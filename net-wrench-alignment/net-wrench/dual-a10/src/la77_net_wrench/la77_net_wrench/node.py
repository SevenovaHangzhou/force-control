"""Read-only dual-wrist ROS 2 publisher. It never writes tare or motor commands."""
from pathlib import Path
import hashlib
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Bool
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from .compensation import Compensator
from .source import WristSource
from .coverage import TrainingSupport


class NetWrenchNode(Node):
    def __init__(self):
        super().__init__('la77_net_wrench')
        share = Path(get_package_share_directory('la77_net_wrench'))
        defaults = dict(bundle_path=str(share/'config/compensation.json'), model_path=str(share/'config/model.urdf'),
                        coverage_path=str(share/'config/coverage.json'),
                        runtime_urdf_path='', shm_directory='/dev/shm', shm_segment='',
                        source_domain=int(os.environ.get('ROS_DOMAIN_ID', '0')), source_max_age_s=.2,
                        expected_slaves=27, poll_period_s=.002, publish_auxiliary=False,
                        compute_backend='native')
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        get = lambda name: self.get_parameter(name).value
        if not get('runtime_urdf_path'):
            raise ValueError('runtime_urdf_path is required to verify the runtime sensor rotation chain')
        if get('source_max_age_s') <= 0 or get('poll_period_s') <= 0 or get('expected_slaves') <= 0:
            raise ValueError('Source age, poll period and slave count must be positive')
        self.compensator = Compensator(get('bundle_path'), get('model_path'), get('runtime_urdf_path'),
                                      backend=get('compute_backend'))
        xml = Path(get('runtime_urdf_path')).read_text().strip()
        self.runtime_digest = hashlib.sha256(xml.encode()).hexdigest()
        self.training_support = TrainingSupport(get('coverage_path'), self.compensator, get('bundle_path'))
        qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.pubs, self.valid_pubs, self.wrench_messages = {}, {}, {}
        self.valid = {side: False for side in self.compensator.bundle['sides']}
        self.count = dict.fromkeys(self.valid, 0)
        self.latest_positions = dict.fromkeys(self.valid)
        self.coverage_status = dict.fromkeys(self.valid)
        self.source_valid_pubs, self.coverage_pubs = {}, {}
        self.last_error, self.faulted = 'Waiting for independent samples', False
        self.auxiliary = get('publish_auxiliary')
        for side in self.valid:
            topics = {'external_wrench': 'external_wrench'}
            if self.auxiliary:
                topics.update(raw_wrench='raw_wrench', predicted_load='predicted_load')
            self.pubs[side] = {key: self.create_publisher(WrenchStamped, f'~/{side}/{topic}', qos) for key, topic in topics.items()}
            self.wrench_messages[side] = {key: WrenchStamped() for key in topics}
            for message in self.wrench_messages[side].values():
                message.header.frame_id = self.compensator.bundle['sides'][side]['sensor_frame']
            self.valid_pubs[side] = self.create_publisher(Bool, f'~/{side}/valid', 1)
            self.source_valid_pubs[side] = self.create_publisher(Bool, f'~/{side}/source_valid', 1)
            self.coverage_pubs[side] = self.create_publisher(Bool, f'~/{side}/coverage_supported', 1)
        self.diagnostics = self.create_publisher(DiagnosticArray, '~/diagnostics', 4)
        # DDS registration and executor startup can exceed the age limit. The
        # first acquisition callback establishes the live cursor, exactly once.
        self.source = None
        self.cpu_start = time.process_time_ns()
        self.interval_start = time.monotonic_ns()
        self.max_poll_ns = self.max_poll_cycles = 0
        self.poll_period_ns = round(get('poll_period_s') * 1e9)
        if self.poll_period_ns < 1:
            raise ValueError('poll_period_s is shorter than one nanosecond')
        self.previous_poll_ns = None
        self.poll_overruns = self.missed_polls = self.max_gap_ns = 0
        self.max_net_age_ns = dict.fromkeys(self.valid, 0)
        self.source_parameters = dict(domain=get('source_domain'), directory=get('shm_directory'),
                                      segment=get('shm_segment'), age_s=get('source_max_age_s'),
                                      expected_slaves=get('expected_slaves'))
        self.poll_timer = self.create_timer(get('poll_period_s'), self.poll)
        self.health_timer = self.create_timer(.1, self.publish_validity)
        self.diag_timer = self.create_timer(1., self.publish_diagnostics)
        self.get_logger().info('Static tool compensation; backend=' + get('compute_backend') +
                               '; source attaches on first acquisition')

    def poll(self):
        started = time.monotonic_ns()
        if self.previous_poll_ns is not None:
            gap = started - self.previous_poll_ns
            self.max_gap_ns = max(self.max_gap_ns, gap)
            self.missed_polls += max(0, gap // self.poll_period_ns - 1)
        self.previous_poll_ns = started
        try:
            if self.source is None:
                self.source = WristSource(self.compensator, **self.source_parameters)
            batch, samples = self.source.read()
            self.max_poll_cycles = max(self.max_poll_cycles, len(batch.seqs))
            for side, rows in samples.items():
                self.valid[side] = rows['valid']
                if not len(rows['stamp_ns']):
                    continue
                net, raw, load = self.compensator.compensate_rows(side, rows)
                self.latest_positions[side] = (int(rows['stamp_ns'][-1]), rows['positions'])
                for index, stamp in enumerate(rows['stamp_ns']):
                    age = time.time_ns() - int(stamp)
                    if not 0 <= age <= self.source_parameters['age_s'] * 1e9:
                        raise RuntimeError('NET_SAMPLE_EXPIRED:' + side)
                    self.max_net_age_ns[side] = max(self.max_net_age_ns[side], age)
                    self.publish_wrench(side, 'external_wrench', stamp, net[index])
                    if self.auxiliary:
                        self.publish_wrench(side, 'raw_wrench', stamp, raw[index])
                        self.publish_wrench(side, 'predicted_load', stamp, load[index])
                self.count[side] += len(rows['stamp_ns'])
            self.last_error = '' if all(self.valid.values()) else 'Waiting for fresh wrist samples'
            elapsed = time.monotonic_ns() - started
            self.max_poll_ns = max(self.max_poll_ns, elapsed)
            self.poll_overruns += int(elapsed > self.poll_period_ns)
        except Exception as exc:
            self.faulted = True
            self.last_error = str(exc)
            self.valid = dict.fromkeys(self.valid, False)
            self.poll_timer.cancel()
            self.publish_validity()
            self.publish_diagnostics()
            self.get_logger().error('Input fault; wrench publishing stopped. ' + self.last_error)

    def publish_wrench(self, side, kind, stamp, values):
        # SingleThreadedExecutor calls publish synchronously; rclpy converts the
        # message to the RMW representation before returning. Separate objects
        # per side/topic keep auxiliary publishing independent.
        message = self.wrench_messages[side][kind]
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(int(stamp), 1_000_000_000)
        message.wrench.force.x = float(values[0])
        message.wrench.force.y = float(values[1])
        message.wrench.force.z = float(values[2])
        message.wrench.torque.x = float(values[3])
        message.wrench.torque.y = float(values[4])
        message.wrench.torque.z = float(values[5])
        self.pubs[side][kind].publish(message)

    def publish_validity(self):
        for side, publisher in self.valid_pubs.items():
            latest = self.latest_positions[side]
            if self.valid[side] and latest is not None:
                stamp, batch_positions = latest
                positions = {name: values[-1:] for name, values in batch_positions.items()}
                gravity = self.compensator.gravity[side].gravity(positions)[0]
                q = [positions[name][0] for name in self.compensator.bundle['sides'][side]['joint_names']]
                self.coverage_status[side] = dict(self.training_support.assess(side, gravity, q), source_stamp_ns=stamp)
            supported = bool(self.valid[side] and self.coverage_status[side] is not None
                             and self.coverage_status[side]['coverage_supported'])
            publisher.publish(Bool(data=bool(self.valid[side])))
            self.source_valid_pubs[side].publish(Bool(data=bool(self.valid[side])))
            self.coverage_pubs[side].publish(Bool(data=supported))

    def publish_diagnostics(self):
        now, cpu = time.monotonic_ns(), time.process_time_ns()
        cpu_pct = 100. * (cpu-self.cpu_start) / max(1, now-self.interval_start)
        self.interval_start, self.cpu_start = now, cpu
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        for side in self.valid:
            status = DiagnosticStatus()
            status.name, status.hardware_id = self.get_fully_qualified_name()+'/'+side, self.compensator.bundle['sides'][side]['sensor_serial']
            support = self.coverage_status[side]
            supported = bool(support is not None and support['coverage_supported'])
            status.level = (DiagnosticStatus.OK if supported else DiagnosticStatus.WARN) if self.valid[side] else DiagnosticStatus.ERROR if self.faulted else DiagnosticStatus.WARN
            status.message = ('Source healthy; within empirical training support; accuracy not certified' if supported
                              else 'Source healthy; outside empirical training support or assessment pending') if self.valid[side] else self.last_error
            values = dict(published=self.count[side], ring_gaps=self.source.gaps if self.source else 0,
                                   process_cpu_pct=cpu_pct, max_poll_us=self.max_poll_ns / 1000.,
                                   max_poll_cycles=self.max_poll_cycles,
                                   max_poll_gap_us=self.max_gap_ns/1000., missed_poll_periods=self.missed_polls,
                                   poll_overruns=self.poll_overruns, max_net_age_ms=self.max_net_age_ns[side]/1e6,
                                   writer_pid=self.source.reader.writer_pid if self.source else 0,
                                   source_cycles=self.source.total_cycles if self.source else 0,
                                   source_valid=self.valid[side], static_only=True, automatic_tare=False,
                                   coverage_supported=bool(self.valid[side] and supported), force_error_guaranteed=False)
            binding = self.compensator.bundle['sides'][side]
            values.update(bias_owner='r6', runtime_model_sha256=self.runtime_digest,
                          model_kind=binding['model']['kind'], tool_version=binding.get('tool_version', ''),
                          mass_kg=self.compensator.models[side]['mass'],
                          calibration_id=self.compensator.bundle.get('assembly_id', ''),
                          session_zero=self.compensator.bundle.get('session_zero', {}).get('window_last_ns', ''))
            if support is not None:
                values.update(support)
                values['coverage_supported'] = bool(self.valid[side] and supported)
            for key, value in values.items():
                status.values.append(KeyValue(key=key, value=str(value)))
            message.status.append(status)
        self.diagnostics.publish(message)
        self.max_gap_ns = 0
        self.max_net_age_ns = dict.fromkeys(self.valid, 0)
        self.max_poll_ns = self.max_poll_cycles = 0

    def destroy_node(self):
        self.valid = dict.fromkeys(self.valid, False)
        if rclpy.ok():
            self.publish_validity()
        if self.source is not None:
            self.source.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = NetWrenchNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
