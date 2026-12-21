"""Report a net-force threshold crossing only during commanded Cartesian motion."""
from functools import partial
import signal
import time

import rclpy
from geometry_msgs.msg import Vector3Stamped, WrenchStamped
from la77_wrench_interfaces.msg import ContactStatus
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

from .contact import ARMS, Contact, positive, resolve_motion
from .contact_delta import DeltaContact
from .contact_lease import LeaseClient
from .motion_watch import MotionWatch


class ContactDetector(Node):
    def __init__(self, **kwargs):
        super().__init__('la77_contact_detector', **kwargs)
        defaults = dict(motion_node='/alfa_curobo_motion', arm_parameter='', mode_parameter='',
                        arm='both', mode='auto', invert_force_direction=True,
                        side_threshold_n=8., top_threshold_n=8., direction_check=True,
                        trigger_logic='original', reference_ms=200., delta_threshold_n=8.,
                        filter_window_ms=40., contact_confirm_ms=50.,
                        motion_poll_s=.1, motion_timeout_s=.35, service_timeout_s=.5,
                        wrench_timeout_s=.03, valid_timeout_s=.35, publish_hz=50.,
                        wrench_node='/la77_net_wrench',
                        status_topic='/motion/contact/status',
                        output_topic='/motion/contact/{side}/seated')
        cfg = {k:self.declare_parameter(k, v).value for k,v in defaults.items()}
        self.config = cfg
        if cfg['trigger_logic'] not in ('original', 'delta'):
            raise ValueError('trigger_logic must be original or delta')
        self.delta = cfg['trigger_logic'] == 'delta'
        for key, value in defaults.items():
            if isinstance(value, float) and key not in ('filter_window_ms', 'contact_confirm_ms'):
                positive(cfg[key], key)
        if cfg['motion_poll_s'] >= cfg['motion_timeout_s']:
            raise ValueError('motion_poll_s must be shorter than motion_timeout_s')
        cfg['arm'] = cfg['arm'].strip().lower()
        if not resolve_motion(True, 'both' if cfg['arm_parameter'] else cfg['arm'],
                              'side' if cfg['mode_parameter'] else cfg['mode']):
            raise ValueError('Configure remote arm/mode parameter names or fixed arm/mode')
        if '{side}' not in cfg['output_topic'] and (cfg['arm_parameter'] or cfg['arm'] == 'both'):
            raise ValueError('Use {side} in output_topic for multiple arms')
        self.root = cfg['wrench_node'].rstrip('/')
        if not self.root.startswith('/'):
            raise ValueError('wrench_node must be an absolute node name')
        self.publishers_by_arm = {s: self.create_publisher(
            Bool, cfg['output_topic'].replace('{side}', s), 1)
            for s in ARMS if cfg['arm_parameter'] or cfg['arm'] in (s, 'both')}
        self.status_pub = self.create_publisher(ContactStatus, cfg['status_topic'], 1)
        self.observed = {
            s: DeltaContact(s, cfg) if self.delta else Contact(s, cfg['wrench_timeout_s'], cfg['valid_timeout_s'],
                       cfg['invert_force_direction'], direction_check=cfg['direction_check'],
                       filter_window_ms=cfg['filter_window_ms'], contact_confirm_ms=cfg['contact_confirm_ms'])
            for s in ARMS}
        self.last_true = set()
        self.motion = None
        self.subs = []
        self.generation = 0
        self.lease = LeaseClient(self, self.root, self.stream_change, cfg['service_timeout_s'])
        self.watch = MotionWatch(self, cfg, self.set_motion)
        self.interval = 1./cfg['publish_hz']
        self.next_report = dict.fromkeys(ARMS, 0.)
        self.worker = self.create_timer(min(.02, self.interval), self.tick)
        self.worker.cancel()
        self.status_timer = self.create_timer(self.interval, self._publish_status)
        self.status_timer.cancel()
        self.add_on_set_parameters_callback(self._validate_update)

    def _validate_update(self, params):
        for param in params:
            if self.delta or param.name not in ('side_threshold_n','top_threshold_n'):
                return SetParametersResult(successful=False, reason='Startup setting')
            try:
                positive(param.value, param.name)
            except ValueError as exc:
                return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def _clear(self, side):
        if side in self.last_true:
            self.publishers_by_arm[side].publish(Bool(data=False))
            self.last_true.remove(side)
        self.next_report[side] = 0.

    def set_motion(self, motion):
        if self.motion == motion:
            return
        previous = self.motion
        self.motion = motion
        if previous:
            self.status_timer.cancel()
            self.status_pub.publish(ContactStatus())  # Invalidate both arms before a stop or switch.
        if motion:
            self.status_timer.reset()
        self._reset_observations()
        self._start_delta_phase()
        self.lease.request(motion[0] if motion else None)
        if (self.lease.key and previous and motion
                and (previous[1] == 'auto') != (motion[1] == 'auto')):
            # Keep the lease (and any unloaded reference) while changing input frame.
            self.stream_change(True)
        self.worker.reset()
        self.lease.tick()

    def _reset_observations(self):
        start = time.time_ns()
        for s in ARMS:
            self._clear(s)
            self.observed[s].clear(start, self.motion[1] if self.motion else 'auto')

    def stream_change(self, enabled):
        self.generation += 1
        for sub in self.subs:
            self.destroy_subscription(sub)
        self.subs.clear()
        self._reset_observations()
        self._start_delta_phase()
        if enabled:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.force_topics = {}
            if not self.delta and self.motion[1] == 'auto':
                self.force_topics['force_base'] = Vector3Stamped
            if self.delta or self.motion[1] != 'auto' or self.config['direction_check']:
                self.force_topics['external_wrench'] = WrenchStamped
            for arm in self.arms():
                prefix = self.root+'/'+arm+'/'
                for topic, kind in self.force_topics.items():
                    self.subs.append(self.create_subscription(
                        kind, prefix+topic, partial(self._wrench, self.generation, arm), qos))
                self.subs.append(self.create_subscription(
                    Bool, prefix+'source_valid',
                    partial(self._validity, self.generation, arm), 1))

    def _start_delta_phase(self):
        if not self.delta or not self.motion:
            return
        wall_ns, now = time.time_ns(), time.monotonic()
        for side in self.arms():
            self.observed[side].phase(True, wall_ns, now)

    def arms(self):
        return ARMS if self.motion[0]=='both' else (self.motion[0],)

    def _validity(self, generation, arm, msg):
        if generation == self.generation:
            self.observed[arm].validity(msg.data, time.monotonic())
            if not msg.data:
                self._clear(arm)

    def _wrench(self, generation, arm, msg):
        if generation != self.generation:
            return
        stamp = msg.header.stamp
        sample = self.observed[arm]
        base = isinstance(msg, Vector3Stamped)
        if msg.header.frame_id != ('base_footprint' if base else sample.sensor_frame):
            sample.reset()
        else:
            force = msg.vector if base else msg.wrench.force
            sample.sample(stamp.sec*10**9 + stamp.nanosec, msg.header.frame_id,
                          (force.x, force.y, force.z), time.time_ns(), time.monotonic())
        self._report(arm)

    def _decision(self, side, wall_ns, now):
        """None means unavailable, False means valid but not confirmed."""
        sample = self.observed[side]
        if (not self.motion or self.watch.refreshing or now >= self.watch.until
                or not self.lease.key or now >= self.lease.until):
            sample.since_ns = None
            return None
        if self.delta:
            return sample.decision(wall_ns, now)
        if sample.mode is None:
            return None
        threshold = self.get_parameter(sample.mode+'_threshold_n').value
        return sample.above(threshold, wall_ns, now)

    def _unique_source(self, side):
        prefix = self.root+'/'+side+'/'
        if (all(self.count_publishers(prefix+topic) == 1 for topic in self.force_topics)
                and self.count_publishers(prefix+'source_valid') == 1):
            return True
        self.observed[side].reset()
        self._clear(side)
        return False

    def _publish_status(self):
        if not self.motion:
            return
        msg = ContactStatus()
        wall_ns, now = time.time_ns(), time.monotonic()
        for side in self.arms():
            success = self._decision(side, wall_ns, now)
            if success is not None and self._unique_source(side):
                setattr(msg, side+'_valid', True)
                setattr(msg, side+'_success', success)
                setattr(msg, side+'_stamp_ns', self.observed[side].last_ns)
        self.status_pub.publish(msg)

    def _report(self, side):
        now = time.monotonic()
        if not self._decision(side, time.time_ns(), now):
            self._clear(side)
            return
        due = self.next_report[side]
        if now < due:
            return
        if not self._unique_source(side):
            return
        self.publishers_by_arm[side].publish(Bool(data=True))
        self.last_true.add(side)
        self.next_report[side] = (due if now - due < self.interval else now) + self.interval

    def tick(self):
        if self.motion and time.monotonic() >= self.watch.until:
            self.set_motion(None)
        self.lease.tick()
        if not self.motion:
            if not self.lease.pending and not self.lease.releasing:
                self.worker.cancel()
            return
        if not self.lease.key:
            return
        for side in self.arms():
            self._report(side)

    def close(self, executor):
        self.watch.close()
        self.set_motion(None)
        stop = time.monotonic()+self.config['service_timeout_s']
        while rclpy.ok() and (self.lease.pending or self.lease.releasing) and time.monotonic()<stop:
            executor.spin_once(timeout_sec=.01)
            self.lease.tick()


def main(args=None):
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    previous = {sig:signal.signal(sig, stop) for sig in (signal.SIGINT,signal.SIGTERM)}
    node = None
    executor = SingleThreadedExecutor()
    try:
        node = ContactDetector()
        executor.add_node(node)
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node and rclpy.ok():
            node.close(executor)
        executor.shutdown()
        if node:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in previous.items():
            signal.signal(sig,handler)
