"""Private continuous consumer. Explicit start; serial left/right execution."""
from dataclasses import asdict
import json
from pathlib import Path
import threading
from types import SimpleNamespace

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from admittance_trial_interfaces.msg import CartesianSuggestion
from admittance_trial_interfaces.srv import StartStream

from .configuration import load
from .contracts import from_message, validate, LatestTarget
from .stream_runner import StreamRunner


class StreamNode(Node):
    def __init__(self, *, shared_motion=None, **kwargs):
        super().__init__('cartesian_admittance_stream', **kwargs)
        self.config, self.cores = load(self.declare_parameter('config', '').value)
        self.targets = {s: LatestTarget() for s in self.cores}
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.worker = None
        self.active = None
        self.unified = False
        self.input_error = ''
        self.bridge = None
        self.runner = None
        self.shared_motion = shared_motion
        self.auto_start = self.config.get('auto_start_from_input_switch', False)
        self.input_enabled = False
        self.input_generation = -1
        self.input_sessions = {}
        self.attempted_generation = None
        self.last_outcome = None
        self.status = self.create_publisher(String, '~/status', 10)
        self.subs = [self.create_subscription(CartesianSuggestion,
            self.config['suggestion_topics'][s], lambda msg, side=s: self.receive(side, msg), 1)
            for s in self.cores]
        if self.config['execution']['enabled'] is True:
            if shared_motion is None:
                self.setup_gateway()
            else:
                self.bridge = shared_motion.bridge
                self.runner = StreamRunner(shared_motion.runner.gateway, self.config['stream'])
        if self.auto_start:
            self.subs.append(self.create_subscription(String, self.config['input_switch']['state_topic'],
                self.on_input_state, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                               reliability=ReliabilityPolicy.RELIABLE)))
        self.create_service(StartStream, '~/start', self.start)
        self.create_service(Trigger, '~/stop', self.stop)
        self.create_timer(self.config['status_period_s'], self.poll)

    def setup_gateway(self):
        from ament_index_python.packages import get_package_share_directory
        import yaml
        from integ_operator_web.arm.console import ArmConsole
        from integ_operator_web.arm.console_types import config_from_mapping
        from integ_operator_web.arm.model import resolve_mesh
        from integ_operator_web.arm.rolling_output import RollingOutput
        from integ_operator_web.arm.ros_bridge import RosBridge
        from integ_operator_web.cartesian.runtime import load_settings
        from integ_operator_web._rolling_sender import Sender
        from robot_cartesian_motion.gateway import Gateway
        e = self.config['execution']
        arm = config_from_mapping(yaml.safe_load(Path(e['arm_config']).read_text()))
        settings = load_settings(e['jog_config'])
        self.bridge = RosBridge(e['joint_state_topic'], node_name='admittance_stream_feedback')
        console = ArmConsole(arm, '', self.bridge, Path(e['unused_pose_store']))
        self.bridge.attach_console(console)
        console.jog_output = RollingOutput(console, self.bridge, Sender(100))
        gateway = Gateway(console, self.bridge, settings,
            lambda path: resolve_mesh(path, get_package_share_directory),
            lambda: self.count_publishers('/rt/arms/rolling/target_batch'))
        self.runner = StreamRunner(gateway, self.config['stream'])

    def on_input_state(self, msg):
        with self.lock:
            try:
                state = json.loads(msg.data)
                if type(state['enabled']) is not bool or type(state['generation']) is not int:
                    raise ValueError('BAD_INPUT_SWITCH_STATE')
                if state['enabled'] and state['generation'] != self.input_generation:
                    self.input_error = ''
                self.input_enabled = state['enabled']
                self.input_generation = state['generation']
                self.input_sessions = state['source_sessions']
                if not self.input_enabled:
                    if self.active and state.get('reason') not in ('STARTUP', 'INPUT_DISABLED', 'EXPLICIT_RESET'):
                        self.input_error = state.get('reason', 'INPUT_DISABLED')
                    self.cancel.set()
                    for slot in self.targets.values():
                        slot.latest = None
            except Exception:
                self.input_enabled = False
                self.cancel.set()

    def receive(self, side, msg):
        with self.lock:
            if self.auto_start and not self.input_enabled:
                return
            if not msg.valid:
                if self.active == side:
                    self.input_error = '' if msg.reason in ('INPUT_DISABLED', 'EXPLICIT_RESET') else msg.reason or 'INVALID_SUGGESTION'
                    self.cancel.set()
                self.targets[side].latest = None
                return
            try:
                result = validate(from_message(msg), self.cores[side], self.get_clock().now().nanoseconds)
                self.targets[side].accept(result)
            except Exception as exc:
                if self.active == side:
                    self.input_error = str(exc)
                    self.cancel.set()
                self.status.publish(String(data=json.dumps({'arm': side, 'accepted': False, 'reason': str(exc)})))

    def start(self, request, response):
        with self.lock:
            try:
                if self.runner is None:
                    raise ValueError('EXECUTION_DISABLED_PREVIEW_ONLY')
                if self.unified or self.active is not None or self.worker and self.worker.is_alive():
                    raise ValueError('BUSY')
                if self.runner.blocked:
                    raise ValueError('STOP_UNCONFIRMED')
                core = self.cores[request.arm]
                slot = self.targets[request.arm]
                validate(slot.latest, core, self.get_clock().now().nanoseconds)
                if self.auto_start and (not self.input_enabled or
                        self.input_sessions.get(request.arm) != request.source_session_id):
                    raise ValueError('INPUT_SWITCH_NOT_ARMED')
                slot.bind(request.source_session_id)
                if self.shared_motion and not self.shared_motion.reserve_external_execution(self.cancel.set):
                    slot.release()
                    raise ValueError('CARTESIAN_EXECUTION_BUSY')
                self.active = request.arm
                self.cancel.clear()
                self.input_error = ''
                self.worker = threading.Thread(
                    target=self.run, args=(request.arm, self.input_generation), name='admittance-stream')
                self.worker.start()
                response.accepted, response.reason = True, 'START_REQUEST_ACCEPTED'
            except Exception as exc:
                response.accepted, response.reason = False, str(exc)
        return response

    def run_retained(self, side, external_cancel):
        def latest():
            with self.lock:
                return self.targets[side].latest

        class Cancellation:
            def is_set(inner):
                return self.cancel.is_set() or external_cancel.is_set()

            def set(inner):
                self.cancel.set()

            def wait(inner, duration):
                return self.cancel.wait(duration) or external_cancel.is_set()

        with self.lock:
            self.cancel.clear()
            self.active = side
        try:
            return self.runner.execute(self.cores[side], latest, Cancellation(), retained=True)
        finally:
            with self.lock:
                self.targets[side].release()
                self.active = None

    def run(self, side, generation):
        def latest():
            with self.lock:
                return self.targets[side].latest
        def report(state):
            self.status.publish(String(data=json.dumps(state)))
        outcome = self.runner.execute(self.cores[side], latest, self.cancel, report)
        with self.lock:
            if self.input_error and outcome.stopped:
                outcome.success, outcome.error_code = False, self.input_error
            if (self.auto_start and self.input_enabled and generation == self.input_generation
                    and outcome.error_code and not self.input_error):
                self.input_error = outcome.error_code
            self.targets[side].release()
            self.active = None
            if self.shared_motion:
                self.shared_motion.release_external_execution(outcome.stopped)
            self.last_outcome = {'success': outcome.success, 'stopped': outcome.stopped,
                'error_code': outcome.error_code, 'message': outcome.message}
            # Outcome's unused finite-position error fields are NaN.
            report({k: v for k, v in asdict(outcome).items()
                    if k not in ('position_error_m', 'orientation_error_deg')})

    def stop(self, _, response):
        with self.lock:
            response.success = self.active is not None
            self.cancel.set()
        response.message = 'Stop requested; wait for terminal status with stopped=true'
        return response

    def poll(self):
        if self.bridge and self.shared_motion is None:
            self.bridge.console.poll_authority()
        with self.lock:
            if self.auto_start and not self.unified and self.input_enabled and self.active is None and self.attempted_generation != self.input_generation:
                for side, slot in self.targets.items():
                    if slot.latest is None or slot.latest.session_id != self.input_sessions.get(side):
                        continue
                    self.attempted_generation = self.input_generation
                    response = self.start(SimpleNamespace(arm=side, source_session_id=slot.latest.session_id),
                        SimpleNamespace(accepted=False, reason=''))
                    if not response.accepted:
                        self.input_error = response.reason
                    break
            if self.active and not self.cancel.is_set():
                try:
                    validate(self.targets[self.active].latest, self.cores[self.active], self.get_clock().now().nanoseconds)
                except Exception as exc:
                    self.input_error = str(exc)
                    self.cancel.set()

            self.status.publish(String(data=json.dumps({'active_arm': self.active,
                'input_enabled': self.input_enabled, 'input_generation': self.input_generation,
                'input_error': self.input_error, 'blocked': self.runner.blocked if self.runner else False,
                'timing': self.runner.timing_status() if self.runner else {},
                'last_outcome': self.last_outcome})))

    def request_shutdown(self):
        with self.lock:
            self.auto_start = False
            self.input_enabled = False
            self.cancel.set()

    def close(self):
        self.cancel.set()
        if self.worker:
            self.worker.join()
        if self.bridge and self.shared_motion is None:
            self.bridge.console.jog_output.close()
            self.bridge.destroy_node()


def main(args=None):
    import signal
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    shutdown = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: shutdown.set())
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = StreamNode()
        executor.add_node(node)
        if node.bridge:
            executor.add_node(node.bridge)
        while not shutdown.is_set():
            executor.spin_once(timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.request_shutdown()
            # Keep ROS feedback alive until the worker confirms stopping or
            # records stop_unconfirmed. A signal does not destroy DDS first.
            while node.worker and node.worker.is_alive():
                executor.spin_once(timeout_sec=.02)
            node.close()
        executor.shutdown()
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
