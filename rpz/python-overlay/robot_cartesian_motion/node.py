"""ROS 2 Action front end. No HTTP server and no automatic enable/reset."""
import json
import math
from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray
from robot_cartesian_interfaces.action import MoveCartesian
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
import yaml

from integ_operator_web.arm.console import ArmConsole
from integ_operator_web.arm.console_types import config_from_mapping
from integ_operator_web.arm.model import resolve_mesh
from integ_operator_web.arm.rolling_output import RollingOutput
from integ_operator_web.arm.ros_bridge import RosBridge
from integ_operator_web.cartesian.runtime import load_settings

from .gateway import Gateway
from .motion import Command, Limits, MotionRunner, Outcome


class CartesianMotionNode(Node):
    def __init__(self, *, runner=None, **kwargs):
        super().__init__('cartesian_motion', **kwargs)
        defaults = vars(Limits())
        self.limits = Limits(**{key: self.declare_parameter(key, value).value for key, value in defaults.items()})
        self._busy = False
        self._lock = threading.Lock()
        self._cancel = threading.Event()
        self._external_cancel = None
        self._group = ReentrantCallbackGroup()
        self.bridge = None
        if runner is None:
            arm_path = self.declare_parameter('arm_config', '').value
            settings_path = self.declare_parameter('jog_config', '').value
            joints = self.declare_parameter('joint_state_topic', '/joint_states').value
            if not arm_path or not settings_path:
                raise ValueError('Set arm_config and jog_config to explicit deployment files')
            config = config_from_mapping(yaml.safe_load(Path(arm_path).read_text()))
            settings = load_settings(settings_path)
            self.bridge = RosBridge(joints, node_name='cartesian_motion_feedback')
            console = ArmConsole(config, '', self.bridge,
                Path.home() / '.local/state/rt-control/cartesian-node-unused-poses.json')
            self.bridge.attach_console(console)
            from integ_operator_web._rolling_sender import Sender
            console.jog_output = RollingOutput(console, self.bridge, Sender(100))
            gateway = Gateway(console, self.bridge, settings,
                lambda path: resolve_mesh(path, get_package_share_directory),
                lambda: self.count_publishers('/rt/arms/rolling/target_batch'))
            runner = MotionRunner(gateway, self.limits)
        self.runner = runner
        self._status = self.create_publisher(String, '~/status', 10)
        self._action = ActionServer(self, MoveCartesian, '~/move', self._execute,
            goal_callback=self._goal, cancel_callback=self._cancel_goal, callback_group=self._group)
        self._rpz_status = None
        self.rpz_stream = None
        self._rpz_stop = self.create_client(Trigger, '/rpz_direct/right/alignment/confirm_contact_stop',
            callback_group=self._group)
        self._rpz_input = self.create_client(SetBool, '/rpz_stream_adapter/set_input_enabled',
            callback_group=self._group)
        self._rpz_feedback = self.create_subscription(DiagnosticArray,
            '/rpz_direct/right/alignment/status', self._read_rpz, 10, callback_group=self._group)
        self._rpz_start = self.create_client(Trigger, '/rpz_direct/right/alignment/start',
            callback_group=self._group)
        self._rpz_action = ActionServer(self, MoveCartesian, '~/rpz_approach',
            self._execute_rpz, goal_callback=self._rpz_goal, cancel_callback=self._cancel_goal,
            callback_group=self._group)
        self._stop = self.create_service(Trigger, '~/stop', self._stop_request, callback_group=self._group)
        # The webpage normally polls this state. A standalone node must also
        # reconcile fresh idle/terminal evidence when no Action is executing.
        self._authority_timer = self.create_timer(.1, self._poll_authority,
            callback_group=self._group) if self.bridge else None
        self.get_logger().info('Ready: ~/move (XYZ metres, RPY degrees, default 0.01 m/s and 3 deg/s); no startup motion')

    def reserve_external_execution(self, cancel):
        with self._lock:
            if self._busy or self.runner.blocked:
                return False
            self._busy = True
            self._external_cancel = cancel
            return True

    def release_external_execution(self, stopped):
        with self._lock:
            if not stopped:
                self.runner.blocked = True
            self._external_cancel = None
            self._busy = False

    def _poll_authority(self):
        self.bridge.console.poll_authority()

    def _goal(self, request):
        try:
            Command.parse(request, self.limits)
        except (ValueError, TypeError) as exc:
            self.get_logger().warning(str(exc))
            return GoalResponse.REJECT
        except Exception as exc:
            self.get_logger().warning(str(exc))
            return GoalResponse.REJECT
        with self._lock:
            if self._busy or self.runner.blocked:
                return GoalResponse.REJECT
            self._busy = True
            self._cancel.clear()
        return GoalResponse.ACCEPT

    def _cancel_goal(self, _handle):
        self._cancel.set()
        return CancelResponse.ACCEPT

    def _stop_request(self, _request, response):
        with self._lock:
            response.success = self._busy
            if self._busy:
                self._cancel.set()
                if self._external_cancel:
                    self._external_cancel()
        response.message = '已请求减速停止，结果以 Action 终态及 stopped 为准' if response.success else '当前没有运动目标'
        return response

    def _read_rpz(self, message):
        if message.status and message.status[0].name == '/rpz_direct/right/alignment/alignment':
            stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            self._rpz_status = (stamp, {item.key: item.value for item in message.status[0].values})

    def _rpz_goal(self, request):
        if request.arm != 'right' or self.rpz_stream is None or not all(
                client.service_is_ready() for client in (self._rpz_start, self._rpz_stop, self._rpz_input)):
            return GoalResponse.REJECT
        return self._goal(request)

    def _execute_rpz(self, handle):
        return self._execute(handle, parallel_tare=True)

    def _execute(self, handle, parallel_tare=False):
        def feedback(state):
            handle.publish_feedback(MoveCartesian.Feedback(**state))
        try:
            command = Command.parse(handle.request, self.limits)
            if parallel_tare:
                previous = self._rpz_status
                previous_session = previous[1].get("session") if previous else None
                floor = self.get_clock().now().nanoseconds
                future = self._rpz_start.call_async(Trigger.Request())
                self.get_logger().info(f'RPZ tare requested with approach planning stamp_ns={floor}')

                def allow_motion():
                    deadline = time.monotonic() + 3.0
                    while not self._cancel.is_set() and time.monotonic() < deadline:
                        if future.done():
                            response = future.result()
                            if response is None or not response.success:
                                raise ValueError(response.message if response else "RPZ_TARE_REQUEST_FAILED")
                        status = self._rpz_status
                        if status and status[0] >= floor:
                            stamp, values = status
                            if values.get('phase') == 'FAULT':
                                raise ValueError(values.get('reason') or 'RPZ_TARE_FAILED')
                            if (0 <= self.get_clock().now().nanoseconds - stamp <= 100_000_000
                                    and values.get('phase') == 'WAIT_CONTACT'
                                    and values.get('session') not in (None, previous_session)
                                    and values.get('tare_ready') == 'true'
                                    and values.get('pose_synchronized') == 'true'):
                                return
                        time.sleep(0.01)
                    raise ValueError('RPZ_TARE_NOT_READY')

                session = None
                user_cancel = self._cancel

                def current_status():
                    observed = self._rpz_status
                    if observed is None:
                        return {}
                    stamp, values = observed
                    if stamp < floor or not 0 <= self.get_clock().now().nanoseconds - stamp <= 100_000_000:
                        return {}
                    return values

                def contact_authorized():
                    nonlocal session
                    allow_motion()
                    session = self._rpz_status[1]['session']

                class ApproachCancellation:
                    def is_set(inner):
                        if user_cancel.is_set():
                            return True
                        if session is None:
                            return False
                        status = current_status()
                        return (status.get('session') != session or
                                status.get('phase') != 'WAIT_CONTACT')

                    def set(inner):
                        user_cancel.set()

                def retain_for_seating(stopped):
                    gateway = self.runner.gateway
                    stream = self.rpz_stream

                    def finish(code):
                        stopped.success = not code
                        stopped.error_code = code
                        return stopped

                    def await_reply(future, timeout=3.0):
                        deadline = time.monotonic() + timeout
                        while not future.done() and not user_cancel.is_set() and time.monotonic() < deadline:
                            gateway.sample()
                            time.sleep(.01)
                        answer = future.result() if future.done() else None
                        if answer is None or not answer.success or user_cancel.is_set():
                            raise ValueError(answer.message if answer else 'RPZ_HANDOFF_TIMEOUT')

                    def seated(status):
                        return (status.get('session') == session and
                                status.get('phase') == 'ALIGNED_CANDIDATE' and
                                status.get('seated_reported') == 'true')

                    status = current_status()
                    attempted = False
                    try:
                        if user_cancel.is_set():
                            return finish('cancelled')
                        if status.get('session') != session or status.get('phase') != 'WAIT_SETTLED':
                            return finish(status.get('reason') or 'RPZ_CONTACT_NOT_CONFIRMED')
                        self.get_logger().info('RPZ contact braking complete, Rolling lease retained')
                        with stream.lock:
                            generation = stream.input_generation
                        await_reply(self._rpz_stop.call_async(Trigger.Request()))
                        deadline = time.monotonic() + 3.0
                        while time.monotonic() < deadline and not user_cancel.is_set():
                            status = current_status()
                            if seated(status):
                                return finish('')
                            if (status.get('session') == session and status.get('output_valid') == 'true'):
                                break
                            gateway.sample()
                            time.sleep(.01)
                        else:
                            return finish('RPZ_CORRECTION_UNAVAILABLE')
                        attempted = True
                        await_reply(self._rpz_input.call_async(SetBool.Request(data=True)))
                        deadline = time.monotonic() + 3.0
                        while time.monotonic() < deadline and not user_cancel.is_set():
                            status = current_status()
                            if seated(status):
                                return finish('')
                            with stream.lock:
                                target = stream.targets['right'].latest
                                if (stream.input_generation > generation and stream.input_enabled and target
                                        and target.session_id == stream.input_sessions.get('right')):
                                    stream.targets['right'].bind(target.session_id)
                                    break
                            gateway.sample()
                            time.sleep(.01)
                        else:
                            return finish('RPZ_CORRECTION_TIMEOUT')
                        result = stream.run_retained('right', user_cancel)
                        if result.stopped:
                            status = current_status()
                            if result.success and not seated(status):
                                return finish('RPZ_SEATING_NOT_CONFIRMED')
                        return result
                    except Exception as exc:
                        return finish(str(exc) or type(exc).__name__)
                    finally:
                        try:
                            if attempted:
                                self._rpz_input.call_async(SetBool.Request(data=False))
                            if gateway.acquired and gateway.stopped():
                                gateway.release()
                        finally:
                            if gateway.acquired:
                                self.runner.blocked = True

                stream = self.rpz_stream
                with stream.lock:
                    stream.unified = True
                try:
                    outcome = self.runner.execute(command, ApproachCancellation(), feedback,
                        before_publish=contact_authorized, retained_stop=retain_for_seating)
                    if outcome.success and not outcome.error_code and not (
                            current_status().get('phase') == 'ALIGNED_CANDIDATE'
                            and current_status().get('seated_reported') == 'true'):
                        outcome.success = False
                        outcome.error_code = 'RPZ_NO_CONTACT'
                finally:
                    with stream.lock:
                        stream.unified = False
            else:
                outcome = self.runner.execute(command, self._cancel, feedback)
            result = MoveCartesian.Result(**vars(outcome))
            report = {k: None if isinstance(v, float) and not math.isfinite(v) else v
                      for k, v in vars(outcome).items()}
            self._status.publish(String(data=json.dumps(report, ensure_ascii=False, allow_nan=False)))
            # rclpy Humble caches severity per call site. Keep success and
            # failure on separate lines so a later failure retains its result.
            message = json.dumps(report, ensure_ascii=False, allow_nan=False)
            if outcome.success:
                self.get_logger().info(message)
            else:
                self.get_logger().warning(message)
            if outcome.success:
                handle.succeed()
            elif handle.is_cancel_requested and outcome.stopped:
                handle.canceled()
            else:
                handle.abort()
            return result
        finally:
            with self._lock:
                self._busy = False

    def close(self):
        self._cancel.set()
        if self._authority_timer:
            self.destroy_timer(self._authority_timer)
        self._action.destroy()
        self._rpz_action.destroy()
        if self.bridge:
            self.bridge.console.jog_output.close()
            self.bridge.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = CartesianMotionNode()
        executor.add_node(node)
        if node.bridge:
            executor.add_node(node.bridge)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node._cancel.set()
        executor.shutdown()
        if node:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
