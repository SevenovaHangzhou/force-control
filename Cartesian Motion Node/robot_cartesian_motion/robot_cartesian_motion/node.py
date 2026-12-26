"""Standalone Cartesian target Action node.

The process observes the active Rolling controller. It never switches modes, enables the
robot, resets faults, or publishes a trajectory during startup.
"""
import json
import math
import threading

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from robot_cartesian_interfaces.action import MoveCartesian
from robot_cartesian_interfaces.srv import ComputeCartesianReach
from std_msgs.msg import String
from std_srvs.srv import Trigger

from ament_index_python.packages import get_package_share_directory
from robot_cartesian_motion.arm.console import ArmConsole
from robot_cartesian_motion.arm.model import resolve_mesh
from robot_cartesian_motion.arm.rolling_output import RollingOutput
from robot_cartesian_motion.arm.ros_bridge import RosBridge
from robot_cartesian_motion.cartesian.runtime import load_settings
from .gateway import Gateway
from .motion import Command, Limits, MotionRunner


class CartesianMotionNode(Node):
    def __init__(self, *, runner=None, **kwargs):
        super().__init__('cartesian_motion', **kwargs)
        defaults = vars(Limits())
        values = {key: self.declare_parameter(key, value).value for key, value in defaults.items()}
        self.limits = Limits(**values)
        self._busy = False
        self._cancel = threading.Event()
        self._lock = threading.Lock()
        self._group = ReentrantCallbackGroup()
        self.bridge = None
        self.console = None
        self.gateway = None
        if runner is None:
            settings_path = self.declare_parameter('jog_config', '').value
            joint_topic = self.declare_parameter('joint_state_topic', '/joint_states').value
            if not settings_path:
                raise ValueError('jog_config must point to an explicit collision and TCP configuration')
            settings = load_settings(settings_path)
            self.console = ArmConsole(lambda: self.count_publishers('/rt/arms/rolling/target_batch'))
            self.bridge = RosBridge(joint_topic, self.console)
            from robot_cartesian_motion._rolling_sender import Sender
            sender = Sender(100)
            self.console.jog_output = RollingOutput(self.console, self.bridge, sender)
            gateway = Gateway(self.console, self.bridge, settings,
                lambda path: resolve_mesh(path, get_package_share_directory),
                lambda: self.count_publishers('/rt/arms/rolling/target_batch'))
            runner = MotionRunner(gateway, self.limits)
            self.gateway = gateway
        self.runner = runner
        self._status = self.create_publisher(String, '~/status', 10)
        self._action = ActionServer(self, MoveCartesian, '~/move', self._execute,
            goal_callback=self._goal, cancel_callback=self._cancel_goal,
            callback_group=self._group)
        self._stop = self.create_service(Trigger, '~/stop', self._stop_request,
            callback_group=self._group)
        self._reach = self.create_service(ComputeCartesianReach, '~/reach', self._reach_request,
            callback_group=self._group) if self.gateway else None
        self._authority_timer = self.create_timer(.1, self._poll_authority,
            callback_group=self._group) if self.bridge else None
        self.get_logger().info('Ready: ~/move, no startup motion or mode switch')

    def _poll_authority(self):
        if self.console:
            self.console.poll_authority()

    def _goal(self, request):
        try:
            Command.parse(request, self.limits)
        except Exception as exc:
            self.get_logger().warning(str(exc))
            return GoalResponse.REJECT
        with self._lock:
            if self._busy or self.runner.blocked:
                return GoalResponse.REJECT
            self._busy = True
            self._cancel = threading.Event()
        return GoalResponse.ACCEPT

    def _cancel_goal(self, _handle):
        self._cancel.set()
        return CancelResponse.ACCEPT

    def _stop_request(self, _request, response):
        with self._lock:
            response.success = self._busy
            if self._busy:
                self._cancel.set()
        response.message = '已请求停车' if response.success else '当前没有运动目标'
        return response

    def _reach_request(self, request, response):
        if self._busy or self.runner.blocked:
            response.success = False
            response.message = '运动或停车确认处理中，保持上一次 TCP 限幅'
            response.payload_json = '{}'
            return response
        try:
            payload = self.gateway.reach(request.arm)
            response.success = True
            response.message = '当前姿态的局部连续估计'
            response.payload_json = json.dumps(payload, ensure_ascii=False, allow_nan=False)
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            response.payload_json = '{}'
        return response

    def _execute(self, handle):
        def feedback(state):
            handle.publish_feedback(MoveCartesian.Feedback(**state))
        try:
            command = Command.parse(handle.request, self.limits)
            outcome = self.runner.execute(command, self._cancel, feedback)
            raw = vars(outcome).copy()
            values = {key: None if isinstance(value, float) and not math.isfinite(value) else value
                      for key, value in raw.items()}
            self._status.publish(String(data=json.dumps(values, ensure_ascii=False, allow_nan=False)))
            if outcome.success:
                handle.succeed()
            elif handle.is_cancel_requested and outcome.stopped:
                handle.canceled()
            else:
                handle.abort()
            return MoveCartesian.Result(**raw)
        finally:
            with self._lock:
                self._busy = False

    def close(self):
        self._cancel.set()
        if self._authority_timer:
            self.destroy_timer(self._authority_timer)
        self._action.destroy()
        if self.bridge:
            self.bridge.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CartesianMotionNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    if node.bridge:
        executor.add_node(node.bridge)
    try:
        executor.spin()
    finally:
        node.close()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
