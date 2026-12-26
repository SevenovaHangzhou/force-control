"""Read-only driver discovery. No mode change, enable, reset or JTC client."""
import math
import time
from typing import Callable

from controller_manager_msgs.srv import ListControllers
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import GetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from .model import load_arm_model
from .readback import ArmReadback
from .rolling_hold import RollingHold
from .rolling_rejection import RollingRejections

AXES = [f'{side}_joint{i}' for side in ('right', 'left') for i in range(1, 8)] + ['updown']
ROLLING_PARAMETER_TYPES = {
    "joints": 9, "joint_position_lower": 8, "joint_position_upper": 8,
    "joint_velocity_limits": 8, "joint_acceleration_limits": 8,
    "position_margin": 3, "position_margins": 8, "stop_deceleration": 8, "stop_jerk": 8,
    "buffer_capacity": 2, "max_horizon_ms": 2, "update_timeout_ms": 2, "replace_lead_ms": 2,
}
ROLLING_PARAMETERS = list(ROLLING_PARAMETER_TYPES)
ENABLE_DIAGNOSTIC = "/robot/rt_control/enable_manager"


class RosBridge(Node):
    def __init__(self, joint_state_topic, console):
        super().__init__('cartesian_motion_feedback')
        self.console = console
        self._group = ReentrantCallbackGroup()
        self._pending = {}
        self._manager = self._controller = self._standstill_group = ''
        self._motion_groups = ()
        self._standstill_parameters = self._rolling_parameters = None
        self.rolling_hold = self.rolling_parameters = self.rolling_rejections = None
        self.rolling_parameters_at = self.model_at = -math.inf
        self._readback = ArmReadback(self, self._group, console)
        self.create_subscription(JointState, joint_state_topic, self._joint_states,
                                 qos_profile_sensor_data, callback_group=self._group)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._diagnostics,
                                 qos_profile_sensor_data, callback_group=self._group)
        self._controllers = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self._manager_parameters = self.create_client(GetParameters, '/controller_manager/get_parameters')
        self.create_timer(.5, self._refresh)

    def _request(self, key: str, client, request, callback: Callable) -> None:
        prior = self._pending.get(key)
        if prior is not None and not prior[0].done():
            if time.monotonic() - prior[1] < 3.0:
                return
            client.remove_pending_request(prior[0])
        if client is None or not client.service_is_ready():
            return
        future = client.call_async(request)
        self._pending[key] = (future, time.monotonic())

        def finished(done) -> None:
            current = self._pending.get(key)
            if current is None or current[0] is not done:
                return
            try:
                callback(done.result())
            except Exception as exc:  # noqa: BLE001 - logged; the next refresh retries
                self.get_logger().warning(f"{key}: {exc}")

        future.add_done_callback(finished)

    def _refresh(self) -> None:
        if self.console is None:
            return
        self._request(
            "controllers", self._controllers, ListControllers.Request(), self._received_controllers
        )
        if self._standstill_parameters is not None:
            groups = self._motion_groups
            names = ["motion_groups", *(f"{group}.motion_joints" for group in groups)]
            self._request("standstill_joints", self._standstill_parameters,
                GetParameters.Request(names=names),
                lambda response: self._received_standstill_joints(groups, response))
        if self._rolling_parameters is not None:
            self._request("rolling_parameters", self._rolling_parameters,
                          GetParameters.Request(names=ROLLING_PARAMETERS), self._received_rolling_parameters)
        if self.rolling_parameters:
            self._request("model", self._manager_parameters,
                          GetParameters.Request(names=["robot_description"]), self._model)

    def _model(self, response):
        xml = response.values[0].string_value if response.values else ''
        if not xml or self.rolling_parameters is None:
            return
        c = self.console
        if c.model is None:
            c.set_model(load_arm_model(xml, AXES, mesh_prefix='/jog-mesh/'))
        elif xml != c.model.source_xml:
            c.error = '运行模型已更换，请停稳后重启节点'
            return
        self.model_at = time.monotonic()

    def _received_controllers(self, response):
        items = response.controller
        managers = [c for c in items if c.type.endswith('/EnableManagerController')]
        rolling = [c for c in items if c.type.endswith('/RollingTrajectoryController')]
        valid = (len(managers) == len(rolling) == 1 and managers[0].state == 'active'
                 and self._manager in ('', managers[0].name)
                 and self._controller in ('', rolling[0].name))
        evidence = self._readback.evidence
        with evidence.lock:
            evidence.controllers_at = time.monotonic()
            evidence.rolling_active = valid and rolling[0].state == 'active'
            evidence.jtc_active = any(c.type.endswith('/JointTrajectoryController')
                and c.state == 'active' and any(i.split('/')[0] in AXES for i in c.claimed_interfaces)
                for c in items)
        if not valid or self._controller:
            return
        self._manager = managers[0].name
        self._controller = self.console.controller = rolling[0].name
        self._standstill_parameters = self.create_client(GetParameters, f'/{self._manager}/get_parameters')
        self._rolling_parameters = self.create_client(GetParameters, f'/{self._controller}/get_parameters')
        self.rolling_hold = RollingHold(self, self._controller, self._group)
        self.rolling_rejections = RollingRejections(self, self._controller, self._group)

    def _received_standstill_joints(self, groups, response):
        values = response.values
        if len(values) != 1 + len(groups) or any(value.type != 9 for value in values):
            self._readback.motion_joints = ()
            return
        self._motion_groups = tuple(values[0].string_array_value)
        joints = {group: tuple(value.string_array_value) for group, value in zip(groups, values[1:])}
        group = next((g for g, names in joints.items() if names == tuple(self.console.joint_names)), "")
        if group != self._standstill_group:
            self._readback.evidence.confirm_standstill(False, time.monotonic())
            self._readback.pending = None
            self._readback.standstill_client = None if not group else self.create_client(
                Trigger, f"/{self._manager}/{group}/confirm_standstill", callback_group=self._group)
            self._standstill_group = group
        self._readback.motion_joints = joints.get(group, ())
        self._readback.motion_joints_at = time.monotonic()

    def _received_rolling_parameters(self, response):
        fields = {2: "integer_value", 3: "double_value", 8: "double_array_value", 9: "string_array_value"}
        valid = (len(response.values) == len(ROLLING_PARAMETERS) and all(
            v.type == ROLLING_PARAMETER_TYPES[n]
            for n, v in zip(ROLLING_PARAMETERS, response.values)))
        if not valid:
            # Do not keep using a prior controller's limits after a mode or deployment change.
            self.rolling_parameters = None
            self.rolling_parameters_at = -float("inf")
            return
        self.rolling_parameters = {
            n: list(getattr(v, fields[v.type])) if v.type in (8, 9)
            else getattr(v, fields[v.type])
            for n, v in zip(ROLLING_PARAMETERS, response.values)
        }
        if self.rolling_parameters['joints'] != AXES:
            self.rolling_parameters = None
            self.console.error = '要求右臂 7 轴、左臂 7 轴、updown 的固定轴序'
            return
        if self.console.bound_parameters is None:
            self.console.bound_parameters = self.rolling_parameters
        elif self.rolling_parameters != self.console.bound_parameters:
            self.console.error = 'Rolling 限值或轴序已改变，请停稳后重启节点'
            return
        self.rolling_parameters_at = time.monotonic()

    def _joint_states(self, message: JointState) -> None:
        if self.console is not None:
            stamp = message.header.stamp
            self.console.receive_joints(message.name, message.position, message.velocity,
                                        stamp.sec * 10**9 + stamp.nanosec)

    def _diagnostics(self, message: DiagnosticArray) -> None:
        for status in message.status:
            if status.name == ENABLE_DIAGNOSTIC and self.console is not None:
                values = {item.key: item.value for item in status.values}
                self.console.update(
                    enable_state=values.get("state", "UNKNOWN"),
                    enable_stage=values.get("stage", ""),
                    enable_at=time.monotonic(),
                )
