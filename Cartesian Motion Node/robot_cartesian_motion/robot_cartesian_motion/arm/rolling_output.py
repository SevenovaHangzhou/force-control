"""Only send validated windows on an already active Rolling controller."""

import math

from .console_types import ConsoleError
from .console_types import STATE_STALE_S
from .rolling_hold import holding_identity
from .rolling_axes import held_scope_axes
from ..cartesian.rolling_capacity import point_capacity


def time_ns(value):
    if not isinstance(value, dict) or set(value) != {"sec", "nanosec"}:
        raise ValueError("invalid ROS time")
    sec, nano = value["sec"], value["nanosec"]
    if (
        type(sec) is not int
        or type(nano) is not int
        or not 0 <= sec < 2**31
        or not 0 <= nano < 10**9
    ):
        raise ValueError("invalid ROS time")
    return sec * 10**9 + nano


class RollingOutput:
    def __init__(self, console, bridge, sender):
        self.console, self.bridge, self.sender = console, bridge, sender
        self.started = False
        self.hold_reference = None

    def snapshot(self):
        result = self.sender.status()
        evidence = self.bridge._readback.evidence
        with evidence.lock:
            state = evidence.rolling
            result["state_age_s"] = (
                evidence.clock() - evidence.rolling_at
                if math.isfinite(evidence.rolling_at)
                else None
            )
            result["controller"] = (
                None
                if state is None
                else {
                    key: getattr(state, key)
                    for key in ("epoch", "state", "last_sequence", "last_result", "stop_reason")
                }
            )
        rejections = getattr(self.bridge, "rolling_rejections", None)
        result["rejection_detail"] = (
            rejections.matching(result["controller"], (self.bridge.rolling_parameters or {}).get("joints", ()))
            if rejections
            else None
        )
        return result

    def ready(self):
        return (not self.console._mode_busy and self._controller_ready()
                and self.console.publisher_count() == 1)

    def begin(self, connection, body):
        c = self.console
        with c._lock:
            owner = c._permit_for(connection)
            if owner is None or owner.entry != "jog":
                raise ConsoleError("lease_required", "请先获取双臂控制权")
            c.authority.require(owner)
            identity = (c.model.source_sha256 if c.model else None, list(c.joint_names))
            if (body.get("model_sha256"), body.get("joint_names")) != identity:
                raise ConsoleError("jog_model_mismatch", "模型或双臂轴序与运动节点不一致")
            rolling_names = self._joint_names()
        with c.reserve_begin():
            with c._lock:
                owner = c._permit_for(connection)
                c.authority.require(owner)
                # The mode reservation is ours here; only controller readiness is checked.
                if not self._controller_ready() or not self.sender.reset():
                    raise ConsoleError(
                        "jog_not_ready", "需要已使能、Rolling HOLDING 和完整停稳反馈"
                    )
                before = holding_identity(self.snapshot(), self.sender)
            # Keep the mode reservation, but let disconnect/stop invalidate its
            # permit while the read-only service is in flight.
            if self.bridge.rolling_hold is None:
                raise ConsoleError("jog_hold_unavailable", "Rolling 指令保持值查询尚未发现")
            positions = self.bridge.rolling_hold.query(rolling_names)
            with c._lock:
                c.authority.require(owner)
                if (
                    not self._controller_ready()
                    or holding_identity(self.snapshot(), self.sender) != before
                    or self._joint_names() != rolling_names
                ):
                    raise ConsoleError("jog_hold_changed", "Rolling 保持状态已变化，未启动运动")
                c._reserve_motion(connection)
                self.hold_reference = {"positions": positions, "identity": before}
                self.started = False
                c._jog_busy = True
                return {
                    "positions": dict(c.robot.positions),
                    "parameters": self.bridge.rolling_parameters,
                    "rolling": self.snapshot(),
                    "hold_reference": self.hold_reference,
                }

    def _joint_names(self):
        c = self.console
        parameters = self.bridge.rolling_parameters
        if c.model is None or parameters is None:
            raise ConsoleError("jog_not_ready", "运行模型或 Rolling 参数未就绪")
        names = tuple(parameters["joints"])
        sender_axes = getattr(self.sender, "AXIS_COUNT", None)
        bounded = getattr(self.sender, "POINTS_BOUNDED", None)
        wire_capacity = getattr(self.sender, "MAX_POINTS", None)
        if (type(sender_axes) is not int or len(names) != sender_axes
                or bounded is not True or type(wire_capacity) is not int
                or wire_capacity < 2):
            raise ConsoleError("jog_wire_mismatch", "Rolling 轴数或点序列与发送端编译接口不一致，请使用匹配接口重新构建")
        try:
            held_scope_axes(c.model.source_xml, c.joint_names, names)
        except ValueError as exc:
            raise ConsoleError("jog_axes", str(exc)) from exc
        return names

    def _feedback_ready(self):
        c, b = self.console, self.bridge
        now = c._clock()
        return (
            c.model is not None
            and c.robot.enable_state == "ENABLED"
            and now - c.robot.enable_at <= STATE_STALE_S
            and now - c.robot.feedback_at <= c.config.max_feedback_age
            and b.rolling_parameters is not None
            and now - b.rolling_parameters_at <= STATE_STALE_S
        )

    def _controller_ready(self):
        e = self.bridge._readback.evidence
        return (
            self._feedback_ready()
            and e.rolling_active
            and not e.jtc_active
            and self.console.idle_probe(-math.inf)
        )

    def publish(self, connection, body):
        c = self.console
        with c._lock:
            owner = c._permit_for(connection)
            if owner is None or owner.entry != "jog" or not c._jog_busy:
                raise ConsoleError("lease_required", "末端运动未持有双臂执行资源")
            c.authority.require(owner)
            if c.authority.poll(owner)["phase"] != "moving":
                raise ConsoleError("jog_not_started", "末端运动尚未启动")
            if not self._feedback_ready() or not c.can_stream():
                raise ConsoleError("rolling_interrupted", "反馈、使能、发布者或 Rolling 激活状态已改变")
            window = body["window"]
            lead_ms = self._validate(window)
            result = self.sender.send(window)
            if result == int(self.sender.SendResult.SENT):
                self.started = True
            return {"send_result": result, "rolling": self.snapshot(), "lead_ms": lead_ms}

    def _validate(self, window):
        parameters = self.bridge.rolling_parameters
        points = window["points"]
        capacity = point_capacity(parameters)
        wire_capacity = self.sender.MAX_POINTS
        if (capacity > wire_capacity or type(window["final"]) is not bool or len(points) < 2
                or len(points) > capacity):
            raise ValueError("invalid Rolling window")
        start, previous = time_ns(window["replace_from"]), -1
        for point in points:
            at = time_ns(point["time_from_start"])
            if at <= previous or (previous < 0 and at != 0):
                raise ValueError("Rolling knots must increase from zero")
            previous = at
            for key in ("positions", "velocities"):
                values = point[key]
                if len(values) != len(parameters["joints"]) or any(
                    type(v) not in (int, float) or not math.isfinite(v) for v in values
                ):
                    raise ValueError("invalid Rolling joint values")
        if window["final"] and any(v != 0 for v in points[-1]["velocities"]):
            raise ValueError("final window must end at rest")
        if not self.started:
            self._validate_start(points)
        # Include the first-window hold check in the last pre-send time read.
        now = self.sender.status()["ros_time_ns"]
        if start < now + parameters["replace_lead_ms"] * 10**6:
            raise ConsoleError("jog_late", f"发送前接缝提前量 {(start-now)/1e6:.2f} ms，"
                               f"低于要求 {parameters['replace_lead_ms']} ms")
        if start + previous > now + parameters["max_horizon_ms"] * 10**6:
            raise ValueError("Rolling horizon exceeded")
        return (start - now) / 1e6

    def _validate_start(self, points):
        reference = self.hold_reference
        if (
            reference is None
            or holding_identity(self.snapshot(), self.sender) != reference["identity"]
        ):
            raise ConsoleError("jog_hold_changed", "首窗发布前 Rolling 保持状态已变化，请重新按键")
        first = points[0]
        for axis, name in enumerate(self.bridge.rolling_parameters["joints"]):
            if (
                first["positions"][axis] != reference["positions"][name]
                or first["velocities"][axis] != 0.0
            ):
                raise ConsoleError("jog_start_mismatch", f"{name} 首点未对齐控制器保持指令，未发布")

    def stop(self, connection, *, release=False):
        c = self.console
        with c._lock:
            owner = c._permit_for(connection)
            if owner is not None and owner.entry == "jog":
                phase = c.authority.poll(owner)["phase"]
                if phase in ("moving", "stopping"):
                    c.authority.request_stop(owner, release=release)
                elif release:
                    c.authority.release(owner)
        return {"stopping": c._jog_busy}

    def poll(self):
        c = self.console
        if not c._jog_busy:
            return
        phase = self.sender.status()["phase"]
        phases = self.sender.Phase
        if phase in (int(phases.START_TIMED_OUT), int(phases.INTERRUPTED)):
            c._authority_unknown = True
        ended = phase in (int(phases.COMPLETED), int(phases.STOPPED), int(phases.REJECTED))
        never_sent = not self.started and c.authority.poll()["phase"] == "stopping"
        if ended or never_sent:
            c._jog_busy = False
            c._authority_outcome_at = c._clock()

    def close(self):
        self.sender.close()
