"""Disabled candidate. Force-control owns no pump or valve writes."""
import math
import time


def approved():
    # Policy files and legacy approvals cannot enable this candidate.
    raise RuntimeError("PRESEAT_DISABLED")


def prespin(rt):
    raise RuntimeError("PUMP_CONTROL_FORBIDDEN_FORCE_CONTROL")


def check_plc(msg, now, sides, *, opened=False, since=0):
    if msg is None:
        raise RuntimeError("MISSING_PLC")
    t = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    if not (t > since and 0 <= now - t < 500_000_000 and msg.connected
            and msg.data_fresh and not msg.io_alarm and msg.pump_output_valid
            and msg.left_valve_output_valid and msg.right_valve_output_valid
            and msg.vacuum_pump_on):
        raise RuntimeError("PRESPIN_PLC_INVALID")
    for side in sides:
        if getattr(msg, side + "_solenoid_on") is not opened:
            raise RuntimeError("VALVE_OUTPUT_MISMATCH:" + side)


def check_pair(executor):
    pair = executor.rpz_pair
    if not pair or pair[0] != 3 or not 0 <= time.monotonic()-pair[1] < .5:
        raise RuntimeError("PUMP_PAIR_UNCONFIRMED")


def bind_feedback(executor):
    from std_msgs.msg import UInt8
    from rt_control_interfaces.msg import PlcIoState
    from sensor_msgs.msg import JointState
    from rclpy.qos import qos_profile_sensor_data
    executor.rpz_pair = None
    executor.create_subscription(
        UInt8, "/plc_io_modbus/pump/state",
        lambda m: setattr(executor, "rpz_pair", (m.data, time.monotonic())),
        qos_profile_sensor_data, callback_group=executor.group)
    executor.rpz_plc = executor.rpz_joint = None
    for typ, topic, field in [(PlcIoState, "/plc/io_state", "rpz_plc"),
                              (JointState, "/joint_states", "rpz_joint")]:
        executor.create_subscription(typ, topic, lambda m, f=field: setattr(executor, f, m),
                                     qos_profile_sensor_data, callback_group=executor.group)


def ready(host, session):
    approved()
    if host.request.get("vacuum_policy") != "strict" or session.vacuum_only:
        raise RuntimeError("REQUIRES_STRICT_FORCE_MODE")
    if not session.sides or not set(session.sides) <= {"left", "right"}:
        raise RuntimeError("BAD_SIDES")
    for side in session.sides:
        if session.config["sides"][side]["cup"] != "rpz_" + side + "_a10_cup":
            raise RuntimeError("A10_REQUIRED:" + side)
    check_pair(host.executor)
    check_plc(host.executor.rpz_plc, host.now_ns(), session.sides)


def stopped(executor, now, after):
    state = executor.sender.state()
    if (state is None or state.state != state.HOLDING or state.stop_reason != state.STOP_COMPLETED
            or state.last_sequence != executor.sender.sequence):
        raise RuntimeError("HOLD_ACK_REQUIRED")
    j = executor.rpz_joint
    if j is None:
        return False
    stamp = j.header.stamp.sec * 10**9 + j.header.stamp.nanosec
    if not after < stamp <= now or now - stamp > 100_000_000:
        return False
    speed = dict(zip(j.name, j.velocity))
    joints = [f"{side}_joint{i}" for side in ("left", "right") for i in range(1, 8)]
    return (len(speed) == len(j.name)
            and all(abs(speed.get(k, math.inf)) <= .005 for k in joints)
            and abs(speed.get("updown", math.inf)) <= .001)


def seated(session, now, after):
    p = session.config["policy"]
    if session.fault:
        raise RuntimeError(session.fault)
    for side in session.sides:
        rec = session.outcome[side]
        if (rec.get("end_reason") != "SEATED" or rec.get("seated") is not True
                or rec.get("contact") is not True or rec.get("valve_opened")):
            raise RuntimeError("SEAT_REQUIRED:" + side)
        t, w, receipt = session.last_sample[side]
        if (not 0 <= now-t <= session.config["input_timeout_s"]*1e9
                or not 0 <= time.monotonic()-receipt <= session.config["input_timeout_s"]):
            raise RuntimeError("STALE_WRENCH:" + side)
        if t <= after:
            return False
        axial = p["axial_force_sign"] * (w[2] - session.tares[side].mean[2])
        if not p["seat_hold_min_n"] <= axial <= p["seat_hold_max_n"]:
            raise RuntimeError("SEAT_LOST:" + side)
    return True


def after_final(session):
    raise RuntimeError("PUMP_VALVE_CONTROL_FORBIDDEN_FORCE_CONTROL")
