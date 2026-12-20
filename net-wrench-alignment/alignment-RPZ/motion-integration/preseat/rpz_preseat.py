"""Strategy A integration. Only Autonomy owns pump writes. Motion owns valves."""
import json
import math
import time
from pathlib import Path

STRATEGY = "PRESPIN_AFTER_SEAT"


def approved():
    path = Path(__file__).with_name("preseat.json")
    cfg = json.loads(path.read_text(encoding="utf-8"))
    if cfg.get("strategy") != STRATEGY:
        raise RuntimeError("UNSUPPORTED_PRESEAT_STRATEGY")
    # Existing Autonomy may wait indefinitely for manual box selection.
    if (cfg.get("continuous_closed_inlet_approved") is not True
            or cfg.get("dual_a10_geometry_verified") is not True
            or not all(isinstance(cfg.get(k), str) and cfg[k].strip()
                       for k in ("pump_model", "approval_reference", "geometry_reference"))):
        raise RuntimeError("PRESPIN_NOT_APPROVED")
    return cfg


def prespin(rt):
    approved()
    if rt.vacuum_enabled is not True or rt.pressure_check is not True:
        raise RuntimeError("PRESPIN_REQUIRES_REAL_FEEDBACK")
    # Existing SetEnabled adapter rejects unacknowledged / mismatched outputs.
    rt.set_pump(True, "robot_autonomy")
    if rt.outputs().get("pump") is not True:
        raise RuntimeError("PUMP_UNCONFIRMED")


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
    """Only after RollingSender.execute returned for the final matched sequence."""
    host = session.host
    ex = host.executor
    start = host.now_ns()
    limit = time.monotonic() + ex.policy["stationary_wait_s"]
    while True:
        host.check()
        now = host.now_ns()
        check_pair(ex)
        check_plc(ex.rpz_plc, now, session.sides)
        with session.lock:
            if seated(session, now, start) and stopped(ex, now, start):
                break
        if time.monotonic() >= limit:
            raise RuntimeError("SEATED_HOLD_TIMEOUT")
        time.sleep(.005)
    # Reserve both arms together before concurrent commands. No retry, no auto-release.
    from concurrent.futures import ThreadPoolExecutor
    with session.lock:
        if getattr(session, "rpz_requested", False):
            raise RuntimeError("DUPLICATE_VALVE_REQUEST")
        session.rpz_requested = True
        if session.fault:
            raise RuntimeError(session.fault)
    def dispatch(side):
        host.check()
        check_pair(ex)
        if session.fault or not stopped(ex, host.now_ns(), start):
            raise RuntimeError("LOST_HOLD_BEFORE_VALVE")
        session._open_valve(side)

    with ThreadPoolExecutor(max_workers=len(session.sides)) as pool:
        list(pool.map(dispatch, session.sides))
    if session.fault:
        raise RuntimeError(session.fault)
    since = max(session.outcome[s]["valve_opened_ns"] for s in session.sides)
    deadline = time.monotonic() + host.pressure_timeout_s
    while True:
        host.check()
        if session.fault:
            raise RuntimeError(session.fault)
        check_pair(ex)
        m = ex.rpz_plc
        if m and m.header.stamp.sec * 10**9 + m.header.stamp.nanosec > since:
            check_plc(m, host.now_ns(), session.sides, opened=True, since=since)
            return
        if time.monotonic() >= deadline:
            raise RuntimeError("VALVE_PLC_UNCONFIRMED")
        time.sleep(.005)
