"""Dual A10 net-wrench contract. No ROS imports or motion authority."""
from math import isfinite, isclose

SERIAL = {"left": "2640142", "right": "2640145"}
ROOT = "/la77_net_wrench"
DIAG = ROOT + "/diagnostics"
TTL_NS = 5400_000_000_000


def topics(side):
    if side not in SERIAL:
        raise ValueError("SIDE")
    base = ROOT + "/" + side
    return {base+"/external_wrench": "geometry_msgs/msg/WrenchStamped",
            base+"/source_valid": "std_msgs/msg/Bool",
            base+"/coverage_supported": "std_msgs/msg/Bool",
            DIAG: "diagnostic_msgs/msg/DiagnosticArray"}


def check_graph(node, side):
    if node.get_node_names_and_namespaces().count((ROOT[1:], "/")) != 1:
        raise ValueError("R6_NODE_COUNT")
    for topic, kind in topics(side).items():
        pubs = node.get_publishers_info_by_topic(topic)
        if len(pubs) != 1 or (pubs[0].node_name, pubs[0].node_namespace,
                              pubs[0].topic_type) != (ROOT[1:], "/", kind):
            raise ValueError("R6_ENDPOINT:" + topic)


def qualify(side, msg, now, model=None, calibration=None):
    row, = [s for s in msg.status if s.name == ROOT + "/" + side]
    data = {v.key: v.value for v in row.values}
    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    zero = int(data["session_zero"])
    if not (len(data) == len(row.values) and row.level in (b'\x00', 0)
            and row.hardware_id == SERIAL[side] and data["tool_version"] == "A10"
            and data["model_kind"] == "physical" and data["automatic_tare"] == "False"
            and data["source_valid"] == data["coverage_supported"] == "True"
            and data["bias_owner"] == "r6" and data["calibration_id"]
            and int(data["writer_pid"]) > 0 and 0 < float(data["mass_kg"]) < float('inf')
            and 0 <= now-stamp <= 1_500_000_000 and 0 < zero <= stamp
            and now-zero < TTL_NS and len(data["runtime_model_sha256"]) == 64
            and all(c in '0123456789abcdef' for c in data['runtime_model_sha256'])
            and (model is None or model == data["runtime_model_sha256"])
            and (calibration is None or calibration == data["calibration_id"])):
        raise ValueError("R6_UNQUALIFIED")
    return (zero, data["writer_pid"], data["calibration_id"], data["runtime_model_sha256"])


def check_profile(side, p):
    if (p["input_frame"] != side+"_ft_sensor_link"
            or p["cup_frame"] != "rpz_"+side+"_a10_cup"
            or p["wrench_topic"] != ROOT+"/"+side+"/external_wrench"
            or p["tare"].get("validate_only") is not True
            or p["tare"].get("stddev_sliding") is not True
            or p["tare"].get("allow_degraded") is not False
            or p["tare"]["duration_s"] != 0.2):
        raise ValueError("A10_PROFILE_MISMATCH")
    for key, expected in [("r_sc_m", (0,0,.1427)), ("q_c_s_xyzw", (0,0,2**-.5,2**-.5))]:
        if len(p[key]) != len(expected) or not all(
                isclose(x,y,abs_tol=1e-7) for x,y in zip(p[key],expected)):
            raise ValueError("A10_GEOMETRY:"+key)


def check_wrench(side, msg, now):
    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    if (msg.header.frame_id != side+"_ft_sensor_link" or not 0 <= now-stamp <= 30_000_000
            or not all(isfinite(v) for vec in (msg.wrench.force, msg.wrench.torque)
                       for v in (vec.x,vec.y,vec.z))):
        raise ValueError("R6_INVALID_WRENCH")
    return stamp
