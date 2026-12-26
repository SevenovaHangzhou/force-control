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


def qualify(side, msg, now, model=None, calibration=None,
            allow_static_only=False, static_rpz_closed_loop=None):
    row, = [s for s in msg.status if s.name == ROOT + "/" + side]
    data = {v.key: v.value for v in row.values}
    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    # A V1 producer certifies the algorithm. Never infer authority from its name.
    if (len(data) != len(row.values) or row.hardware_id != SERIAL[side]
            or not 0 < stamp <= now or now-stamp > 1_500_000_000):
        raise ValueError("NET_IDENTITY_OR_TIME")
    static_only = data.get("static_only") == "True"
    if static_rpz_closed_loop is None:
        # Backward-compatible name for already-rendered test configurations.
        static_rpz_closed_loop = allow_static_only
    if "contract_version" in data:
        if data["contract_version"] != "la77.net.v1":
            raise ValueError("NET_UNKNOWN_VERSION")
        # A physical static profile can be used for the low-speed RPZ seating loop when
        # the deployment explicitly opts into RPZ static admission.  This does not
        # promote the producer to dynamic closed-loop qualification.  In this mode
        # pose coverage and dynamic qualification are advisory diagnostics.  The
        # hard gates remain fresh net data, a valid session zero, the A10 model,
        # READY state, model/calibration identity, and publisher uniqueness.
        required = ("net_valid", "zero_valid", "data_fresh", "tool_model_matched")
        if not (static_rpz_closed_loop and static_only):
            required += ("pose_verified", "algorithm_qualified", "closed_loop_eligible")
        for key in required:
            if data.get(key) != "True":
                raise ValueError("NET_NOT_READY:" + key)
        observation_ok = (data.get("observation_only") == "False"
                          or (static_rpz_closed_loop and static_only
                              and data.get("observation_only") == "True"))
        if (not observation_ok
                or data.get("startup_state") != "READY"
                or int(data["zero_ttl_ns"]) != TTL_NS
                or not 0 < int(data["max_sample_age_ns"]) <= 30_000_000):
            raise ValueError("NET_POLICY")
    else:
        # Only genuine legacy messages may use the old profile checks.
        if (any(k in data for k in ("algorithm_qualified", "closed_loop_eligible",
                                    "net_valid", "pose_verified", "publication_mode"))
                or data.get("observation_only", "False") != "False"
                or data["model_kind"] != "physical" or data["automatic_tare"] != "False"
                or data["bias_owner"] != "r6" or not 0 < float(data["mass_kg"]) < float("inf")):
            raise ValueError("R6_UNQUALIFIED")
    zero = int(data["session_zero"])
    if "contract_version" in data:
        sample = int(data["source_stamp_ns"])
        if not zero <= sample <= stamp or stamp-sample > int(data["max_sample_age_ns"]):
            raise ValueError("NET_STALE_AT_SOURCE")
    source_gate = data["source_valid"] == "True"
    coverage_gate = data["coverage_supported"] == "True"
    if not (row.level in (b'\x00', 0) and data["tool_version"] == "A10"
            and source_gate
            and (coverage_gate or (static_rpz_closed_loop and static_only))
            and data["calibration_id"] and int(data["writer_pid"]) > 0
            and 0 < zero <= stamp and now-zero < TTL_NS
            and len(data["runtime_model_sha256"]) == 64
            and all(c in '0123456789abcdef' for c in data['runtime_model_sha256'])
            and (model is None or model == data["runtime_model_sha256"])
            and (calibration is None or calibration == data["calibration_id"])):
        raise ValueError("NET_UNQUALIFIED")
    identity = (zero, data["writer_pid"], data["calibration_id"], data["runtime_model_sha256"])
    if "contract_version" in data:
        # A different estimator must not inherit the previous estimator's active session.
        return identity + (data["contract_version"], data["model_kind"], data.get("algorithm_id", ""))
    return identity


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
