"""Replay actual labelled PDO captures in an isolated ROS domain."""

import argparse
import json
import os
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from control_msgs.msg import DynamicJointState, InterfaceValue
from geometry_msgs.msg import WrenchStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from robot_system_interfaces.msg import DomainReadiness
from scipy.spatial.transform import Rotation
from std_msgs.msg import String


def gravity_vectors(path, q):
    joints = {j.find("child").get("link"): j for j in ET.parse(path).findall("joint")}
    link = "left_ft_sensor_link"
    chain = []
    while link in joints:
        j = joints[link]
        chain.append(j)
        link = j.find("parent").get("link")
    result = np.broadcast_to(np.eye(3), (len(q), 3, 3)).copy()
    for j in chain[::-1]:
        origin = j.find("origin")
        fixed = [0, 0, 0] if origin is None else [float(x) for x in origin.get("rpy", "0 0 0").split()]
        result = result @ Rotation.from_euler("xyz", fixed).as_matrix()
        if j.get("type") in ("revolute", "continuous"):
            column = int(j.get("name")[-1]) - 1
            axis = [float(x) for x in j.find("axis").get("xyz").split()]
            result = result @ Rotation.from_rotvec(q[:, column, None] * axis).as_matrix()
    return -result[:, 2, :]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captured", type=Path)
    parser.add_argument("resources", type=Path)
    parser.add_argument("--synthetic-distinct", action="store_true",
                        help="Use every recorded row with a simulated fresh sensor counter.")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") != "231" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("Replay requires isolated localhost ROS domain 231")
    names = ("startup_baseline", "P05", "P10")
    recordings = [np.load(args.captured / (name + ".npz"), allow_pickle=False)["raw"] for name in names]
    cfg = json.loads((args.resources / "left_calibration.json").read_text())
    model = args.resources / "approved.urdf"
    predictions = []
    for raw in recordings:
        force = cfg["mass_kg"] * 9.80665 * gravity_vectors(model, raw[:, 10:])
        predictions.append(np.c_[force, np.cross(cfg["center_of_mass_sensor_m"], force)])
    rclpy.init()
    node = rclpy.create_node("la77_recorded_sample_replay")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    description = node.create_publisher(String, "/robot_description", qos)
    source = node.create_publisher(DynamicJointState, "/la77/left/rt_feedback_1khz", qos_profile_sensor_data)
    ready = node.create_publisher(DomainReadiness, "/rt/readiness", 10)
    packet = DynamicJointState()
    packet.joint_names = [*(f"left_joint{i}" for i in range(1, 8)), "ethercat_slave_18",
                          "ethercat_master", "ethercat_domain", "left_wrist_force_sensor"]
    packet.interface_values = [
        *[InterfaceValue(interface_names=["position"], values=[0.]) for _ in range(7)],
        InterfaceValue(interface_names=["al_state"], values=[8.]),
        InterfaceValue(interface_names=["link_up"], values=[1.]),
        InterfaceValue(interface_names=["process_data_age_ms"], values=[0.]),
        InterfaceValue(interface_names=[*[f"channel_{i}_raw" for i in range(1, 7)],
                                        "status_code_raw", "sample_counter_raw"], values=[0.] * 8),
    ]
    count = 0
    expected = {}
    seen = set()
    errors = {name: [] for name in names}
    bias = None

    def check(msg):
        nonlocal bias
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp in seen or stamp not in expected:
            return
        if bias is None:
            records = sorted((args.resources / "records").glob("*_startup_bias.json"))
            if not records:
                return
            bias = np.asarray(json.loads(records[-1].read_text())["bias"])
        seen.add(stamp)
        index, reference = expected[stamp]
        f, m = msg.wrench.force, msg.wrench.torque
        actual = np.asarray([f.x, f.y, f.z, m.x, m.y, m.z])
        errors[names[index]].append(float(np.max(np.abs(actual - reference + bias))))

    sub = node.create_subscription(WrenchStamped, "/la77_framework_trial/channels/left/external_wrench",
                                   check, qos_profile_sensor_data)
    description.publish(String(data=model.read_text()))
    start = time.monotonic()
    counter, previous = 200000, None
    last_ready = 0
    try:
        while (elapsed := time.monotonic() - start) < 26.0:
            if elapsed - last_ready >= 0.2:
                ready.publish(DomainReadiness(readiness_name="la77_left_calibration", ready=True,
                                              producer_instance_id="isolated-replay-231"))
                last_ready = elapsed
            index = 0 if elapsed < 9 or elapsed >= 21 else (1 if elapsed < 15 else 2)
            recording = recordings[index]
            row_id = count % len(recording)
            raw = recording[row_id]
            frame_counter = (index, count if args.synthetic_distinct else int(raw[2]))
            if frame_counter != previous:
                counter += 1 if args.synthetic_distinct else 2
            stamp = node.get_clock().now().nanoseconds
            packet.header.stamp.sec, packet.header.stamp.nanosec = divmod(stamp, 10**9)
            for i in range(7):
                packet.interface_values[i].values = [float(raw[10+i])]
            packet.interface_values[-1].values = [*map(float, raw[4:10]), float(raw[3]), float(counter)]
            if frame_counter != previous:
                expected[stamp] = (index, raw[4:10] / 10000 - predictions[index][row_id])
            previous = frame_counter
            source.publish(packet)
            count += 1
            rclpy.spin_once(node, timeout_sec=0)
            delay = start + count / 1000 - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        result = {name: {"matched_independent_samples": len(rows), "max_abs_error": max(rows, default=None)}
                  for name, rows in errors.items()}
        print(json.dumps(result, indent=2), flush=True)
        assert all(len(rows) >= 200 and max(rows) < 1e-8 for rows in errors.values()), result
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
