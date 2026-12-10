"""Configure, activate and measure a separate LA77 framework node in a live ROS graph."""

import collections
import json
import os
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import WrenchStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_srvs.srv import Trigger

NAME = "/la77_framework_trial"


def main():
    rclpy.init()
    node = rclpy.create_node("la77_cpp_rate_probe")
    data = []
    status = {}

    def on_wrench(msg):
        w = msg.wrench
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        data.append((stamp, msg.header.frame_id, w.force.x, w.force.y, w.force.z,
                     w.torque.x, w.torque.y, w.torque.z))

    def on_diag(msg):
        for entry in msg.status:
            status.update({v.key: v.value for v in entry.values}, message=entry.message)

    subs = [
        node.create_subscription(WrenchStamped, NAME + "/channels/left/external_wrench",
                                 on_wrench, QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT)),
        node.create_subscription(DiagnosticArray, NAME + "/diagnostics", on_diag, 10),
    ]

    def spin_until(predicate, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not predicate():
            rclpy.spin_once(node, timeout_sec=.025)
        return predicate()

    def call(client, req):
        assert client.wait_for_service(timeout_sec=8)
        future = client.call_async(req)
        assert spin_until(future.done, 5)
        return future.result()

    callback = node.create_client(ChangeState, NAME + "/change_state")
    confirm = node.create_client(Trigger, NAME + "/confirm_startup_bias")
    try:
        for ident in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            req = ChangeState.Request()
            req.transition.id = ident
            assert call(callback, req).success, ident
        assert spin_until(lambda: int(status.get("sample_counter", 0)) > 0, 6), status
        assert not data, "wrench must not be published before zero-bias capture"
        response = call(confirm, Trigger.Request())
        assert response.success, response.message
        assert spin_until(lambda: status.get("integration_wrench_valid") == "true", 12), status
        data.clear()
        start = time.monotonic()
        spin_until(lambda: False, float(os.getenv("LA77_PROBE_SECONDS", "10")))
        span = time.monotonic() - start
        counts = collections.Counter(a[0] for a in data)
        assert data and all(v[1] == "left_ft_sensor_link" for v in data)
        assert len(data) == len(counts), "each source stamp may be emitted only once"
        report = {
            "duration_s": span, "frames": len(data), "independent_stamps": len(counts),
            "received_hz": len(data) / span, "independent_hz": len(counts) / span,
            "repeats": len(data) - len(counts), "diagnostics": status,
        }
        print(json.dumps(report, indent=2))
        assert status.get("integration_wrench_valid") == "true"
        for key in ("backend_net_force_vector_N", "backend_net_torque_vector_Nm"):
            parts = status[key].strip("[]").split(",")
            assert len(parts) == 3 and all(v.startswith(("+", "-")) for v in parts), status
        expected_sensors_hz = int(os.getenv("LA77_EXPECTED_SENSOR_HZ", "500"))
        assert 0.95 * expected_sensors_hz <= report["received_hz"] <= 1.05 * expected_sensors_hz
        if expected_sensors_hz == 500:
            assert int(status["duplicate_source_counters"]) > 0
        elif expected_sensors_hz == 1000:
            assert int(status["duplicate_source_counters"]) == 0
        data.clear()
        req = ChangeState.Request()
        req.transition.id = Transition.TRANSITION_DEACTIVATE
        assert call(callback, req).success
        spin_until(lambda: False, .2)
        data.clear()
        spin_until(lambda: False, .4)
        assert not data, "deactivation must stop output"
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
