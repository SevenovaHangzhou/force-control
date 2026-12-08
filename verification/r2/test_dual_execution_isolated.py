"""Exercise the dual ROS request, two arm feeds, paired executor and terminal result."""
import json
import os
import sys
import time
from threading import RLock
from types import SimpleNamespace as NS
from unittest.mock import patch

from admittance_trial_interfaces.msg import CartesianSuggestion
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from admittance_pipeline import dual_execution as api

SIDES = api.SIDES


class Bench:
    def __init__(self, node, case):
        self.node = node
        self.case = case
        self.phase = dict.fromkeys(SIDES, "IDLE")
        self.enabled = dict.fromkeys(SIDES, False)
        self.sessions = dict.fromkeys(SIDES, 0)
        self.events = []
        self.joint_windows = []
        self.tick = 0
        self.ready = node.create_publisher(String, "/motion/rpz/precontact_reached", 10)
        self.status = {}
        self.targets = {}
        self.writer = node.create_publisher(String, "/rt/arms/rolling/target_batch", 10)
        node.create_subscription(String, "/motion/rpz/result", self.record_result, 10)
        for side in SIDES:
            prefix = f"/rpz_direct/{side}/alignment"
            self.status[side] = node.create_publisher(DiagnosticArray, prefix + "/status", 10)
            self.targets[side] = node.create_publisher(CartesianSuggestion,
                                                       f"/rpz_dual_{side}_adapter/{side}/suggestion", 10)
            node.create_service(Trigger, prefix + "/start", lambda req, res, s=side: self.start(s, res))
            node.create_service(Trigger, prefix + "/stop", lambda req, res, s=side: self.stop(s, res))
            node.create_service(SetBool, f"/rpz_dual_{side}_adapter/set_input_enabled",
                                lambda req, res, s=side: self.switch(s, req, res))
        node.create_timer(.02, self.publish)

    def record_result(self, msg):
        self.events.append(json.loads(msg.data))

    def start(self, side, response):
        self.phase[side] = "SEARCHING"
        self.sessions[side] += 1
        response.success = True
        return response

    def stop(self, side, response):
        self.phase[side] = "IDLE"
        response.success = True
        return response

    def switch(self, side, request, response):
        self.enabled[side] = request.data
        response.success = True
        return response

    def publish(self):
        self.tick += 1
        now = self.node.get_clock().now()
        if self.enabled["left"] and len(self.joint_windows) >= 3:
            self.phase["left"] = "ALIGNED_CANDIDATE"
        if self.enabled["right"] and len(self.joint_windows) >= 7:
            self.phase["right"] = "FAULT" if self.case == "fault" else "ALIGNED_CANDIDATE"
        for side in SIDES:
            seated = self.phase[side] == "ALIGNED_CANDIDATE"
            values = {
                "phase": self.phase[side], "reason": "SOURCE_STALE" if self.phase[side] == "FAULT" else "",
                "session": str(self.sessions[side]), "pose_synchronized": "true",
                "source_stamp_ns": str(now.nanoseconds), "in_window": str(seated).lower(),
                "seated_reported": str(seated).lower(), "tare_ready": "true", "output_valid": "true",
            }
            status = DiagnosticStatus(values=[KeyValue(key=k, value=v) for k, v in values.items()])
            result = DiagnosticArray(status=[status])
            result.header.stamp = now.to_msg()
            self.status[side].publish(result)
            if self.enabled[side]:
                self.targets[side].publish(CartesianSuggestion(
                    arm=side, valid=True, session_id=f"{side}-{self.sessions[side]}",
                    source_ns=now.nanoseconds, sequence=self.tick))

    def run(self, cores, pair, cancel, progress, holding):
        deadline = time.monotonic() + 3
        while not cancel.is_set() and time.monotonic() < deadline:
            targets = pair()
            if targets and not cancel.is_set():
                assert set(targets) == set(SIDES) and all(targets.values())
                self.joint_windows.append(tuple(sorted(holding())))
                progress({"rolling_sequence": len(self.joint_windows)})
            time.sleep(.04)
        return NS(stopped=self.case != "hold_timeout", success=True, error_code="")


class FakeRunner:
    def __init__(self, bench):
        self.bench, self.blocked = bench, False

    def check_pair(self, targets, cores, sessions, stamp):
        assert set(targets) == set(SIDES)
        return targets

    def execute_pair(self, *args):
        return self.bench.run(*args)


def run_case(case):
    sender = rclpy.create_node("dual_isolated_bench")
    bench = Bench(sender, case)

    def fake_gateway(executor):
        executor.runner = NS(gateway=None)

    with patch.object(api.StreamNode, "setup_gateway", fake_gateway), patch.object(
        api, "validate", lambda target, *_: target
    ):
        execution = api.DualExecution()
        execution.runner = FakeRunner(bench)
        executor = SingleThreadedExecutor()
        executor.add_node(execution)
        executor.add_node(sender)
        try:
            started = time.monotonic()
            while not bench.events and time.monotonic() - started < 8:
                executor.spin_once(timeout_sec=.02)
                if not bench.joint_windows and execution.task is None and execution.qualified("IDLE"):
                    if all(client.service_is_ready() for clients in execution.arm_clients.values()
                           for client in clients.values()) and execution.count_publishers("/rt/arms/rolling/target_batch") == 1:
                        bench.ready.publish(String(data=json.dumps({"task_id": case, "stamp_ns": execution.now(),
                                                                    "left_ready": True, "right_ready": True})))
            assert len(bench.events) == 1, bench.events
            expected = {"success": ("SUCCEEDED", "BOTH_ARMS_SEATED_AND_HOLDING"),
                        "fault": ("FAILED", "right:SOURCE_STALE"),
                        "hold_timeout": ("FAILED", "ROLLING_HOLD_TIMEOUT")}[case]
            terminal = bench.events[0]
            assert (terminal["status"], terminal["reason"]) == expected, bench.events
            assert () in bench.joint_windows and ("left",) in bench.joint_windows, bench.joint_windows
            assert not any(bench.enabled.values()) and set(bench.phase.values()) == {"IDLE"}, bench.enabled
            print(f"PASS ROS dual {case}: {len(bench.joint_windows)} joint updates, {terminal['reason']}")
        finally:
            execution.request_shutdown()
            while execution.worker and execution.worker.is_alive():
                executor.spin_once(timeout_sec=.02)
            executor.shutdown()
            execution.destroy_node()
            sender.destroy_node()


if __name__ == "__main__":
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or os.environ.get("ROS_DOMAIN_ID") != "229":
        raise SystemExit("Run this synthetic graph only in localhost ROS domain 229")
    rclpy.init(args=["--ros-args", "-p", f"config:={sys.argv[1]}"])
    try:
        for case in ("success", "fault", "hold_timeout"):
            run_case(case)
    finally:
        rclpy.try_shutdown()
