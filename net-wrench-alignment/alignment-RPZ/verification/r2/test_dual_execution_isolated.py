"""Exercise the dual ROS request, two arm feeds, paired executor and terminal result."""
import json
import os
import sys
import time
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
        self.no_box = case in ('no_box', 'no_box_contact', 'no_box_peak')
        self.starts = {}
        self.seats = {}
        self.sent_command = False
        self.valve_ack = False
        self.valve = node.create_publisher(String, "/motion/rpz/left/notify_valve_open", 10)
        self.suction = node.create_publisher(String, "/motion/rpz/suction_confirmed", 10)
        self.ready = node.create_publisher(String, "/motion/rpz/precontact_reached", 10)
        self.status = {}
        self.targets = {}
        self.writer = node.create_publisher(String, "/rt/arms/rolling/target_batch", 10)
        node.create_subscription(String, "/motion/rpz/result", self.record_result, 10)
        node.create_subscription(String, "/motion/rpz/status", self.record_status, 10)
        for side in SIDES:
            prefix = f"/rpz_direct/{side}/alignment"
            self.status[side] = node.create_publisher(DiagnosticArray, prefix + "/status", 10)
            self.targets[side] = node.create_publisher(CartesianSuggestion,
                                                       f"/rpz_dual_{side}_adapter/{side}/suggestion", 10)
            node.create_service(Trigger, prefix + "/start", lambda req, res, s=side: self.start(s, res))
            node.create_service(Trigger, prefix + "/stop", lambda req, res, s=side: self.stop(s, res))
            node.create_service(Trigger, prefix + "/confirm_suction_hold", self.suction_hold)
            node.create_service(SetBool, f"/rpz_dual_{side}_adapter/set_input_enabled",
                                lambda req, res, s=side: self.switch(s, req, res))
        node.create_timer(.02, self.publish)

    def record_result(self, msg):
        self.events.append(json.loads(msg.data))

    def record_status(self, msg):
        message = json.loads(msg.data)
        if message["task_id"] == self.case and message["left"]["valve_pending"]:
            self.valve_ack = True

    def start(self, side, response):
        self.phase[side] = "SEARCHING"
        self.sessions[side] += 1
        self.starts[side] = self.node.get_clock().now().nanoseconds
        response.success = True
        return response

    def stop(self, side, response):
        self.phase[side] = "IDLE"
        response.success = True
        return response

    def suction_hold(self, request, response):
        response.success = True
        return response

    def switch(self, side, request, response):
        self.enabled[side] = request.data
        response.success = True
        return response

    def publish(self):
        self.tick += 1
        now = self.node.get_clock().now()
        count = len(self.joint_windows)
        if self.case in ("valve_timeout", "suction") and count >= 4 and not self.sent_command:
            self.sent_command = True
            self.valve.publish(String(data=json.dumps({"task_id": self.case, "stamp_ns": now.nanoseconds})))
        if (self.case == "suction" and self.valve_ack or
                self.case == "early_suction" and count >= 2):
            self.suction.publish(String(data=json.dumps({"task_id": self.case, "side": "left",
                                                        "stamp_ns": now.nanoseconds})))
        for side, threshold in (("left", 3), ("right", 7)):
            if self.enabled[side] and count >= threshold:
                if self.case in ("fault", "no_box_contact") and side == "right":
                    self.phase[side] = "FAULT"
                elif (not self.no_box and self.case != "standard_no_box" and
                      not (self.case in ("partial", "early_suction") and side == "left")):
                    self.phase[side] = "ALIGNED_CANDIDATE"
                    self.seats.setdefault(side, now.nanoseconds)
            phase = self.phase[side]
            seated = phase == "ALIGNED_CANDIDATE"
            force = 12.1 if seated and side == "left" and count >= 4 else 13.1
            if seated and side == "left" and count >= 4:
                force = {"low": 10.5, "high": 19.5}.get(self.case, force)
                if self.case in ("suction", "valve_timeout"):
                    force = 8. if self.valve_ack else 13.1
            reason = {"fault": "SOURCE_STALE", "standard_no_box": "BOX_NOT_FOUND",
                      "no_box_contact": "UNEXPECTED_CONTACT_IN_NO_BOX_TRIAL"}.get(self.case, "")
            values = {
                "phase": phase, "reason": reason if phase == "FAULT" else "",
                "session": str(self.sessions[side]), "pose_synchronized": "true",
                "source_stamp_ns": str(now.nanoseconds),
                "in_window": str(seated and 13 <= force <= 17).lower(),
                "in_hold_window": str(seated and 11 <= force <= 19).lower(),
                "seated_reported": str(seated).lower(), "tare_ready": "true", "output_valid": "true",
                "expect_no_box": str(self.no_box).lower(),
                "search_limit_held": str(
                    (self.no_box or self.case == "standard_no_box" or self.case == "partial" and side == "left")
                    and count >= threshold and phase != "FAULT").lower(),
                "contact_reported": str(seated or self.case == "early_suction" and side == "left" and count >= 2).lower(),
                "search_peak_force_n": "1.5" if side == "right" and self.case == "no_box_peak" else "0.5",
                "tare_ready_stamp_ns": str(self.starts.get(side, 0)),
                "seated_stamp_ns": str(self.seats.get(side, 0)),
                "seat_mean_force_n": str(force),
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
        deadline = time.monotonic() + 7
        first_wait = None
        while not cancel.is_set() and time.monotonic() < deadline:
            targets = pair()
            if targets and not cancel.is_set():
                assert set(targets) == set(SIDES) and all(targets.values())
                self.joint_windows.append(tuple(sorted(holding())))
                progress({"rolling_sequence": len(self.joint_windows)})
            if self.case == "success" and holding() == {"left"} and len(self.joint_windows) >= 4:
                first_wait = first_wait or time.monotonic()
                while time.monotonic() - first_wait < 5 and not cancel.is_set():
                    pair()
                    time.sleep(.02)
            time.sleep(.04)
        progress({"holding_stamp_ns": self.node.get_clock().now().nanoseconds})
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
        execution.expect_no_box = bench.no_box
        execution.runner = FakeRunner(bench)
        executor = SingleThreadedExecutor()
        executor.add_node(execution)
        executor.add_node(sender)
        try:
            started = time.monotonic()
            while not bench.events and time.monotonic() - started < 12:
                executor.spin_once(timeout_sec=.02)
                if not bench.joint_windows and execution.task is None and execution.qualified("IDLE"):
                    if all(client.service_is_ready() for clients in execution.arm_clients.values()
                           for client in clients.values()) and execution.count_publishers("/rt/arms/rolling/target_batch") == 1:
                        bench.ready.publish(String(data=json.dumps({"task_id": case, "stamp_ns": execution.now(),
                                                                    "left_ready": True, "right_ready": True})))
            assert len(bench.events) == 1, bench.events
            expected = {"success": ("SUCCEEDED", "BOTH_ARMS_SEATED_AND_HOLDING"),
                        "fault": ("FAILED", "right:SOURCE_STALE"),
                        "hold_timeout": ("FAILED", "ROLLING_HOLD_TIMEOUT"),
                        "low": ("FAILED", "left:SEAT_LOST"),
                        "high": ("FAILED", "left:SEAT_LOST"),
                        "no_box": ("ENDED", "BOX_NOT_FOUND"),
                        "no_box_contact": ("FAILED", "right:UNEXPECTED_CONTACT_IN_NO_BOX_TRIAL"),
                        "no_box_peak": ("FAILED", "right:SEARCH_FORCE_EXCEEDS_1P33_N"),
                        "standard_no_box": ("ENDED", "BOX_NOT_FOUND"),
                        "partial": ("PARTIAL", "ONE_ARM_BOX_NOT_FOUND"),
                        "suction": ("SUCCEEDED", "BOTH_ARMS_DONE_AND_HOLDING"),
                        "early_suction": ("SUCCEEDED", "BOTH_ARMS_DONE_AND_HOLDING"),
                        "valve_timeout": ("FAILED", "left:VALVE_HOLD_TIMEOUT")}[case]
            terminal = bench.events[0]
            assert (terminal["status"], terminal["reason"]) == expected, bench.events
            assert () in bench.joint_windows and ("left",) in bench.joint_windows, bench.joint_windows
            if case == "partial":
                assert terminal["left"]["outcome"] == "BOX_NOT_FOUND" and terminal["right"]["outcome"] == "SEATED"
            if case in ("suction", "early_suction"):
                assert terminal["left"]["outcome"] == "SUCTION_CONFIRMED" and terminal["right"]["outcome"] == "SEATED"
            if case == "early_suction":
                assert terminal["left"]["timestamps_ns"]["seated"] is None
            if case == "success":
                assert terminal["first_seated"] == "left" and terminal["first_seated_wait_s"] >= 5
                assert terminal["left"]["seat_mean_force_n"] == 12.1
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
        for case in ("success", "fault", "hold_timeout", "low", "high", "no_box",
                     "no_box_contact", "no_box_peak", "standard_no_box", "partial", "suction",
                     "early_suction", "valve_timeout"):
            run_case(case)
    finally:
        rclpy.try_shutdown()
