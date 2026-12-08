"""One task, two RPZ inputs and one Rolling execution owner."""
from collections import deque
import json
import signal
import threading
import time

from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .contracts import from_message, validate
from .dual_stream_runner import DualStreamRunner
from .stream_node import StreamNode


SIDES = ("left", "right")
FRESH_NS = 100_000_000


def fresh(value, now, limit=FRESH_NS):
    return type(value) is int and 0 <= now - value < limit


class DualExecution(StreamNode):
    """Keep arm-local RPZ on its own ROS interface and serialize Rolling writes."""

    def __init__(self):
        super().__init__()
        if len(self.cores) != 2 or set(self.cores) != set(SIDES) or self.auto_start or self.runner is None:
            raise ValueError("DUAL_EXECUTION_CONFIG_REQUIRED")
        self.runner = DualStreamRunner(self.runner.gateway, self.config["stream"])
        self.reports = {}
        self.sessions = {}
        self.holding_arms = set()
        self.task = None
        self.finished = deque(maxlen=128)
        self.accepting = True
        self.end_reason = ""
        self.stage = "IDLE"
        self.progress = {}
        self.public_status = self.create_publisher(String, "/motion/rpz/status", 10)
        self.result = self.create_publisher(String, "/motion/rpz/result", 10)
        self.create_subscription(String, "/motion/rpz/precontact_reached", self.on_ready, 10)
        self.create_subscription(String, "/motion/rpz/end", self.on_end, 10)
        self.arm_clients = {}
        for side in SIDES:
            prefix = f"/rpz_direct/{side}/alignment"
            self.create_subscription(DiagnosticArray, f"{prefix}/status",
                                     lambda message, s=side: self.read_status(s, message), 10)
            self.arm_clients[side] = {
                "start": self.create_client(Trigger, f"{prefix}/start"),
                "stop": self.create_client(Trigger, f"{prefix}/stop"),
                "input": self.create_client(SetBool, f"/rpz_dual_{side}_adapter/set_input_enabled"),
            }

    def now(self):
        return self.get_clock().now().nanoseconds

    def read_status(self, side, msg):
        if len(msg.status) != 1:
            return
        sec, nanosec = msg.header.stamp.sec, msg.header.stamp.nanosec
        if not fresh(sec * 1_000_000_000 + nanosec, self.now()):
            return
        values = {entry.key: entry.value for entry in msg.status[0].values}
        try:
            values["source_stamp_ns"] = int(values["source_stamp_ns"])
            values["session"] = int(values["session"])
        except (KeyError, ValueError):
            return
        with self.lock:
            self.reports[side] = values

    def read_command(self, msg):
        try:
            request = json.loads(msg.data)
            if isinstance(request, dict) and fresh(request.get("stamp_ns"), self.now(), 1_000_000_000):
                key = request.get("task_id")
                if isinstance(key, str) and 0 < len(key) <= 128:
                    return request
        except ValueError:
            pass
        return {}

    def publish_result(self, task, status, reason):
        self.result.publish(String(data=json.dumps({
            "task_id": task, "side": "both", "status": status, "reason": reason, "stamp_ns": self.now(),
        })))

    def on_ready(self, msg):
        request = self.read_command(msg)
        if not request:
            return
        key = request["task_id"]
        with self.lock:
            if key == self.task or key in self.finished:
                return
            if self.task or self.runner.blocked or not self.accepting:
                self.publish_result(key, "REJECTED", "DUAL_EXECUTION_BUSY_OR_BLOCKED")
                return
            if not all(request.get(f"{side}_ready") is True for side in SIDES):
                self.publish_result(key, "REJECTED", "BOTH_ARMS_AT_PRECONTACT_REQUIRED")
                return
            if (not self.qualified("IDLE") or self.count_publishers("/rt/arms/rolling/target_batch") != 1
                    or not all(client.service_is_ready() for clients in self.arm_clients.values()
                               for client in clients.values())):
                self.publish_result(key, "REJECTED", "DUAL_EXECUTION_NOT_READY")
                return
            self.cancel.clear()
            self.end_reason = ""
            self.sessions.clear()
            self.holding_arms.clear()
            self.progress.clear()
            for slot in self.targets.values():
                slot.release()
                slot.latest = None
            self.task, self.active, self.stage = key, "both", "TARE"
            self.worker = threading.Thread(target=self.run_task, args=(key,), name="dual-rpz")
            self.worker.start()

    def on_end(self, msg):
        request = self.read_command(msg)
        with self.lock:
            if request and request["task_id"] == self.task and not self.cancel.is_set():
                self.end_reason = "OPERATOR_ENDED"
                self.cancel.set()
                self.publish_result(self.task, "STOP_PENDING", self.end_reason)

    def start(self, _, response):
        response.accepted = False
        response.reason = "USE_DUAL_PRECONTACT_TOPIC"
        return response

    def stop(self, _, response):
        with self.lock:
            response.success = self.task is not None
            if self.task and not self.cancel.is_set():
                self.end_reason = "OPERATOR_ENDED"
                self.cancel.set()
        response.message = "Wait for the task result"
        return response

    def receive(self, side, msg):
        with self.lock:
            if self.task is None or self.stage not in ("PAIRING", "TRACKING") or self.cancel.is_set():
                return
            try:
                self.targets[side].accept(validate(from_message(msg), self.cores[side], self.now()))
            except (ValueError, TypeError) as exc:
                self.targets[side].latest = None
                if self.stage == "TRACKING":
                    self.end_reason = f"{side}:{msg.reason if not msg.valid else exc}"
                    self.cancel.set()

    def qualified(self, phase):
        now = self.now()
        return all(
            (report := self.reports.get(side, {})).get("phase") == phase
            and report.get("pose_synchronized") == "true"
            and fresh(report.get("source_stamp_ns"), now)
            and (phase != "SEARCHING" or report.get("tare_ready") == "true"
                 and report.get("output_valid") == "true")
            for side in SIDES
        )

    def wait_until(self, predicate, reason, timeout=4.0, *, ending=False):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not ending and self.cancel.is_set():
                raise ValueError(self.end_reason or "OPERATOR_ENDED")
            with self.lock:
                if predicate():
                    return
            time.sleep(.005)
        raise ValueError(reason)

    def call_both(self, operation, *, enable=False, ending=False):
        pending = {}
        for side, clients in self.arm_clients.items():
            client = clients[operation]
            if client.service_is_ready():
                request = SetBool.Request(data=enable) if operation == "input" else Trigger.Request()
                pending[side] = client, client.call_async(request)
        try:
            self.wait_until(lambda: all(future.done() for _, future in pending.values()),
                            f"DUAL_{operation.upper()}_TIMEOUT", ending=ending)
            for side in SIDES:
                if side not in pending or not pending[side][1].result().success:
                    raise ValueError(f"{side}:DUAL_{operation.upper()}_REJECTED")
        finally:
            for client, future in pending.values():
                if not future.done():
                    client.remove_pending_request(future)

    def paired(self):
        with self.lock:
            pair = {side: self.targets[side].latest for side in SIDES}
            if any(target is None for target in pair.values()):
                return None
            sessions = {side: pair[side].session_id for side in SIDES}
            try:
                return self.runner.check_pair(pair, self.cores, sessions, self.now())
            except ValueError:
                return None

    def get_pair(self):
        with self.lock:
            for side in SIDES:
                report = self.reports.get(side, {})
                if (not fresh(report.get("source_stamp_ns"), self.now())
                        or report.get("session") != self.sessions.get(side) or report.get("phase") == "FAULT"):
                    self.end_reason = f"{side}:{report.get('reason') or 'RPZ_STATUS_INVALID'}"
                    self.cancel.set()
                    return None
                if side in self.holding_arms and report.get("in_window") != "true":
                    self.end_reason = f"{side}:SEAT_LOST"
                    self.cancel.set()
                    return None
                if report.get("seated_reported") == "true":
                    self.holding_arms.add(side)
            if len(self.holding_arms) == 2:
                self.cancel.set()
            return {side: self.targets[side].latest for side in SIDES}

    def get_holding(self):
        with self.lock:
            return set(self.holding_arms)

    def run_task(self, key):
        state, reason, attempted = "FAILED", "DUAL_EXECUTION_FAILED", False
        try:
            self.call_both("start")
            self.wait_until(lambda: self.qualified("SEARCHING"), "DUAL_TARE_NOT_READY")
            with self.lock:
                self.sessions = {side: self.reports[side]["session"] for side in SIDES}
                self.stage = "PAIRING"
            self.call_both("input", enable=True)
            self.wait_until(self.paired, "NO_FRESH_TARGET_PAIR")
            with self.lock:
                pair = self.paired()
                if pair is None:
                    raise ValueError("NO_FRESH_TARGET_PAIR")
                for side, target in pair.items():
                    self.targets[side].bind(target.session_id)
                self.stage = "TRACKING"
            attempted = True
            outcome = self.runner.execute_pair(self.cores, self.get_pair, self.cancel,
                                               self.report_progress, self.get_holding)
            with self.lock:
                reason = self.end_reason or outcome.error_code
                if not outcome.stopped:
                    reason = "ROLLING_HOLD_TIMEOUT"
                elif self.end_reason == "OPERATOR_ENDED" and outcome.success:
                    state, reason = "ENDED", self.end_reason
                elif outcome.success and not reason and len(self.holding_arms) == 2:
                    if self.in_window():
                        state, reason = "SUCCEEDED", "BOTH_ARMS_SEATED_AND_HOLDING"
                    else:
                        reason = "SEAT_LOST_BEFORE_HOLDING"
                elif not reason:
                    reason = "BOTH_ARMS_NOT_SEATED"
        except (ValueError, RuntimeError) as exc:
            reason = str(exc)
            if reason == "OPERATOR_ENDED" and not attempted:
                state = "ENDED"
        finally:
            for operation in ("input", "stop"):
                try:
                    self.call_both(operation, ending=True)
                except (ValueError, RuntimeError) as exc:
                    self.runner.blocked = True
                    if state != "FAILED":
                        state, reason = "FAILED", str(exc)
            with self.lock:
                self.publish_result(key, state, reason)
                self.finished.append(key)
                self.task, self.active = None, None
                self.stage = "BLOCKED" if self.runner.blocked else "IDLE"

    def report_progress(self, progress):
        with self.lock:
            self.progress = progress

    def in_window(self):
        return all(
            (report := self.reports.get(side, {})).get("in_window") == "true"
            and fresh(report.get("source_stamp_ns"), self.now())
            and report.get("session") == self.sessions.get(side)
            for side in SIDES
        )

    def poll(self):
        if self.bridge:
            self.bridge.console.poll_authority()
        with self.lock:
            message = {"task_id": self.task, "side": "both", "state": self.stage,
                       "stamp_ns": self.now(), "both_in_window": self.in_window(),
                       "rolling_sequence": self.progress.get("rolling_sequence")}
            for side in SIDES:
                report = self.reports.get(side, {})
                message[side] = {key: report.get(key) for key in (
                    "phase", "reason", "session", "source_stamp_ns", "in_window", "seat_mean_force_n")}
                message[side]["hold_requested"] = side in self.holding_arms
            self.public_status.publish(String(data=json.dumps(message)))

    def request_shutdown(self):
        with self.lock:
            self.accepting = False
        super().request_shutdown()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    shutdown = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: shutdown.set())
    node = DualExecution()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(node.bridge)
    try:
        while not shutdown.is_set():
            executor.spin_once(timeout_sec=.05)
    finally:
        node.request_shutdown()
        while node.worker and node.worker.is_alive():
            executor.spin_once(timeout_sec=.02)
        executor.remove_node(node.bridge)
        executor.remove_node(node)
        node.close()
        node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
