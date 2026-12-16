"""One task, two RPZ inputs and one Rolling execution owner."""
from collections import deque
import json
import math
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
from .return_session import ReturnSession
from .return_path import ReturnLimits, request_context


SIDES = ("left", "right")
FRESH_NS = 100_000_000
ARM_METRICS = (
    "search_peak_force_n", "axial_peak_force_n", "seated_mean_force_n",
    "seat_mean_force_n", "held_mean_min_n", "held_mean_max_n",
    "cumulative_forward_m", "cumulative_angle_rad", "seat_peak_to_peak_n", "seat_valid_windows",
    "contact_stiffness_n_per_m", "forward_gain_m_per_n_s",
)


TARE_FIELDS = (
    "tare_quality", "tare_failure", "tare_trace_file", "tare_stats_file", "tare_latency_ms", "tare_pose_delta_m",
    "tare_pose_delta_rad", "tare_pose_range_m",
    *(f"tare_std_{axis}" for axis in range(6)),
    *(f"tare_half_delta_{axis}" for axis in range(6)),
)


def fresh(value, now, limit=FRESH_NS):
    return type(value) is int and 0 <= now - value < limit


def number(report, key):
    try:
        value = float(report[key])
        return value if math.isfinite(value) else None
    except (KeyError, TypeError, ValueError):
        return None


class DualExecution(StreamNode):
    """Keep arm-local RPZ on its own ROS interface and serialize Rolling writes."""
    fresh_ns = FRESH_NS

    def __init__(self):
        super().__init__()
        self.return_limits = None
        self.return_session = None
        self.sides = SIDES
        if "return_to_p" in self.config:
            self.return_limits = ReturnLimits(**self.config["return_to_p"])
            self.sides = tuple(s for s in SIDES if s in self.cores)
        if not self.sides or set(self.cores) != set(self.sides) or self.auto_start or self.runner is None:
            raise ValueError("DUAL_EXECUTION_CONFIG_REQUIRED")
        self.group = "both" if len(self.sides) == 2 else self.sides[0]
        self.runner = DualStreamRunner(self.runner.gateway, self.config["stream"])
        self.runner.sides = self.sides
        self.reports = {}
        self.sessions = {}
        self.holding_arms = set()
        self.search_holds = set()
        self.suction_confirmed = {}
        self.valve_deadline = {}
        self.suction_requests = {}
        self.expect_no_box = self.declare_parameter("expect_no_box", False).value
        self.accepted_ns = 0
        self.hold_ns = None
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
        self.create_subscription(String, "/motion/rpz/suction_confirmed", self.on_suction, 10)
        if self.return_limits:
            self.carry_pub = self.create_publisher(String, "/motion/rpz/carry_plan_request", 1)
            self.create_subscription(String, "/motion/rpz/carry_plan_status", self.on_carry, 10)
            self.plan_pub = self.create_publisher(String, "/motion/rpz/return_plan", 1)
            self.create_subscription(String, "/motion/rpz/return_clearance", self.on_clearance, 10)
            self.create_subscription(String, "/motion/rpz/suction_lost", self.on_loss, 10)
        self.arm_clients = {}
        for side in self.sides:
            prefix = f"/rpz_direct/{side}/alignment"
            self.create_subscription(DiagnosticArray, f"{prefix}/status",
                                     lambda message, s=side: self.read_status(s, message), 10)
            self.create_subscription(String, f"/motion/rpz/{side}/notify_valve_open",
                                     lambda message, s=side: self.on_valve(s, message), 10)
            self.arm_clients[side] = {
                "start": self.create_client(Trigger, f"{prefix}/start"),
                "stop": self.create_client(Trigger, f"{prefix}/stop"),
                "input": self.create_client(SetBool, f"/rpz_dual_{side}_adapter/set_input_enabled"),
                "suction": self.create_client(Trigger, f"{prefix}/confirm_suction_hold"),
            }
            if self.return_limits:
                self.arm_clients[side]["monitor"] = self.create_client(Trigger, f"{prefix}/monitor_return")

    def now(self):
        return self.get_clock().now().nanoseconds

    def send_plan(self, text):
        self.plan_pub.publish(String(data=text))

    def send_carry(self, text):
        self.carry_pub.publish(String(data=text))

    def on_carry(self, msg):
        request = self.read_command(msg)
        with self.lock:
            if self.return_session:
                self.return_session.accept_carry(request)

    def on_clearance(self, msg):
        request = self.read_command(msg)
        with self.lock:
            if self.return_session:
                self.return_session.accept_clearance(request)

    def on_loss(self, msg):
        request = self.read_command(msg)
        with self.lock:
            if (self.return_session and self.task and request.get("task_id") == self.task
                    and request.get("side") in self.sides):
                self.end_reason = "SUCTION_LOST:" + request["side"]
                self.return_session.abort.set()
                self.cancel.set()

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
            if (self.task and self.stage == "TARE" and values.get("phase") == "FAULT"
                    and values.get("tare_quality") == "failed"):
                self.sessions[side] = values["session"]
                self.end_reason = f"{side}:{values.get('reason') or 'TARE_UNSTABLE'}"
                self.cancel.set()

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

    def publish_result(self, task, status, reason, **details):
        self.result.publish(String(data=json.dumps({
            "task_id": task, "side": self.group, "status": status, "reason": reason, "stamp_ns": self.now(),
            **details,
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
            if request.get("return_to_p", False) is not bool(self.return_limits):
                self.publish_result(key, "REJECTED", "RETURN_MODE_MISMATCH")
                return
            if self.return_limits and (request.get("side") != self.group or self.expect_no_box):
                self.publish_result(key, "REJECTED", "RETURN_ARM_MISMATCH")
                return
            if not all(request.get(f"{side}_ready") is True for side in self.sides):
                self.publish_result(key, "REJECTED", "BOTH_ARMS_AT_PRECONTACT_REQUIRED")
                return
            if (not self.qualified("IDLE") or self.count_publishers("/rt/arms/rolling/target_batch") != 1
                    or not all(client.service_is_ready() for clients in self.arm_clients.values()
                               for client in clients.values())):
                self.publish_result(key, "REJECTED", "DUAL_EXECUTION_NOT_READY")
                return
            if self.return_limits:
                try:
                    context = request_context(request, self.sides, self.return_limits)
                except (ValueError, OverflowError) as exc:
                    self.publish_result(key, "REJECTED", str(exc))
                    return
            self.cancel.clear()
            self.end_reason = ""
            self.sessions.clear()
            self.holding_arms.clear()
            self.search_holds.clear()
            self.suction_confirmed.clear()
            self.valve_deadline.clear()
            self.suction_requests.clear()
            self.progress.clear()
            self.runner.timing = {}
            self.accepted_ns, self.hold_ns = self.now(), None
            for slot in self.targets.values():
                slot.release()
                slot.latest = None
            self.return_session = ReturnSession(self, self.return_limits) if self.return_limits else None
            if self.return_session:
                self.return_session.context = context
            self.task, self.active, self.stage = key, self.group, "TARE"
            self.worker = threading.Thread(target=self.run_task, args=(key,), name="dual-rpz")
            self.worker.start()

    def on_end(self, msg):
        request = self.read_command(msg)
        with self.lock:
            if request and request["task_id"] == self.task and (self.return_session or not self.cancel.is_set()):
                if self.return_session:
                    self.return_session.abort.set()
                self.end_reason = "OPERATOR_ENDED"
                self.cancel.set()
                self.publish_result(self.task, "STOP_PENDING", self.end_reason)

    def current_side(self, side):
        report = self.reports.get(side, {})
        if (self.task and self.stage == "TRACKING" and not self.expect_no_box
                and not self.cancel.is_set() and side in self.sides
                and side not in self.search_holds and side not in self.suction_confirmed
                and report.get("session") == self.sessions.get(side)
                and fresh(report.get("source_stamp_ns"), self.now())
                and report.get("phase") != "FAULT" and report.get("contact_reported") == "true"):
            return report
        return {}

    def on_valve(self, side, msg):
        request = self.read_command(msg)
        with self.lock:
            if request and request["task_id"] == self.task and side not in self.valve_deadline:
                report = self.current_side(side)
                if report.get("seated_reported") == "true" and report.get("in_hold_window") == "true":
                    self.valve_deadline[side] = time.monotonic() + 3.

    def on_suction(self, msg):
        request = self.read_command(msg)
        side = request.get("side")
        if side not in self.sides or not fresh(request.get("stamp_ns"), self.now(), 500_000_000):
            return
        with self.lock:
            if (request["task_id"] != self.task or request["stamp_ns"] < self.accepted_ns
                    or not self.current_side(side)
                    or side in self.suction_requests):
                return
            client = self.arm_clients[side]["suction"]
            if not client.service_is_ready():
                self.end_reason = f"{side}:SUCTION_HOLD_UNAVAILABLE"
                self.cancel.set()
                return
            future = client.call_async(Trigger.Request())
            self.suction_requests[side] = future, self.now(), time.monotonic() + .5
            self.holding_arms.add(side)

    def start(self, _, response):
        response.accepted = False
        response.reason = "USE_DUAL_PRECONTACT_TOPIC"
        return response

    def stop(self, _, response):
        with self.lock:
            response.success = self.task is not None
            if self.task and (self.return_session or not self.cancel.is_set()):
                if self.return_session:
                    self.return_session.abort.set()
                self.end_reason = "OPERATOR_ENDED"
                self.cancel.set()
        response.message = "Wait for the task result"
        return response

    def receive(self, side, msg):
        with self.lock:
            returning = self.return_session and self.stage in ("TRACKING", "RETURN_CHECK", "RETURNING_TO_P", "P_HOLDING")
            if self.task is None or (not returning and (
                    self.stage not in ("PAIRING", "TRACKING") or self.cancel.is_set())):
                return
            try:
                self.targets[side].accept(validate(from_message(msg), self.cores[side], self.now()))
            except (ValueError, TypeError) as exc:
                self.targets[side].latest = None
                if self.stage == "TRACKING" or returning:
                    if self.return_session:
                        self.return_session.abort.set()
                    self.end_reason = f"{side}:{msg.reason if not msg.valid else exc}"
                    self.cancel.set()

    def qualified(self, phase):
        now = self.now()
        return all(
            (report := self.reports.get(side, {})).get("phase") == phase
            and report.get("pose_synchronized") == "true"
            and report.get("expect_no_box") == str(self.expect_no_box).lower()
            and fresh(report.get("source_stamp_ns"), now)
            and (phase != "SEARCHING" or report.get("tare_ready") == "true"
                 and report.get("output_valid") == "true")
            for side in self.sides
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
            for side in self.sides:
                if side not in pending or not pending[side][1].result().success:
                    raise ValueError(f"{side}:DUAL_{operation.upper()}_REJECTED")
        finally:
            for client, future in pending.values():
                if not future.done():
                    client.remove_pending_request(future)

    def paired(self):
        with self.lock:
            pair = {side: self.targets[side].latest for side in self.sides}
            if any(target is None for target in pair.values()):
                return None
            sessions = {side: pair[side].session_id for side in self.sides}
            try:
                return self.runner.check_pair(pair, self.cores, sessions, self.now())
            except ValueError:
                return None

    def get_pair(self):
        with self.lock:
            for side in self.sides:
                report = self.reports.get(side, {})
                if (not fresh(report.get("source_stamp_ns"), self.now())
                        or report.get("session") != self.sessions.get(side) or report.get("phase") == "FAULT"):
                    self.end_reason = f"{side}:{report.get('reason') or 'RPZ_STATUS_INVALID'}"
                    self.cancel.set()
                    return None
                if pending := self.suction_requests.get(side):
                    future, stamp, deadline = pending
                    if future.done() and future.result().success:
                        self.suction_confirmed[side] = stamp
                        del self.suction_requests[side]
                        self.valve_deadline.pop(side, None)
                    elif future.done() or time.monotonic() >= deadline:
                        self.end_reason = f"{side}:SUCTION_HOLD_UNCONFIRMED"
                        self.cancel.set()
                        return None
                if side in self.valve_deadline and time.monotonic() >= self.valve_deadline[side]:
                    self.end_reason = f"{side}:VALVE_HOLD_TIMEOUT"
                    self.cancel.set()
                    return None
                if (side in self.holding_arms and side not in self.valve_deadline
                        and side not in self.suction_requests and side not in self.suction_confirmed
                        and report.get("in_hold_window") != "true"):
                    self.end_reason = f"{side}:SEAT_LOST"
                    self.cancel.set()
                    return None
                if report.get("seated_reported") == "true":
                    self.holding_arms.add(side)
                if report.get("search_limit_held") == "true":
                    self.search_holds.add(side)
            if len(self.get_holding()) == len(self.sides) and not self.valve_deadline and not self.suction_requests:
                if not self.return_session or self.return_session.should_finish():
                    self.cancel.set()
            return {side: self.targets[side].latest for side in self.sides}

    def get_holding(self):
        with self.lock:
            return self.holding_arms | self.search_holds

    def arm_outcome(self, side):
        if side in self.suction_confirmed:
            return "SUCTION_CONFIRMED"
        if side in self.search_holds:
            return "BOX_NOT_FOUND"
        if side in self.holding_arms and side not in self.suction_requests:
            return "SEATED"
        return "INCOMPLETE"

    def details(self, state, reason):
        sides = {}
        seats = {}
        for side in self.sides:
            report = self.reports.get(side, {})
            if report.get("session") != self.sessions.get(side):
                report = {}
            times = {"holding": self.hold_ns, "suction_confirmed": self.suction_confirmed.get(side)}
            for event in ("tare_ready", "contact", "seated"):
                stamp = int(report.get(f"{event}_stamp_ns", 0))
                times[event] = stamp or None
            if times["seated"] is not None:
                seats[side] = times["seated"]
            outcome = self.arm_outcome(side)
            failure = reason.removeprefix(side + ":") if state == "FAILED" and reason.startswith(side + ":") else None
            sides[side] = {
                "outcome": "FAILED" if failure else outcome,
                "reason": failure,
                "timestamps_ns": times,
                "seconds_from_accept": {key: (stamp - self.accepted_ns) / 1e9 if stamp is not None else None
                                         for key, stamp in times.items()},
                **{key: number(report, key) for key in ARM_METRICS},
                **{key: report.get(key) for key in TARE_FIELDS},
            }
        first = min(seats, key=seats.get) if seats else None
        return {
            **sides, "accepted_stamp_ns": self.accepted_ns,
            "first_seated": first,
            "seat_gap_s": (max(seats.values()) - min(seats.values())) / 1e9 if len(seats) == 2 else None,
            "first_seated_wait_s": (self.hold_ns - seats[first]) / 1e9
            if first and self.hold_ns is not None else None,
        }

    def run_task(self, key):
        state, reason, attempted = "FAILED", "DUAL_EXECUTION_FAILED", False
        try:
            self.call_both("start")
            self.wait_until(lambda: self.qualified("SEARCHING"), "DUAL_TARE_NOT_READY")
            with self.lock:
                self.sessions = {side: self.reports[side]["session"] for side in self.sides}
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
            extra = {"return_session": self.return_session} if self.return_session else {}
            outcome = self.runner.execute_pair(self.cores, self.get_pair, self.cancel,
                                               self.report_progress, self.get_holding, **extra)
            with self.lock:
                reason = self.end_reason or outcome.error_code
                self.hold_ns = self.progress.get("holding_stamp_ns") if outcome.stopped else None
                if not outcome.stopped:
                    reason = "ROLLING_HOLD_TIMEOUT"
                elif self.end_reason == "OPERATOR_ENDED" and outcome.success:
                    state, reason = "ENDED", self.end_reason
                elif self.return_session:
                    if outcome.success and not reason and self.return_session.result["returned_to_p"]:
                        state, reason = "SUCCEEDED", "RETURNED_TO_P_AND_HOLDING"
                    elif not reason:
                        reason = "RETURN_NOT_CONFIRMED"
                elif outcome.success and not reason and len(self.search_holds) == 2:
                    peaks = {side: number(self.reports.get(side, {}), "search_peak_force_n") for side in SIDES}
                    failed = next((side for side, peak in peaks.items() if peak is None or peak > 4 / 3), None)
                    if self.expect_no_box and failed:
                        reason = f"{failed}:SEARCH_FORCE_EXCEEDS_1P33_N"
                    else:
                        state, reason = "ENDED", "BOX_NOT_FOUND"
                elif outcome.success and not reason and len(self.get_holding()) == 2:
                    if not all(self.valid_finish(side) for side in SIDES):
                        reason = "SEAT_LOST_BEFORE_HOLDING"
                    elif self.search_holds:
                        state, reason = "PARTIAL", "ONE_ARM_BOX_NOT_FOUND"
                    else:
                        state = "SUCCEEDED"
                        reason = ("BOTH_ARMS_DONE_AND_HOLDING" if self.suction_confirmed
                                  else "BOTH_ARMS_SEATED_AND_HOLDING")
                elif not reason:
                    reason = "BOTH_ARMS_NOT_SEATED"
        except (ValueError, RuntimeError) as exc:
            reason = str(exc)
            if reason == "OPERATOR_ENDED" and not attempted:
                state = "ENDED"
        finally:
            with self.lock:
                details = self.details(state, reason)
                details["timing"] = {k: v.stats() for k, v in getattr(self.runner, "timing", {}).copy().items()}
            for operation in ("input", "stop"):
                try:
                    self.call_both(operation, ending=True)
                except (ValueError, RuntimeError) as exc:
                    self.runner.blocked = True
                    if state != "FAILED":
                        state, reason = "FAILED", str(exc)
            with self.lock:
                if self.return_session:
                    if self.return_session.abort.is_set() and state == "SUCCEEDED":
                        state, reason = "FAILED", self.end_reason or "RETURN_ABORTED"
                    if state == "SUCCEEDED" and not self.return_session.still_valid():
                        state, reason = "FAILED", "CARRY_OR_CLEARANCE_EXPIRED"
                    details.update(self.return_session.result, handoff_ready=state == "SUCCEEDED")
                    self.return_session = None
                self.publish_result(key, state, reason, **details)
                self.get_logger().info(json.dumps({"task_id": key, "status": state, "reason": reason, **details}))
                self.finished.append(key)
                self.task, self.active = None, None
                self.stage = "BLOCKED" if self.runner.blocked else "IDLE"

    def report_progress(self, progress):
        with self.lock:
            self.progress = progress

    def in_window(self):
        return all(
            (report := self.reports.get(side, {})).get("in_hold_window") == "true"
            and fresh(report.get("source_stamp_ns"), self.now())
            and report.get("session") == self.sessions.get(side)
            for side in self.sides
        )

    def valid_finish(self, side):
        if self.arm_outcome(side) in ("BOX_NOT_FOUND", "SUCTION_CONFIRMED"):
            return True
        report = self.reports.get(side, {})
        return (report.get("in_hold_window") == "true" and report.get("session") == self.sessions.get(side)
                and fresh(report.get("source_stamp_ns"), self.now()))

    def poll(self):
        if self.bridge:
            self.bridge.console.poll_authority()
        with self.lock:
            message = {"task_id": self.task, "side": self.group, "state": self.stage,
                       "stamp_ns": self.now(), "both_in_window": self.in_window(),
                       "timing": {k: v.stats() for k, v in getattr(self.runner, "timing", {}).copy().items()},
                       "rolling_sequence": self.progress.get("rolling_sequence"),
                       "planning_ms": self.progress.get("planning_ms")}
            if self.return_session:
                message.update(self.return_session.result)
                if self.stage == "TRACKING" and self.return_session.waiting_since and not self.cancel.is_set():
                    message["state"] = "WAIT_SUCTION"
            for side in self.sides:
                report = self.reports.get(side, {})
                message[side] = {key: report.get(key) for key in (
                    "phase", "reason", "session", "source_stamp_ns", "in_window", "in_entry_window",
                    "in_hold_window", "search_limit_held", *ARM_METRICS)}
                message[side]["hold_requested"] = side in self.get_holding()
                message[side]["valve_pending"] = side in self.valve_deadline
                message[side]["outcome"] = self.arm_outcome(side)
            self.public_status.publish(String(data=json.dumps(message)))

    def request_shutdown(self):
        with self.lock:
            self.accepting = False
            if self.return_session:
                self.return_session.abort.set()
            if self.task is not None and not self.cancel.is_set():
                self.end_reason = "OPERATOR_ENDED"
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
