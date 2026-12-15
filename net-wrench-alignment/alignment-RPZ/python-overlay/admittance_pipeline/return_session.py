"""One RPZ task's suction barrier, payload check and return-to-P outcome."""
import json
import threading
import time


class ReturnSession:
    def __init__(self, owner, limits):
        self.owner = owner
        self.limits = limits
        self.abort = threading.Event()
        self.waiting_since = None
        self.path_id = None
        self.clearance = None
        self.requested_ns = None
        self.result = {"returned_to_p": False, "handoff_ready": False}

    def should_finish(self):
        """Called under the owner's lock once all participating arms are holding."""
        node = self.owner
        if node.search_holds:
            # A partial grasp requires a separate loaded-path decision.
            node.end_reason = "RETURN_INCOMPLETE_GRASP"
            return True
        if set(node.suction_confirmed) == set(node.sides):
            return True
        if self.waiting_since is None:
            self.waiting_since = time.monotonic()
        if time.monotonic() - self.waiting_since >= self.limits.suction_timeout_s:
            node.end_reason = "RETURN_SUCTION_TIMEOUT"
            return True
        return False

    def can_return(self):
        node = self.owner
        with node.lock:
            return (not node.end_reason and not self.abort.is_set() and node.accepting
                    and set(node.suction_confirmed) == set(node.sides) and not node.search_holds)

    def guard(self):
        node = self.owner
        with node.lock:
            if not self.can_return():
                raise ValueError(node.end_reason or "RETURN_ABORTED")
            now = node.now()
            for side in node.sides:
                report = node.reports.get(side, {})
                target = node.targets[side].latest
                expected = ("RETURN_MONITOR",) if node.stage == "RETURNING_TO_P" else (
                    "SUCTION_HOLD", "RETURN_MONITOR")
                if (report.get("session") != node.sessions[side]
                        or report.get("phase") not in ("ALIGNING", "ALIGNED_CANDIDATE")
                        or report.get("reason") not in expected
                        or not 0 <= now-report.get("source_stamp_ns", 0) < node.fresh_ns
                        or target is None or not target.source_ns <= now < target.valid_until_ns):
                    raise ValueError(f"RETURN_INPUT_INVALID:{side}")

    def accept_clearance(self, msg):
        node = self.owner
        with node.lock:
            if (node.stage != "RETURN_CHECK" or self.clearance is not None
                    or self.requested_ns is None or msg.get("task_id") != node.task
                    or msg.get("path_id") != self.path_id
                    or type(msg.get("stamp_ns")) is not int or msg["stamp_ns"] < self.requested_ns):
                return
            self.clearance = msg.get("accepted") is True

    def await_clearance(self, path, model_id, names, gateway):
        node = self.owner
        plan = path.proposal(node.task, model_id, names, node.suction_confirmed, node.sessions)
        with node.lock:
            self.path_id = plan["path_id"]
            self.result.update(path_id=self.path_id, return_points=len(path.points))
            self.requested_ns = plan["stamp_ns"] = node.now()
            node.stage = "RETURN_CHECK"
        node.send_plan(json.dumps(plan, allow_nan=False, separators=(',', ':')))
        deadline = time.monotonic() + self.limits.clearance_timeout_s
        while time.monotonic() < deadline:
            self.guard()
            gateway.sample()
            if not gateway.stopped():
                raise ValueError("RETURN_HOLD_LOST")
            with node.lock:
                if self.clearance is False:
                    raise ValueError("RETURN_CLEARANCE_REJECTED")
                if self.clearance is True:
                    break
            self.abort.wait(.01)
        else:
            raise ValueError("RETURN_CLEARANCE_TIMEOUT")
        node.call_both("monitor", ending=True)
        while time.monotonic() < deadline:
            self.guard()
            gateway.sample()
            with node.lock:
                if all(node.reports[s].get("reason") == "RETURN_MONITOR" for s in node.sides):
                    node.stage = "RETURNING_TO_P"
                    return
            self.abort.wait(.01)
        raise ValueError("RETURN_MONITOR_TIMEOUT")

    def arrived(self, errors, stamp):
        with self.owner.lock:
            self.result.update(returned_to_p=True, return_errors=errors, p_holding_stamp_ns=stamp)
            self.owner.stage = "P_HOLDING"
