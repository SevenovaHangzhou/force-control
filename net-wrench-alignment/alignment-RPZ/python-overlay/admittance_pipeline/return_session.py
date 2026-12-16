"""One RPZ task's suction barrier, payload check and return-to-P outcome."""
import json
import threading
import time
import uuid

from .return_path import tcp_state


class ReturnSession:
    def __init__(self, owner, limits):
        self.owner = owner
        self.limits = limits
        self.abort = threading.Event()
        self.waiting_since = None
        self.path_id = None
        self.clearance = None
        self.requested_ns = None
        self.context = None
        self.request = None
        self.ready = None
        self.expires = None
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
            if self.expires is not None and now >= self.expires:
                raise ValueError("RETURN_CLEARANCE_EXPIRED")
            for side in node.sides:
                report = node.reports.get(side, {})
                target = node.targets[side].latest
                expected = ("RETURN_MONITOR",) if node.stage in ("RETURNING_TO_P", "P_HOLDING") else (
                    "SUCTION_HOLD", "RETURN_MONITOR")
                if (report.get("session") != node.sessions[side]
                        or report.get("phase") not in ("ALIGNING", "ALIGNED_CANDIDATE")
                        or report.get("reason") not in expected
                        or not 0 <= now-report.get("source_stamp_ns", 0) < node.fresh_ns
                        or target is None or not target.source_ns <= now < target.valid_until_ns):
                    raise ValueError(f"RETURN_INPUT_INVALID:{side}")

    def start_carry(self, model, model_id, p, measured_q):
        node = self.owner
        names = list(model.names)
        data = dict(self.context, task_id=node.task, p_id=uuid.uuid4().hex,
                    model_id=model_id, joint_names=names, loaded_sides=sorted(node.sides),
                    sessions=dict(node.sessions), suction_ns=dict(node.suction_confirmed),
                    p_position=[float(p[n]) for n in names],
                    q_measured=[float(measured_q[n]) for n in names],
                    p_tcp=tcp_state(model, p, node.sides), q_tcp=tcp_state(model, measured_q, node.sides),
                    plan_only=True, stamp_ns=node.now())
        with node.lock:
            self.request = data
            self.result.update(p_id=data["p_id"], scene_id=data["scene_id"], carry_state="PLANNING")
            node.stage = "RETURN_CHECK"
        node.send_carry(json.dumps(data, allow_nan=False, separators=(',', ':')))

    def matches(self, msg):
        return (self.request is not None and
                all(msg.get(k) == self.request[k] for k in
                    ("protocol", "task_id", "p_id", "scene_id", "payload_id", "destination_id", "model_id"))
                and type(msg.get("stamp_ns")) is int
                and self.request["stamp_ns"] <= msg["stamp_ns"] <= self.owner.now())

    def accept_carry(self, msg):
        with self.owner.lock:
            if not self.matches(msg):
                return
            state = msg.get("state")
            if state in ("FAILED", "INVALIDATED"):
                self.abort.set()
                self.owner.end_reason = "CARRY_" + state
                self.result.update(carry_state=state)
            elif (state == "READY" and self.ready is None and not self.abort.is_set()
                  and isinstance(msg.get("plan_id"), str) and msg["plan_id"].strip()
                  and type(msg.get("valid_until_ns")) is int
                  and msg["valid_until_ns"] > self.owner.now()
                  and msg.get("start_checked") is True):
                self.ready = msg
                self.result.update(carry_plan_id=msg["plan_id"], carry_state="READY",
                                   valid_until_ns=msg["valid_until_ns"])

    def still_valid(self):
        return (self.ready is not None and not self.abort.is_set()
                and self.ready["stamp_ns"] <= self.owner.now() < self.ready["valid_until_ns"]
                and self.expires is not None and self.owner.now() < self.expires)

    def wait_for_plan(self, gateway):
        deadline = time.monotonic() + self.limits.carry_timeout_s
        while time.monotonic() < deadline:
            self.guard()
            gateway.sample()
            if not gateway.stopped():
                raise ValueError("P_HOLD_LOST")
            with self.owner.lock:
                if self.still_valid():
                    return
                if self.ready:
                    raise ValueError("CARRY_PLAN_EXPIRED")
            self.abort.wait(.01)
        raise ValueError("CARRY_PLAN_TIMEOUT")

    def accept_clearance(self, msg):
        node = self.owner
        with node.lock:
            if (node.stage != "RETURN_CHECK" or self.clearance is not None
                    or self.requested_ns is None or not self.matches(msg)
                    or msg.get("path_id") != self.path_id
                    or type(msg.get("stamp_ns")) is not int or msg["stamp_ns"] < self.requested_ns):
                return
            self.clearance = (msg.get("accepted") is True and
                              type(msg.get("clear_until_ns")) is int and
                              msg["clear_until_ns"] > node.now()+round(self.limits.return_timeout_s*1e9))
            if self.clearance:
                self.expires = msg["clear_until_ns"]
                self.result["clear_until_ns"] = self.expires

    def await_clearance(self, path, gateway):
        node = self.owner
        plan = path.proposal(self.request)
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
        deadline = time.monotonic()+self.limits.clearance_timeout_s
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
