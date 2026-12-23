"""Motion-side adapter. No controller imports, trajectory writes or valve commands."""
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import hashlib
import json
import threading
import uuid


KEYS = ("protocol", "task_id", "p_id", "scene_id", "payload_id", "destination_id", "model_id")


class MotionHandoff:
    """One instance per authorized task. Run planning and clearance on separate workers."""

    def __init__(self, task_id, now, send, plan, inspect, start_ok):
        self.task_id, self.now, self.send = task_id, now, send
        self.plan, self.inspect, self.start_ok = plan, inspect, start_ok
        self.lock = threading.RLock()
        self.pool = ThreadPoolExecutor(max_workers=2)
        self.key = self.request = self.path_id = self.plan_id = self.trajectory = None
        self.until = self.clear_until = 0
        self.closed = False
        self._revoked = False

    def submit(self, message, *, clearance=False):
        data = deepcopy(message)
        with self.lock:
            if (self.closed or data.get("task_id") != self.task_id
                    or data.get("protocol") != "fixed-p/2" or data.get("plan_only") is not True
                    or type(data.get("stamp_ns")) is not int
                    or not 0 <= self.now()-data["stamp_ns"] < 10**9):
                return
            key = {k: data.get(k) for k in KEYS}
            if not all(isinstance(v, str) and v for v in key.values()):
                return
            common = {k:v for k,v in data.items() if k not in
                      ("stamp_ns","path_id","request_id","position","velocity","spacing_ns","r_index")}
            if self.request is not None and self.request != common:
                return
            if clearance:
                if self.path_id or not data.get("path_id"):
                    return
                raw = {k:v for k,v in data.items() if k not in ("path_id","stamp_ns")}
                digest = hashlib.sha256(json.dumps(raw, allow_nan=False, sort_keys=True,
                                                   separators=(",", ":")).encode()).hexdigest()
                if data["path_id"] != digest:
                    return
                self.path_id = digest
            elif self.key is not None:
                return
            else:
                self.key = key
            self.request = common
            return self.pool.submit(self._work, data, key, clearance)

    def _work(self, data, key, clearance):
        try:
            if clearance:
                until = self.inspect(data)
                if type(until) is not int or until <= self.now():
                    raise ValueError("CLEARANCE_INVALID")
            else:
                trajectory, until = self.plan(data)
                if (trajectory is None or type(until) is not int or until <= self.now()
                        or self.start_ok(data, trajectory) is not True):
                    raise ValueError("CARRY_START_INVALID")
        except Exception as exc:
            with self.lock:
                if not self.closed:
                    self.closed = True
                    self.send("return_clearance" if clearance else "carry_plan_status",
                              dict(key, stamp_ns=self.now(), state="FAILED", accepted=False,
                                   path_id=self.path_id, reason=type(exc).__name__))
            return
        with self.lock:
            if self.closed:
                return
            if clearance:
                self.clear_until = until
                self.send("return_clearance", dict(key, stamp_ns=self.now(), accepted=True,
                          path_id=self.path_id, clear_until_ns=until))
            else:
                self.trajectory, self.until, self.plan_id = trajectory, until, uuid.uuid4().hex
                self.send("carry_plan_status", dict(key, stamp_ns=self.now(), state="READY",
                          start_checked=True, plan_id=self.plan_id, valid_until_ns=until))

    def claim(self, result, recheck):
        """Consume once after result and independent scene, suction, pose and owner checks."""
        with self.lock:
            if self.closed or result.get("task_id") != self.task_id:
                return
            if result.get("status") in ("REJECTED", "STOP_PENDING"):
                return
            # Consume the first terminal result even if validation fails.
            # A late success must never revive a failed task.
            self.closed = True
            sides = (self.request or {}).get("loaded_sides", [])
            group = "both" if len(sides) == 2 else next(iter(sides), None)
            if (not self.key or not self.plan_id or not self.path_id
                    or sides not in (["left"], ["right"], ["left","right"])
                    or result.get("side") != group
                    or any(not isinstance(result.get(s), dict)
                           or result[s].get("outcome") != "SUCTION_CONFIRMED" for s in sides)
                    or result.get("status") != "SUCCEEDED"
                    or result.get("reason") != "RETURNED_TO_P_AND_HOLDING"
                    or result.get("handoff_ready") is not True or result.get("returned_to_p") is not True
                    or result.get("p_id") != self.key["p_id"] or result.get("scene_id") != self.key["scene_id"]
                    or result.get("carry_plan_id") != self.plan_id or result.get("path_id") != self.path_id
                    or type(result.get("stamp_ns")) is not int
                    or not 0 <= self.now()-result["stamp_ns"] < 10**9
                    or self.now() >= min(self.until, self.clear_until)):
                return
            stamp = result["stamp_ns"]
            request = deepcopy(self.request)
            trajectory = self.trajectory
        # Allow concurrent cancellation during the independent checks.
        if recheck(request, trajectory) is not True:
            return
        with self.lock:
            now = self.now()
            if (not self._revoked and 0 <= now - stamp < 10**9
                    and now < min(self.until, self.clear_until)):
                return trajectory

    def invalidate(self):
        """Call on scene/payload change. The task owner must also abort the active operation."""
        with self.lock:
            self._revoked = True
            if self.key and not self.closed:
                self.send("carry_plan_status", dict(self.key, stamp_ns=self.now(), state="INVALIDATED"))
            self.closed = True

    def close(self):
        with self.lock:
            self._revoked = True
            self.closed = True
        self.pool.shutdown(wait=False, cancel_futures=True)
