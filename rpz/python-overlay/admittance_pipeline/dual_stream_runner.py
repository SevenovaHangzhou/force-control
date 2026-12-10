"""Validate paired suggestions and run one continuous Rolling execution session."""
import time

import numpy as np
from integ_operator_web.cartesian.current_stream import CurrentStream
from robot_cartesian_motion.motion import Command, Outcome

from .contracts import validate
from .core import array, model_digest, positive
from .dual_tracking import DualTrackingSource
from .stream_runner import StreamRunner


class DualStreamRunner(StreamRunner):
    sides = ("left", "right")

    def check_pair(self, pair, cores, sessions, stamp_ns):
        if pair is None or set(pair) != set(self.sides):
            raise ValueError("BOTH_CARTESIAN_TARGETS_REQUIRED")
        for side in self.sides:
            target = pair[side]
            if target is None:
                raise ValueError("BOTH_CARTESIAN_TARGETS_REQUIRED")
            validate(target, cores[side], stamp_ns)
            if target.session_id != sessions[side]:
                raise ValueError("SOURCE_SESSION_CHANGED")
        skew = abs(pair["left"].source_ns - pair["right"].source_ns)
        if skew > round(positive(self.settings["max_pair_skew_s"], "max_pair_skew_s") * 1e9):
            raise ValueError("DUAL_TARGET_TIME_SKEW")
        return pair

    def execute_pair(self, cores, get_pair, cancel, report=lambda _: None, get_holding=lambda: ()):
        if self.blocked:
            return Outcome(error_code="stop_unconfirmed", message="Previous stop was not confirmed")
        outcome = Outcome()
        reason = ""
        try:
            first = get_pair()
            if not first or set(first) != set(self.sides) or cancel.is_set():
                raise ValueError("PAIR_UNAVAILABLE_BEFORE_ACQUIRE")
            sessions = {side: first[side].session_id for side in self.sides}
            left = first["left"]
            command = Command(left.arm, left.frame_id, tuple(left.target_xyz), (0., 0., 0.), 0., 0.)
            model, begin = self.gateway.open(command, cancel)
            model_id = model_digest(model.xml)
            for side in self.sides:
                chain = model.chains[side]
                if cores[side].model_id != model_id or (chain.base, chain.tip) != (
                        first[side].frame_id, first[side].tcp_frame):
                    raise ValueError(f"RUNTIME_MODEL_OR_TCP_MISMATCH:{side}")
            source = DualTrackingSource(model, begin["positions"], self.settings,
                                        held_positions=begin["hold_reference"]["positions"])
            ns = lambda key: round(self.settings[key] * 1e9)
            initial = self.gateway.sample()["rolling"]["ros_time_ns"]
            self.check_pair(get_pair(), cores, sessions, initial)
            stream = CurrentStream(source, begin["parameters"], initial + ns("initial_lead_s"),
                                   spacing_ns=ns("spacing_s"), lead_ns=ns("replace_lead_s"),
                                   horizon_ns=ns("horizon_s"))
            stopping_since = None
            while True:
                snapshot = self.gateway.sample()["rolling"]
                stream.acknowledge(snapshot)
                if stream.finished:
                    report({"stage": "holding", "rolling_sequence": stream.sequence,
                            "holding_stamp_ns": snapshot["ros_time_ns"]})
                    break
                pair = get_pair()
                if not cancel.is_set():
                    try:
                        self.check_pair(pair, cores, sessions, snapshot["ros_time_ns"])
                        with self.gateway.console._lock:
                            actual = {side: np.array([self.gateway.console.robot.positions[n]
                                      for n in cores[side].chain.names]) for side in self.sides}
                        for side in self.sides:
                            tolerance = array(self.settings["anchor_joint_tolerance"],
                                              len(actual[side]), "anchor_tolerance")
                            if np.any(tolerance <= 0) or np.any(abs(actual[side] - pair[side].q0) > tolerance):
                                raise ValueError(f"ACTUAL_ANCHOR_MISMATCH:{side}")
                        source.set_targets(pair, get_holding())
                    except (ValueError, KeyError) as exc:
                        reason = str(exc)
                        cancel.set()
                if cancel.is_set() and stopping_since is None:
                    stopping_since = time.monotonic()
                if stopping_since is not None and time.monotonic()-stopping_since > self.settings["stop_timeout_s"]:
                    raise ValueError("BRAKING_WINDOW_TIMEOUT")
                finishing = cancel.is_set()
                planning_started = time.monotonic_ns()
                window = stream.propose(snapshot["ros_time_ns"], np.zeros(6), finishing=finishing)
                planning_ms = (time.monotonic_ns() - planning_started) / 1e6 if window is not None else None
                if window is not None:
                    now = self.gateway.sample()["rolling"]["ros_time_ns"]
                    if not finishing:
                        try:
                            self.check_pair(pair, cores, sessions, now)
                            if cancel.is_set():
                                stream.proposed = None
                                continue
                        except (ValueError, KeyError) as exc:
                            stream.proposed = None
                            reason = str(exc)
                            cancel.set()
                            continue
                    start = window["replace_from"]["sec"]*10**9 + window["replace_from"]["nanosec"]
                    if start-now <= begin["parameters"]["replace_lead_ms"]*10**6:
                        raise ValueError("PLANNING_TOO_LATE")
                    stream.sent(self.gateway.publish(window))
                report({"stage": "stopping" if finishing else "tracking",
                        "rolling_sequence": stream.sequence, "planning_ms": planning_ms})
                if finishing:
                    time.sleep(self.settings["period_s"])
                else:
                    cancel.wait(self.settings["period_s"])
            outcome.error_code = reason
            outcome.message = reason or "Requested dual stream stop completed"
        except Exception as exc:
            outcome.error_code = getattr(exc, "code", type(exc).__name__)
            outcome.message = str(exc)
        finally:
            try:
                self.gateway.stop()
                deadline = time.monotonic()+self.settings["stop_timeout_s"]
                while time.monotonic() < deadline:
                    if self.gateway.stopped():
                        outcome.stopped = True
                        break
                    time.sleep(.02)
                if outcome.stopped:
                    self.gateway.release()
                    outcome.success = not bool(outcome.error_code)
                else:
                    self.blocked = True
                    outcome.error_code = "stop_unconfirmed"
            except Exception as exc:
                self.blocked = True
                outcome.error_code, outcome.message = "stop_unconfirmed", str(exc)
        return outcome
