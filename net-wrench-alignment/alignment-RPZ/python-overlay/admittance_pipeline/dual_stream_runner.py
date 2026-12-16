"""Validate paired suggestions and run one continuous Rolling execution session."""
import time

import numpy as np
from integ_operator_web.cartesian.current_stream import CurrentStream
from robot_cartesian_motion.motion import Command, Outcome

from .contracts import validate
from .core import array, model_digest, positive
from .dual_tracking import DualTrackingSource
from .tracking import TrackingSource
from .return_path import LoadedPath, check_frozen, endpoint_errors
from .stream_runner import StreamRunner
from .timing import CycleClock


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
        if len(self.sides) == 1:
            return pair
        skew = abs(pair["left"].source_ns - pair["right"].source_ns)
        if skew > round(positive(self.settings["max_pair_skew_s"], "max_pair_skew_s") * 1e9):
            raise ValueError("DUAL_TARGET_TIME_SKEW")
        return pair

    def execute_pair(self, cores, get_pair, cancel, report=lambda _: None, get_holding=lambda: (),
                     *, return_session=None):
        if self.blocked:
            return Outcome(error_code="stop_unconfirmed", message="Previous stop was not confirmed")
        outcome = Outcome()
        reason = ""
        try:
            first = get_pair()
            if not first or set(first) != set(self.sides) or cancel.is_set():
                raise ValueError("PAIR_UNAVAILABLE_BEFORE_ACQUIRE")
            sessions = {side: first[side].session_id for side in self.sides}
            left = first[self.sides[0]]
            command = Command(left.arm, left.frame_id, tuple(left.target_xyz), (0., 0., 0.), 0., 0.)
            model, begin = self.gateway.open(command, cancel)
            model_id = model_digest(model.xml)
            for side in self.sides:
                chain = model.chains[side]
                if cores[side].model_id != model_id or (chain.base, chain.tip) != (
                        first[side].frame_id, first[side].tcp_frame):
                    raise ValueError(f"RUNTIME_MODEL_OR_TCP_MISMATCH:{side}")
            held = begin["hold_reference"]["positions"]
            if len(self.sides) == 1:
                source = TrackingSource(model, begin["positions"], left.arm, self.settings, held_positions=held)
            else:
                source = DualTrackingSource(model, begin["positions"], self.settings, held_positions=held)
            ns = lambda key: round(self.settings[key] * 1e9)
            if return_session is not None:
                for side in self.sides:
                    if return_session.context["extraction"][side]["frame"] != model.chains[side].base:
                        raise ValueError("RETURN_FRAME_MISMATCH")
                p_positions = dict(begin["positions"])
                endpoint_errors(model, p_positions, dict(zip(model.names, source.anchor.q)),
                                self.sides, return_session.limits, self.settings["anchor_joint_tolerance"])
            initial = self.gateway.sample()["rolling"]["ros_time_ns"]
            self.check_pair(get_pair(), cores, sessions, initial)
            stream = CurrentStream(source, begin["parameters"], initial + ns("initial_lead_s"),
                                   spacing_ns=ns("spacing_s"), lead_ns=ns("replace_lead_s"),
                                   horizon_ns=ns("horizon_s"))
            stopping_since = None
            clock = CycleClock(self.settings["period_s"])
            self.timing = {"approach": clock}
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
                        if len(self.sides) == 1:
                            source.set_target(pair[left.arm])
                        else:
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
                    now = self.gateway.sample()["rolling"]["ros_time_ns"]
                    clock.check_send(window, now, begin["parameters"]["replace_lead_ms"],
                                     () if finishing else pair.values())
                    if not finishing and cancel.is_set():
                        stream.proposed = None
                        continue
                    stream.sent(self.gateway.publish(window))
                report({"stage": "stopping" if finishing else "tracking",
                        "rolling_sequence": stream.sequence, "planning_ms": planning_ms})
                clock.wait(None if finishing else cancel)
            if return_session is not None and not reason and return_session.can_return():
                self._hold()
                self._return_loaded(source, stream.committed[-1], model, model_id,
                                    p_positions, return_session, report)
            outcome.error_code = reason
            outcome.message = reason or "Requested dual stream stop completed"
        except Exception as exc:
            outcome.error_code = getattr(exc, "code", None) or (
                str(exc) if isinstance(exc, ValueError) else type(exc).__name__)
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

    def _hold(self):
        self.gateway.stop()
        deadline = time.monotonic() + self.settings["stop_timeout_s"]
        while time.monotonic() < deadline:
            if self.gateway.stopped():
                return
            time.sleep(.02)
        raise ValueError("RETURN_HOLD_TIMEOUT")

    def _return_loaded(self, source, endpoint, model, model_id, p_positions, session, report):
        limits = session.limits
        tolerance = self.settings["anchor_joint_tolerance"]
        gateway = self.gateway
        start = dict(zip(model.names, endpoint.q))

        def check_hold():
            session.guard()
            gateway.sample()
            if not gateway.stopped():
                raise ValueError("RETURN_HOLD_LOST")

        check_hold()
        measured = self._actual()
        endpoint_errors(model, measured, start, self.sides, limits, tolerance)
        check_frozen(model, self.sides, measured, p_positions, limits)
        check_frozen(model, self.sides, start, p_positions, limits)
        session.start_carry(model, model_id, p_positions, measured)
        path = LoadedPath(source, endpoint, p_positions, model, self.sides, session.context,
                          limits, round(self.settings["spacing_s"]*1e9), check_hold)
        check_hold()
        session.await_clearance(path, gateway)
        session.guard()
        _, begin = gateway.resume()
        endpoint_errors(model, begin["positions"], start, self.sides, limits, tolerance)
        check_frozen(model, self.sides, begin["positions"], p_positions, limits)
        held = begin["hold_reference"]["positions"]
        if any(held[n] != start[n] for n in model.names):
            raise ValueError("RETURN_ANCHOR_CHANGED")
        ns = lambda key: round(self.settings[key] * 1e9)
        initial = gateway.sample()["rolling"]["ros_time_ns"]
        stream = CurrentStream(path, begin["parameters"], initial+ns("initial_lead_s"),
                               spacing_ns=path.spacing, lead_ns=ns("replace_lead_s"),
                               horizon_ns=ns("horizon_s"))
        deadline = time.monotonic() + limits.return_timeout_s
        clock = CycleClock(self.settings["period_s"])
        self.timing["return"] = clock
        while True:
            session.guard()
            if time.monotonic() >= deadline:
                raise ValueError("RETURN_TIMEOUT")
            snapshot = gateway.sample()["rolling"]
            stream.acknowledge(snapshot)
            if stream.finished:
                break
            window = stream.propose(snapshot["ros_time_ns"], np.zeros(6))
            if window is not None:
                session.guard()
                now = gateway.sample()["rolling"]["ros_time_ns"]
                clock.check_send(window, now, begin["parameters"]["replace_lead_ms"])
                if session.abort.is_set() or time.monotonic() >= deadline:
                    raise ValueError("RETURN_ABORTED_OR_EXPIRED")
                stream.sent(gateway.publish(window))
                report({"stage": "returning", "rolling_sequence": stream.sequence})
            clock.wait(session.abort)
        self._hold()
        session.guard()
        final = gateway.sample()["rolling"]
        errors = endpoint_errors(model, self._actual(), p_positions, self.sides, limits, tolerance)
        session.guard()
        session.arrived(errors, final["ros_time_ns"])
        session.wait_for_plan(gateway)
        actual = self._actual()
        check_frozen(model, self.sides, actual, p_positions, limits)
        endpoint_errors(model, actual, p_positions, self.sides, limits, tolerance)
        report({"stage": "holding", "holding_stamp_ns": final["ros_time_ns"],
                "rolling_sequence": stream.sequence})

    def _actual(self):
        with self.gateway.console._lock:
            return dict(self.gateway.console.robot.positions)
