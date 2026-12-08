"""Coordinate two RPZ reporters under one external Rolling execution owner."""
from dataclasses import dataclass

SIDES = ("left", "right")


@dataclass(frozen=True)
class ArmFeedback:
    valid: bool
    first_touch: bool = False
    stopped: bool = False
    stable_force: bool = False
    rpz_output_stopped: bool = False
    in_window: bool = False
    valve_notified: bool = False
    axial_force_n: float | None = None
    tare_ready: bool = True


class DualSeat:
    def __init__(self, *, require_tare=False):
        self.phase = dict.fromkeys(SIDES, "TARE" if require_tare else "APPROACH")
        self.first_touch = dict.fromkeys(SIDES, False)
        self.complete = False
        self.failed = False
        self.ending = False
        self.ended = False
        self.both_in_window = False

    def request_end(self):
        if not self.failed:
            self.ending = True

    def update(self, feedback, rolling_holding=False):
        outputs_closed = all(feedback[s].rpz_output_stopped for s in SIDES)
        if self.ended:
            return dict.fromkeys(SIDES, "HOLD")
        if self.ending:
            self.ended = rolling_holding and outputs_closed
            self.both_in_window = False
            return dict.fromkeys(SIDES, "HOLD" if self.ended else "STOP")
        if self.failed or any(not feedback[s].valid for s in SIDES):
            self.failed = True
            self.both_in_window = False
            return dict.fromkeys(SIDES, "STOP")
        if all(p == "TARE" for p in self.phase.values()):
            if all(feedback[s].tare_ready for s in SIDES):
                self.phase = dict.fromkeys(SIDES, "APPROACH")
            return self.phase.copy()
        for side in SIDES:
            phase = self.phase[side]
            report = feedback[side]
            if phase == "APPROACH" and report.first_touch:
                self.first_touch[side] = True
                self.phase[side] = "STOP"
            elif phase == "STOP" and report.stopped:
                self.phase[side] = "SEAT"
            elif phase == "SEAT" and report.stable_force and report.rpz_output_stopped:
                self.phase[side] = "HOLD"
        both_held = all(self.phase[s] == "HOLD" for s in SIDES)
        self.complete |= rolling_holding and outputs_closed and both_held
        self.both_in_window = both_held and all(feedback[s].in_window for s in SIDES)
        return self.phase.copy()
