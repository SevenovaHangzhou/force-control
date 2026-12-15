"""Steady scheduling, with ROS source/command stamps kept on their own clock."""
import time


class CycleClock:
    def __init__(self, period_s, now=time.monotonic_ns):
        self.period_ns = round(period_s * 1e9)
        if self.period_ns <= 0:
            raise ValueError("INVALID_STREAM_PERIOD")
        self.now = now
        self.release = self.started = now()
        self.skipped = self.overruns = self.cycles = 0
        self.max_work_ns = self.max_late_ns = 0
        self.min_margin_ns = None

    def wait(self, event=None):
        end = self.now()
        self.cycles += 1
        self.max_work_ns = max(self.max_work_ns, end - self.started)
        self.release += self.period_ns
        if end > self.release:
            # Never burst through missed periods to catch up.
            self.overruns += 1
            missed = (end - self.release + self.period_ns - 1) // self.period_ns
            self.skipped += missed
            self.release += missed * self.period_ns
        delay = (self.release - end) / 1e9
        if event is None:
            time.sleep(delay)
        elif event.wait(delay):
            # Cancellation wakes the brake planner early. Give it a new origin.
            self.release = self.started = self.now()
            return
        self.started = self.now()
        late = max(0, self.started - self.release)
        self.max_late_ns = max(self.max_late_ns, late)
        skipped = late // self.period_ns
        self.release += skipped * self.period_ns
        self.skipped += skipped

    def check_send(self, window, now_ns, lead_ms, targets=()):
        """Recheck time after solving/validation and immediately before publication."""
        for target in targets:
            if not target.source_ns <= now_ns < target.valid_until_ns:
                raise ValueError("RPZ_TARGET_EXPIRED_BEFORE_PUBLISH")
        at = window["replace_from"]
        margin = at["sec"]*10**9 + at["nanosec"] - now_ns - lead_ms*10**6
        self.min_margin_ns = margin if self.min_margin_ns is None else min(margin, self.min_margin_ns)
        if margin <= 0:
            raise ValueError("PLANNING_TOO_LATE")

    def stats(self):
        return dict(period_ms=self.period_ns/1e6, cycles=self.cycles, overruns=self.overruns,
                    skipped=self.skipped, max_work_ms=self.max_work_ns/1e6,
                    max_wake_late_ms=self.max_late_ns/1e6,
                    min_send_margin_ms=None if self.min_margin_ns is None else self.min_margin_ns/1e6)
