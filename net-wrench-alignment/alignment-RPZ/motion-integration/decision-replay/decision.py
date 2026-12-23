"""Task-local offline evaluation. No ROS, actuator, lift or control interface."""
from dataclasses import dataclass
from math import isfinite

MODES = ("VACUUM_FIRST", "FORCE_FIRST", "FIRST_EVENT")
PROFILES = {"original": (8,8), "retain": (8,5), "trial": (6,5), "low": (5,5)}


@dataclass(frozen=True)
class Review:
    mode: str = "VACUUM_FIRST"
    profile: str = "original"

    def __post_init__(self):
        if self.mode not in MODES or self.profile not in PROFILES:
            raise ValueError("unsupported observation setting")

    def evaluate(self, samples, baseline_n, event_ms, reason):
        """One arm and probe only. Samples are (ms from valve, filtered delta N).
        event_ms is a trusted external event time. Do not interpolate into the future.
        """
        if reason not in ("ENDED_BY_SUCTION", "STROKE_LIMIT"):
            raise ValueError("unknown end reason")
        if not isfinite(event_ms) or event_ms < 0:
            raise ValueError("invalid event time")
        high, low = PROFILES[self.profile]
        vac = reason == "ENDED_BY_SUCTION"
        valid = isfinite(baseline_n) and 0 <= baseline_n <= 8
        prev = since = first = None
        current = False
        for t, value in samples:
            if not isfinite(t) or not isfinite(value) or t < 0 or value < 0 or t > event_ms:
                raise ValueError("unpaired or invalid sample")
            if prev is not None and t <= prev:
                raise ValueError("samples must be distinct and ordered")
            if t - (prev or 0) > 30:
                valid = False
            prev = t
            if t < 200 or not valid:
                continue
            if current:
                if value <= low:
                    since, current = None, False
            elif value <= high:
                since = None
            else:
                if since is None:
                    since = t
                if t - since >= 50:
                    current = True
                    if first is None:
                        first = t
        valid = valid and prev is not None and event_ms - prev <= 30 and event_ms >= 200
        if not valid:
            first, current = None, None
        # All three policies are historical markers, never movement authorization.
        if self.mode == "VACUUM_FIRST":
            marker = event_ms if vac else None
        elif self.mode == "FORCE_FIRST":
            marker = first
        else:
            marker = first if first is not None else (event_ms if vac else None)
        return dict(vacuum_event=vac, force_valid=valid, first_force_ms=first,
                    force_at_end=current, marker_ms=marker, end_reason=reason,
                    mismatch=(vac and current is not True))
