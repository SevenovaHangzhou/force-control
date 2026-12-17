"""Offline ten-pad comparison of the joint criterion and the faster response."""

import argparse
import json
import sys

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from dual_loop import RESPONSE_DEG_S, SIDES, setup_dual
from m2_loop import MS, PROFILE, require

PARAMS = yaml.safe_load(PROFILE.read_text())["/**"]["ros__parameters"]
POLICY, FWD = PARAMS["policy"], PARAMS["forward"]
DWELL_MS = round(POLICY["stable_duration_s"] * 1000)


def angle(p):
    return float(np.degrees(np.arccos(np.clip(p.pose()[:3, 2] @ p.box_normal, -1, 1))))


class Response:
    """Observe both independent seats. Timing uses the same clock as the Servo."""

    def __init__(self):
        self.contact, self.seat, self.window = {}, {}, {}
        self.samples = {s: [] for s in SIDES}
        self.drift = {s: 0.0 for s in SIDES}
        self.stop_ms = None

    def sample(self, ms, p, status, w):
        side = p.side
        if status["contact_reported"] == "true":
            self.contact.setdefault(side, ms)
        normal = -w[2]
        force_error = abs(FWD["target_force_n"] + p.normal @ (p.pose()[:3, :3] @ w[:3]))
        omega = np.hypot(
            float(status["angular_velocity_roll"]),
            float(status["angular_velocity_pitch"]),
        )
        forward = abs(float(status["forward_velocity_mps"]))
        self.samples[side].append(
            [
                ms,
                angle(p),
                float(normal),
                float(w[3]),
                float(w[4]),
                float(omega),
                forward,
            ]
        )
        # Check the reported candidate against its preceding uninterrupted samples.
        inside = (
            status["contact_reported"] == "true"
            and POLICY["axial_force_min"] <= normal <= POLICY["axial_force_max"]
            and force_error <= FWD["aligned_force_error_n"]
            and max(abs(w[3:5])) <= 0.04
            and omega <= POLICY["aligned_angular_speed"]
            and forward <= FWD["aligned_speed_mps"]
        )
        if not inside:
            self.window.pop(side, None)
            require(side not in self.seat, ("LEFT_STABLE_BAND", side, ms))
        else:
            self.window.setdefault(side, ms)
        if status["seated_reported"] == "true" and side not in self.seat:
            require(
                inside and ms - self.window[side] >= DWELL_MS, ("EARLY_SEAT", side, ms)
            )
            self.seat[side] = ms

    def stopped(self, c):
        self.stop_ms = (c.now - c.base) // MS
        require(set(self.seat) == set(SIDES), "MISSING_SEAT")
        # Continue holding Q for one extra dwell before attaching synthetic loads.
        initial = {s: angle(p) for s, p in c.plants.items()}
        for _ in range(DWELL_MS):
            c.tick()
            require(c.held and c.settled and c.retained, "LOST_Q")
            for s, p in c.plants.items():
                w = p.wrench()
                require(
                    POLICY["axial_force_min"] <= -w[2] <= POLICY["axial_force_max"]
                    and max(abs(w[3:5])) <= 0.04,
                    ("AFTER_STOP", s, w),
                )
                a = angle(p)
                require(a < 0.3, ("REBOUND", s, a))
                self.drift[s] = max(self.drift[s], abs(a - initial[s]))


def trial(exe, mode, first, axis, tilt, response, *, period_ms=20):
    obs = Response()
    with setup_dual(
        exe,
        mode,
        first,
        tilt,
        True,
        True,
        tilt_axis=axis,
        response=response,
        period_ms=period_ms,
    ) as c:
        row = c.run_pair(first, 0, mode, obs)
    peak_rate = float(
        np.degrees(max(point[5] for series in obs.samples.values() for point in series))
    )
    if response:
        require(
            c.peak_cup_rate <= np.deg2rad(RESPONSE_DEG_S),
            ("CUP_OVERSPEED", np.degrees(c.peak_cup_rate)),
        )
        require(peak_rate <= RESPONSE_DEG_S + 1e-10, ("ANGULAR_SPEED", peak_rate))

    require(row.get("seated_ms") == max(obs.seat.values()), "SEAT_MISMATCH")
    require(max(row["p_mm"]) < 0.1 and max(row["angles"]) < 0.3, "ENDPOINT_ERROR")
    require(row["peak_n"] < POLICY["axial_force_limit"], "PEAK_FORCE")
    return dict(
        row,
        axis=axis,
        tilt=tilt,
        policy="response" if response else "joint",
        peak_command_deg_s=peak_rate,
        peak_cup_deg_s=float(np.degrees(c.peak_cup_rate)),
        contact_ms=obs.contact,
        window_ms=obs.window,
        seat_ms=obs.seat,
        stopped_ms=obs.stop_ms,
        drift_deg=obs.drift,
    ), obs.samples


def check_saturation(exe, period_ms):
    """Drive the real RPZ core with a sustained two-axis moment at a fixed pose."""
    with setup_dual(
        exe, "side", "right", 0, True, True, response=True, period_ms=period_ms
    ) as c:
        pose = c.plants["right"].pose()
        quat = Rotation.from_matrix(pose[:3, :3]).as_quat()
        c.request("start", *quat, *pose[:3, 3])
        require(c.proc.stdout.readline().strip() == "1", "START")
        previous = np.zeros(2)
        dt = period_ms / 1000
        ramp = 50.0 * dt
        for i in range(1 + round(0.30 / dt)):
            c.request(
                "force", *quat, *pose[:3, 3], 0, 0, -FWD["target_force_n"], 0.5, -0.5, 0
            )
            phase, why, _, _, x, y, _, _ = c.proc.stdout.readline().split()
            require(phase != "FAULT", why)
            current = np.degrees([float(x), float(y)])
            speed = np.linalg.norm(current)
            # Two contact samples are required before the first correction.
            expected = min(i * ramp, RESPONSE_DEG_S)
            require(
                abs(speed - expected) < 1e-9, ("RAMP", period_ms, i, speed, expected)
            )
            require(np.linalg.norm(current - previous) <= ramp + 1e-9, "ACCELERATION")
            previous = current
        return speed


def check_reset(exe, mode, channel):
    """A single late disturbance must restart qualification from the next sample."""
    with setup_dual(exe, mode, "right", 0, True, True, response=True) as c:
        pose = c.plants["right"].pose()
        quat = Rotation.from_matrix(pose[:3, :3]).as_quat()
        c.request("start", *quat, *pose[:3, 3])
        require(c.proc.stdout.readline().strip() == "1", "START")
        # 20 ms samples. The second qualifying contact starts the initial window.
        step = PARAMS["update_period_ms"]
        disturb = DWELL_MS // step
        require(step == 20 and DWELL_MS % step == 0, "PROFILE_PERIOD")
        for i in range(2 * disturb + 4):
            w = [0.0, 0.0, -FWD["target_force_n"], 0.0, 0.0, 0.0]
            if i == disturb:
                w[channel] += 2.0 if channel == 2 else 0.05
            c.request("force", *quat, *pose[:3, 3], *w)
            phase, why, *_ = c.proc.stdout.readline().split()
            require(phase != "FAULT", (mode, channel, why))
            if phase == "ALIGNED_CANDIDATE":
                elapsed = (i - disturb - 1) * step
                require(
                    DWELL_MS <= elapsed <= DWELL_MS + step, (mode, channel, elapsed)
                )
                return elapsed
        raise AssertionError(("NO_REQUALIFICATION", mode, channel))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bench")
    parser.add_argument(
        "--samples",
        action="store_true",
        help="include 20 ms samples in the JSONL report",
    )
    args = parser.parse_args()
    for period in (20, 10, 5):
        peak = check_saturation(args.bench, period)
        print(period, "ms saturation", round(peak, 6), "deg/s", file=sys.stderr)
    for mode in ("side", "top"):
        for channel in (2, 3, 4):
            elapsed = check_reset(args.bench, mode, channel)
            print(
                mode,
                ("Fz", "Mx", "My")[channel - 2],
                "reset",
                elapsed,
                "ms",
                file=sys.stderr,
            )
    for mode in ("side", "top"):
        for axis, tilt in (
            ("roll", 3),
            ("roll", -3),
            ("pitch", 3),
            ("pitch", -3),
            ("roll", 0),
        ):
            for first in SIDES:
                rows = []
                for fast in (False, True):
                    row, samples = trial(args.bench, mode, first, axis, tilt, fast)
                    rows.append(row)
                    if args.samples:
                        row["samples"] = samples
                    print(json.dumps(row), flush=True)
                old, new = rows
                require(new["contact_ms"] == old["contact_ms"], "APPROACH_CHANGED")
                for metric in ("seated_ms", "stopped_ms"):
                    delta = old[metric] - new[metric]
                    require(
                        delta >= 0 and (not tilt or delta > 0),
                        ("NO_IMPROVEMENT", mode, first, axis, tilt, metric, delta),
                    )
