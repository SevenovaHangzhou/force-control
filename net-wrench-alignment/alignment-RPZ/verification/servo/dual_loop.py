"""Offline paired RPZ, Mink, Servo and loaded Rolling fixture."""

from contextlib import contextmanager
import subprocess
import numpy as np
from admittance_pipeline.paired_rpz import PairedRPZ
from fixture import make_model
from m2_loop import (
    Controller,
    PROFILE,
    MS,
    Plant,
    NAMES,
    rpz_status,
    require,
    ReturnLimits,
    LoadedPath,
    Knot,
    CurveCheck,
    endpoint_errors,
)

RESPONSE_DEG_S = 12.25
SIDES = ("right", "left")
AXES = {"right": slice(0, 7), "left": slice(7, 14)}


class Dual(Controller):
    def __init__(self, proc, plants, period_ms=20):
        self.period_ms = period_ms
        super().__init__(proc, plants["right"])
        self.plants = plants
        self.peak_cup_rate = 0.0
        self.tracking_cap = None
        self.waiting = self.first = self.confirmed = None

    def tick(self, n=1):
        for _ in range(n):
            for p in self.plants.values():
                p.step(self.command)
                if not p.attached:
                    self.peak = max(self.peak, -p.wrench()[2])
                    # MuJoCo spatial velocity is angular first, in rad/s.
                    self.peak_cup_rate = max(
                        self.peak_cup_rate,
                        float(np.linalg.norm(p.data.body("cup").cvel[:3])),
                    )
            q, v = self.feedback()
            self.request("tick", *q, *v)
            self.read()
            require(self.command[-1] == self.start_q[-1], "LIFT_MOVED")
            if self.waiting:
                self.request("ack")
                side, key, held, done, stamp = map(
                    int, self.proc.stdout.readline().split()
                )
                require((side, key) == (SIDES.index(self.waiting) + 1, 42), "HOLD_ID")
                if held and not self.first:
                    self.first = self.writes
                if done:
                    require(held and stamp > 0, "BAD_ACK")
                    self.confirmed = stamp

    def feedback(self):
        # Independent synthetic boxes. Each plant contributes its own seven axes.
        q, v = self.plants["right"].feedback()
        for a, b in zip((q, v), self.plants["left"].feedback()):
            a[7:14] = b[7:14]
        return q, v

    def run_pair(self, first, delay_ms, mode, observer=None):
        plants = self.plants
        arms = {s: p.fixture for s, p in plants.items()}
        pair = PairedRPZ(
            arms["left"].session,
            arms["right"].session,
            task_kind="independent_boxes",
            max_skew_ns=2 * MS,
        )
        for i in range(11000 // self.period_ms):
            now = self.now
            q, _ = self.feedback()
            frames, permits = {}, {}
            if self.waiting and self.confirmed and now > self.confirmed + delay_ms * MS:
                s = self.waiting
                idx = AXES[s]
                ack = dict(
                    arms[s].session.identity,
                    arm=s,
                    request_id=pair.pending[s],
                    command_held=True,
                    measured_stopped=True,
                    q=self.command[idx],
                    measured_q=q[idx],
                    first_held_write_sequence=self.first,
                )
                result = pair.confirm_hold(ack, now)
                require(result["event"] == "SIDE_HELD", result)
                self.waiting = None
            for s, p in plants.items():
                status, w = rpz_status(self, p, i, now)
                if observer is not None:
                    observer.sample((now - self.base) // MS, p, status, w)
                if self.tracking_cap is not None:
                    # Keep the RPZ sample intact for the observer. Scale both axes
                    # together only at the input to the synthetic tracking loop.
                    x, y = (
                        float(status["angular_velocity_roll"]),
                        float(status["angular_velocity_pitch"]),
                    )
                    norm = np.hypot(x, y)
                    require(
                        np.isfinite(norm)
                        and norm <= np.deg2rad(RESPONSE_DEG_S) + 1e-12,
                        "RPZ_ANGULAR_OVERRUN",
                    )
                    if norm > self.tracking_cap:
                        ratio = self.tracking_cap / norm
                        status = dict(
                            status,
                            angular_velocity_roll=str(x * ratio),
                            angular_velocity_pitch=str(y * ratio),
                        )
                status["session"] = arms[s].session.identity["source_session_id"]
                if s in pair.frozen or s in pair.pending:
                    require(11 <= -w[2] <= 19, "HOLD_PRESSURE_LOST")
                    status["in_hold_window"] = "true"
                frames[s] = dict(
                    arms[s].frame,
                    status=status,
                    positions=dict(zip(NAMES, q)),
                    joint_stamp_ns=now,
                    sample_counter=i + 1,
                    anchor=q[AXES[s]].tolist(),
                )
                permits[s] = dict(
                    arms[s].permit, sequence=i + 1, from_ns=now, until_ns=now + 110 * MS
                )
            out = pair.frame(frames, permits, now)
            if out["event"] == "STOP":
                if self.waiting:
                    self.request("revoke")
                    require(self.read() == 0, "REVOKE_FAILED")
                    self.tick(300)
                    self.request("can_handoff")
                    require(
                        self.held
                        and self.settled
                        and self.reason == 2
                        and self.proc.stdout.readline().strip() == "0",
                        "UNCONFIRMED_HANDOFF",
                    )
                    # A timeout or invalid feedback must not satisfy the delayed-ack case.
                    require(
                        out["reason"] == "BOTH_SIDES_DONE" and pair.state == "STOPPING",
                        out,
                    )
                    return dict(outcome="STOP_BEFORE_ACK", mode=mode, first=first)
                require(
                    out["reason"] == "BOTH_SIDES_DONE" and first in pair.frozen, out
                )
                break
            if out["event"] == "SIDE_HOLD":
                require(out["arm"] == first, out)
                if not self.waiting:
                    self.waiting = first
                    for result in (0, 11):
                        self.request("hold", SIDES.index(first) + 1)
                        require(self.read() == result, "HOLD_REQUEST")
                rates = np.zeros(14)
                # Only this synchronous fixture creates the two samples and permits.
                # Consume fresh zero targets while waiting, never renew old motion.
                deadlines = []
                for s, arm in pair.arms.items():
                    row, permit = frames[s], permits[s]
                    require(
                        row["sample_counter"] > arm.seq
                        and now > arm.stamp
                        and row["joint_stamp_ns"]
                        == row["status"]["source_stamp_ns"]
                        == now
                        and permit["sequence"] == row["sample_counter"]
                        and permit["valid"]
                        and permit["from_ns"] <= now,
                        "INVALID_HOLD_INPUT",
                    )
                    arm.check_velocity(np.zeros(7), permit)
                    deadlines.extend(
                        [
                            permit["until_ns"] - permit["brake_ns"],
                            row["status"]["expires_at_ns"],
                        ]
                    )
                expiry = min(deadlines)
                require(expiry > now, "ZERO_EXPIRED")
                pair.until = expiry
                for s, arm in pair.arms.items():
                    arm.seq, arm.stamp, arm.until = (
                        frames[s]["sample_counter"],
                        now,
                        expiry,
                    )
                names = NAMES[:14]
            else:
                require(out["event"] == "TARGET", out)
                names, rates, expiry = (
                    out["joint_names"],
                    out["velocity_rad_s"],
                    out["valid_until_ns"],
                )
            self.request(
                "pair",
                i + 1,
                expiry,
                i + 1,
                now,
                i + 1,
                now,
                *(x for entry in zip(names, rates) for x in entry),
            )
            code = self.read()
            require(code == 0, ("SUBMIT", code, i, self.reason))
            self.tick(self.period_ms)
            require(
                self.adopted == i + 1 and not self.reason, ("ADOPTION", i, self.reason)
            )
        else:
            raise RuntimeError("TIMEOUT")
        self.stop()
        if observer is not None:
            observer.stopped(self)
        for s in SIDES:
            pair.side_event(s, "SUCTION_CONFIRMED")
        verified = self.trace(arms["right"].session, pair)
        require(verified["event"] == "Q_VERIFIED", verified)
        angles = [
            np.degrees(np.arccos(np.clip(p.pose()[:3, 2] @ p.box_normal, -1, 1)))
            for p in plants.values()
        ]
        model = self.plant.model
        limits = ReturnLimits(
            0.001, 0.5, 1.0, 1.0, 3.0, 128, 0.64, 0.64, 0.05, 0.001, 1.0
        )
        end = Knot(
            0,
            np.array([verified["q"][n] for n in model.names]),
            np.zeros(15),
            np.zeros(15),
        )
        context = dict(
            extraction={
                s: dict(frame=p.chain.base, delta_m=(-0.006 * p.normal).tolist())
                for s, p in plants.items()
            }
        )

        def guard():
            require(self.held and self.settled and self.retained, "Q_NOT_HELD")

        guard()
        path = LoadedPath(
            CurveCheck(self.plant),
            end,
            verified["p"],
            model,
            list(SIDES),
            context,
            limits,
            20 * MS,
            guard,
        )
        order = [model.names.index(n) for n in NAMES]
        require(np.array_equal(path.points[0].q[order], self.command), "Q_SEAM")
        require(np.array_equal(path.points[-1].q[order], self.start_q), "P_SEAM")
        for p in plants.values():
            p.attach()
        self.handoff(path, order)
        errors = endpoint_errors(
            model,
            dict(zip(NAMES, self.feedback()[0])),
            self.plant.p,
            list(SIDES),
            limits,
            [0.01] * 7,
        )
        mm = [1000 * errors[s]["position_error_m"] for s in SIDES]
        return dict(
            mode=mode,
            first=first,
            held_write=self.first,
            seated_ms=(now - self.base) // MS,
            peak_n=self.peak,
            angles=angles,
            p_mm=mm,
        )


@contextmanager
def setup_dual(
    exe,
    mode,
    first,
    tilt,
    tuned,
    ten,
    *,
    tilt_axis="roll",
    response=False,
    period_ms=20,
):
    require(mode in ("side", "top") and first in SIDES, "BAD_SCENARIO")
    model = make_model()
    plants = {
        s: Plant(
            mode,
            0.005 if s == first else 0.013,
            tilt,
            side=s,
            model=model,
            ten=ten,
            tilt_axis=tilt_axis,
        )
        for s in SIDES
    }
    require(not response or (ten and tuned), "RESPONSE_REQUIRES_TEN_PAD_JOINT_TEST")
    policy = "response" if response else "joint"
    args = [exe, str(PROFILE), mode] + ([policy] if tuned else [])
    require(
        period_ms in (20, 10, 5) and (period_ms == 20 or response), "BAD_SAMPLE_RATE"
    )
    if period_ms != 20:
        args.append(str(period_ms))
    with subprocess.Popen(
        args, text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE
    ) as proc:
        controller = Dual(proc, plants, period_ms)
        if response:
            controller.request("angular_limits")
            speed, step = map(float, proc.stdout.readline().split())
            require(
                abs(speed - np.deg2rad(RESPONSE_DEG_S)) < 1e-12
                and abs(step - speed * period_ms / 1000) < 1e-12,
                "ANGULAR_BUDGET",
            )
            # A 0.02 deg/s margin still produced 10.023 deg/s on positive pitch.
            # This margin belongs only to the test fixture.
            controller.tracking_cap = speed - np.deg2rad(0.10)
            for plant in plants.values():
                solver = plant.fixture.solver
                solver.params["policy"]["max_angular_speed"] = speed
                solver.caps[3:] = speed
        yield controller
    require(proc.returncode == 0, "DUAL_PROCESS_FAILED")


def simulate(exe, mode, first, tilt, tuned=True, ten=False, delay_ms=0):
    with setup_dual(exe, mode, first, tilt, tuned, ten) as c:
        return c.run_pair(first, delay_ms, mode)


if __name__ == "__main__":
    import json
    import sys

    for mode in ("side", "top"):
        for first in SIDES:
            for tilt, tuned in [(0, True), (3, False), (3, True)]:
                row = simulate(sys.argv[1], mode, first, tilt, tuned, True)
                require("p_mm" in row, row)
                require(max(row["p_mm"]) < 0.1, "RETURN_ERROR")
                if tuned:
                    require(max(row["angles"]) < 0.3, "MISALIGNED")
                print(json.dumps(dict(row, tilt=tilt, joint=tuned)), flush=True)
    for mode, tilt in (("top", 0), ("side", 3)):
        row = simulate(sys.argv[1], mode, "left", tilt, True, True, 1000)
        require(
            ("p_mm" in row) if not tilt else row.get("outcome") == "STOP_BEFORE_ACK",
            row,
        )
        print(json.dumps(dict(row, ack_delay_ms=1000)), flush=True)
