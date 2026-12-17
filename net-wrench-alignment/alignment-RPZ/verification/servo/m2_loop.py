"""Local software loop using only synthetic contact and the M2 memory writer."""

from argparse import ArgumentParser
from contextlib import contextmanager
import json
from pathlib import Path
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation

from integ_operator_web.cartesian.rolling_stream import Knot, validate_window
from admittance_pipeline.return_path import LoadedPath, ReturnLimits, endpoint_errors
from m2_plant import Plant, NAMES

HERE = Path(__file__).resolve().parent
PROFILE = HERE.parents[1] / "runtime/la77-rpz-direct.GPHEwAB5/right-r2-20.yaml"
MS = 1_000_000


def require(ok, why):
    if not ok:
        raise RuntimeError(why)


class Controller:
    """Virtual clock transport. M2 consumes only the seven named arm rates."""

    def __init__(self, proc, plant):
        self.proc = proc
        self.plant = plant
        self.request(*(plant.p[n] for n in NAMES))
        self.read()
        self.base = self.now
        self.count = 0
        self.peak = 0.0
        self.first_motion = None
        self.max_drift = 0.0
        self.start_q = self.command.copy()

    def request(self, *args):
        print(*args, file=self.proc.stdin, flush=True)

    def read(self):
        line = self.proc.stdout.readline().split()
        require(len(line) == 28, ("bad M2 response", line))
        (
            code,
            self.now,
            self.mode,
            self.received,
            self.adopted,
            self.writes,
            self.first_change,
            self.held,
            self.settled,
            self.retained,
            self.reason,
            self.stop_id,
            self.rolling_reason,
        ) = map(int, line[:13])
        self.command = np.asarray(line[13:], float)
        require(code != -2, ("M2 update fault", self.now, self.mode, self.reason))
        return code

    def tick(self, n=1):
        for _ in range(n):
            self.plant.step(self.command)
            q, v = self.plant.feedback()
            if not self.plant.attached:
                if self.plant.data.ncon:
                    self.peak = max(self.peak, float(-self.plant.wrench()[2]))
                if self.first_motion is None and np.max(abs(q[:7] - self.start_q[:7])) > 1e-6:
                    self.first_motion = (self.now + MS - self.base) / MS
            self.request("tick", *q, *v)
            self.read()
            self.max_drift = max(self.max_drift, float(np.max(abs(self.command[7:] - self.start_q[7:]))))
            require(self.max_drift < 1e-10, "INACTIVE_AXES_CHANGED")

    def send(self, seq, stamp, expiry, names, rates, anchor, permission=9):
        self.request(
            "send",
            seq,
            stamp,
            expiry,
            permission,
            *(x for pair in zip(names, rates) for x in pair),
            *anchor,
        )
        return self.read()

    def reserve(self):
        # M2 acquires on submit. A separate zero-speed P sample reserves this
        # synthetic session; no RPZ measurement is ever retimestamped.
        require(
            self.send(1, self.now, self.now + 80 * MS, NAMES[:7], [0.0] * 7, self.command) == 0, "P_RESERVE"
        )
        p = self.command.copy()
        self.tick(20)
        require(self.first_change == 0 and np.array_equal(self.command, p), "P_MOVED")
        require(np.allclose(self.plant.feedback()[0], p, atol=1e-10, rtol=0.0), "P_FEEDBACK_MOVED")
        self.base = self.now

    def submit(self, r, permit, q):
        # Per-frame permit is checked at RPZ; M2 independently enforces its
        # constant synthetic session box. Never change its ID on a renewal.
        require(r["event"] == "TARGET" and r["shadow_only"] is True, r)
        require(
            r["permit_id"] == permit["permit_id"]
            and permit["valid"] is True
            and r["sequence"] == permit["sequence"]
            and self.now < r["valid_until_ns"] <= permit["until_ns"] - permit["brake_ns"],
            "FRAME_PERMIT",
        )
        require(tuple(r["joint_names"]) == NAMES[:7] and np.array_equal(r["q0"], q[:7]), "AXES")
        require(
            self.send(
                r["sequence"] + 1,
                r["source_ns"],
                r["valid_until_ns"],
                r["joint_names"],
                r["velocity_rad_s"],
                q,
            )
            == 0,
            ("SUBMIT", self.now, r["sequence"]),
        )
        require(self.received == r["sequence"] + 1, "SUBMIT_NOT_RECEIVED")
        self.count += 1

    def stop(self):
        self.request("stop")
        require(self.read() == 0, "STOP_REJECTED")
        for _ in range(700):
            self.tick()
            if self.held and self.settled:
                require(self.retained and self.stop_id == 37, "LEASE_LOST")
                return
        raise RuntimeError(("NO_STOP", self.mode, self.held, self.settled, self.reason))

    def trace(self, session, pair=None):
        self.request("trace")
        header = self.proc.stdout.readline().split()
        trace_id, stop_id, count = map(int, header[:3])
        actual = dict(zip(NAMES, map(float, header[3:])))
        require(stop_id == 37 and trace_id == 4 and count == self.writes, "STOP_IDENTITY")
        samples = []
        for _ in range(count):
            row = self.proc.stdout.readline().split()
            q = dict(zip(NAMES, map(float, row[2:17])))
            v = dict(zip(NAMES, map(float, row[17:])))
            samples.append(
                dict(
                    write_sequence=int(row[0]),
                    relative_ns=int(row[1]),
                    written=True,
                    q=[q[n] for n in session.p],
                    v=[v[n] for n in session.p],
                )
            )
        record = dict(
            session.identity,
            trace_id=str(trace_id),
            complete=True,
            final=True,
            joint_names=list(session.p),
            samples=samples,
        )
        ack = dict(
            session.identity,
            trace_id=str(trace_id),
            last_write_sequence=count,
            request_id=pair.stop_id if pair else session.stop_event["request_id"],
            command_held=bool(self.held),
            measured_stopped=bool(self.settled),
            measured_q=[actual[n] for n in session.p],
        )
        if pair is not None:
            for obj in (ack,record):
                obj.update(pair.key,arm_bindings=pair.bindings())
            ack["request_id"]=pair.stop_id
            result=pair.finish(ack,record,dict(zip(NAMES,self.command)),12000)
            require(result["event"]=="HOLD",result)
            return pair.fixed_p_candidate()
        session.finish(ack, record, dict(zip(NAMES, self.command)), 12000)
        return session.fixed_p_candidate()

    def handoff(self, path, order):
        self.request("handoff", len(path.points))
        for k in path.points:
            self.request(k.time_ns, *k.q[order], *k.v[order])
        code = self.read()
        require(code == 0 and self.mode == 2, ("HANDOFF_FAILED", code, self.mode))
        for _ in range(path.end_ns // MS + 700):
            self.tick()
            if self.mode == 0:
                break
        require(
            self.mode == 0 and self.settled and self.held and self.rolling_reason == 7,
            ("ROLLING_TERMINAL", self.mode, self.rolling_reason, self.reason),
        )

    def window(self, window, order, sequence):
        def ns(t):
            return t["sec"] * 10**9 + t["nanosec"]

        self.request(
            "window", sequence, ns(window["replace_from"]), int(window["final"]), len(window["points"])
        )
        for pt in window["points"]:
            self.request(
                ns(pt["time_from_start"]),
                *np.asarray(pt["positions"])[order],
                *np.asarray(pt["velocities"])[order],
            )
        code = self.read()
        require(code == 0, ("ROLLING_REJECTED", sequence, code, self.rolling_reason))


@contextmanager
def setup(exe, mode, **settings):
    plant = Plant(mode, **settings)
    proc = subprocess.Popen(
        [str(exe), str(PROFILE), mode], text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE
    )
    try:
        yield plant, Controller(proc, plant)
    except BaseException:
        proc.kill()
        proc.wait()
        raise
    finally:
        proc.stdin.close()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise
        proc.stdout.close()
    require(proc.returncode == 0, "M2_PROCESS_FAILED")


def rpz_status(c, plant, step, stamp, *, allow_fault=False):
    pose = plant.pose()
    quat = Rotation.from_matrix(pose[:3, :3]).as_quat()
    if not step:
        c.request("left start" if plant.side=="left" else "start", *quat, *pose[:3, 3])
        require(c.proc.stdout.readline().strip() == "1", "RPZ_START")
    wrench = plant.wrench()
    c.request("left force" if plant.side=="left" else "force", *quat, *pose[:3, 3], *wrench)
    phase, why, emit, v, x, y, z, mean = c.proc.stdout.readline().split()
    if not allow_fault:
        require(phase != "FAULT", ("RPZ_FAULT", why, step, wrench))
    seated = phase == "ALIGNED_CANDIDATE"
    return dict(
        source_stamp_ns=stamp,
        pose_stamp_ns=stamp,
        session="1",
        surface_mode=plant.fixture.solver.params["surface_mode"],
        pressure_axis_reference_x=plant.normal[0],
        pressure_axis_reference_y=plant.normal[1],
        pressure_axis_reference_z=plant.normal[2],
        phase="SEARCHING" if phase == "WAIT_CONTACT" else phase,
        reason=why,
        output_valid="true" if emit == "1" else "false",
        pose_synchronized="true",
        last_output_stamp_ns=stamp,
        expires_at_ns=stamp + 100 * MS,
        angular_velocity_roll=x,
        angular_velocity_pitch=y,
        angular_velocity_yaw=z,
        forward_velocity_mps=v,
        contact_reported="true" if phase in ("ALIGNING", "ALIGNED_CANDIDATE") else "false",
        seated_reported="true" if seated else "false",
        bias_owner="r6",
        search_limit_held="true" if why == "SEARCH_LIMIT_HOLD" else "false",
        seat_mean_force_n=mean,
    ), wrench


class CurveCheck:
    def __init__(self, plant):
        self.model = plant.model
        self.config = self.model.configuration(dict(zip(NAMES, plant.feedback()[0])))

    def validate(self, knots):
        curve = validate_window(knots, *self.model.bounds, np.inf, joint_names=self.model.names)
        self.model.collision.check_curve(curve, self.config)
        return curve


def return_to_p(c, plant, verified):
    # Fixture-only clearance, timing and error tolerances. No production approval.
    limits = ReturnLimits(0.001, 0.5, 1.0, 1.0, 3.0, 128, 0.64, 0.64, 0.05, 0.001, 1.0)
    model = plant.model
    anchor = np.array([verified["q"][n] for n in model.names])
    end = Knot(0, anchor, np.zeros(15), np.zeros(15))
    context = dict(
        extraction={"right": dict(frame=plant.chain.base, delta_m=(-0.006 * plant.normal).tolist())}
    )

    def guard():
        require(c.held and c.settled and c.retained, "Q_NOT_HELD")

    guard()
    path = LoadedPath(
        CurveCheck(plant), end, verified["p"], model, ["right"], context, limits, 20 * MS, guard
    )
    order = [model.names.index(n) for n in NAMES]
    require(np.array_equal(path.points[0].q[order], c.command), "Q_SEAM_CHANGED")
    require(np.array_equal(path.points[-1].q[order], [plant.p[n] for n in NAMES]), "P_END_CHANGED")
    plant.attach()
    c.handoff(path, order)
    q, v = plant.feedback()
    errors = endpoint_errors(model, dict(zip(NAMES, q)), plant.p, ["right"], limits, [0.01] * 7)["right"]
    require(np.max(abs(q[7:] - [plant.p[n] for n in NAMES[7:]])) <= limits.held_tolerance, "HELD_DRIFT")
    return dict(
        return_points=len(path.points),
        r_index=path.split,
        return_held=True,
        held_max_error=float(np.max(abs(q[7:] - [plant.p[n] for n in NAMES[7:]]))),
        p_error_mm=1000 * errors["position_error_m"],
        p_error_deg=errors["orientation_error_deg"],
    )


def simulate(exe, mode, tilt=0.0):
    with setup(exe, mode, tilt_deg=tilt) as (plant, c):
        r = plant.fixture
        session = r.session
        c.reserve()
        history = []
        contact = None
        for i in range(500):
            stamp = c.now
            q, _ = plant.feedback()
            status, wrench = rpz_status(c, plant, i, stamp)
            if status["contact_reported"] == "true" and contact is None:
                contact = i
            history.append(
                [i * 20, -wrench[2], wrench[3], wrench[4], float(status["forward_velocity_mps"])]
            )
            frame = dict(
                r.frame,
                positions=dict(zip(NAMES, q)),
                anchor=q[:7].tolist(),
                status=status,
                joint_stamp_ns=stamp,
                sample_counter=i + 1,
            )
            permit = dict(
                r.permit,
                permit_id=f"frame-{i + 1}",
                sequence=i + 1,
                from_ns=stamp,
                until_ns=stamp + 110 * MS,
            )
            c.tick(5)
            out = session.from_rpz(frame, permit, c.now)
            if out["event"] == "STOP":
                require(out["reason"] == "SEATED", ("UNEXPECTED_STOP", out["reason"], i, history[-2:]))
                break
            c.submit(out, permit, q)
            c.tick(15)
            require(c.adopted == out["sequence"] + 1 and c.reason == 0, "M2_ADOPTION_FAILED")
        else:
            raise RuntimeError(("NO_SEAT", history[-3:]))
        c.stop()
        normal = plant.pose()[:3, 2]
        angle = float(np.degrees(np.arccos(np.clip(normal @ plant.box_normal, -1.0, 1.0))))
        # Synthetic suction input is independent of force, no vacuum model.
        session.process_event("SUCTION_CONFIRMED")
        verified = c.trace(session)
        require(verified["event"] == "Q_VERIFIED" and not verified["handoff_ready"], "RETURN_GUARD")
        peak = float(max(k[1] for k in history))
        stats = dict(
            mode=mode,
            tilt_deg=tilt,
            contact_ms=contact * 20,
            seated_ms=i * 20,
            outcome="SEATED",
            bending_at_q_nm=float(np.linalg.norm(plant.wrench()[3:5])),
            settled_ms=(c.now - c.base) / MS,
            stop_confirmed=True,
            first_motion_ms=c.first_motion,
            peak_1khz_n=c.peak,
            backend="servo",
            peak_sampled_n=peak,
            seat_mean_n=float(status["seat_mean_force_n"]),
            targets=c.count,
            trace_points=c.writes,
            held=True,
            verified=verified["event"],
            normal_error_at_q_deg=angle,
            force_at_q_n=float(-plant.wrench()[2]),
        )
        stats.update(return_to_p(c, plant, verified))
        stats["inactive_command_drift"] = c.max_drift
        return stats, history


def main():
    p = ArgumentParser(description=__doc__)
    p.add_argument("bench", type=Path)
    p.add_argument("--mode", choices=["side", "top", "both"], default="both")
    p.add_argument("--tilt-deg", type=float, default=0.0)
    args = p.parse_args()
    for mode in ["side", "top"] if args.mode == "both" else [args.mode]:
        stats, _ = simulate(args.bench.resolve(), mode, args.tilt_deg)
        print(json.dumps(stats, allow_nan=False))


if __name__ == "__main__":
    main()
