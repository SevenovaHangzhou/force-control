"""Compare approach timing with a fixed synthetic plate, body and virtual clock."""

from argparse import ArgumentParser
import json
from pathlib import Path

import numpy as np

from integ_operator_web.cartesian.real_source import RealRollingSource
from integ_operator_web.cartesian.current_stream import CurrentStream
from m2_loop import MS, setup, require, simulate, rpz_status
from m2_plant import NAMES


def rolling(exe, mode, lead):
    """M2 Rolling + real Mink constant-twist rollout. Not the field pose tracker."""
    with setup(exe, mode) as (plant, c):
        source = RealRollingSource(plant.model, plant.p, "right", response_s=0.02, held_positions=plant.p)
        order = [plant.model.names.index(n) for n in NAMES]
        params = dict(replace_lead_ms=4, max_horizon_ms=2500, buffer_capacity=128)
        stream = CurrentStream(
            source,
            params,
            c.now + (lead + 20 + 5) * MS,
            spacing_ns=20 * MS,
            lead_ns=lead * MS,
            horizon_ns=160 * MS,
        )
        history = []
        contact = None
        seated = None
        offset = []
        seq = 0
        outcome = "TIMEOUT"
        # Evaluate RPZ every 20 ms, planner every 30 ms. Both see a 5 ms old observation.
        for t in range(0, 10000, 10):
            if t % 20 == 0:
                status, wrench = rpz_status(c, plant, t // 20, c.now, allow_fault=True)
                if status["contact_reported"] == "true" and contact is None:
                    contact = t
                history.append([t, -wrench[2], wrench[3], wrench[4], float(status["forward_velocity_mps"])])
                if status["phase"] == "FAULT" or status["reason"] == "SEARCH_LIMIT_HOLD":
                    outcome = status["reason"]
                    break
                if status["seated_reported"] == "true" and seated is None:
                    seated = t
                # The planar fixture is aligned; the vector is in the arm base.
                pose = plant.pose()
                omega = pose[:3, :3] @ np.array(
                    [float(status["angular_velocity_roll"]), float(status["angular_velocity_pitch"]), 0.0]
                )
                center = pose[:3, :3] @ plant.cup[:3, :3].T @ plant.cup[:3, 3]
                velocity = np.r_[
                    plant.normal * float(status["forward_velocity_mps"]) - np.cross(omega, center), omega
                ]
            c.tick(5)
            if t % 30 == 0 and not stream.final_sent:
                if stream.pending is not None:
                    require(c.received == stream.pending, "M2_ROLLING_RECEIPT")
                    stream.acknowledge(
                        dict(
                            controller=dict(epoch=4, last_sequence=c.received, last_result=0),
                            phase=1,
                            state_age_s=0.0,
                        )
                    )
                window = stream.propose(c.now, velocity, finishing=seated is not None)
                require(window is not None, "MISSING_ROLLING_WINDOW")
                seq += 1
                c.window(window, order, seq)
                stream.sent(dict(send_result=0, rolling=dict(last_sent_sequence=seq)))
                at = window["replace_from"]
                offset.append((at["sec"] * 10**9 + at["nanosec"] - c.now) / MS)
            c.tick(5)
            if c.mode == 0 and seq:
                outcome = "SEATED" if seated is not None else "UNEXPECTED_END"
                break
        if outcome != "SEATED" and c.mode == 2:
            c.request("stop")
            require(c.read() == 0, "ROLLING_FAULT_STOP_REJECTED")
            for _ in range(700):
                c.tick()
                if c.mode == 0:
                    break
        require(
            c.mode == 0 and c.settled and c.held and (outcome != "SEATED" or c.rolling_reason == 7),
            ("NO_ROLLING_STOP", c.mode, c.rolling_reason, history[-2:]),
        )
        return dict(
            backend=f"rolling-{lead}",
            mode=mode,
            contact_ms=contact,
            seated_ms=seated,
            outcome=outcome,
            stop_confirmed=True,
            first_motion_ms=c.first_motion,
            peak_1khz_n=c.peak,
            windows=seq,
            min_lead_ms=min(offset),
            max_lead_ms=max(offset),
            inactive_command_drift=c.max_drift,
        ), history


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("bench", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    records = []
    for mode in ("side", "top"):
        for lead in (160, 50, None):
            if lead is None:
                stats, history = simulate(args.bench.resolve(), mode)
            else:
                stats, history = rolling(args.bench.resolve(), mode, lead)
            print(json.dumps(stats, allow_nan=False), flush=True)
            records.append(dict(summary=stats, history=history))
        stats, history = simulate(args.bench.resolve(), mode, 3.0)
        print(json.dumps(stats, allow_nan=False), flush=True)
        records.append(dict(summary=stats, history=history))
    if args.output:
        args.output.write_text(
            json.dumps(
                dict(columns=["time_ms", "compression_n", "mx_nm", "my_nm", "request_mps"], cases=records),
                allow_nan=False,
            )
        )


if __name__ == "__main__":
    main()
