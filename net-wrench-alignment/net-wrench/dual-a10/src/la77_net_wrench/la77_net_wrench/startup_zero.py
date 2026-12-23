"""One dual A10 session zero, before accepting any stream lease."""
import json
from pathlib import Path
import sys
import time

import numpy as np

from .source import WristSource

# The estimate and review windows are separate. Review samples never enter the
# bias estimate.
ESTIMATE_NS = 5_000_000_000
GAP_NS = 1_000_000_000
REVIEW_NS = 2_000_000_000
TOTAL_NS = ESTIMATE_NS + GAP_NS + REVIEW_NS


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def collect(source, cancelled=lambda: False):
    # Use only cycles committed after attaching. WristSource enforces health,
    # monotonic timestamps, contiguous RT cycles and independent wrist counts.
    deadline = time.monotonic() + 20
    values, stamps = [], []
    while time.monotonic() < deadline:
        require(not cancelled(), "Startup zero cancelled")
        batch, wrists = source.read()
        if batch.seqs:
            for side, rows in wrists.items():
                require(rows["valid"], side + " stale wrist during startup zero")
            stamps.extend(batch.times_ns)
            values.append(batch.values)
            if stamps[-1] - stamps[0] >= TOTAL_NS:
                return np.array(stamps, dtype=np.int64), np.vstack(values)
            require(len(stamps) < 15000, "Unexpected source rate")
        time.sleep(0.005)
    raise TimeoutError("Incomplete Runtime-LOG capture")


def summarize(model, source, stamps, data, side, predictor=None):
    # Same static and raw noise checks as tools/prepare_a10.py.
    binding = model.bundle["sides"][side]
    require(binding["model"]["kind"] == "physical", "Expected dual A10 physical profile")
    joints = data[:, source.joint_columns[side]]
    span = float(np.rad2deg(np.ptp(joints, axis=0)).max())
    require(span < 0.2, side + " moved during capture")
    counter = data[:, source.wrist_columns[side][0]]
    increments = np.diff(counter)
    require(np.isin(increments, [0, 1, 2, 3]).all(), side + " counter gap")
    idx = np.flatnonzero(increments != 0) + 1
    # Check the entire acquisition including the interval between estimation and review.
    # The initial frame only establishes the counter, not an independent observation.
    times = np.r_[stamps[0], stamps[idx], stamps[-1]]
    require((np.diff(stamps) > 0).all() and np.diff(times).max() <= source.age_s * 1e9,
            side + " stale wrist during startup zero")
    elapsed = stamps[idx] - stamps[0]
    fit = elapsed < ESTIMATE_NS
    hold = (elapsed >= ESTIMATE_NS + GAP_NS) & (elapsed < TOTAL_NS)
    require(
        4999 <= np.count_nonzero(stamps - stamps[0] < ESTIMATE_NS) <= 5003,
        "Unexpected RT sampling rate",
    )
    require(fit.sum() >= 2490 and hold.sum() >= 990, side + " too few independent samples")
    raw = data[idx][:, source.raw_columns[side]] / np.array(binding["raw_units_per_N_Nm"])
    std = raw[fit].std(axis=0, ddof=1)
    require(std[:3].max() <= 2 and std[3:].max() <= 0.2, side + " unstable zero window")
    positions = {k: data[idx, col] for k, col in source.position_columns[side].items()}
    gravity = model.gravity[side].gravity(positions)
    physical = binding["model"]["physical"]
    unloaded = raw - np.c_[physical["mass"] * gravity, np.cross(physical["first_moment"], gravity)]
    bias = unloaded[fit].mean(axis=0)
    # No values from the holdout enter the session bias. No old bias is applied.
    residual = unloaded[hold] - bias
    # Validate the actual D force predictor, using unique wrist samples only.
    # The torque reference remains fixed for the lifetime of this writer.
    if predictor is not None:
        force_delta = raw[:, :3] - predictor.predicted_force(model, positions, joints[idx])
        force_bias = force_delta[fit].mean(axis=0)
        residual[:, :3] = force_delta[hold] - force_bias
    force = np.linalg.norm(residual[:, :3], axis=1)
    torque = np.linalg.norm(residual[:, 3:], axis=1)
    require(np.isfinite(residual).all(), side + " invalid residual")
    return {
        "force_reference": force_bias.tolist() if predictor is not None else None,
        "zero_samples": int(fit.sum()),
        "review_samples": int(hold.sum()),
        "max_joint_span_deg": span,
        "candidate_bias_N_Nm": bias.tolist(),
        "zero_std_N_Nm": std.tolist(),
        "review_mean_N_Nm": residual.mean(axis=0).tolist(),
        "review_force_rms_N": float(np.sqrt(np.mean(force**2))),
        "review_force_p99_N": float(np.percentile(force, 99)),
        "review_force_peak_N": float(force.max()),
        "review_torque_peak_Nm": float(torque.max()),
    }


def review_limits(model, folder, side):
    # Read the limits paired with this fitted tool. Never use the contact threshold.
    binding = model.bundle["sides"][side]
    calibration = json.loads((folder / (side + "-calibration.json")).read_text())
    require(binding["model"]["kind"] == "physical" and
            calibration["tool_version"] == binding["tool_version"] == "A10" and
            calibration["sensor_serial"] == binding["sensor_serial"] and
            calibration["sensor_frame"] == binding["sensor_frame"] and
            calibration["runtime_urdf_sha256"] == model.runtime_model_sha256,
            side + " calibration mismatch")
    limits = calibration["limits"]
    for key in ("force_N", "torque_Nm"):
        v = limits[key]
        require(type(v) in (float, int) and np.isfinite(v) and v > 0,
                side + " invalid calibration limit " + key)
    return limits


def initialize(model, bundle, parameters, cancelled=lambda: False, force_predictors=None):
    """The site starts unloaded. Only the validated in-memory model is updated."""
    sides = ("left", "right")
    require(model.backend == "numpy" and set(model.models) == set(sides),
            "Startup zero requires dual A10 before native coefficient packing")
    limits = {s: review_limits(model, Path(bundle).parent, s) for s in sides}
    # Ignore the template's boot-specific shm_segment and find exactly one active writer.
    args = dict(parameters, segment="")
    source = WristSource(model, **args)
    try:
        reader = source.reader
        print("A10 startup zero: keep both wrists unloaded and stationary for 8 s "
              "(5 s estimate, 1 s gap, 2 s independent review)", file=sys.stderr, flush=True)
        stamps, data = collect(source, cancelled)
        if "updown/position" in source.index:
            lift = data[:, source.index["updown/position"]]
            require(np.ptp(lift) <= 0.001, "Lift moved during startup zero")
        results = {s: summarize(model, source, stamps, data, s,
                                force_predictors[s] if force_predictors is not None else None)
                   for s in sides}
        for side, result in results.items():
            f, m = result["review_force_peak_N"], result["review_torque_peak_Nm"]
            print(f"{side} independent peaks {f:.3f} N, {m:.4f} Nm", file=sys.stderr)
            require(f <= limits[side]["force_N"] and m <= limits[side]["torque_Nm"],
                    side + " startup zero independent review failed")
        require(not cancelled() and reader.writer_alive() and reader.writer_state == "active"
                and reader.path.stat().st_ino == reader.inode, "Startup zero writer changed or stopped")
        identity = dict(segment=str(reader.path), writer_pid=reader.writer_pid, inode=reader.inode,
                        created_ns=reader.created_monotonic_ns)
    finally:
        source.close()
    # Commit both wrists together. The old profile bias never enters the estimate.
    for side in sides:
        b = results[side]["candidate_bias_N_Nm"]
        model.models[side]["bias"] = np.asarray(b)
        model.bundle["sides"][side]["model"]["physical"]["bias"] = b
    if force_predictors:
        model.bundle["startup_force_bias"] = {s: results[s]["force_reference"] for s in sides}
        for side in sides:
            print("D-A10-physical-v1 " + json.dumps(dict(side=side, writer=identity["writer_pid"],
                  serial=model.bundle["sides"][side]["sensor_serial"], first_ns=int(stamps[0]),
                  checked_ns=int(stamps[-1]), **results[side]),allow_nan=False), file=sys.stderr, flush=True)
    end = np.searchsorted(stamps, stamps[0] + ESTIMATE_NS)
    model.bundle["session_zero"] = dict(window_last_ns=int(stamps[end-1]), source=reader.path.name)
    return identity
