#!/usr/bin/env python3
"""Offline S0 analysis for one or two 1 kHz static captures. No ROS or motion APIs."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import signal


TORQUE_COLUMNS = [f"left_j{joint}_torque_raw" for joint in range(3, 7)]
POSITION_COLUMNS = [f"left_j{joint}_position_count" for joint in range(3, 7)]
WRENCH_COLUMNS = [f"left_la77_{axis}_raw" for axis in ("fx", "fy", "fz", "tx", "ty", "tz")]
CHANNELS = TORQUE_COLUMNS + POSITION_COLUMNS + WRENCH_COLUMNS


def load_csv(path: Path) -> dict[str, np.ndarray]:
    data = np.genfromtxt(path, delimiter=",", names=True, dtype=float, encoding="utf-8")
    if data.shape == ():
        data = np.array([data], dtype=data.dtype)
    names = set(data.dtype.names or ())
    required = {"stamp_ns", *CHANNELS}
    missing = sorted(required - names)
    if missing:
        raise ValueError(f"{path}: missing columns {missing}")
    return {name: np.asarray(data[name], dtype=float) for name in required}


def finite(values: np.ndarray) -> np.ndarray:
    return values[np.isfinite(values)]


def autocorrelation(values: np.ndarray, lag: int) -> float:
    values = finite(values)
    if len(values) <= lag or np.std(values) == 0:
        return math.nan
    return float(np.corrcoef(values[:-lag], values[lag:])[0, 1])


def same_value_runs(values: np.ndarray) -> list[int]:
    values = finite(values)
    if len(values) == 0:
        return []
    changes = np.flatnonzero(values[1:] != values[:-1]) + 1
    return np.diff(np.r_[0, changes, len(values)]).astype(int).tolist()


def resolution(values: np.ndarray) -> float:
    unique = np.unique(finite(values))
    if len(unique) < 2:
        return math.nan
    differences = np.diff(unique)
    positive = differences[differences > 0]
    return float(np.min(positive)) if len(positive) else math.nan


def drift_per_120s(stamp_ns: np.ndarray, values: np.ndarray) -> float:
    mask = np.isfinite(stamp_ns) & np.isfinite(values)
    if np.count_nonzero(mask) < 2:
        return math.nan
    time = (stamp_ns[mask] - stamp_ns[mask][0]) * 1e-9
    slope = np.polyfit(time, values[mask], 1)[0]
    return float(slope * 120.0)


def block_ratio(values: np.ndarray, block: int = 20) -> tuple[float, float]:
    values = finite(values)
    single = float(np.std(values, ddof=1)) if len(values) > 1 else math.nan
    count = len(values) // block
    if count < 2 or not math.isfinite(single) or single == 0:
        return math.nan, single
    means = values[:count * block].reshape(count, block).mean(axis=1)
    return float(np.std(means, ddof=1) / single), single


def spectrum(values: np.ndarray, fs: float) -> tuple[float, float]:
    values = finite(values)
    if len(values) < 16 or fs <= 0:
        return math.nan, math.nan
    frequency, density = signal.welch(values - np.mean(values), fs=fs, nperseg=min(8192, len(values)))
    mask = (frequency > 0) & (frequency <= 100)
    if not np.any(mask):
        return math.nan, math.nan
    chosen = np.flatnonzero(mask)[np.argmax(density[mask])]
    return float(frequency[chosen]), float(density[chosen])


def channel_metrics(stamp_ns: np.ndarray, values: np.ndarray, fs: float) -> dict:
    valid = finite(values)
    ratio, single_std = block_ratio(values)
    runs = same_value_runs(values)
    peak_hz, peak_psd = spectrum(values, fs)
    transitions = sum(1 for a, b in zip(valid[:-1], valid[1:]) if a != b)
    duration = (stamp_ns[-1] - stamp_ns[0]) * 1e-9 if len(stamp_ns) > 1 else math.nan
    return {
        "samples": int(len(valid)),
        "mean": float(np.mean(valid)) if len(valid) else math.nan,
        "std": single_std,
        "peak_to_peak": float(np.ptp(valid)) if len(valid) else math.nan,
        "resolution_min_step": resolution(values),
        "same_value_run_mean": float(np.mean(runs)) if runs else math.nan,
        "same_value_run_p50": float(np.percentile(runs, 50)) if runs else math.nan,
        "same_value_run_p95": float(np.percentile(runs, 95)) if runs else math.nan,
        "same_value_run_max": int(max(runs)) if runs else 0,
        "observed_value_change_rate_hz": float(transitions / duration) if duration and duration > 0 else math.nan,
        "autocorrelation_1ms": autocorrelation(values, max(1, round(fs * 0.001))),
        "autocorrelation_5ms": autocorrelation(values, max(1, round(fs * 0.005))),
        "autocorrelation_20ms": autocorrelation(values, max(1, round(fs * 0.020))),
        "dominant_frequency_0_100_hz": peak_hz,
        "dominant_psd": peak_psd,
        "linear_drift_per_120s": drift_per_120s(stamp_ns, values),
        "block20_std_ratio": ratio,
        "block20_pass_le_0_35": bool(math.isfinite(ratio) and ratio <= 0.35),
    }


def read_nominal_scales(path: Path | None) -> dict[str, float]:
    if path is None:
        return {}
    data = json.loads(path.read_text(encoding="utf-8"))
    return {str(key): float(value) for key, value in data.items()}


def analyze_sync(path: Path | None) -> dict:
    if path is None:
        return {"status": "NOT_PROVIDED", "pass_le_2ms": None}
    data = np.genfromtxt(path, delimiter=",", names=True, dtype=float, encoding="utf-8")
    names = set(data.dtype.names or ())
    if not {"torque_stamp_ns", "wrench_stamp_ns"}.issubset(names):
        raise ValueError(f"{path}: expected torque_stamp_ns,wrench_stamp_ns")
    torque = np.atleast_1d(data["torque_stamp_ns"])
    wrench = np.atleast_1d(data["wrench_stamp_ns"])
    difference_ms = (wrench - torque) * 1e-6
    finite_diff = finite(difference_ms)
    maximum = float(np.max(np.abs(finite_diff))) if len(finite_diff) else math.nan
    return {
        "status": "MEASURED",
        "samples": int(len(finite_diff)),
        "mean_difference_ms_wrench_minus_torque": float(np.mean(finite_diff)) if len(finite_diff) else math.nan,
        "max_absolute_difference_ms": maximum,
        "p99_absolute_difference_ms": float(np.percentile(np.abs(finite_diff), 99)) if len(finite_diff) else math.nan,
        "pass_le_2ms": bool(math.isfinite(maximum) and maximum <= 2.0),
    }


def analyze_one(path: Path, nominal_scales: dict[str, float]) -> dict:
    data = load_csv(path)
    stamps = data["stamp_ns"]
    differences = np.diff(stamps)
    if len(differences) == 0 or np.any(differences <= 0):
        raise ValueError(f"{path}: timestamps must be strictly increasing")
    fs = 1e9 / float(np.median(differences))
    channels = {name: channel_metrics(stamps, data[name], fs) for name in CHANNELS}
    for name in TORQUE_COLUMNS:
        scale = nominal_scales.get(name)
        channels[name]["nominal_nm_per_raw"] = scale
        channels[name]["nominal_mean_nm_unvalidated"] = (
            channels[name]["mean"] * scale if scale is not None else None)
        channels[name]["nominal_std_nm_unvalidated"] = (
            channels[name]["std"] * abs(scale) if scale is not None else None)
    return {
        "source": str(path),
        "sampling_rate_hz": fs,
        "duration_s": float((stamps[-1] - stamps[0]) * 1e-9),
        "timestamp_monotonic": True,
        "channels": channels,
    }


def write_table(runs: list[dict], output: Path) -> None:
    fields = ["run", "channel", "samples", "mean", "std", "peak_to_peak", "resolution_min_step",
              "same_value_run_mean", "same_value_run_p50", "same_value_run_p95", "same_value_run_max",
              "observed_value_change_rate_hz", "autocorrelation_1ms", "autocorrelation_5ms",
              "autocorrelation_20ms", "dominant_frequency_0_100_hz", "linear_drift_per_120s",
              "block20_std_ratio", "block20_pass_le_0_35", "nominal_nm_per_raw",
              "nominal_mean_nm_unvalidated", "nominal_std_nm_unvalidated"]
    with output.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for index, run in enumerate(runs, start=1):
            for channel, metrics in run["channels"].items():
                writer.writerow({"run": index, "channel": channel, **{key: metrics.get(key) for key in fields[2:]}})


def plot_runs(paths: list[Path], runs: list[dict], output: Path) -> None:
    figure, axes = plt.subplots(4, 2, figsize=(14, 12), constrained_layout=True)
    for run_index, path in enumerate(paths):
        data = load_csv(path)
        t = (data["stamp_ns"] - data["stamp_ns"][0]) * 1e-9
        for joint_index, column in enumerate(TORQUE_COLUMNS):
            axes[joint_index, 0].plot(t, data[column], linewidth=0.5, alpha=0.8, label=f"run {run_index + 1}")
            values = finite(data[column])
            frequency, density = signal.welch(values - np.mean(values), fs=runs[run_index]["sampling_rate_hz"],
                                                nperseg=min(8192, len(values)))
            mask = frequency <= 100
            axes[joint_index, 1].semilogy(frequency[mask], density[mask], alpha=0.8,
                                          label=f"run {run_index + 1}")
            axes[joint_index, 0].set_ylabel(column)
            axes[joint_index, 1].set_ylabel("PSD")
    for axis in axes[:, 0]: axis.set_xlabel("time (s)"); axis.legend()
    for axis in axes[:, 1]: axis.set_xlabel("frequency (Hz)"); axis.legend()
    figure.suptitle("Left J3-J6 raw torque: static traces and 0-100 Hz PSD")
    figure.savefig(output, dpi=150)
    plt.close(figure)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("captures", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--nominal-scales", type=Path,
                        help="optional JSON mapping torque column to nominal N*m/raw; never treated as calibrated")
    parser.add_argument("--sync-csv", type=Path,
                        help="optional torque_stamp_ns,wrench_stamp_ns pairs from the simultaneous bag")
    args = parser.parse_args()
    if len(args.captures) not in (1, 2):
        raise SystemExit("provide one or two capture CSV files")
    args.output.mkdir(parents=True, exist_ok=True)
    scales = read_nominal_scales(args.nominal_scales)
    runs = [analyze_one(path, scales) for path in args.captures]
    comparison = {}
    if len(runs) == 2:
        comparison = {name: {
            "mean_difference_run2_minus_run1": runs[1]["channels"][name]["mean"] - runs[0]["channels"][name]["mean"]
        } for name in CHANNELS}
    pass_channels = {name: all(run["channels"][name]["block20_pass_le_0_35"] for run in runs)
                     for name in TORQUE_COLUMNS}
    report = {
        "runs": runs,
        "between_run_comparison": comparison,
        "torque_wrench_timestamp_sync": analyze_sync(args.sync_csv),
        "s0_block_average_pass_by_torque_channel": pass_channels,
        "overall_s0_pass": all(pass_channels.values()),
        "nominal_conversion_status": "UNVALIDATED" if scales else "NOT_PROVIDED",
        "notes": [
            "Torque values remain raw. Nominal N*m columns, when present, are explicitly uncalibrated.",
            "Minimum adjacent unique-value spacing is sensitive to floating noise; retain the raw data for review.",
            "Actual update rate is reported as observed value-change rate plus same-value run statistics."
        ],
    }
    (args.output / "analysis.json").write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=True), encoding="utf-8")
    write_table(runs, args.output / "channel_metrics.csv")
    plot_runs(args.captures, runs, args.output / "torque_trace_and_psd.png")
    print(json.dumps({"overall_s0_pass": report["overall_s0_pass"], "output": str(args.output)}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
