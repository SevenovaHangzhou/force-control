#!/usr/bin/env python3
"""Fail-closed integrity checks for a 120 s, 1 kHz S0 raw capture."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path


CHANNELS = [
    *(f"left_j{joint}_position_count" for joint in range(3, 7)),
    *(f"left_j{joint}_torque_raw" for joint in range(3, 7)),
    *(f"left_la77_{axis}_raw" for axis in ("fx", "fy", "fz", "tx", "ty", "tz")),
]
REQUIRED = ["stamp_ns", *CHANNELS]


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def verify(path: Path) -> dict:
    rows = 0
    first_stamp = None
    last_stamp = None
    previous_stamp = None
    non_finite = {name: 0 for name in CHANNELS}
    non_monotonic = 0
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        missing = sorted(set(REQUIRED) - set(reader.fieldnames or ()))
        if missing:
            raise ValueError(f"{path}: missing columns {missing}")
        for row in reader:
            rows += 1
            stamp = int(row["stamp_ns"])
            if first_stamp is None:
                first_stamp = stamp
            if previous_stamp is not None and stamp <= previous_stamp:
                non_monotonic += 1
            previous_stamp = stamp
            last_stamp = stamp
            for name in CHANNELS:
                try:
                    value = float(row[name])
                except (TypeError, ValueError):
                    value = math.nan
                if not math.isfinite(value):
                    non_finite[name] += 1
    duration = ((last_stamp - first_stamp) * 1e-9) if rows > 1 else 0.0
    interval = duration / (rows - 1) if rows > 1 else math.nan
    checks = {
        "rows_exactly_120000": rows == 120000,
        "timestamps_strictly_monotonic": non_monotonic == 0,
        "duration_119_to_121_s": 119.0 <= duration <= 121.0,
        "mean_period_0p9_to_1p1_ms": 0.0009 <= interval <= 0.0011,
        "all_required_values_finite": all(count == 0 for count in non_finite.values()),
    }
    return {
        "file": path.name,
        "sha256": sha256(path),
        "rows": rows,
        "first_stamp_ns": first_stamp,
        "last_stamp_ns": last_stamp,
        "duration_s": duration,
        "mean_period_ms": interval * 1000.0,
        "non_monotonic_timestamps": non_monotonic,
        "non_finite_by_channel": non_finite,
        "checks": checks,
        "passed": all(checks.values()),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("capture", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = verify(args.capture)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({"passed": report["passed"], "output": str(args.output)}, ensure_ascii=False))
    return 0 if report["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
