#!/usr/bin/env python3
"""Compare three fresh startup-bias records and the legacy five-sample record."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

AXES = ("Fx", "Fy", "Fz", "Tx", "Ty", "Tz")


def load(path: Path) -> dict:
    record = json.loads(path.read_text(encoding="utf-8"))
    required = ("bias", "std", "samples", "last_stamp_ns", "generation")
    if record.get("kind") != "startup_bias" or not record.get("accepted") or any(key not in record for key in required):
        raise ValueError(f"{path}: not an accepted traceable startup-bias record")
    if len(record["bias"]) != 6 or len(record["std"]) != 6:
        raise ValueError(f"{path}: expected six bias/std axes")
    return record


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("fresh", nargs=3, type=Path)
    parser.add_argument("--legacy", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    fresh = [load(path) for path in args.fresh]
    legacy = load(args.legacy)
    args.output.mkdir(parents=True, exist_ok=True)
    pairwise = []
    for axis, name in enumerate(AXES):
        values = [float(record["bias"][axis]) for record in fresh]
        pairwise.append({
            "axis": name,
            "run1": values[0], "run2": values[1], "run3": values[2],
            "max_pairwise_difference": max(values) - min(values),
            "suggested_limit": 0.3 if axis < 3 else 0.02,
            "suggested_limit_pass": max(values) - min(values) <= (0.3 if axis < 3 else 0.02),
            "run1_minus_legacy": values[0] - float(legacy["bias"][axis]),
            "run2_minus_legacy": values[1] - float(legacy["bias"][axis]),
            "run3_minus_legacy": values[2] - float(legacy["bias"][axis]),
        })
    report = {
        "fresh_records": [path.name for path in args.fresh],
        "legacy_record": args.legacy.name,
        "fresh_metadata": [{key: record[key] for key in ("samples", "last_stamp_ns", "generation", "std")}
                           for record in fresh],
        "axes": pairwise,
        "suggested_initial_limits_pass": all(row["suggested_limit_pass"] for row in pairwise),
        "decision_owner": "蒋梓欣",
    }
    (args.output / "bias_restart_comparison.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    with (args.output / "bias_restart_comparison.csv").open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=pairwise[0].keys())
        writer.writeheader(); writer.writerows(pairwise)
    print(json.dumps({"suggested_initial_limits_pass": report["suggested_initial_limits_pass"],
                      "output": str(args.output)}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
