#!/usr/bin/env python3
"""Compare emitted blocks to an independent recomputation from the 1 kHz CSV."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path


TORQUE = [f"left_j{joint}_torque_raw" for joint in range(3, 7)]
WRENCH = [f"left_la77_{axis}_raw" for axis in ("fx", "fy", "fz", "tx", "ty", "tz")]


def close(a: float, b: float, tolerance: float = 1e-10) -> bool:
    return (math.isnan(a) and math.isnan(b)) or math.isclose(a, b, rel_tol=tolerance, abs_tol=tolerance)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("raw", type=Path)
    parser.add_argument("blocks", type=Path)
    args = parser.parse_args()
    with args.raw.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    blocks = [json.loads(line) for line in args.blocks.read_text(encoding="utf-8").splitlines() if line.strip()]
    errors: list[str] = []
    previous_stamp = -1
    for index, block in enumerate(blocks):
        chunk = rows[index * 20:(index + 1) * 20]
        if len(chunk) != 20:
            errors.append(f"block {index}: raw chunk length {len(chunk)}")
            continue
        expected_stamp = int(chunk[-1]["stamp_ns"])
        if block["stamp"] != expected_stamp or block["stamp"] <= previous_stamp:
            errors.append(f"block {index}: timestamp mismatch/non-monotonic")
        previous_stamp = block["stamp"]
        if block["samples_per_block"] != 20 or block["dropped_blocks"] != 0:
            errors.append(f"block {index}: size/drop counter invalid")
        for offset, column in enumerate(TORQUE):
            expected = sum(float(row[column]) for row in chunk) / 20.0
            actual = float(block["torque_raw_mean"][9 + offset])
            if not close(expected, actual) or block["valid_samples"][9 + offset] != 20:
                errors.append(f"block {index}: {column} mismatch")
        for axis, column in enumerate(WRENCH):
            expected = sum(float(row[column]) for row in chunk) / 20.0
            actual = float(block["wrench_mean"][6 + axis])
            if not close(expected, actual):
                errors.append(f"block {index}: {column} mismatch")
        if block["wrench_valid_samples"] != [0, 20]:
            errors.append(f"block {index}: wrench valid sample counts invalid")
    report = {"passed": not errors, "raw_samples": len(rows), "blocks": len(blocks), "errors": errors}
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if not errors else 1


if __name__ == "__main__":
    raise SystemExit(main())
