#!/usr/bin/env python3
"""Generate deterministic 1 kHz raw data and matching 50 Hz blocks for isolation tests."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import random

from block_reference import BLOCK_SIZE, Cycle, JOINTS, make_block


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=4.0)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    count = int(round(args.seconds * 1000.0))
    if count <= 0 or count % BLOCK_SIZE:
        raise SystemExit("sample count must be a positive multiple of 20")
    rng = random.Random(1708)
    start = 10_000_000_000
    raw_path = args.output / "synthetic_raw.csv"
    block_path = args.output / "synthetic_blocks.jsonl"
    sync_path = args.output / "synthetic_sync.csv"
    fields = ["stamp_ns"]
    fields += [f"left_j{j}_position_count" for j in range(3, 7)]
    fields += [f"left_j{j}_torque_raw" for j in range(3, 7)]
    fields += [f"left_la77_{axis}_raw" for axis in ("fx", "fy", "fz", "tx", "ty", "tz")]
    cycles: list[Cycle] = []
    with raw_path.open("w", newline="", encoding="utf-8") as handle, \
         block_path.open("w", encoding="utf-8") as blocks, \
         sync_path.open("w", newline="", encoding="utf-8") as sync_handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        sync = csv.DictWriter(sync_handle, fieldnames=("torque_stamp_ns", "wrench_stamp_ns"))
        sync.writeheader()
        sequence = 0
        for index in range(count):
            t = index / 1000.0
            stamp = start + index * 1_000_000
            torques = [math.nan] * 14
            row = {"stamp_ns": stamp}
            for offset, joint in enumerate(range(3, 7)):
                position_count = 100000 * joint + index // (10 + offset)
                torque = 1000.0 * joint + 2.0 * math.sin(2.0 * math.pi * (5.0 + offset * 0.1) * t) + rng.gauss(0.0, 0.4)
                row[f"left_j{joint}_position_count"] = position_count
                row[f"left_j{joint}_torque_raw"] = torque
                torques[7 + joint - 1] = torque
            wrench_values = []
            for offset, axis in enumerate(("fx", "fy", "fz", "tx", "ty", "tz")):
                value = 10.0 * (offset + 1) + math.sin(2.0 * math.pi * 5.25 * t) + rng.gauss(0.0, 0.1)
                row[f"left_la77_{axis}_raw"] = value
                wrench_values.append(value)
            writer.writerow(row)
            cycles.append(Cycle(
                stamp_ns=stamp,
                position_rad=tuple(index * 1e-6 + joint * 0.01 for joint in range(14)),
                torque_raw=tuple(torques),
                wrench=(tuple([math.nan] * 6), tuple(wrench_values)),
                temperature_c=tuple(30.0 + joint * 0.1 for joint in range(14)),
            ))
            if len(cycles) == BLOCK_SIZE:
                sequence += 1
                block = make_block(cycles, sequence)
                blocks.write(json.dumps(block, allow_nan=True) + "\n")
                sync.writerow({"torque_stamp_ns": block["stamp"], "wrench_stamp_ns": block["stamp"]})
                cycles.clear()
    print(json.dumps({"raw": str(raw_path), "blocks": str(block_path), "sync": str(sync_path),
                      "samples": count, "blocks_count": count // 20}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
