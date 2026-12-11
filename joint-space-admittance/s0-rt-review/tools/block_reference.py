"""Executable reference for the RT block contract; never connects to ROS or hardware."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

JOINTS = tuple([f"right_joint{i}" for i in range(1, 8)] + [f"left_joint{i}" for i in range(1, 8)])
BLOCK_SIZE = 20


@dataclass(frozen=True)
class Cycle:
    stamp_ns: int
    position_rad: tuple[float, ...]
    torque_raw: tuple[float, ...]
    wrench: tuple[tuple[float, ...], tuple[float, ...]]
    temperature_c: tuple[float, ...]


def _finite_mean(values: Iterable[float]) -> tuple[float, int]:
    valid = [value for value in values if math.isfinite(value)]
    return (sum(valid) / len(valid), len(valid)) if valid else (math.nan, 0)


def make_block(cycles: list[Cycle], sequence: int = 1, dropped: int = 0) -> dict:
    if len(cycles) != BLOCK_SIZE:
        raise ValueError(f"expected {BLOCK_SIZE} cycles, got {len(cycles)}")
    if any(len(row.position_rad) != 14 or len(row.torque_raw) != 14 for row in cycles):
        raise ValueError("each cycle must contain 14 joints")
    if any(cycles[index].stamp_ns <= cycles[index - 1].stamp_ns for index in range(1, len(cycles))):
        raise ValueError("cycle timestamps must be strictly monotonic")

    torque, counts = zip(*(_finite_mean(row.torque_raw[j] for row in cycles) for j in range(14)))
    wrench_mean: list[float] = []
    wrench_counts: list[int] = []
    for side in range(2):
        complete = [row.wrench[side] for row in cycles if all(math.isfinite(v) for v in row.wrench[side])]
        wrench_counts.append(len(complete))
        for axis in range(6):
            wrench_mean.append(sum(row[axis] for row in complete) / len(complete) if complete else math.nan)
    return {
        "stamp": cycles[-1].stamp_ns,
        "producer_instance_id": "isolated-fixture",
        "joint_names": list(JOINTS),
        "position_rad": list(cycles[-1].position_rad),
        "torque_raw_mean": list(torque),
        "valid_samples": list(counts),
        "samples_per_block": BLOCK_SIZE,
        "wrench_mean": wrench_mean,
        "wrench_valid_samples": wrench_counts,
        "temperature_c": list(cycles[-1].temperature_c),
        "block_sequence": sequence,
        "dropped_blocks": dropped,
    }
