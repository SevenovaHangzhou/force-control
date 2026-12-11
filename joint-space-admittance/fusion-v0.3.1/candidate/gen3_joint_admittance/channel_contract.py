"""Traceable, fail-closed conversion of Gen3 joint torque channels."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Mapping


class ChannelUnavailable(ValueError):
    """The channel cannot yet produce an independently validated torque."""


def _finite(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


@dataclass(frozen=True)
class TorqueChannel:
    joint: str
    source_object: str
    source_kind: str
    raw_unit: str
    scale_to_nm: float | None
    rated_torque_nm: float | None
    zero_raw: float | None
    physical_sign: int | None
    calibration_accepted: bool
    independent_validation_passed: bool
    source_version: str

    @classmethod
    def from_mapping(cls, joint: str, value: Mapping) -> "TorqueChannel":
        channel = cls(
            joint=joint,
            source_object=str(value["source_object"]),
            source_kind=str(value["source_kind"]),
            raw_unit=str(value["raw_unit"]),
            scale_to_nm=value.get("scale_to_nm"),
            rated_torque_nm=value.get("rated_torque_nm"),
            zero_raw=value.get("zero_raw"),
            physical_sign=value.get("physical_sign"),
            calibration_accepted=value.get("calibration_accepted") is True,
            independent_validation_passed=value.get("independent_validation_passed") is True,
            source_version=str(value["source_version"]),
        )
        channel._validate_definition()
        return channel

    def _validate_definition(self) -> None:
        if not self.joint or not self.source_object or not self.source_version:
            raise ValueError("joint, source_object and source_version must be nonempty")
        if self.source_kind not in {"sensor_mnm", "drive_torque_permille"}:
            raise ValueError(f"unsupported source_kind for {self.joint}")
        if self.scale_to_nm is not None and (not _finite(self.scale_to_nm) or self.scale_to_nm <= 0):
            raise ValueError(f"invalid scale_to_nm for {self.joint}")
        if self.rated_torque_nm is not None and (
            not _finite(self.rated_torque_nm) or self.rated_torque_nm <= 0
        ):
            raise ValueError(f"invalid rated_torque_nm for {self.joint}")
        if self.zero_raw is not None and not _finite(self.zero_raw):
            raise ValueError(f"invalid zero_raw for {self.joint}")
        if self.physical_sign not in (None, -1, 1):
            raise ValueError(f"physical_sign must be -1, 1 or null for {self.joint}")

    @property
    def effective_scale_to_nm(self) -> float | None:
        if self.source_kind == "sensor_mnm":
            return self.scale_to_nm
        if self.rated_torque_nm is None:
            return None
        return self.rated_torque_nm / 1000.0

    @property
    def readiness_reasons(self) -> tuple[str, ...]:
        reasons = []
        if self.effective_scale_to_nm is None:
            reasons.append("MISSING_PHYSICAL_SCALE")
        if self.zero_raw is None:
            reasons.append("MISSING_ZERO")
        if self.physical_sign is None:
            reasons.append("MISSING_PHYSICAL_SIGN")
        if not self.calibration_accepted:
            reasons.append("CALIBRATION_NOT_ACCEPTED")
        if not self.independent_validation_passed:
            reasons.append("INDEPENDENT_VALIDATION_NOT_PASSED")
        return tuple(reasons)

    @property
    def deployable(self) -> bool:
        return not self.readiness_reasons

    def convert(self, raw_value: float) -> float:
        if not _finite(raw_value):
            raise ChannelUnavailable(f"{self.joint}: NONFINITE_RAW")
        if self.readiness_reasons:
            raise ChannelUnavailable(f"{self.joint}: {','.join(self.readiness_reasons)}")
        assert self.zero_raw is not None
        assert self.physical_sign is not None
        assert self.effective_scale_to_nm is not None
        return self.physical_sign * (float(raw_value) - self.zero_raw) * self.effective_scale_to_nm


def load_contract(path: str | Path) -> dict[str, TorqueChannel]:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if payload.get("schema_version") != 1:
        raise ValueError("unsupported channel contract schema")
    axes = payload.get("axes")
    if not isinstance(axes, dict) or not axes:
        raise ValueError("channel contract must contain axes")
    result = {joint: TorqueChannel.from_mapping(joint, value) for joint, value in axes.items()}
    expected = [f"{side}_joint{index}" for side in ("left", "right") for index in range(1, 8)]
    if list(result) != expected:
        raise ValueError("channel contract must use canonical 14-axis order")
    if payload.get("deployable") is True and not all(channel.deployable for channel in result.values()):
        raise ValueError("contract marked deployable while one or more axes are not admitted")
    return result
