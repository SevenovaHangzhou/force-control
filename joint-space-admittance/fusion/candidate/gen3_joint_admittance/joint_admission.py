"""逐关节准入：每个关节能用到哪一级，由通道契约和证据决定（无 I/O、无 ROS）。

通道契约沿用 Codex 的 channel_contract.TorqueChannel（比例、零点、符号、标定接受、独立验证），本模块不改它。
在它之上再加一层证据：取样、分辨率、阈值、影子验收、停止测试、退让测试。

级别只会因为配置里补了证据而升高（人工、可追溯），运行时只会自动降低。任何一项缺失都停在较低的级别：

    REJECTED    不在本次范围内，或没有通道
    RAW_ONLY    只允许记录原始值，用于标定采集；不换算成 N·m
    RESIDUAL    比例、符号、零点已接受并经独立验证，模型版本一致：可以算残差，用于采基线
    SHADOW      取样方式和分辨率已核对，阈值已冻结：可以做影子检测（只判断，不动作）
    PAUSE_STOP  影子验收已通过：这个关节的残差可以触发暂停和停止
    YIELD       停止测试和单关节退让测试已通过：这个关节可以参与退让
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
import math
from typing import Mapping

from .channel_contract import TorqueChannel

REGIMES = ('STATIC', 'LOW_SPEED')


class Level(IntEnum):
    REJECTED = 0
    RAW_ONLY = 1
    RESIDUAL = 2
    SHADOW = 3
    PAUSE_STOP = 4
    YIELD = 5


def _positive(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and value > 0


def _report(value) -> bool:
    return isinstance(value, str) and bool(value.strip())


@dataclass(frozen=True)
class JointEvidence:
    """一个关节的准入证据。全部默认缺失。报告字段填报告或工单的编号，代码只检查有没有填，不判断真假。"""
    in_scope: bool = False
    block_average_verified: bool = False        # 实时周期里的块平均已实现并核对
    sample_rate_hz: float | None = None         # 原始取样率
    samples_per_block: int | None = None
    resolution_nm: float | None = None          # 一个计数对应的力矩
    thresholds: Mapping[str, tuple[float, float]] = field(default_factory=dict)   # 工况 → (一级, 二级)，N·m
    baseline_report: str | None = None          # 冻结阈值所依据的无接触基线
    shadow_report: str | None = None
    stop_test_report: str | None = None
    yield_test_report: str | None = None
    max_level: Level = Level.REJECTED           # 人工设定的上限

    @classmethod
    def from_mapping(cls, value: Mapping) -> 'JointEvidence':
        known = {'in_scope', 'block_average_verified', 'sample_rate_hz', 'samples_per_block', 'resolution_nm',
                 'thresholds', 'baseline_report', 'shadow_report', 'stop_test_report', 'yield_test_report', 'max_level'}
        extra = set(value) - known
        if extra: raise ValueError(f'unknown evidence fields: {sorted(extra)}')
        thresholds = {}
        for regime, pair in (value.get('thresholds') or {}).items():
            if regime not in REGIMES: raise ValueError(f'unknown regime {regime}')
            if pair is None: continue
            t1, t2 = pair
            if not (_positive(t1) and _positive(t2) and t2 > t1): raise ValueError(f'invalid thresholds for {regime}')
            thresholds[regime] = (float(t1), float(t2))
        level = value.get('max_level', 'REJECTED')
        if level not in Level.__members__: raise ValueError(f'unknown max_level {level}')
        for key in ('in_scope', 'block_average_verified'):
            if key in value and not isinstance(value[key], bool): raise ValueError(f'{key} must be boolean')
        return cls(in_scope=value.get('in_scope', False), block_average_verified=value.get('block_average_verified', False),
                   sample_rate_hz=value.get('sample_rate_hz'), samples_per_block=value.get('samples_per_block'),
                   resolution_nm=value.get('resolution_nm'), thresholds=thresholds,
                   baseline_report=value.get('baseline_report'), shadow_report=value.get('shadow_report'),
                   stop_test_report=value.get('stop_test_report'), yield_test_report=value.get('yield_test_report'),
                   max_level=Level[level])


def evaluate_joint(channel: TorqueChannel, evidence: JointEvidence, model_lock_ok: bool) -> tuple[Level, tuple[str, ...]]:
    """返回 (级别, 没能再升一级的原因)。逐级检查，停在第一处缺口。"""
    if not evidence.in_scope:
        return Level.REJECTED, ('OUT_OF_SCOPE',)
    if channel.source_kind != 'sensor_mnm':
        # 驱动侧力矩里有减速器摩擦，要先有摩擦模型和额定值；本候选不支持
        return _cap(Level.RAW_ONLY, evidence, ('DRIVE_SIDE_CHANNEL_NOT_SUPPORTED',))
    if channel.readiness_reasons:
        return _cap(Level.RAW_ONLY, evidence, channel.readiness_reasons)
    if not model_lock_ok:
        return _cap(Level.RAW_ONLY, evidence, ('MODEL_LOCK_FAILED',))
    gaps = []
    if not evidence.block_average_verified: gaps.append('BLOCK_AVERAGE_NOT_VERIFIED')
    if not _positive(evidence.sample_rate_hz): gaps.append('SAMPLE_RATE_NOT_VERIFIED')
    if not (isinstance(evidence.samples_per_block, int) and evidence.samples_per_block >= 1): gaps.append('BLOCK_SIZE_NOT_VERIFIED')
    if not _positive(evidence.resolution_nm): gaps.append('RESOLUTION_NOT_VERIFIED')
    if 'STATIC' not in evidence.thresholds: gaps.append('THRESHOLDS_NOT_FROZEN')
    if not _report(evidence.baseline_report): gaps.append('BASELINE_REPORT_MISSING')
    if gaps: return _cap(Level.RESIDUAL, evidence, tuple(gaps))
    if not _report(evidence.shadow_report):
        return _cap(Level.SHADOW, evidence, ('SHADOW_ACCEPTANCE_MISSING',))
    gaps = []
    if not _report(evidence.stop_test_report): gaps.append('STOP_TEST_MISSING')
    if not _report(evidence.yield_test_report): gaps.append('YIELD_TEST_MISSING')
    if gaps: return _cap(Level.PAUSE_STOP, evidence, tuple(gaps))
    return _cap(Level.YIELD, evidence, ())


def _cap(level: Level, evidence: JointEvidence, reasons: tuple[str, ...]):
    if evidence.max_level < level:
        return evidence.max_level, ('CAPPED_BY_MAX_LEVEL',) + tuple(reasons)
    return level, tuple(reasons)


class AdmissionTable:
    """一侧手臂七个关节的准入结果。"""
    def __init__(self, side: str, contract: Mapping[str, TorqueChannel], evidence: Mapping[str, JointEvidence],
                 model_lock_ok: bool):
        if side not in ('left', 'right'): raise ValueError('side must be left or right')
        self.side = side; self.names = tuple(f'{side}_joint{i}' for i in range(1, 8))
        self.channels = tuple(contract[name] for name in self.names)
        self.evidence = tuple(evidence.get(name, JointEvidence()) for name in self.names)
        results = [evaluate_joint(c, e, model_lock_ok) for c, e in zip(self.channels, self.evidence)]
        self.levels = tuple(level for level, _ in results)
        self.reasons = tuple(reasons for _, reasons in results)

    def mask(self, minimum: Level):
        return tuple(level >= minimum for level in self.levels)

    def report(self) -> dict:
        return {name: dict(level=level.name, reasons=list(reasons), source_object=channel.source_object,
                           source_kind=channel.source_kind)
                for name, level, reasons, channel in zip(self.names, self.levels, self.reasons, self.channels)}
