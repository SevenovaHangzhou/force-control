"""单臂关节链的总入口：准入 → 时间保护 → 通道换算 → 外力矩估计 → 检测分类 → 响应（无 I/O、无 ROS）。

融合的来源：
  - Codex 的离线基础：通道契约（channel_contract）、时间戳和会话保护、通道卡死判断、速度工况、
    “任何一项无效就输出 UNKNOWN”的原则（shadow_estimator）。
  - 下午的关节链：以腕部传感器为界的动力学模型、动量观测器、与腕部联合的分类、分级响应。

与 Codex 的 JointShadowEstimator 的三处不同：
  1. 不要求 14 轴全部有效。按关节准入，范围内已准入的关节参与，其余明确标为不参与。
  2. 残差用动量观测器算，不需要关节加速度；模型只到腕部传感器为止，工具和负载由 LA77 读数代表。
  3. 残差的符号：本模块的 residual 是“外力对关节的力矩 τ_ext”。Codex 数据契约里的
     external_torque = 实测 − 预测 = −τ_ext。两个都输出，字段名不同。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Mapping

import numpy as np

from .arm_dynamics import ArmDynamics
from .channel_contract import ChannelUnavailable
from .joint_admission import AdmissionTable, Level, REGIMES
from .joint_admittance import JointReaction, ReactionManager, YieldParams
from .joint_contact_estimator import ContactDetector, DetectorConfig, LinkTorqueObserver, null_yield_estimate
from .runtime_guard import ModelLock, Permit, TimeGuard


@dataclass
class ChainConfig:
    wrench_frame: str                              # LA77 读数所在的坐标系，必须与模型里的传感器坐标系同名
    nominal_period_s: float = 0.02
    max_age_s: float = 0.05
    future_tolerance_s: float = 0.005
    max_gap_s: float = 0.05
    wrench_sync_tolerance_s: float = 0.002         # 关节力矩块与 LA77 块的时间戳最多差这么多。两者要在同一段时间里平均：
                                                   # 带 20 kg、关节速度 0.1–0.3 rad/s 时每差 1 ms，J3 上约多出 0.07 N·m 的假残差
    min_valid_samples: int = 16                    # 一个块里至少这么多有效样本（每块 20 个时）
    stuck_timeout_s: float = 2.0                   # 原始值这么久一点不变，按通道卡死处理
    health_latch_cycles: int = 25                  # 连续这么多个周期不健康就锁存，需人工复位
    observer_gain_rad_s: float = 15.0
    static_velocity_rad_s: float = 0.01
    low_speed_velocity_rad_s: float = 0.20         # 超过它没有验证过，输出 UNKNOWN
    t2_ratio: float = 3.0
    off_ratio: float = 0.6
    debounce: int = 2
    load_coef: float = 0.03
    wrist_on_N: float = 6.0
    wrist_off_N: float = 4.0
    q_valid_min: np.ndarray | None = None          # 标定和基线覆盖过的关节角范围；出了范围输出 UNKNOWN
    q_valid_max: np.ndarray | None = None
    temperature_range_c: tuple[float, float] | None = None   # 标定适用的温度范围；None 表示不检查
    null_yield_admitted: bool = False              # 让肘会带动没有力矩通道的关节，必须单独准入
    yield_params: YieldParams = field(default_factory=YieldParams)


@dataclass
class ChainInput:
    stamp_s: float                     # 力矩块的块末时刻，源端单调时钟
    producer_instance_id: str          # 采集进程实例标识；变化即新会话
    q: np.ndarray                      # 块末时刻的 7 轴位置，弧度
    raw_torque: np.ndarray             # 7 轴块平均原始值；没有通道的轴填 NaN
    valid_samples: np.ndarray          # 7 轴本块有效样本数
    wrench: np.ndarray                 # LA77 块平均，已换算成 N、N·m，未扣零偏
    wrench_stamp_s: float
    wrench_frame: str
    wrench_bias: np.ndarray            # 当前零偏
    wrench_bias_valid: bool
    wrist_force_ext_N: float           # 末端链算出的外力合力（已扣工具和负载重力）
    runtime_model_sha256: str          # 运行时 robot_description 的哈希，由封装层取得
    temperature_c: float | None = None
    averaging_lag_s: float | None = None   # 力矩和 LA77 平均值的时间中心比 stamp_s 早多少秒：（样本数 − 1）÷ 2 个采样周期，
                                           # 20 个 1 kHz 样本是 0.0095，单点取样是 0。不给时按 valid_samples 和名义周期推算


class JointChain:
    """按估计器周期调用 update()。任何检查不过都输出 UNKNOWN，不用旧值或降级数据凑结果。"""
    def __init__(self, dyn: ArmDynamics, gravity_params, admission: AdmissionTable, lock: ModelLock,
                 loaded_urdf_sha256: str, loaded_contract_sha256: str, config: ChainConfig):
        self.dyn = dyn; self.cfg = config; self.admission = admission; self.lock = lock
        self.loaded = (loaded_urdf_sha256, loaded_contract_sha256)
        self.params = dyn.params() if gravity_params is None else np.asarray(gravity_params, float)
        self.time = TimeGuard(config.nominal_period_s, config.max_age_s, config.future_tolerance_s, config.max_gap_s)
        levels = np.array([int(v) for v in admission.levels])
        self.residual_mask = levels >= Level.RESIDUAL      # 可以算残差
        self.detect_mask = levels >= Level.SHADOW          # 参与影子检测
        self.trigger_mask = levels >= Level.PAUSE_STOP     # 可以触发暂停和停止
        self.move_mask = levels >= Level.YIELD             # 可以参与退让
        self.observer = LinkTorqueObserver(dyn, self.residual_mask, config.observer_gain_rad_s, self.params)
        self.thresholds = {regime: self._thresholds(regime) for regime in REGIMES}
        self.shadow_detector = ContactDetector(self._detector_config('STATIC', self.detect_mask))
        self.trigger_detector = ContactDetector(self._detector_config('STATIC', self.trigger_mask))
        t1_move = np.where(self.move_mask, self.thresholds['STATIC'][0], np.nan)
        self.manager = ReactionManager(config.yield_params, t1_move, config.off_ratio)
        self.null_prev = None; self.q_prev = None
        self._last_raw = np.full(7, np.nan); self._unchanged_since = np.zeros(7); self._bad_cycles = np.zeros(7, int)
        self.health_latched = np.zeros(7, bool)

    # ------------------------------------------------------------ 配置
    def _thresholds(self, regime):
        """某个工况没有单独冻结阈值的关节，在该工况下留空（不参与），不借用别的工况的阈值。"""
        t1 = np.full(7, np.nan); t2 = np.full(7, np.nan)
        for j, ev in enumerate(self.admission.evidence):
            pair = ev.thresholds.get(regime)
            if pair is not None: t1[j], t2[j] = pair
        return t1, t2

    def _detector_config(self, regime, mask):
        t1, t2 = self.thresholds[regime]; c = self.cfg
        return DetectorConfig(t1=np.where(mask, t1, np.nan), t2=np.where(mask, t2, np.nan), t2_ratio=c.t2_ratio,
                              off_ratio=c.off_ratio, debounce=c.debounce, load_coef=c.load_coef,
                              wrist_on_N=c.wrist_on_N, wrist_off_N=c.wrist_off_N)

    def reset_health(self):
        """人工确认通道恢复后调用。"""
        self.health_latched[:] = False; self._bad_cycles[:] = 0

    def reset(self):
        self.observer.reset(); self.shadow_detector.reset(); self.trigger_detector.reset()
        self.q_prev = None; self.null_prev = None

    # ------------------------------------------------------------ 每周期
    def update(self, inp: ChainInput, now_s: float, permit: Permit = Permit.NONE):
        """返回 (JointReaction, status)。permit 是本周期最多允许的动作，由 Supervisor 给出。"""
        c = self.cfg
        status = dict(state='UNKNOWN', reason=None, regime='UNKNOWN', residual=None, external_torque_nm=None,
                      detection=None, trigger=None, null_estimate=None, permit=Permit(permit).name,
                      levels=[level.name for level in self.admission.levels],
                      parameters_hash=self.lock.parameters_hash, valid_for_detection=False)

        # 1 版本锁：模型、契约与配置冻结时一致
        reasons = self.lock.verify(inp.runtime_model_sha256, *self.loaded)
        if reasons: return self._unknown(status, reasons[0], permit, hard=True)

        # 2 时间戳与会话
        tc = self.time.check(inp.stamp_s, now_s, inp.producer_instance_id)
        if not tc.ok: return self._unknown(status, tc.reason, permit)
        if tc.restarted: self.reset()

        # 3 输入形状、坐标系、同步
        q = np.asarray(inp.q, float); raw = np.asarray(inp.raw_torque, float)
        wrench = np.asarray(inp.wrench, float); bias = np.asarray(inp.wrench_bias, float)
        counts = np.asarray(inp.valid_samples)
        if q.shape != (7,) or raw.shape != (7,) or counts.shape != (7,) or wrench.shape != (6,) or bias.shape != (6,):
            return self._unknown(status, 'WRONG_SHAPE', permit)
        if not (np.isfinite(q).all() and np.isfinite(wrench).all() and np.isfinite(bias).all()):
            return self._unknown(status, 'NONFINITE_INPUT', permit)
        if inp.wrench_frame != c.wrench_frame: return self._unknown(status, 'WRENCH_FRAME_MISMATCH', permit)
        if not inp.wrench_bias_valid: return self._unknown(status, 'WRENCH_BIAS_INVALID', permit)
        if not np.isfinite(inp.wrench_stamp_s) or abs(inp.stamp_s - inp.wrench_stamp_s) > c.wrench_sync_tolerance_s:
            return self._unknown(status, 'WRENCH_NOT_SYNCHRONOUS', permit)
        if not np.isfinite(inp.wrist_force_ext_N): return self._unknown(status, 'WRIST_FORCE_INVALID', permit)
        lag = inp.averaging_lag_s
        if lag is not None and not (np.isfinite(lag) and 0.0 <= lag <= self.time.max_gap):     # 平均窗不可能比允许的最大帧间隔还长
            return self._unknown(status, 'AVERAGING_LAG_INVALID', permit)

        # 4 逐关节健康：有限、样本数够、没有卡死。范围内应当参与的关节有一个不健康，整条链就不给结论
        expected = self.residual_mask
        if not expected.any(): return self._unknown(status, 'NO_ADMITTED_JOINTS', permit)
        changed = raw != self._last_raw
        self._unchanged_since = np.where(changed | tc.restarted, inp.stamp_s, self._unchanged_since)
        self._last_raw = raw.copy()
        stuck = inp.stamp_s - self._unchanged_since >= c.stuck_timeout_s
        unhealthy = expected & (~np.isfinite(raw) | (counts < c.min_valid_samples) | stuck)
        self._bad_cycles = np.where(unhealthy, self._bad_cycles + 1, 0)
        self.health_latched |= self._bad_cycles >= c.health_latch_cycles
        bad = unhealthy | (expected & self.health_latched)
        if bad.any():
            j = int(np.flatnonzero(bad)[0]); name = self.admission.names[j]
            why = ('CHANNEL_FAULT_LATCHED' if self.health_latched[j] else 'TORQUE_CHANNEL_CONSTANT' if stuck[j]
                   else 'TOO_FEW_VALID_SAMPLES' if np.isfinite(raw[j]) else 'NONFINITE_RAW')
            status['invalid_joints'] = [self.admission.names[k] for k in np.flatnonzero(bad)]
            self.reset()
            return self._unknown(status, f'{why}:{name}', permit)

        # 5 通道换算（Codex 的通道契约）
        tau = np.full(7, np.nan)
        try:
            for j in np.flatnonzero(expected): tau[j] = self.admission.channels[j].convert(float(raw[j]))
        except ChannelUnavailable as exc:
            return self._unknown(status, f'CHANNEL_UNAVAILABLE:{exc}', permit)

        # 6 适用范围：速度、姿态、温度
        dt = tc.dt
        qd = np.zeros(7) if (dt is None or self.q_prev is None) else (q - self.q_prev) / dt
        self.q_prev = q.copy()
        speed = float(np.max(np.abs(qd)))
        regime = 'STATIC' if speed <= c.static_velocity_rad_s else 'LOW_SPEED' if speed <= c.low_speed_velocity_rad_s else None
        if regime is None:
            self.reset()
            return self._unknown(status, 'VELOCITY_OUT_OF_SCOPE', permit)
        status['regime'] = regime
        if c.q_valid_min is not None and (np.any(q < c.q_valid_min) or np.any(q > c.q_valid_max)):
            return self._unknown(status, 'POSE_OUT_OF_VALIDATED_RANGE', permit)
        if c.temperature_range_c is not None:
            t = inp.temperature_c
            if t is None or not np.isfinite(t): return self._unknown(status, 'TEMPERATURE_MISSING', permit)
            if not c.temperature_range_c[0] <= t <= c.temperature_range_c[1]:
                return self._unknown(status, 'TEMPERATURE_OUT_OF_RANGE', permit)

        # 7 外力矩估计。第一帧和断流后的第一帧没有间隔可用，只做初始化。
        # 力矩和 LA77 是块平均值，时间中心比块末的位置早 lag；观测器把与姿态有关的项取在那个时刻（见 LinkTorqueObserver）。
        # 没给 lag 时按“n 个样本均匀铺满一个名义周期”推算：n = 20 时是 9.5 ms，单点取样时是 0。
        if lag is None:
            n = int(np.max(counts[expected]))
            lag = 0.5 * c.nominal_period_s * (n - 1) / n if n > 1 else 0.0
        w_unbiased = wrench - bias
        frames = self.dyn.frames(q)
        r = self.observer.update(q, qd, tau, w_unbiased, c.nominal_period_s if dt is None else dt, mean_lag_s=float(lag))
        measured_minus_predicted = -r                       # Codex 数据契约里的 external_torque
        status.update(residual=r, external_torque_nm=measured_minus_predicted, torque_nm=tau, velocity_rad_s=qd,
                      averaging_lag_s=float(lag))
        if dt is None: return self._unknown(status, 'WARMUP', permit, keep=True)

        # 8 检测与分类。影子检测用全部 SHADOW 及以上的关节；能触发动作的只有 PAUSE_STOP 及以上的关节
        load = np.abs(self.dyn.wrench_torque(q, w_unbiased, frames))
        for det, mask in ((self.shadow_detector, self.detect_mask), (self.trigger_detector, self.trigger_mask)):
            det.cfg = self._detector_config(regime, mask)
        shadow = self.shadow_detector.update(r, qd, inp.wrist_force_ext_N, load)
        status['residual_only'] = not self.detect_mask.any()
        if shadow['state'] == 'UNKNOWN':
            # 有残差、没有冻结的阈值：只输出残差，供采基线用
            return self._unknown(status, 'THRESHOLDS_NOT_ADMITTED', permit, keep=True)
        status.update(state=shadow['state'], reason='OK', detection=shadow, valid_for_detection=True)

        # 9 响应。按本周期的许可收紧；没有可触发的关节或许可不到 PAUSE_STOP 时不产生任何动作
        if permit < Permit.PAUSE_STOP or not self.trigger_mask.any():
            self.trigger_detector.reset()
            if self.manager.mode != 'STOP': self.manager._to_none()
            return JointReaction('NONE', 1.0, info=dict(reason='SHADOW_ONLY')), status
        trigger = self.trigger_detector.update(r, qd, inp.wrist_force_ext_N, load)
        status['trigger'] = trigger
        n = self._null_vector(self.dyn.tool_jacobian(q, frames))
        allow_joint = permit >= Permit.JOINT_YIELD and bool(self.move_mask.any())
        allow_null = (permit >= Permit.NULL_YIELD and c.null_yield_admitted and bool(self.move_mask[2] and self.move_mask[3]))
        self.manager.set_policy(allow_null_yield=allow_null, allow_joint_yield=allow_joint)
        self.manager.t1 = np.where(self.move_mask, self.thresholds[regime][0], np.nan)
        est = None
        if trigger['state'] != 'UNKNOWN' and trigger['level'] >= 1 and allow_null:
            valid = np.isfinite(r) & self.move_mask
            est = null_yield_estimate(self.dyn, q, np.where(valid, r, 0.0), valid, n, trigger['farthest'], frames)
        status['null_estimate'] = est
        reaction = self.manager.update(trigger, r, n, est, dt)
        return reaction, status

    # ------------------------------------------------------------ 内部
    def _null_vector(self, jacobian):
        n = np.linalg.svd(jacobian)[2][-1]
        if self.null_prev is not None and n @ self.null_prev < 0: n = -n      # 奇异值分解的符号是任意的
        self.null_prev = n
        return n

    def _unknown(self, status, reason, permit, hard=False, keep=False):
        """没有有效结论。许可在 PAUSE_STOP 及以上时任务速度受限；已锁存的 STOP 保持。
        keep 为真表示估计本身在正常运行（启动或只出残差），不清检测状态。"""
        status.update(state='UNKNOWN', reason=reason, valid_for_detection=False)
        if not keep:
            self.shadow_detector.reset(); self.trigger_detector.reset()
        if hard: self.reset()
        if permit < Permit.PAUSE_STOP:
            return JointReaction('NONE', 1.0, info=dict(reason=reason)), status
        det = dict(state='UNKNOWN', level=None, over=None, farthest=None, segment=None, z=None)
        reaction = self.manager.update(det, np.full(7, np.nan), np.zeros(7), None, self.cfg.nominal_period_s)
        reaction.info['reason'] = reason
        return reaction, status
