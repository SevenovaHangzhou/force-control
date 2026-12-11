"""关节链：通道换算、标定、连杆外力矩估计、接触检测与分类（无 I/O、无 ROS）。

本模块只产生估计和判断，不产生运动指令。任何输入无效时输出 NaN / UNKNOWN，不用降级数据凑结果。

记号（与 arm_dynamics.py 一致）：
    τ_joint = g(q) + M·q̈ + C·q̇ − J_sᵀ·w − τ_ext
    w        LA77 去零偏后的读数（不扣工具和负载重力），sensor 系
    τ_ext    连杆上的外力引起的关节力矩，即 J_cᵀ·F（F 为作用在连杆上的力）
因为工具和负载的重力、惯性力都已经包含在 w 里，所以 τ_ext 的估计与工具质量、箱重无关。
"""
from dataclasses import dataclass
import numpy as np
from .arm_dynamics import ArmDynamics, Body

SEGMENTS = {1: '肩部到上臂（只有 J1、J2 有响应）', 2: '肩部到上臂（只有 J1、J2 有响应）',
            3: '上臂旋转段到前臂', 4: '前臂到腕部壳体', 5: '腕部（J5 之后）', 6: '腕部（J6 之后）', 7: '法兰到传感器之间'}


# ---------------------------------------------------------------- 通道
# 通道换算统一走 Codex 的 channel_contract.TorqueChannel：
#     τ = physical_sign × (raw − zero_raw) × scale_to_nm
# 本模块的标定结果用 calibration_to_contract() 换成契约里的字段。
def calibration_to_contract(slope_nm_per_raw, zero_nm):
    """把两步标定的结果换成通道契约字段。
    slope_nm_per_raw  fit_scale 的斜率（原始值 → N·m，含符号）
    zero_nm           fit_gravity 的零点（按斜率换算后的 N·m）
    返回每个关节一个 dict(scale_to_nm, physical_sign, zero_raw)；未标定的关节为 None。
    calibration_accepted 和 independent_validation_passed 不在这里给：它们要人看过报告、用新数据复测后才能置真。"""
    out = []
    for s, z in zip(np.asarray(slope_nm_per_raw, float), np.asarray(zero_nm, float)):
        if not (np.isfinite(s) and np.isfinite(z)) or s == 0: out.append(None); continue
        out.append(dict(scale_to_nm=float(abs(s)), physical_sign=int(np.sign(s)), zero_raw=float(z / s)))
    return out


def fit_scale(delta_raw, delta_reference):
    """J1 比例和符号标定：在固定姿态下，沿多个方向推传感器之后的工具。
    delta_raw        各次加载前后通道原始值之差（n×7）
    delta_reference  同一时刻的参考力矩变化 −J_sᵀ·Δw（n×7）
    返回每关节过原点的回归斜率（原始值 → N·m，含符号）和决定系数。"""
    x = np.asarray(delta_raw, float); y = np.asarray(delta_reference, float)
    scale = np.full(x.shape[1], np.nan); r2 = np.full(x.shape[1], np.nan)
    for j in range(x.shape[1]):
        ok = np.isfinite(x[:, j]) & np.isfinite(y[:, j]); sxx = np.sum(x[ok, j] ** 2)
        if ok.sum() < 3 or sxx == 0: continue
        scale[j] = np.sum(x[ok, j] * y[ok, j]) / sxx
        res = y[ok, j] - scale[j] * x[ok, j]; tot = np.sum(y[ok, j] ** 2)
        r2[j] = 1 - np.sum(res ** 2) / tot if tot > 0 else np.nan
    return scale, r2


# ---------------------------------------------------------------- 重力参数与零点
def fit_gravity(dyn: ArmDynamics, poses, torque, wrench_sensor, usable, sigma_mass=None, sigma_moment=None):
    """多姿态静态辨识：同时估计连杆重力参数和各通道零点。
        torque_j + (J_sᵀ·w)_j = [Y(q)·π]_j + zero_j        （静止、无接触）
    poses          n×7 关节角
    torque         n×7 已按 scale 换算、未扣零点的关节力矩（不可用通道填 NaN）
    wrench_sensor  n×6 去零偏的 LA77 读数
    连杆参数以名义值为先验做岭回归：CAD 给了质量的连杆约束紧，缺质量的连杆（link5–7）约束松。
    返回 dict(params, zero, rms, residual)。"""
    poses = np.asarray(poses, float); torque = np.asarray(torque, float); usable = np.asarray(usable, bool)
    pi0 = dyn.params(); nb = len(dyn.bodies); joints = np.flatnonzero(usable)
    rows = []; rhs = []; index = []
    for i, q in enumerate(poses):
        fr = dyn.frames(q); Y = dyn.gravity_regressor(q, fr); wt = dyn.wrench_torque(q, wrench_sensor[i], fr)
        for c, j in enumerate(joints):
            if not np.isfinite(torque[i, j]): continue
            e = np.zeros(len(joints)); e[c] = 1.0
            rows.append(np.r_[Y[j], e]); rhs.append(torque[i, j] + wt[j] - Y[j] @ pi0); index.append((i, j))
    if len(rows) < len(joints) + 4: raise ValueError('TOO_FEW_SAMPLES')
    A = np.array(rows); y = np.array(rhs)
    sig = np.zeros(4 * nb)
    for b_i, b in enumerate(dyn.bodies):
        known = b.mass > 0
        sig[4 * b_i] = (sigma_mass or (0.5 if known else 6.0))
        sig[4 * b_i + 1:4 * b_i + 4] = (sigma_moment or (0.15 if known else 1.0))
    reg = np.c_[np.diag(1.0 / sig), np.zeros((4 * nb, len(joints)))] * 0.05     # 先验权重：0.05 N·m 的等效测量噪声
    sol, *_ = np.linalg.lstsq(np.r_[A, reg], np.r_[y, np.zeros(4 * nb)], rcond=None)
    params = pi0 + sol[:4 * nb]; zero = np.full(7, np.nan); zero[joints] = sol[4 * nb:]
    res = y - A @ sol; residual = np.full(torque.shape, np.nan)
    for (i, j), r in zip(index, res): residual[i, j] = r
    rms = np.array([np.sqrt(np.nanmean(residual[:, j] ** 2)) if np.isfinite(residual[:, j]).any() else np.nan for j in range(7)])
    return dict(params=params, zero=zero, rms=rms, residual=residual)


def apply_params(dyn: ArmDynamics, params):
    """把辨识出的 [m, m·c] 写回一个新的动力学模型（惯量张量保持名义值）。"""
    bodies = []
    for i, b in enumerate(dyn.bodies):
        m = max(float(params[4 * i]), 0.0); h = params[4 * i + 1:4 * i + 4]
        bodies.append(Body(b.joint, m, h / m if m > 1e-6 else np.zeros(3), b.inertia, b.name))
    out = dyn.with_bodies([]); out.bodies = bodies
    return out


# ---------------------------------------------------------------- 外力矩估计
class LinkTorqueObserver:
    """广义动量观测器。输出 r → τ_ext（一阶收敛，带宽为 gain rad/s），不需要关节加速度。
    只对 usable 的关节给出估计，其余为 NaN。

    时间对齐：力矩和腕力是块平均值时，它们对应的是平均窗的中点，比块末的关节状态早
    mean_lag_s =（样本数 − 1）÷ 2 个采样周期（20 个 1 kHz 样本是 9.5 ms）。
    手臂在动的时候，重力项和 J_sᵀ·w 在这段时间里的变化会原样变成假残差，大小约为 mean_lag_s·d(g − J_sᵀw)/dt，
    带 20 kg 负载、0.2 rad/s 时能到一级阈值的量级。所以 update() 要知道 mean_lag_s，
    并把与姿态有关的被积项取在平均窗中点的姿态 q − mean_lag_s·q̇ 上；动量仍按传入的 (q, q̇) 计算。"""
    def __init__(self, dyn: ArmDynamics, usable, gain=15.0, params=None):
        self.dyn = dyn; self.usable = np.asarray(usable, bool); self.gain = float(gain)
        self.params = dyn.params() if params is None else np.asarray(params, float)
        self.integral = None; self.p0 = None; self.r = np.zeros(7)

    def reset(self):
        self.integral = None; self.p0 = None; self.r = np.zeros(7)

    def update(self, q, qd, torque, wrench_sensor, dt, mean_lag_s=0.0):
        """q、qd          本帧时间戳（块末）时刻的关节位置和速度
        torque、wrench  块平均值，两者必须是同一段时间里的平均；它们的时间中心比时间戳早 mean_lag_s 秒。
                        mean_lag_s = 0 表示它们是时间戳时刻的瞬时取样
        dt             与上一帧的间隔"""
        q = np.asarray(q, float); qd = np.asarray(qd, float); tau = np.asarray(torque, float)
        ok = self.usable & np.isfinite(tau)
        if not (np.isfinite(q).all() and np.isfinite(qd).all() and np.isfinite(wrench_sensor).all() and dt > 0
                and np.isfinite(mean_lag_s) and mean_lag_s >= 0):
            self.reset(); return np.full(7, np.nan)
        if self.gain * dt >= 1.0: raise ValueError('OBSERVER_GAIN_TOO_HIGH_FOR_RATE')
        fr = self.dyn.frames(q)
        p = self.dyn.mass_matrix(q, fr) @ qd
        qc = q - mean_lag_s * qd; fc = fr if mean_lag_s == 0 else self.dyn.frames(qc)       # 平均窗中点的姿态
        n = self.dyn.kinetic_gradient(qc, qd) if np.max(np.abs(qd)) > 2e-3 else np.zeros(7)
        beta = self.dyn.gravity_regressor(qc, fc) @ self.params - n
        drive = np.where(ok, tau, 0.0) + self.dyn.wrench_torque(qc, wrench_sensor, fc) - beta
        if self.integral is None:
            # 用静态残差作初值：启动时已经存在的接触立刻显示出来，不必等观测器收敛。
            # r = gain·(p − p0 − integral)，所以把积分初值取成 −r0/gain。
            self.p0 = p.copy(); self.r = np.where(ok, -drive, 0.0)
            self.integral = -self.r / self.gain
            return np.where(ok, self.r, np.nan)
        self.integral = np.where(ok, self.integral + (drive + self.r) * dt, p - self.p0)   # 不可用的关节不积累
        self.r = np.where(ok, self.gain * (p - self.p0 - self.integral), 0.0)
        return np.where(ok, self.r, np.nan)


# ---------------------------------------------------------------- 阈值
def derive_thresholds(baseline, margin_p999=1.5, margin_max=1.2, floor=None):
    """与末端链相同的规则：T = max(1.5·P99.9, 1.2·max)，数据来自无接触基线的 |r|。"""
    a = np.abs(np.asarray(baseline, float)); out = np.full(a.shape[1], np.nan)
    for j in range(a.shape[1]):
        x = a[:, j][np.isfinite(a[:, j])]
        if x.size < 200: continue
        out[j] = max(margin_p999 * np.percentile(x, 99.9), margin_max * x.max())
    if floor is not None: out = np.where(np.isfinite(out), np.maximum(out, floor), out)
    return out


@dataclass
class DetectorConfig:
    t1: np.ndarray                    # 一级阈值 N·m（NaN 表示该关节不参与）：由无接触基线的噪声决定，回答“有没有接触”
    t2: np.ndarray = None             # 二级阈值 N·m：由力预算决定（允许的最大接触力 × 参考力臂），回答“力是不是已经太大”
    t2_ratio: float = 3.0             # 二级阈值不低于 t2_ratio × 一级阈值
    off_ratio: float = 0.6
    debounce: int = 2                 # 连续多少个估计周期
    velocity_coef: np.ndarray = None  # N·m/(rad/s)，运动时阈值的增量
    load_coef: float = 0.03           # 阈值随 |J_sᵀ·w| 增加的比例：通道比例误差乘以经腕部传下来的力矩
    friction_band: np.ndarray = None  # N·m，只对驱动侧力矩通道有意义：库仑摩擦的不确定带，直接加在阈值上
    wrist_on_N: float = 6.0           # 末端链的触发阈值（与导纳一致）
    wrist_off_N: float = 4.0


class ContactDetector:
    """输出：level 0/1/2、哪些关节越限、最远的越限关节、与腕部传感器的联合分类。"""
    def __init__(self, cfg: DetectorConfig):
        self.cfg = cfg; self.count = np.zeros(7, int); self.active = np.zeros(7, bool)
        self.count2 = 0; self.level = 0; self.wrist = False

    def reset(self):
        self.count[:] = 0; self.active[:] = False; self.count2 = 0; self.level = 0; self.wrist = False

    def update(self, r, qd, wrist_force_ext_N, wrench_torque_abs=None):
        cfg = self.cfg; r = np.asarray(r, float)
        valid = np.isfinite(r) & np.isfinite(cfg.t1)
        if not valid.any() or not np.isfinite(wrist_force_ext_N):
            self.reset()
            return dict(state='UNKNOWN', level=None, over=None, farthest=None, segment=None, z=None)
        t1 = cfg.t1.copy()
        if cfg.velocity_coef is not None: t1 = t1 + cfg.velocity_coef * np.abs(qd)
        if cfg.friction_band is not None: t1 = t1 + np.nan_to_num(np.asarray(cfg.friction_band, float))
        if wrench_torque_abs is not None: t1 = t1 + cfg.load_coef * np.asarray(wrench_torque_abs, float)
        z = np.where(valid, np.abs(r) / t1, 0.0)
        t2 = cfg.t2_ratio * t1 if cfg.t2 is None else np.fmax(cfg.t2, cfg.t2_ratio * t1)
        z2 = np.where(valid & np.isfinite(t2), np.abs(r) / t2, 0.0)
        over = z >= 1.0; under = z <= cfg.off_ratio
        self.count = np.where(over, self.count + 1, 0)
        self.active = np.where(self.active, ~under, self.count >= cfg.debounce) & valid
        self.count2 = self.count2 + 1 if np.any(z2 >= 1.0) else 0
        if not self.active.any(): self.level = 0
        elif self.count2 >= cfg.debounce or (self.level == 2 and np.any(z2 >= cfg.off_ratio)): self.level = 2
        else: self.level = 1
        self.wrist = (wrist_force_ext_N >= cfg.wrist_on_N) or (self.wrist and wrist_force_ext_N > cfg.wrist_off_N)
        farthest = int(np.flatnonzero(self.active)[-1]) + 1 if self.active.any() else None
        if self.level == 0: state = 'END' if self.wrist else 'CLEAR'
        else: state = 'BOTH' if self.wrist else 'LINK'
        return dict(state=state, level=self.level, over=self.active.copy(), farthest=farthest,
                    segment=SEGMENTS[farthest] if farthest else None, z=z, z2=z2)


# ---------------------------------------------------------------- 接触力重构（给零空间避让定方向）
def forearm_reference_point(dyn: ArmDynamics):
    """前臂中点在 link4 坐标系里的位置（J4 原点到 J5 原点连线的中点；J5、J6、J7 的轴线交于腕部中心）。"""
    return 0.5 * dyn.origins_local[4][:3, 3]


def contact_reconstruction(dyn: ArmDynamics, q, r, valid, joint, p_link, frames=None):
    """假设接触点在第 joint 个关节之后的连杆上 p_link 处，用可用关节的外力矩反推最小范数的接触力。
    返回 (F̂（根坐标系）, 完整的 τ̂ = J_cᵀ·F̂, 可观测方向的个数)。
    J1、J2 没有力矩通道，它们受到的外力矩只能这样间接得到；沿不可观测方向的分力求不出来。"""
    Jc, _ = dyn.point_jacobian(q, joint, p_link, frames)
    use = np.asarray(valid, bool) & (np.arange(7) <= joint)
    if not use.any(): return None
    A = Jc[:, use].T
    sv = np.linalg.svd(A, compute_uv=False); rank = int(np.sum(sv > 0.03))       # 力臂小于 3 cm 的方向按不可观测处理
    if rank == 0: return None
    F = np.linalg.pinv(A, rcond=0.03 / sv[0]) @ np.asarray(r, float)[use]
    return F, Jc.T @ F, rank


def null_yield_estimate(dyn: ArmDynamics, q, r, valid, null_vector, farthest, frames=None, p_ref=None):
    """零空间（肘部摆动）避让的方向和力度。只在最远越限关节恰好是 J4 时给出，即能确认接触在前臂上：
      - J4 有响应，说明受力点在肘关节之后；J5、J6 没有响应，说明不在腕部壳体的外缘。
      - 只有 J3 有响应时不给出：前臂上沿让肘方向的力和肘部壳体上的切向摩擦力，在 J3–J6 上的表现一样，
        但需要的避让方向可能相反（抽样统计里后者的方向正确率只有一半）。这种情况交给关节退让处理。
      - 肩部到上臂的接触只有 J1、J2 有响应，现有通道看不到。
    返回 dict(tau_null, cos, point_speed, force)：
      tau_null     沿零空间坐标的广义力 = (J_c·n)·F̂，符号即避让方向
      cos          零空间运动在接触点的方向与 F̂ 的夹角余弦，越接近 1 说明让肘越有效
    对前臂轴线上的接触，肘部摆动方向与肘关节轴线平行，可观测的两个方向（J3、J4）恰好张成垂直于前臂的平面，
    所以符号不受假设位置和轴向分力的影响；力度会随真实位置变化。受力点偏离轴线（前臂表面）时，
    轴向的摩擦力会混进来，在真实的让肘分力很小时可能把方向判反，由 ReactionManager 的三道保护兜底。"""
    if farthest != 4: return None
    p_ref = forearm_reference_point(dyn) if p_ref is None else p_ref
    rec = contact_reconstruction(dyn, q, r, valid, 3, p_ref, frames)
    if rec is None or rec[2] < 2: return None                 # 肘部接近伸直时 J3 的力臂趋于零，方向定不出来
    F, tau_hat, rank = rec
    v = dyn.point_jacobian(q, 3, p_ref, frames)[0] @ np.asarray(null_vector, float)
    nv = np.linalg.norm(v); nf = np.linalg.norm(F)
    if nv < 1e-3 or nf < 1e-6: return None
    return dict(tau_null=float(v @ F), cos=float(v @ F / (nv * nf)), point_speed=float(nv), force=F, rank=rank)


def force_budget_thresholds(dyn: ArmDynamics, q_ref, force_N, wrist_lever_m=0.08):
    """二级阈值：允许的最大接触力 × 参考力臂。J3、J4 取参考姿态下前臂中点的力臂，
    J5、J6 取腕部壳体的参考力臂；J1、J2、J7 没有可用通道，留空。"""
    Jc, _ = dyn.point_jacobian(q_ref, 3, forearm_reference_point(dyn))
    t2 = np.full(7, np.nan)
    t2[2] = force_N * np.linalg.norm(Jc[:, 2]); t2[3] = force_N * np.linalg.norm(Jc[:, 3])
    t2[4] = t2[5] = force_N * wrist_lever_m
    return t2


# ---------------------------------------------------------------- 用关节力矩给 LA77 零偏更新做独立校验
def bias_update_consistent(dyn: ArmDynamics, q, residual, valid, t1, bias_old, bias_new, frames=None, margin=1.0):
    """LA77 的零偏从 bias_old 改成 bias_new 之后，连杆残差是否仍在一级阈值以内。

    如果更新零偏的那个“静止无接触”窗口里其实有一个持续的末端接触力，它会被吃进新零偏；
    但各关节的力矩通道仍然带着这个力，两边就对不上，残差会变成 J_sᵀ·(新零偏 − 旧零偏) 的量级。
    返回 (是否一致, 更新后的残差预测, 各关节残差 ÷ 阈值)。只能发现在已准入关节上力矩够大的那部分，
    沿这些关节都没有力臂的分量查不出来。"""
    r = np.asarray(residual, float); valid = np.asarray(valid, bool) & np.isfinite(r) & np.isfinite(t1)
    shift = dyn.wrench_torque(q, np.asarray(bias_new, float) - np.asarray(bias_old, float), frames)
    after = r + shift
    z = np.where(valid, np.abs(after) / np.where(valid, t1, 1.0), 0.0)
    return bool(valid.any() and np.all(z <= margin)), np.where(valid, after, np.nan), z


# ---------------------------------------------------------------- 可检测性
def detectability(dyn: ArmDynamics, q, joint, p_link, direction, thresholds):
    """在第 joint 个关节之后的连杆上 p_link 处，沿 direction 施力时：
    返回 (各关节每牛顿的力矩 N·m/N, 最小可检测力 N, 由哪个关节检出)。thresholds 中 NaN 的关节不参与。"""
    J, _ = dyn.point_jacobian(q, joint, p_link)
    d = np.asarray(direction, float); d = d / np.linalg.norm(d)
    lever = J.T @ d; t = np.asarray(thresholds, float)
    with np.errstate(divide='ignore', invalid='ignore'):
        f = np.where(np.isfinite(t) & (np.abs(lever) > 1e-6), t / np.abs(lever), np.inf)
    k = int(np.argmin(f))
    return lever, float(f[k]), (k + 1 if np.isfinite(f[k]) else None)
