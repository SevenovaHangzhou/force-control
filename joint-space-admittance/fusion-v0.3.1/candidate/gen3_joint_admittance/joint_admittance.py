"""关节链的响应：分级状态机、零空间避让、有界的关节退让（无 I/O、无 ROS）。
把检测结果变成 JointReaction；检测、准入和时间保护在 joint_chain.py。

位置控制下能做的响应只有四种，按力度从小到大：
    PAUSE        任务运动和末端导纳暂停（速度倍率可配，默认 0），手臂保持在原地
    NULL_YIELD   保持 TCP 位姿不变，在零空间里让开（七轴臂的零空间是一维的肘部摆动）
    JOINT_YIELD  放弃 TCP 位姿，各关节顺着自己受到的外力矩退让一段有限的角度
    STOP         原地保持并锁存，需要上层确认后才解除
本模块给出每个周期的 JointReaction，由 AdmittanceEngine 在同一条 Rolling 轨迹里执行。

两种避让的可靠性不同：
  - JOINT_YIELD 只让有力矩通道的关节动，而且每个关节都顺着自己测到的外力矩动，
    所以接触力一定在做正功，方向不会错。
  - NULL_YIELD 需要 J1、J2 一起动，而它们没有力矩通道，方向要靠接触力重构来定
    （joint_contact_estimator.null_yield_estimate）。因此加了三道保护：只对前臂上的接触启用、
    残差不降反升就放弃、摆动幅度和持续时间有上限。放弃后转入 PAUSE → JOINT_YIELD。
"""
from dataclasses import dataclass, field
import numpy as np


@dataclass
class JointReaction:
    mode: str = 'NONE'
    speed_scale: float = 1.0                    # 乘在任务速度和末端导纳速度上
    null_velocity: np.ndarray = None            # 关节空间速度，由引擎投影到零空间
    joint_velocity: np.ndarray = None           # JOINT_YIELD 时的关节速度
    info: dict = field(default_factory=dict)


@dataclass
class YieldParams:
    period_s: float = 0.02                      # 估计器名义周期；update() 给了实际间隔时以实际间隔为准
    contact_speed_scale: float = 0.0            # 连杆有接触时任务速度的倍率：默认暂停，不再往接触方向走
    degraded_speed_scale: float = 0.3           # 估计失效（通道中断等）时任务速度的倍率：连杆保护已失去，只允许慢速
    allow_null_yield: bool = True               # 上层按任务阶段开关：例如吸附、放置时两种避让都关掉
    allow_joint_yield: bool = True
    # 零空间避让：虚拟惯量和阻尼作用在零空间坐标 s 上（q̇ = n·ṡ，n 为单位零空间向量）
    null_inertia: float = 1.0                   # kg·m²
    null_damping: float = 20.0                  # N·m·s/rad
    null_speed: float = 0.15                    # rad/s
    null_accel: float = 1.0                     # rad/s²
    null_accel_rise: float = 10.0               # rad/s³，起步时加速度增大的速率上限（不是完整的加加速度限制）
    rho_min: float = 0.5                        # 重构出的接触力与让肘方向的夹角余弦下限，低于它说明让肘没用
    null_max_travel_rad: float = 0.35           # 一次接触里零空间坐标最多走这么远
    null_timeout_s: float = 4.0                 # 让了这么久接触还在，就不再让
    null_growth_ratio: float = 1.5              # 残差比进入时的水平涨到这个倍数，说明方向不对或让不开
    null_settle_s: float = 0.3                  # 进入后这段时间只记录残差水平，不做上面这项判断
    # 关节退让
    joint_inertia: np.ndarray = field(default_factory=lambda: np.array([4, 4, 1.5, 1.5, 0.5, 0.25, 0.1]))   # kg·m²
    joint_damping: np.ndarray = field(default_factory=lambda: np.array([100, 100, 40, 40, 15, 8, 3.0]))      # N·m·s/rad
    joint_speed: np.ndarray = field(default_factory=lambda: np.full(7, 0.10))
    joint_accel: np.ndarray = field(default_factory=lambda: np.full(7, 0.5))
    joint_accel_rise: float = 5.0               # rad/s³，同上
    max_retreat_rad: float = float(np.deg2rad(5.0))
    yield_timeout_s: float = 6.0                # 关节退让持续这么久接触仍在，停止并锁存
    # 升降级的时间
    escalate_s: float = 1.0                     # 暂停后一级接触持续这么久仍未解除就升级
    release_s: float = 0.4                      # 残差回落并保持这么久才算解除


class ReactionManager:
    def __init__(self, params: YieldParams, t1, off_ratio=0.6):
        self.p = params; self.t1 = np.asarray(t1, float); self.off_ratio = off_ratio
        self.mode = 'NONE'; self.s_dot = 0.0; self.qd = np.zeros(7); self.retreat = np.zeros(7)
        self.s_acc = 0.0; self.q_acc = np.zeros(7); self.dt = params.period_s
        self.slow_time = 0.0; self.clear_time = 0.0; self.yield_time = 0.0
        self.null_time = 0.0; self.null_travel = 0.0; self.null_blocked = None; self.z_entry = 0.0; self.stop_reason = None

    def clear_stop(self):
        """STOP 是锁存的：上层确认现场后调用。"""
        if self.mode == 'STOP': self._to_none()

    def set_policy(self, allow_null_yield=None, allow_joint_yield=None):
        if allow_null_yield is not None: self.p.allow_null_yield = bool(allow_null_yield)
        if allow_joint_yield is not None: self.p.allow_joint_yield = bool(allow_joint_yield)

    def update(self, det, r, null_vector, null_est, dt=None):
        """det：ContactDetector 的输出；r：外力矩估计（NaN 表示不可用）；
        null_vector：单位零空间向量（符号已与上一周期保持一致）；null_est：null_yield_estimate 的输出或 None；
        dt：距上一次调用的实际间隔，计时和积分都按它算。"""
        p = self.p; dt = p.period_s if dt is None else float(dt); self.dt = dt; n = np.asarray(null_vector, float)
        if det['state'] == 'UNKNOWN':
            # 估计失效：不做任何避让动作，只限速，由上层决定是否继续
            self.s_dot = 0.0; self.qd[:] = 0
            return JointReaction('STOP' if self.mode == 'STOP' else 'NONE', 0.0 if self.mode == 'STOP' else p.degraded_speed_scale,
                                 info=dict(reason='ESTIMATE_INVALID'))
        valid = np.isfinite(r) & np.isfinite(self.t1); rv = np.where(valid, r, 0.0)
        level = det['level']; both = det['state'] == 'BOTH'; zmax = float(np.max(det['z']))
        self.clear_time = 0.0 if level >= 1 else self.clear_time + dt
        tau_n = null_est['tau_null'] if null_est else 0.0; cos = null_est['cos'] if null_est else 0.0
        info = dict(tau_null=tau_n, cos=cos, level=level, state=det['state'], z=zmax)

        # ---- 状态转移 ----
        if self.mode == 'STOP':
            pass
        elif self.mode == 'JOINT_YIELD':
            self.yield_time += dt
            if np.max(np.abs(self.retreat)) >= p.max_retreat_rad and level >= 1: self._stop('RETREAT_LIMIT')
            elif both: self._stop('WRIST_CONTACT_DURING_YIELD')
            elif not p.allow_joint_yield: self._stop('YIELD_PERMISSION_WITHDRAWN')
            elif self.yield_time >= p.yield_timeout_s and level >= 1: self._stop('YIELD_TIMEOUT')
            elif level == 0 and self.clear_time >= p.release_s and not np.any(np.abs(self.qd) > 1e-4): self._to_none()
        elif level == 0:
            if self.clear_time >= p.release_s and abs(self.s_dot) < 1e-4: self._to_none()
        elif level == 2:
            # 力已经超过预算：立刻停止任务并退让；末端同时有接触时分不清该往哪退，直接停
            if both or not p.allow_joint_yield: self._stop('HARD_CONTACT')
            else: self.mode = 'JOINT_YIELD'; self.s_dot = 0.0; self.s_acc = 0.0
        elif both:
            # 一级接触，同时末端也有接触（例如正在吸附或放置）：暂停，持续不解除就停
            self._pause(dt, to_stop=True, reason='LINK_AND_WRIST_CONTACT')
        else:
            usable = (p.allow_null_yield and self.null_blocked is None and null_est is not None and abs(cos) >= p.rho_min)
            if usable:
                if self.mode != 'NULL_YIELD': self.null_time = 0.0; self.z_entry = zmax; self.slow_time = 0.0
                self.mode = 'NULL_YIELD'; self.null_time += dt
                if self.null_time <= p.null_settle_s: self.z_entry = max(self.z_entry, zmax)
                elif zmax > p.null_growth_ratio * self.z_entry: self.null_blocked = 'RESIDUAL_GROWING'
                if abs(self.null_travel) >= p.null_max_travel_rad: self.null_blocked = 'TRAVEL_LIMIT'
                if self.null_time >= p.null_timeout_s: self.null_blocked = 'TIMEOUT'
                if self.null_blocked: self._pause(dt, to_stop=not p.allow_joint_yield, reason='NULL_YIELD_INEFFECTIVE')
            else:
                self._pause(dt, to_stop=not p.allow_joint_yield, reason='CONTACT_PERSISTS')
        if self.null_blocked: info['null_blocked'] = self.null_blocked
        if self.stop_reason and self.mode == 'STOP': info['stop_reason'] = self.stop_reason

        # ---- 各状态的输出 ----
        if self.mode == 'NONE':
            return JointReaction('NONE', 1.0, info=info)
        if self.mode == 'STOP':
            self.s_dot = 0.0; self.qd[:] = 0
            return JointReaction('STOP', 0.0, info=info)
        if self.mode in ('PAUSE', 'NULL_YIELD'):
            drive = 0.0
            if self.mode == 'NULL_YIELD' and level >= 1 and zmax > self.off_ratio:
                drive = tau_n * (1.0 - self.off_ratio / zmax)          # 连续的死区：残差刚过阈值时只用一部分
            self.s_dot, self.s_acc = self._first_order(self.s_dot, drive, p.null_inertia, p.null_damping, p.null_accel,
                                                       p.null_speed, self.s_acc, p.null_accel_rise)
            self.null_travel += self.s_dot * dt
            info['null_travel_deg'] = float(np.rad2deg(self.null_travel))
            return JointReaction(self.mode, p.contact_speed_scale, null_velocity=n * self.s_dot, info=info)
        # JOINT_YIELD：各可用关节顺着自己的外力矩退让；达到位移上限的关节不再继续
        off = self.off_ratio * np.where(valid, self.t1, np.inf)
        eff = np.where(valid & (level >= 1), np.sign(rv) * np.maximum(0.0, np.abs(rv) - off), 0.0)
        for j in range(7):
            if abs(self.retreat[j]) >= p.max_retreat_rad and np.sign(eff[j]) == np.sign(self.retreat[j]): eff[j] = 0.0
            self.qd[j], self.q_acc[j] = self._first_order(self.qd[j], eff[j], p.joint_inertia[j], p.joint_damping[j],
                                                          p.joint_accel[j], p.joint_speed[j], self.q_acc[j], p.joint_accel_rise)
        self.retreat += self.qd * dt
        info['retreat_deg'] = np.rad2deg(self.retreat).tolist()
        return JointReaction('JOINT_YIELD', 0.0, joint_velocity=self.qd.copy(), info=info)

    def _pause(self, dt, to_stop, reason):
        self.mode = 'PAUSE'; self.slow_time += dt
        if self.slow_time >= self.p.escalate_s:
            if to_stop: self._stop(reason)
            else: self.mode = 'JOINT_YIELD'; self.s_dot = 0.0; self.s_acc = 0.0

    def _stop(self, reason):
        self.mode = 'STOP'; self.stop_reason = reason; self.s_dot = 0.0; self.qd[:] = 0; self.s_acc = 0.0; self.q_acc[:] = 0

    def _to_none(self):
        self.mode = 'NONE'; self.slow_time = 0.0; self.s_dot = 0.0; self.qd[:] = 0; self.retreat[:] = 0
        self.s_acc = 0.0; self.q_acc[:] = 0; self.yield_time = 0.0
        self.null_time = 0.0; self.null_travel = 0.0; self.null_blocked = None; self.z_entry = 0.0; self.stop_reason = None

    def _first_order(self, v, load, inertia, damping, amax, vmax, a_prev, rise):
        """质量—阻尼的一阶响应（精确离散），再限加速度和速度。返回 (新速度, 本周期加速度)。
        加速度增大的速率不超过 rise，所以起步是平缓的；加速度减小（到达限速、力消失）不受这个限制。
        这不是完整的加加速度限制：最终轨迹由引擎按加速度上限生成，加加速度没有约束。
        速度只会顺着 load 的方向建立；load 为零时只会衰减到零，不会反向。"""
        dt = self.dt; k = np.exp(-damping / inertia * dt)
        acc = (k * v + (1 - k) * load / damping - v) / dt
        acc = float(np.clip(acc, -amax, amax))
        acc = float(np.clip(acc, min(0.0, a_prev) - rise * dt, max(0.0, a_prev) + rise * dt))
        new = float(np.clip(v + acc * dt, -vmax, vmax))
        if new * v < 0 and new * load <= 0: new = 0.0          # 减速不允许变成反向运动
        return new, (new - v) / dt
