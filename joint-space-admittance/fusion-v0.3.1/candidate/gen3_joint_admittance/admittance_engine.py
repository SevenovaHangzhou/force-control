"""末端导纳周期引擎（无 ROS）。

把“零偏和重力补偿 → 输入调理 → 导纳 → 运动学 → 轨迹 → Rolling 批次协议”串成一个 tick()，
ROS 封装层只负责收发消息和切换控制模式。本文件不发任何运动指令，也不判断现场是否安全。

每个周期（接口契约 M-09 为 30 Hz）：
    batch, status = engine.tick(now, arms, ctrl, compliant)
    if batch is not None and engine.confirm_publish(ros_now()):
        publish(batch)

失效处理原则：任何输入失效都只做一件事——不再续发。每条已被接受的轨迹末尾都带制动段，
停止续发后机器人按该制动段停稳；引擎进入 FAULT，由封装层在确认 HOLDING 后切回轨迹控制。
"""
from dataclasses import dataclass, field
import numpy as np
from .accepted_horizon import Horizon, AcceptedHorizon
from .bias_tracker import BiasTracker
from .cartesian_admittance_core import (AdmittanceParams, WrenchConditioner, linear_admittance,
                                       angular_admittance, ArmModel, CartesianTracker, plan_horizon,
                                       wrench_to_root_at_tcp)

SIDES = ('left', 'right')
CANONICAL = tuple(f'{s}_joint{i}' for s in SIDES for i in range(1, 8))


@dataclass
class EngineConfig:
    lead_s: float = 0.030             # replace_from 相对本周期起始时刻的提前量
    min_lead_s: float = 0.004         # 控制器 replace_lead_ms
    joint_accel_rad_s2: float = float(np.deg2rad(1.0))
    reaction_accel_rad_s2: float = 3.0   # 关节链有响应（暂停、避让、停止）的那一侧用它；候选值，约为控制器最低关节加速度上限 6.5 的一半
    max_tick_gap_periods: float = 3.0    # 两次 tick 的间隔超过这么多个周期，视为本进程卡顿：停止续发
    max_ack_skips: int = 2            # 上一批未确认时最多连续跳过几个周期
    wrench_max_age_s: float = 0.05
    joint_max_age_s: float = 0.05
    state_max_age_s: float = 0.2      # R-OUT-07 最大年龄
    tracking_tol_rad: float = float(np.deg2rad(0.5))
    hold_tol_rad: float = float(np.deg2rad(0.05))
    precheck_residual_N: float = 4.0  # 进入柔顺前的无接触残余上限（规范：P99 < 4 N）
    precheck_ticks: int = 15          # 连续满足多少个周期才放行
    tare_on_engage: bool = False      # 放行瞬间把预检窗口的残余当作本次接入的本地去皮
    tare_limit_N: float = 4.0
    payload_force_margin_N: float = 2.0   # 持箱时限制加速度：a ≤ margin / 总质量
    tcp_in_sensor_m: tuple = (0.0, 0.0, 0.1427)   # URDF：tool0 在 link7 +Z 234.2 mm，sensor 在 91.5 mm
    collision_dt_s: float = 0.005


@dataclass
class ControllerView:
    """R-OUT-07 /rt/arms/rolling/state 的镜像，由封装层按消息常量填写。"""
    epoch: int
    last_sequence: int
    last_accepted: bool      # last_result == ACCEPTED
    holding: bool            # state == HOLDING
    stop_none: bool          # stop_reason == STOP_NONE
    completed: bool          # stop_reason == STOP_COMPLETED
    age_s: float


@dataclass
class ArmInput:
    q: np.ndarray            # 7 轴实测位置
    joint_age_s: float
    wrench: np.ndarray       # N×6：本周期新到的样本，sensor 系、SI 单位、未清零（R-OUT-23）
    wrench_age_s: float      # 最新样本的年龄
    reaction: object = None  # 关节链给出的 JointReaction（joint_admittance.py），没有关节链时留空


class ArmChannel:
    def __init__(self, model: ArmModel, bias: BiasTracker, params: AdmittanceParams):
        self.model, self.bias, self.p = model, bias, params
        self.cond = WrenchConditioner(params)
        self.lin = linear_admittance(params); self.rot = angular_admittance(params)
        self.tracker = None; self.tare = np.zeros(6); self.filtered = np.zeros(6)
        self._window = []

    def arm(self, q_ref):
        self.tracker = CartesianTracker(self.model, self.p, self.model.fk(q_ref)[0])
        self.cond.reset(); self.lin.reset(); self.rot.reset(); self.tare = np.zeros(6); self._window = []

    def set_payload(self, mass_kg, com_m, force_margin_N):
        """吸取称重后调用：负载重力并入补偿，并按总质量收紧加速度上限。"""
        self.bias.set_payload(mass_kg, com_m)
        total = self.bias.tool.mass_kg + mass_kg
        accel = min(self.p.tcp_accel_m_s2, force_margin_N / total)
        v = self.lin.velocity.copy(); self.lin = linear_admittance(self.p, accel); self.lin.velocity = v

    def clear_payload(self):
        self.bias.clear_payload()
        v = self.lin.velocity.copy(); self.lin = linear_admittance(self.p); self.lin.velocity = v

    def snapshot(self):
        t = self.tracker
        return (t.reference.copy(), t.reference_rotation.copy(), self.lin.velocity.copy(), self.lin.active,
                self.rot.velocity.copy(), self.rot.active)

    def restore(self, s):
        t = self.tracker
        t.reference, t.reference_rotation, self.lin.velocity, self.lin.active, self.rot.velocity, self.rot.active = \
            s[0].copy(), s[1].copy(), s[2].copy(), s[3], s[4].copy(), s[5]


class AdmittanceEngine:
    def __init__(self, channels, controller_order, collision_check, cfg: EngineConfig = None):
        self.ch = dict(channels)                      # side -> ArmChannel；未列出的手臂保持不动
        self.order = tuple(controller_order)
        if len(self.order) != 14 or set(self.order) != set(CANONICAL):
            raise ValueError('MODEL_CONTROLLER_JOINT_MISMATCH')
        if not self.ch or not set(self.ch) <= set(SIDES):
            raise ValueError('INVALID_CHANNELS')
        if collision_check is None:
            raise ValueError('COLLISION_CHECK_UNAVAILABLE')
        periods = {c.p.period_s for c in self.ch.values()}
        if len(periods) != 1: raise ValueError('PERIOD_MISMATCH')
        self.period = periods.pop()
        self.to_ctrl = np.array([CANONICAL.index(n) for n in self.order])      # ctrl = canon[to_ctrl]
        self.to_canon = np.array([self.order.index(n) for n in CANONICAL])     # canon = ctrl[to_canon]
        self.collision_check = collision_check
        self.cfg = cfg or EngineConfig()
        self.phase = 'IDLE'; self.fault = None; self.ledger = None

    # ---- 接入 ----
    def arm(self, epoch, last_sequence, q_ref, now):
        """切到 ROLLING_READY、控制器 HOLDING 之后调用。q_ref 必须是控制器当前保持的指令位置
        （原实现取静止的 FJT 参考），不能用编码器实测值兜底。"""
        ref = np.array([q_ref[n] for n in CANONICAL], float)
        if not np.isfinite(ref).all(): raise ValueError('NONFINITE')
        self.hold = ref.copy(); self.epoch = epoch; self.seq = int(last_sequence)
        pos = ref[self.to_ctrl]; zero = np.zeros(14)
        # HOLDING 时控制器没有轨迹，本地用一段足够长的静止段表示“保持在当前位置”
        self.ledger = AcceptedHorizon(epoch, Horizon(self.seq, [now, now + 3600.0], [pos, pos], [zero, zero]))
        for side, c in self.ch.items(): c.arm(ref[self._slice(side)])
        self.phase = 'HOLD'; self.fault = None; self.skips = 0; self.accepted = 0
        self.ready_ticks = 0; self.final_sequence = None; self._snap = None; self._last_plan = None; self._last_tick = None
        self._history = [self.ledger.accepted]     # 最近被接受的轨迹，用来查“此刻的指令位置”

    def _command_at(self, t):
        """控制器在 t 时刻执行的指令位置（规范轴序）。提前量大于一个周期时，
        最新被接受的轨迹可能还没开始，要回到上一条轨迹上取值。"""
        for h in reversed(self._history):
            if h.times[0] <= t:
                return (h.sample(t)[0] if t <= h.times[-1] else h.positions[-1])[self.to_canon]
        return self.hold.copy()

    @staticmethod
    def _slice(side):
        i = SIDES.index(side) * 7
        return slice(i, i + 7)

    def _fail(self, reason, status):
        self.phase = 'FAULT'; self.fault = reason
        status.update(phase='FAULT', reason=reason)
        return None, status

    def abort_pending(self):
        """已生成但没有发出的批次：撤销账本中的待确认项，并回滚参考位姿。"""
        if self.ledger is not None: self.ledger.pending = None
        if self._snap:
            for side, s in self._snap.items(): self.ch[side].restore(s)
        self._snap = None

    def confirm_publish(self, ros_now):
        """发布前最后一次检查提前量。返回 False 时不要发布。"""
        p = self.ledger.pending if self.ledger else None
        if p is None: return False
        if p.times[0] < ros_now + self.cfg.min_lead_s:
            self.abort_pending(); return False
        return True

    # ---- 周期 ----
    def tick(self, now, arms, ctrl: ControllerView, compliant: bool, finalize: bool = False):
        cfg = self.cfg
        st = dict(phase=self.phase, reason=None, arms={})
        if self.phase in ('IDLE', 'FAULT', 'DONE'): return None, st
        # 0 本进程的节拍：用单调时钟的实际间隔做滤波和积分；间隔过大说明卡顿，旧数据不能当新数据用
        gap = None if self._last_tick is None else now - self._last_tick
        self._last_tick = now
        if gap is not None and not (0 < gap <= cfg.max_tick_gap_periods * self.period): return self._fail('TICK_OVERRUN', st)
        tick_dt = self.period if gap is None else float(max(gap, 0.25 * self.period))

        # 1 控制器状态与上一批的确认
        if ctrl.age_s > cfg.state_max_age_s: return self._fail('CONTROLLER_STATE_STALE', st)
        if ctrl.epoch != self.epoch: return self._fail('EPOCH_CHANGED', st)
        if self.ledger.pending is not None:
            if ctrl.last_sequence == self.ledger.pending.sequence:
                try:
                    ok = self.ledger.acknowledge(ctrl.epoch, ctrl.last_sequence, 0 if ctrl.last_accepted else 1)
                except ValueError as exc:
                    return self._fail(str(exc), st)
                if not ok: return self._fail('BATCH_REJECTED', st)
                self.accepted += 1; self.skips = 0; self._snap = None
                self._history.append(self.ledger.accepted); del self._history[:-6]
            else:       # 上一批还没有结果：本周期照常处理力数据，但不发新批次
                self.skips += 1
                if self.skips > cfg.max_ack_skips: return self._fail('ACK_TIMEOUT', st)
        if self.phase == 'FINALIZING':
            if self.ledger.pending is None and ctrl.completed and ctrl.holding:
                self.phase = 'DONE'; st['phase'] = 'DONE'
            elif self.accepted and not ctrl.stop_none and not ctrl.completed:
                return self._fail('CONTROLLER_STOPPED', st)
            return None, st
        if self.accepted and not ctrl.stop_none: return self._fail('CONTROLLER_STOPPED', st)

        # 2 输入有效性
        cmd_now = self._command_at(now)
        for side in SIDES:
            a = arms.get(side)
            if a is None: return self._fail('MISSING_ARM_INPUT', st)
            q = np.asarray(a.q, float)
            if q.shape != (7,) or not np.isfinite(q).all(): return self._fail('NONFINITE', st)
            if a.joint_age_s > cfg.joint_max_age_s: return self._fail('JOINT_STALE', st)
            err = np.max(np.abs(q - cmd_now[self._slice(side)]))
            if side in self.ch:
                if err > cfg.tracking_tol_rad: return self._fail('TRACKING_ERROR', st)
                if a.wrench_age_s > cfg.wrench_max_age_s: return self._fail('WRENCH_STALE', st)
                if not self.ch[side].bias.valid: return self._fail('BIAS_INVALID', st)
            elif err > cfg.hold_tol_rad:
                return self._fail('HOLD_DRIFT', st)

        # 3 力处理与导纳
        replace = now + cfg.lead_s
        try:
            cp, cv = self.ledger.accepted.sample(replace)
        except ValueError:      # 已被接受的轨迹在此之前已经停稳
            cp, cv = self.ledger.accepted.positions[-1], np.zeros(14)
        cp, cv = cp[self.to_canon], cv[self.to_canon]
        want = compliant and not finalize
        residual_ok = True; filtered = {}
        for side, c in self.ch.items():
            a = arms[side]; samples = np.atleast_2d(np.asarray(a.wrench, float))
            if samples.size:
                if samples.shape[1] != 6 or not np.isfinite(samples).all(): return self._fail('NONFINITE', st)
                rot = c.model.fk(a.q)[2]
                ext = c.bias.external(samples, rot.T @ c.model.gravity_root)
                c._window.append(ext.mean(axis=0)); del c._window[:-cfg.precheck_ticks]
                try:
                    c.filtered = c.cond.step(wrench_to_root_at_tcp(ext - c.tare, rot, cfg.tcp_in_sensor_m), tick_dt)
                except ValueError as exc:
                    return self._fail(str(exc), st)
            filtered[side] = c.filtered
            if np.linalg.norm(c.filtered[:3]) >= cfg.precheck_residual_N: residual_ok = False
        if self.phase == 'HOLD':
            self.ready_ticks = self.ready_ticks + 1 if (want and residual_ok) else 0
            if want and not residual_ok: st['reason'] = 'PRECHECK_RESIDUAL'
            if self.ready_ticks >= cfg.precheck_ticks:
                for c in self.ch.values():
                    if cfg.tare_on_engage and len(c._window) >= cfg.precheck_ticks:
                        t = np.mean(c._window, axis=0)
                        if np.linalg.norm(t[:3]) < cfg.tare_limit_N: c.tare = t; c.cond.reset()
                self.phase = 'COMPLIANT'
        elif self.phase == 'COMPLIANT' and not want:
            self.phase = 'HOLD'; self.ready_ticks = 0
        active = self.phase == 'COMPLIANT'

        # 4 导纳（每个周期都算，保证滤波和动力学的节拍不受确认延迟影响）
        snap = {side: c.snapshot() for side, c in self.ch.items()}
        twist = {}
        for side, c in self.ch.items():
            if active:
                v = c.lin.step(filtered[side][:3], tick_dt)
                w = c.rot.step(filtered[side][3:], tick_dt) if c.p.rotation_enabled else np.zeros(3)
            else:
                c.lin.reset(); c.rot.reset(); v = np.zeros(3); w = np.zeros(3)
            twist[side] = (v, w)
            st['arms'][side] = dict(force=filtered[side][:3].tolist(), torque=filtered[side][3:].tolist(),
                                    velocity=v.tolist(), angular=w.tolist(), active=c.lin.active)
        if self.ledger.pending is not None:
            st['reason'] = 'AWAITING_ACK'
            return None, st

        # 5 关节目标与轨迹
        self._snap = snap
        dt = float(np.clip(now - self._last_plan, self.period, 3 * self.period)) if self._last_plan is not None else self.period
        self._last_plan = now
        targets = {}; self._accel = {}
        for side, c in self.ch.items():
            re = arms[side].reaction; mode = re.mode if re is not None else 'NONE'
            self._accel[side] = cfg.joint_accel_rad_s2 if mode == 'NONE' else max(cfg.joint_accel_rad_s2, cfg.reaction_accel_rad_s2)
            v, w = twist[side]; cps = cp[self._slice(side)]
            st['arms'][side]['reaction'] = mode
            if finalize:
                # 收尾批：不管导纳和关节链给了什么，目标都是就地减速到零，并且按响应用的加速度上限制动。
                # 不这样做的话，退让途中失去许可时会按保持用的 1°/s² 滑行好几秒。
                self._accel[side] = max(cfg.joint_accel_rad_s2, cfg.reaction_accel_rad_s2)
                c.lin.reset(); c.rot.reset(); c.tracker.follow(cps); targets[side] = np.zeros(7)
                continue
            if mode in ('JOINT_YIELD', 'STOP'):
                # 关节退让或停止：末端导纳不参与，参考位姿跟着走，结束后不拉回
                c.lin.reset(); c.rot.reset(); c.tracker.follow(cps)
                targets[side] = np.zeros(7) if mode == 'STOP' else c.tracker.limit(cps, re.joint_velocity)[0]
                continue
            if re is not None:
                v = v * re.speed_scale; w = w * re.speed_scale
                if re.speed_scale == 0.0: c.lin.reset(); c.rot.reset()     # 暂停期间不积累导纳速度，解除后从零起步
            try:
                targets[side] = c.tracker.joint_velocity(cps, v, w, dt, re.null_velocity if re is not None else None)
            except ValueError as exc:
                targets[side] = np.zeros(7); st['reason'] = str(exc)
        horizon = self._plan(replace, cp, cv, targets)
        if horizon is None or not self._collision_free(horizon):
            # 运动被拒：回滚参考位姿，改发就地制动；制动也被拒则停止续发
            for side, s in self._snap.items():
                self.ch[side].restore(s); self.ch[side].lin.reset(); self.ch[side].rot.reset()
            st['reason'] = 'MOTION_REJECTED'
            horizon = self._plan(replace, cp, cv, {side: np.zeros(7) for side in self.ch})
            if horizon is None or not self._collision_free(horizon): return self._fail('COLLISION_REJECTED', st)

        # 6 记账并输出批次
        self.seq += 1
        times, pos, vel = horizon
        candidate = Horizon(self.seq, times, [p[self.to_ctrl] for p in pos], [v[self.to_ctrl] for v in vel])
        try:
            self.ledger.propose(candidate, now, cfg.min_lead_s)
        except ValueError as exc:
            self.abort_pending(); st['reason'] = str(exc)
            return None, st
        if finalize: self.phase = 'FINALIZING'; self.final_sequence = self.seq
        st['phase'] = self.phase
        batch = dict(epoch=self.epoch, sequence=self.seq, replace_from=float(times[0]), final=bool(finalize),
                     time_from_start=[float(t - times[0]) for t in times],
                     positions=[p.tolist() for p in candidate.positions],
                     velocities=[v.tolist() for v in candidate.velocities])
        return batch, st

    def _plan(self, replace, cp, cv, targets):
        plans = {}
        for side, c in self.ch.items():
            s = self._slice(side)
            try:
                plans[side] = plan_horizon(replace, cp[s], cv[s], targets[side], c.model, c.tracker.origin, c.p,
                                           getattr(self, '_accel', {}).get(side, self.cfg.joint_accel_rad_s2))
            except ValueError:
                return None
        n = max(len(p[0]) for p in plans.values())
        times = [replace + i * self.period for i in range(n)]
        pos = [self.hold.copy() for _ in range(n)]; vel = [np.zeros(14) for _ in range(n)]
        for side, (t, P, V) in plans.items():
            s = self._slice(side)
            for i in range(n):          # 较短的一侧停稳后保持在末点
                pos[i][s] = P[min(i, len(P) - 1)]
                vel[i][s] = V[i] if i < len(V) else np.zeros(7)
        return times, pos, vel

    def _collision_free(self, horizon):
        times, pos, vel = horizon
        h = Horizon(0, times, pos, vel)
        n = max(2, int(np.ceil((times[-1] - times[0]) / self.cfg.collision_dt_s)) + 1)
        dense = [h.sample(t)[0] for t in np.linspace(times[0], times[-1], n)]   # 含起点和末点
        return bool(self.collision_check(dense))
