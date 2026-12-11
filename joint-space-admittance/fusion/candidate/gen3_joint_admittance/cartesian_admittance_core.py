"""末端笛卡尔导纳核心（无 I/O、无 ROS）。

相对 single_axis_core.py 的改动：
1. 输入调理：周期内全部样本取均值，再过一阶低通；超量程先饱和，持续超限才中止。
2. 向量死区：按合力（合力矩）模长做滞回死区，各方向手感一致。
3. 导纳：M·dv/dt + D·v = f，固定周期精确离散；速度、加速度限幅，激活时从零连续起步。
4. 平移三轴 + 可选转动三轴（默认关闭）；力矩先换算到 TCP 再进导纳。
5. 位姿闭环：虚拟参考位姿积分导纳速度，误差用比例项拉回；松手后参考点重新锚定，不蠕动。
6. 工作包络：接近包络时只削掉向外的速度分量，不直接报错中止。
7. 奇异与限位：自适应阻尼最小二乘，接近奇异先降速；指向关节限位的速度平滑降到零。
8. 轨迹：斜坡、匀速、制动三段，制动时长按速度和加速度上限计算；
   替换提前量由调用方决定（控制器 replace_lead_ms=4，原实现固定用 100 ms）。

坐标约定：所有笛卡尔量表达在机械臂根坐标系（URDF 中 *_joint1 的父连杆，即 arm_carriage）。
该坐标系相对 base_link 绕 X 轴转了 180°，重力方向由 ArmModel.gravity_root 给出，不要假设为 -Z。
"""
from dataclasses import dataclass, field
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

STANDARD_GRAVITY = 9.80665


@dataclass
class AdmittanceParams:
    period_s: float = 1 / 30          # 接口契约 M-09 为 30 Hz
    # ---- 平移 ----
    mass_kg: float = 10.0
    damping_Ns_m: float = 1500.0
    force_on_N: float = 6.0
    force_off_N: float = 4.0          # 接口规范建议 6 N / 4 N
    force_sat_N: float = 30.0         # 超过后按此值饱和
    force_abort_N: float = 60.0       # 持续超过则中止
    tcp_speed_m_s: float = 0.002
    tcp_accel_m_s2: float = 0.05
    axis_mask: tuple = (1.0, 1.0, 1.0)   # 根坐标系下各平移方向是否柔顺
    envelope_radius_m: float = 0.30
    envelope_margin_m: float = 0.02
    # ---- 转动（默认关闭）----
    rot_mask: tuple = (0.0, 0.0, 0.0)
    inertia_kgm2: float = 0.3
    rot_damping_Nms_rad: float = 30.0
    torque_on_Nm: float = 1.5
    torque_off_Nm: float = 1.0
    torque_sat_Nm: float = 10.0
    torque_abort_Nm: float = 20.0
    tcp_rot_speed_rad_s: float = 0.02
    tcp_rot_accel_rad_s2: float = 0.2
    rot_envelope_rad: float = 0.26
    rot_envelope_margin_rad: float = 0.03
    # ---- 公共 ----
    abort_hold_s: float = 0.05
    lowpass_hz: float = 15.0
    kp_position: float = 4.0          # 1/s
    kp_orientation: float = 4.0       # 1/s
    sigma_min: float = 0.015          # 低于此值拒绝运动
    sigma_damp: float = 0.06          # 低于此值开始加阻尼并降速
    joint_margin_rad: float = 0.02
    joint_slow_zone_rad: float = 0.10
    nullspace_gain: float = 0.0       # >0 时在零空间内远离关节限位

    @property
    def rotation_enabled(self):
        return bool(np.any(np.asarray(self.rot_mask) != 0))


class WrenchConditioner:
    """周期内均值 + 一阶低通 + 饱和。
    输入：已扣零偏和重力、已转到根坐标系的 [F(3), M_tcp(3)]，单位 N、N·m。"""
    def __init__(self, p: AdmittanceParams):
        self.p = p; self.state = None; self.over = 0.0

    def step(self, samples, dt=None):
        """dt：距上一次调用的实际间隔（单调时钟）。不给时按名义周期算。"""
        s = np.atleast_2d(np.asarray(samples, float))
        if s.size == 0 or s.shape[1] != 6 or not np.isfinite(s).all():
            raise ValueError('INVALID_INPUT')
        raw = s.mean(axis=0); p = self.p; dt = p.period_s if dt is None else float(dt)
        fn, tn = np.linalg.norm(raw[:3]), np.linalg.norm(raw[3:])
        exceeded = fn > p.force_abort_N or (p.rotation_enabled and tn > p.torque_abort_Nm)
        self.over = self.over + dt if exceeded else 0.0
        if self.over >= p.abort_hold_s:
            raise ValueError('FORCE_LIMIT')
        if fn > p.force_sat_N: raw[:3] *= p.force_sat_N / fn
        if tn > p.torque_sat_Nm: raw[3:] *= p.torque_sat_Nm / tn
        alpha = 1 - np.exp(-2 * np.pi * p.lowpass_hz * dt)
        self.state = raw if self.state is None else self.state + alpha * (raw - self.state)
        return self.state.copy()

    def reset(self):
        self.state = None; self.over = 0.0


class VectorAdmittance:
    """三维质量-阻尼导纳，按模长滞回死区。平移和转动各用一个实例。"""
    def __init__(self, inertia, damping, on, off, vmax, amax, mask, period_s):
        if not (0 < off < on and inertia > 0 and damping > 0 and vmax > 0 and amax > 0 and period_s > 0):
            raise ValueError('INVALID_ADMITTANCE_PARAMS')
        self.inertia, self.damping, self.on, self.off = inertia, damping, on, off
        self.vmax, self.amax, self.mask, self.period_s = vmax, amax, np.asarray(mask, float), period_s
        self.active = False; self.velocity = np.zeros(3)

    def step(self, load, dt=None):
        """dt：距上一次调用的实际间隔。离散化、加速度限幅都按它算，周期抖动不会改变等效的质量和阻尼。"""
        dt = self.period_s if dt is None else float(dt)
        f = np.asarray(load, float) * self.mask; n = np.linalg.norm(f)
        if n >= self.on: self.active = True
        elif n <= self.off: self.active = False
        # 有效载荷从 off 起算；激活瞬间的速度连续性由惯量项和加速度限幅保证
        eff = f * (max(0.0, n - self.off) / n) if self.active and n > 0 else np.zeros(3)
        a = np.exp(-self.damping / self.inertia * dt)
        dv = a * self.velocity + (1 - a) * eff / self.damping - self.velocity
        lim = self.amax * dt; k = np.linalg.norm(dv)
        if k > lim: dv *= lim / k
        v = self.velocity + dv; s = np.linalg.norm(v)
        if s > self.vmax: v *= self.vmax / s
        if not self.active and np.linalg.norm(v) < 1e-3 * self.vmax: v = np.zeros(3)   # 松手后归零
        self.velocity = v
        return v.copy()

    def reset(self):
        self.active = False; self.velocity = np.zeros(3)


def linear_admittance(p: AdmittanceParams, accel_limit=None):
    return VectorAdmittance(p.mass_kg, p.damping_Ns_m, p.force_on_N, p.force_off_N, p.tcp_speed_m_s,
                            accel_limit or p.tcp_accel_m_s2, p.axis_mask, p.period_s)


def angular_admittance(p: AdmittanceParams):
    return VectorAdmittance(p.inertia_kgm2, p.rot_damping_Nms_rad, p.torque_on_Nm, p.torque_off_Nm,
                            p.tcp_rot_speed_rad_s, p.tcp_rot_accel_rad_s2, p.rot_mask, p.period_s)


def _origin(joint):
    a = np.eye(4); o = joint.find('origin')
    if o is not None:
        a[:3, 3] = np.fromstring(o.get('xyz', '0 0 0'), sep=' ')
        a[:3, :3] = Rotation.from_euler('xyz', np.fromstring(o.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    return a


class ArmModel:
    """单臂运动学。fk 返回 tool0 位姿、6×7 雅可比和 link7 姿态（均在根坐标系）。"""
    def __init__(self, urdf_text, side='left', joint_speed_deg_s=None):
        root = ET.fromstring(urdf_text)
        joints = {j.get('name'): j for j in root.findall('joint')}
        self.side = side
        self.names = [f'{side}_joint{i}' for i in range(1, 8)]
        self.chain = [joints[k] for k in self.names] + [joints[f'{side}_tool0_fixed']]
        lim = [joints[k].find('limit') for k in self.names]
        self.lower = np.array([float(l.get('lower')) for l in lim])
        self.upper = np.array([float(l.get('upper')) for l in lim])
        self.vmax = np.array([float(l.get('velocity')) for l in lim])
        if joint_speed_deg_s is not None:
            self.vmax = np.minimum(self.vmax, np.deg2rad(joint_speed_deg_s))
        # 根坐标系相对世界的姿态：沿父关节一路走到 URDF 根（途中关节按零位计，只取姿态）
        by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        r = np.eye(3); link = self.chain[0].find('parent').get('link')
        while link in by_child:
            j = by_child[link]
            if j.get('type') in ('revolute', 'continuous'):
                raise ValueError('ARM_ROOT_HAS_MOVING_ROTARY_PARENT')
            r = _origin(j)[:3, :3] @ r; link = j.find('parent').get('link')
        self.root_rotation = r
        self.gravity_root = r.T @ np.array([0.0, 0.0, -STANDARD_GRAVITY])

    def fk(self, q):
        t = np.eye(4); axes = []; origins = []; link7 = None
        for j in self.chain:
            t = t @ _origin(j)
            if j.get('type') in ('revolute', 'continuous'):
                axis = np.fromstring(j.find('axis').get('xyz'), sep=' ')
                origins.append(t[:3, 3].copy()); axes.append(t[:3, :3] @ axis)
                r = np.eye(4); r[:3, :3] = Rotation.from_rotvec(axis * q[len(axes) - 1]).as_matrix()
                t = t @ r; link7 = t[:3, :3].copy()
        jac = np.array([np.r_[np.cross(a, t[:3, 3] - p), a] for p, a in zip(origins, axes)]).T
        return t, jac, link7   # 规范：sensor 相对 link7 零旋转，link7 姿态即传感器姿态

    def gravity_in_sensor(self, q):
        return self.fk(q)[2].T @ self.gravity_root


def wrench_to_root_at_tcp(external_sensor, sensor_rotation, tcp_in_sensor):
    """把 sensor 系、以 sensor 原点为矩心的外力旋量，换成根坐标系、以 TCP 为矩心。"""
    w = np.atleast_2d(np.asarray(external_sensor, float))
    f = w[:, :3]; m = w[:, 3:] - np.cross(np.asarray(tcp_in_sensor, float), f)
    return np.c_[f @ sensor_rotation.T, m @ sensor_rotation.T]


def _shape(v, d, radius, margin):
    """d 为相对原点的偏移。越过 (radius - margin) 后，向外的速度分量线性降到零。"""
    r = np.linalg.norm(d)
    if r > 1e-9 and r > radius - margin:
        out = d / r; vo = float(v @ out)
        if vo > 0:
            v = v - out * vo * (1 - max(0.0, (radius - r) / margin))
    return v


@dataclass
class CartesianTracker:
    """虚拟参考位姿：位置和姿态由导纳速度积分，误差用比例项拉回。"""
    model: ArmModel
    p: AdmittanceParams
    origin: np.ndarray
    reference: np.ndarray = field(init=False)
    reference_rotation: np.ndarray = field(init=False)

    def __post_init__(self):
        self.reference = self.origin[:3, 3].copy()
        self.reference_rotation = self.origin[:3, :3].copy()

    def follow(self, q):
        """把参考位姿对齐到给定关节位置。关节退让或停止期间调用，结束后不会被拉回原位。"""
        pose = self.model.fk(q)[0]
        self.reference = pose[:3, 3].copy(); self.reference_rotation = pose[:3, :3].copy()

    def limit(self, q, qd):
        """关节限位慢速区和限速。返回 (限制后的关节速度, 整体缩放比例)。"""
        p = self.p; m = self.model; qd = np.asarray(qd, float).copy(); scale = 1.0
        for i in range(7):
            room = (m.upper[i] - p.joint_margin_rad - q[i]) if qd[i] > 0 else (q[i] - m.lower[i] - p.joint_margin_rad)
            if room <= 0: scale = 0.0
            elif room < p.joint_slow_zone_rad: scale = min(scale, room / p.joint_slow_zone_rad)
        qd = qd * scale
        ratio = np.max(np.abs(qd) / m.vmax)
        if ratio > 1: qd = qd / ratio; scale /= ratio
        return qd, scale

    def joint_velocity(self, q, v_lin, w_ang=None, dt=None, null_velocity=None):
        """dt 为距上一次调用的时间；有周期被跳过时传实际间隔，保证平均速度不变。
        null_velocity 是关节链给出的避让速度，只取它在零空间里的分量，不影响 TCP 位姿。"""
        p = self.p; m = self.model; dt = p.period_s if dt is None else float(dt)
        v = np.asarray(v_lin, float); w = np.zeros(3) if w_ang is None else np.asarray(w_ang, float)
        pose, jac, _ = m.fk(q)
        sigma = np.linalg.svd(jac, compute_uv=False)[-1]
        if sigma < p.sigma_min: raise ValueError('SINGULARITY')
        if not v.any():      # 松手：把柔顺方向的参考点锚定到当前指令位置，不再追赶
            self.reference = self.reference + np.asarray(p.axis_mask) * (pose[:3, 3] - self.reference)
        v = _shape(v, self.reference - self.origin[:3, 3], p.envelope_radius_m, p.envelope_margin_m)
        d_rot = Rotation.from_matrix(self.reference_rotation @ self.origin[:3, :3].T).as_rotvec()
        w = _shape(w, d_rot, p.rot_envelope_rad, p.rot_envelope_margin_rad)
        e_pos = self.reference - pose[:3, 3]
        e_rot = Rotation.from_matrix(self.reference_rotation @ pose[:3, :3].T).as_rotvec()
        slow = 1.0; lam2 = 1e-6
        if sigma < p.sigma_damp:
            k = (p.sigma_damp - sigma) / (p.sigma_damp - p.sigma_min)
            lam2 = (0.03 * k) ** 2; slow = 1 - k
        twist = np.r_[slow * v + p.kp_position * e_pos, slow * w + p.kp_orientation * e_rot]
        jinv = jac.T @ np.linalg.inv(jac @ jac.T + lam2 * np.eye(6))
        qd = jinv @ twist
        if p.nullspace_gain > 0:
            mid = (m.lower + m.upper) / 2; span = (m.upper - m.lower) / 2
            qd = qd + (np.eye(7) - jinv @ jac) @ (-p.nullspace_gain * (np.asarray(q) - mid) / span ** 2)
        if null_velocity is not None:
            qd = qd + (np.eye(7) - jinv @ jac) @ np.asarray(null_velocity, float)
        qd, scale = self.limit(q, qd)   # 关节限位：指向限位的速度在慢速区内线性降到零
        # 参考位姿只按实际能执行的比例前进，避免积分饱和
        self.reference = self.reference + v * slow * scale * dt
        self.reference_rotation = Rotation.from_rotvec(w * slow * scale * dt).as_matrix() @ self.reference_rotation
        return qd


def plan_horizon(start, q, qd, target_qd, model, origin, p: AdmittanceParams, joint_accel_rad_s2,
                 ramp_steps=2, cruise_steps=2):
    """从 (q, qd) 过渡到 target_qd，匀速一小段后减速到零，返回 (times, positions, velocities)。
    续发正常时每周期只执行开头一段；续发中断时按末尾制动段停稳。"""
    step = p.period_s; ramp = ramp_steps * step; cruise = cruise_steps * step
    q = np.asarray(q, float).copy(); qd = np.asarray(qd, float).copy()
    if q.shape != (7,) or qd.shape != (7,) or not np.isfinite(np.r_[q, qd, target_qd]).all():
        raise ValueError('INVALID_PLAN')
    tq = np.clip(np.asarray(target_qd, float), -model.vmax, model.vmax)
    tq = np.clip(tq, qd - joint_accel_rad_s2 * ramp, qd + joint_accel_rad_s2 * ramp)
    brake = max(step, float(np.max(np.abs(tq)) / joint_accel_rad_s2))
    n = int(np.ceil((ramp + cruise + brake) / step - 1e-9))
    times = [start]; positions = [q.copy()]; velocities = [qd.copy()]
    for i in range(1, n + 1):
        t = i * step
        if t <= ramp + 1e-12: new = qd + (tq - qd) * (t / ramp)
        elif t <= ramp + cruise + 1e-12: new = tq
        else: new = tq * max(0.0, 1 - (t - ramp - cruise) / brake)
        if i == n: new = np.zeros(7)
        q = q + (velocities[-1] + new) * step / 2
        if np.any(q < model.lower + p.joint_margin_rad) or np.any(q > model.upper - p.joint_margin_rad):
            raise ValueError('JOINT_MARGIN')
        pose, _, _ = model.fk(q)
        if np.linalg.norm(pose[:3, 3] - origin[:3, 3]) > p.envelope_radius_m + 2e-3:
            raise ValueError('TCP_ENVELOPE')
        times.append(start + t); positions.append(q.copy()); velocities.append(new)
    return times, positions, velocities
