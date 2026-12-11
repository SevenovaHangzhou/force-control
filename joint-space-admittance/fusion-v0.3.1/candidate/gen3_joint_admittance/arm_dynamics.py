"""单臂刚体动力学，模型只包含到腕部传感器为止的连杆（无 I/O、无 ROS）。

关节链设计的约定：
    M(q)·q̈ + C(q,q̇)·q̇ + g(q) = τ_joint + J_s(q)ᵀ·w + τ_ext
其中
    τ_joint  各关节执行器经减速器传到连杆侧的力矩（关节力矩通道测的就是它）
    w        传感器之后的部分（吸盘、箱体、末端接触）作用在手臂上的力旋量，
             即 LA77 去零偏后的读数，不扣工具和负载重力
    τ_ext    传感器之前的连杆上的外力引起的关节力矩（要估计的量）
    g(q)     保持姿态所需的重力力矩，只含 link1–link7
所有笛卡尔量表达在机械臂根坐标系（arm_carriage），重力方向见 gravity_root。
"""
from dataclasses import dataclass, field
import copy
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from .cartesian_admittance_core import _origin, STANDARD_GRAVITY


@dataclass
class Body:
    joint: int                  # 固连在第几个关节之后（0 起）
    mass: float
    com: np.ndarray             # 质心，连杆坐标系
    inertia: np.ndarray = field(default_factory=lambda: np.zeros((3, 3)))   # 关于质心，连杆坐标系
    name: str = ''


def _inertial(link):
    i = link.find('inertial')
    if i is None: return None
    o = i.find('origin'); xyz = np.zeros(3); rot = np.eye(3)
    if o is not None:
        xyz = np.fromstring(o.get('xyz', '0 0 0'), sep=' ')
        rot = Rotation.from_euler('xyz', np.fromstring(o.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    t = i.find('inertia'); I = np.zeros((3, 3))
    if t is not None:
        g = lambda k: float(t.get(k, 0))
        I = np.array([[g('ixx'), g('ixy'), g('ixz')], [g('ixy'), g('iyy'), g('iyz')], [g('ixz'), g('iyz'), g('izz')]])
    return float(i.find('mass').get('value')), xyz, rot @ I @ rot.T


class ArmDynamics:
    def __init__(self, urdf_text, side='left'):
        root = ET.fromstring(urdf_text)
        joints = {j.get('name'): j for j in root.findall('joint')}
        links = {l.get('name'): l for l in root.findall('link')}
        self.side = side
        self.names = [f'{side}_joint{i}' for i in range(1, 8)]
        self.chain = [joints[n] for n in self.names]
        self.axes_local = [np.fromstring(j.find('axis').get('xyz'), sep=' ') for j in self.chain]
        self.origins_local = [_origin(j) for j in self.chain]
        lim = [j.find('limit') for j in self.chain]
        self.lower = np.array([float(l.get('lower')) for l in lim]); self.upper = np.array([float(l.get('upper')) for l in lim])
        by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        r = np.eye(3); link = self.chain[0].find('parent').get('link')
        while link in by_child:
            r = _origin(by_child[link])[:3, :3] @ r; link = by_child[link].find('parent').get('link')
        self.gravity_root = r.T @ np.array([0.0, 0.0, -STANDARD_GRAVITY])
        self.bodies = []; self.missing = []
        for k, j in enumerate(self.chain):
            name = j.find('child').get('link'); ine = _inertial(links[name])
            if ine is None:
                self.missing.append(name); self.bodies.append(Body(k, 0.0, np.zeros(3), np.zeros((3, 3)), name))
            else:
                self.bodies.append(Body(k, ine[0], ine[1], ine[2], name))
        # 传感器、tool0、工具体相对 link7 的固定变换
        tool_fixed = _origin(joints[f'{side}_tool_fixed']) if f'{side}_tool_fixed' in joints else np.eye(4)
        if f'{side}_ft_sensor_fixed' in joints:
            self.sensor_in_link7 = tool_fixed @ _origin(joints[f'{side}_ft_sensor_fixed'])
        else:
            self.sensor_in_link7 = np.eye(4); self.sensor_in_link7[2, 3] = 0.0915
        self.tool0_in_link7 = _origin(joints[f'{side}_tool0_fixed'])
        self.distal = None      # 传感器之后的工具体：只在仿真“真值”里用，估计器不需要它
        if f'{side}_tool_link' in links and _inertial(links[f'{side}_tool_link']) is not None:
            m, c, I = _inertial(links[f'{side}_tool_link'])
            self.distal = Body(6, m, tool_fixed[:3, 3] + tool_fixed[:3, :3] @ c, tool_fixed[:3, :3] @ I @ tool_fixed[:3, :3].T, 'tool')

    def with_bodies(self, extra):
        """返回一个多带若干刚体的副本（仿真里用来构造与名义模型不同的“真实”手臂）。"""
        other = copy.copy(self); other.bodies = list(self.bodies) + list(extra)
        return other

    # ---- 运动学 ----
    def frames(self, q):
        """返回 (各连杆坐标系 4×4, 各关节原点, 各关节轴)，均在根坐标系。"""
        t = np.eye(4); T = []; o = []; a = []
        for k in range(7):
            t = t @ self.origins_local[k]
            o.append(t[:3, 3].copy()); a.append(t[:3, :3] @ self.axes_local[k])
            r = np.eye(4); r[:3, :3] = Rotation.from_rotvec(self.axes_local[k] * q[k]).as_matrix()
            t = t @ r; T.append(t.copy())
        return T, o, a

    def point_jacobian(self, q, joint, p_link, frames=None):
        """固连在第 joint 个关节之后的连杆上一点的 3×7 线速度雅可比，以及该点位置。"""
        T, o, a = frames or self.frames(q)
        p = T[joint][:3, 3] + T[joint][:3, :3] @ np.asarray(p_link, float)
        J = np.zeros((3, 7))
        for j in range(joint + 1): J[:, j] = np.cross(a[j], p - o[j])
        return J, p

    def sensor_jacobian(self, q, frames=None):
        """传感器原点的 6×7 雅可比和传感器姿态。"""
        T, o, a = frames or self.frames(q)
        Ts = T[6] @ self.sensor_in_link7; p = Ts[:3, 3]
        J = np.array([np.r_[np.cross(a[j], p - o[j]), a[j]] for j in range(7)]).T
        return J, Ts[:3, :3]

    def tool_jacobian(self, q, frames=None):
        """tool0 的 6×7 雅可比（与 ArmModel.fk 返回的一致）。"""
        T, o, a = frames or self.frames(q)
        p = (T[6] @ self.tool0_in_link7)[:3, 3]
        return np.array([np.r_[np.cross(a[j], p - o[j]), a[j]] for j in range(7)]).T

    def wrench_torque(self, q, wrench_sensor, frames=None):
        """J_sᵀ·w：把 sensor 系、以 sensor 原点为矩心的力旋量换成关节力矩。"""
        J, R = self.sensor_jacobian(q, frames)
        w = np.asarray(wrench_sensor, float)
        return J.T @ np.r_[R @ w[:3], R @ w[3:]]

    # ---- 重力 ----
    def gravity_regressor(self, q, frames=None):
        """Y(q)，使保持力矩 g(q) = Y·π，π 按刚体排列为 [m, m·cx, m·cy, m·cz]。"""
        T, o, a = frames or self.frames(q); g = self.gravity_root
        Y = np.zeros((7, 4 * len(self.bodies)))
        for i, b in enumerate(self.bodies):
            p = T[b.joint][:3, 3]; R = T[b.joint][:3, :3]
            for j in range(b.joint + 1):
                Y[j, 4 * i] = -a[j] @ np.cross(p - o[j], g)
                Y[j, 4 * i + 1:4 * i + 4] = -(R.T @ np.cross(g, a[j]))
        return Y

    def params(self):
        return np.concatenate([np.r_[b.mass, b.mass * b.com] for b in self.bodies])

    def gravity(self, q, params=None, frames=None):
        return self.gravity_regressor(q, frames) @ (self.params() if params is None else params)

    # ---- 惯性 ----
    def mass_matrix(self, q, frames=None, rotor_inertia=None):
        T, o, a = frames or self.frames(q); M = np.zeros((7, 7))
        for b in self.bodies:
            if b.mass <= 0: continue
            R = T[b.joint][:3, :3]; pc = T[b.joint][:3, 3] + R @ b.com
            Jv = np.zeros((3, 7)); Jw = np.zeros((3, 7))
            for j in range(b.joint + 1):
                Jv[:, j] = np.cross(a[j], pc - o[j]); Jw[:, j] = a[j]
            M += b.mass * Jv.T @ Jv + Jw.T @ (R @ b.inertia @ R.T) @ Jw
        if rotor_inertia is not None: M += np.diag(rotor_inertia)
        return M

    def kinetic_gradient(self, q, qd, h=1e-5):
        """n = ½·∂(q̇ᵀ·M(q)·q̇)/∂q，即 Cᵀ·q̇。动量观测器用它，不需要加速度。"""
        q = np.asarray(q, float); qd = np.asarray(qd, float); n = np.zeros(7)
        if not qd.any(): return n
        for k in range(7):
            d = np.zeros(7); d[k] = h
            n[k] = 0.5 * (qd @ self.mass_matrix(q + d) @ qd - qd @ self.mass_matrix(q - d) @ qd) / (2 * h)
        return n
