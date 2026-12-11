"""左臂关节链离线闭环仿真（不需要 ROS 和真机）。

    python3 sims/joint_chain_sim.py [输出目录]

仿真里的“真实手臂”与估计器手里的名义模型故意不同：
  - 连杆质量和质心与名义值相差 10%–30%；
  - 关节力矩通道有增益误差、零点、量化和抖动。
量化台阶和抖动幅度取自 2026-11-26 的真机静态快照；其余都是假设值。
控制器是按接口契约文字写的 FakeRolling，伺服按 15 ms 一阶滞后。通过这些仿真只说明逻辑自洽，不是实机验收。

流程与真机上的放行顺序一致：标定 → 写通道契约 → RESIDUAL 级采基线 → 冻结阈值 → 逐级放开。
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import sys
import tempfile

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path: sys.path.insert(0, str(ROOT))

from gen3_joint_admittance.admittance_engine import AdmittanceEngine, ArmChannel, ArmInput, EngineConfig, CANONICAL  # noqa: E402
from gen3_joint_admittance.arm_dynamics import ArmDynamics, Body  # noqa: E402
from gen3_joint_admittance.bias_tracker import BiasTracker, ToolModel  # noqa: E402
from gen3_joint_admittance.cartesian_admittance_core import AdmittanceParams, ArmModel  # noqa: E402
from gen3_joint_admittance.config import file_sha256, load_config  # noqa: E402
from gen3_joint_admittance.joint_admittance import ReactionManager, YieldParams  # noqa: E402
from gen3_joint_admittance.joint_chain import ChainInput  # noqa: E402
from gen3_joint_admittance.joint_contact_estimator import (LinkTorqueObserver, apply_params, bias_update_consistent,  # noqa: E402
                                                           calibration_to_contract, derive_thresholds, detectability,
                                                           fit_gravity, fit_scale, force_budget_thresholds,
                                                           forearm_reference_point, null_yield_estimate)
from gen3_joint_admittance.runtime_guard import ControlLease, Permit, Supervisor, Watchdog  # noqa: E402
from gen3_joint_admittance.sim_support import FakeRolling  # noqa: E402

FIX = ROOT / 'fixtures'
URDF_PATH = FIX / 'alfav3_mobile_1124_compat.urdf'
FALLBACK_PATH = FIX / 'unified_20261112_r2_robot_alfav3_mobile.urdf'
CONTRACT_PATH = FIX / 'channel_contract_v3_pdo_verified.json'
SIDE = 'left'; FRAME = 'left_ft_sensor_link'; SESSION = 'sim-session-1'
SENSOR = [2, 3, 4, 5]                                   # J3–J6
QUANTUM = {2: 1.217, 3: 1.203, 4: 0.740, 5: 0.275}      # N·m/计数，真机快照
JITTER = {2: 1.08, 3: 1.46, 4: 1.01, 5: 1.24}           # 位置计数抖动的标准差，真机快照
GAIN = {2: 1.05, 3: 0.96, 4: 1.03, 5: 0.98}             # 假设：通道增益误差
ZERO = {2: -3.0, 3: 1.5, 4: 2.8, 5: -1.8}               # 假设：通道零点，N·m
TCP_IN_SENSOR = np.array([0.0, 0.0, 0.1427])
BIAS = np.array([1.5, -2.0, 3.0, 0.05, -0.08, 0.02])    # 假设：LA77 零偏
HARD_FORCE_N = 50.0                                     # 二级阈值的力预算（候选值，待确认）


class World:
    """仿真用的全局量：名义模型、真实模型、几何。"""
    def __init__(self, seed=7):
        self.rng = np.random.default_rng(seed)
        self.urdf = URDF_PATH.read_text(encoding='utf-8')
        home = yaml.safe_load((FIX / 'home.yaml').read_text(encoding='utf-8'))['positions']
        self.Q0 = {n: float(home[n]) for n in CANONICAL}
        self.order = [f'right_joint{i}' for i in range(1, 8)] + [f'left_joint{i}' for i in range(1, 8)]
        self.workdir = Path(tempfile.mkdtemp(prefix='joint_chain_sim_'))
        self.base = self._write_config('base', evidence=None)
        loaded = load_config(self.base)
        self.nom = loaded.dyn                                        # 名义模型：新版总装 + unified 模型的腕部连杆
        self.q_home = np.array([self.Q0[n] for n in self.nom.names])
        # 真实手臂：前四个连杆的质量和质心各有偏差，腕部三个连杆比名义值重 30%
        scale = [1.0, 1.0, 0.9, 1.12, 1.3, 1.3, 1.3]; shift = [0, 0, 0.004, -0.006, 0.01, 0.002, 0.004]
        truth = self.nom.with_bodies([])
        truth.bodies = [Body(b.joint, b.mass * s, b.com + np.array([0, d, d]), b.inertia * s, b.name)
                        for b, s, d in zip(self.nom.bodies, scale, shift)]
        self.truth = truth
        z = self.nom.sensor_in_link7[2, 3]
        self.tool = ToolModel(self.nom.distal.mass, self.nom.distal.com - np.array([0, 0, z]))   # 质心换到 sensor 系
        self.report = {}

    # ---------------------------------------------------------------- 配置文件
    def _write_config(self, name, evidence, contract=None, gravity_params=None, permit_cap='NONE', null_yield=False,
                      min_valid_samples=16, yield_params=None):
        contract_path = CONTRACT_PATH if contract is None else contract
        ev = evidence if evidence is not None else {}
        cfg = {
            'schema_version': 1, 'side': SIDE,
            'model': {'urdf': str(URDF_PATH), 'urdf_sha256': file_sha256(URDF_PATH), 'wrench_frame': FRAME,
                      'inertial_fallback': {'urdf': str(FALLBACK_PATH), 'urdf_sha256': file_sha256(FALLBACK_PATH),
                                            'links': ['left_link5', 'left_link6', 'left_link7'], 'source': 'unified-20261112-r2'},
                      'gravity_params': None if gravity_params is None else [float(v) for v in gravity_params],
                      'gravity_params_source': None if gravity_params is None else 'SIM-B2'},
            'channel_contract': {'path': str(contract_path), 'sha256': file_sha256(contract_path)},
            'timing': {'nominal_period_s': 0.02, 'max_age_s': 0.05, 'future_tolerance_s': 0.005, 'max_gap_s': 0.05,
                       'wrench_sync_tolerance_s': 0.002, 'min_valid_samples': min_valid_samples, 'stuck_timeout_s': 2.0,
                       'health_latch_cycles': 25},
            'observer': {'gain_rad_s': 15.0},
            'regimes': {'static_velocity_rad_s': 0.01, 'low_speed_velocity_rad_s': 0.2},
            'detector': {'t2_ratio': 3.0, 'off_ratio': 0.6, 'debounce': 2, 'load_coef': 0.03, 'wrist_on_N': 6.0, 'wrist_off_N': 4.0},
            'validity': {'q_min_rad': None, 'q_max_rad': None, 'temperature_range_c': None},
            'evidence': ev,
            'response': {'null_yield_admitted': null_yield, 'permit_cap': permit_cap, 'yield': yield_params or {}},
        }
        path = self.workdir / f'{name}.json'
        path.write_text(json.dumps(cfg, ensure_ascii=False, indent=1), encoding='utf-8')
        return path

    def write_contract(self, fields):
        """把标定结果写成一份新的通道契约（仿真里“验收通过”由留出姿态的残差决定）。"""
        payload = json.loads(CONTRACT_PATH.read_text(encoding='utf-8'))
        for j in SENSOR:
            axis = payload['axes'][f'left_joint{j + 1}']
            axis.update(fields[j]); axis.update(calibration_accepted=True, independent_validation_passed=True,
                                                source_version='SIM-B1-B2')
        path = self.workdir / 'contract_calibrated.json'
        path.write_text(json.dumps(payload, ensure_ascii=False, indent=1), encoding='utf-8')
        return path

    def evidence(self, level, thresholds=None, samples_per_block=20):
        out = {}
        for j in SENSOR:
            e = dict(in_scope=True, max_level=level)
            if thresholds is not None:
                e.update(block_average_verified=True, sample_rate_hz=1000.0, samples_per_block=samples_per_block,
                         resolution_nm=QUANTUM[j], baseline_report='SIM-C', shadow_report='SIM-D',
                         stop_test_report='SIM-H', yield_test_report='SIM-G',
                         thresholds={k: [float(v[0][j]), float(v[1][j])] for k, v in thresholds.items()})
            out[f'left_joint{j + 1}'] = e
        return out

    # ---------------------------------------------------------------- 物理量
    def tool_wrench(self, q, frames, f_tool=None, payload=0.0):
        """传感器之后的部分作用在手臂上的力旋量（sensor 系，无零偏）。"""
        rs = self.truth.sensor_jacobian(q, frames)[1]; g = rs.T @ self.truth.gravity_root
        w = self.tool.gravity_wrench(g)
        if payload: w = w + ToolModel(payload, np.array([0, 0, 0.30])).gravity_wrench(g)
        if f_tool is not None:
            f = rs.T @ np.asarray(f_tool, float); w = w + np.r_[f, np.cross(TCP_IN_SENSOR, f)]
        return w

    def raw_torque(self, tau_true, n=1):
        """n 个 1 kHz 原始样本（mN·m），没有通道的关节为 NaN。"""
        out = np.full((n, 7), np.nan)
        for j in SENSOR:
            counts = np.round((tau_true[j] * GAIN[j] + ZERO[j]) / QUANTUM[j] + self.rng.normal(0, JITTER[j], n))
            out[:, j] = counts * QUANTUM[j] * 1000.0
        return out

    def measure_static(self, q, f_tool=None, n=500):
        fr = self.truth.frames(q); w = self.tool_wrench(q, fr, f_tool)
        tau = self.truth.gravity(q, frames=fr) - self.truth.wrench_torque(q, w, fr)
        wm = w + np.r_[self.rng.normal(0, 0.15 / np.sqrt(n / 2), 3), self.rng.normal(0, 0.01 / np.sqrt(n / 2), 3)]
        return self.raw_torque(tau, n).mean(axis=0), wm

    def random_pose(self, spread=np.deg2rad([35, 30, 40, 35, 60, 40, 90])):
        q = self.q_home + self.rng.uniform(-1, 1, 7) * spread
        return np.clip(q, self.nom.lower + 0.1, self.nom.upper - 0.1)

    def note(self, key, value):
        def plain(v):
            if isinstance(v, (np.floating, np.integer)): return v.item()
            if isinstance(v, (list, tuple)): return [plain(x) for x in v]
            return v
        self.report[key] = plain(value)


# ------------------------------------------------------------------ A 模型与观测器
def model_tests(W: World):
    nom, truth = W.nom, W.truth
    q = W.random_pose(); assert np.allclose(nom.gravity_regressor(q) @ nom.params(), nom.gravity(q))
    W.note('A 名义模型里仍然缺质量的连杆', ', '.join(nom.missing) or '无（腕部三个连杆取自 unified-20261112-r2）')
    W.note('A 回零姿态下名义重力力矩 J3–J6', np.round(nom.gravity(W.q_home)[2:6], 2).tolist())
    W.note('A 同姿态仿真里“真实”重力力矩 J3–J6', np.round(truth.gravity(W.q_home)[2:6], 2).tolist())
    # 动量观测器：沿平滑轨迹用逆动力学造关节力矩，中途加入已知外力矩；周期带 ±30% 抖动并丢一帧
    obs = LinkTorqueObserver(truth, np.ones(7, bool), 15.0)
    ext = np.array([0, 0, 5.0, -4.0, 2.0, 1.0, 0]); err = []; w0 = np.zeros(6); t = 0.0; k = 0
    traj = lambda t: W.q_home + np.deg2rad([8, 6, 10, 12, 15, 10, 20]) * np.sin(2 * np.pi * 0.15 * t + np.arange(7))
    def momentum(t):
        h = 1e-4; q = traj(t); qd = (traj(t + h) - traj(t - h)) / (2 * h)
        return truth.mass_matrix(q) @ qd, q, qd
    while t < 8.0:
        dt = 0.02 * W.rng.uniform(0.7, 1.3) if k != 150 else 0.04; t += dt; k += 1; h = 1e-3
        p1, _, _ = momentum(t + h); p0, _, _ = momentum(t - h); _, q, qd = momentum(t)
        e = ext if t >= 3.0 else np.zeros(7)
        tau = (p1 - p0) / (2 * h) - truth.kinetic_gradient(q, qd) + truth.gravity(q) - e
        r = obs.update(q, qd, tau, w0, dt)
        if t >= 3.5: err.append(np.abs(r - e).max())
        elif 1.0 < t < 3.0: err.append(np.abs(r).max())
    W.note('A 观测器沿运动轨迹的最大误差 N·m（周期抖动 ±30%，丢一帧）', round(float(max(err)), 4)); assert max(err) < 0.25
    # 启动时已经存在的外力矩：第一帧就应当给出
    obs = LinkTorqueObserver(truth, np.ones(7, bool), 15.0); q = W.q_home
    r = obs.update(q, np.zeros(7), truth.gravity(q) - ext, w0, 0.02)
    W.note('A 启动时已有外力矩 第一帧的估计误差 N·m', round(float(np.abs(r - ext).max()), 6)); assert np.abs(r - ext).max() < 1e-6


# ------------------------------------------------------------------ B 标定 → 通道契约
def calibration(W: World):
    nom = W.nom
    d_raw = []; d_ref = []
    for q in [W.q_home, W.random_pose(), W.random_pose()]:
        r0, w0 = W.measure_static(q)
        for _ in range(8):
            f = W.rng.normal(size=3); f = 30.0 * f / np.linalg.norm(f)
            r1, w1 = W.measure_static(q, f_tool=f)
            d_raw.append(r1 - r0); d_ref.append(-nom.wrench_torque(q, w1 - w0))
    slope, r2 = fit_scale(d_raw, d_ref)
    W.note('B1 标定出的比例 ×1000（J3–J6）', np.round(slope[SENSOR] * 1000, 3).tolist())
    W.note('B1 真值 1/增益', [round(1 / GAIN[j], 3) for j in SENSOR])
    W.note('B1 决定系数', np.round(r2[SENSOR], 4).tolist())
    assert all(abs(slope[j] * 1000 * GAIN[j] - 1) < 0.03 for j in SENSOR)
    usable = np.zeros(7, bool); usable[SENSOR] = True
    def collect(n):
        P = [W.random_pose() for _ in range(n)]; M = [W.measure_static(q) for q in P]
        return np.array(P), np.array([m[0] for m in M]) * slope, np.array([m[1] for m in M])
    P, T, Wm = collect(16); fit = fit_gravity(nom, P, T, Wm, usable)
    cal = apply_params(nom, fit['params'])
    Pv, Tv, Wv = collect(8)
    pred = np.array([cal.gravity(q) - cal.wrench_torque(q, w) for q, w in zip(Pv, Wv)]) + np.where(usable, fit['zero'], 0)
    before = np.array([nom.gravity(q) - nom.wrench_torque(q, w) for q, w in zip(Pv, Wv)])
    rms = np.sqrt(np.mean((Tv - pred)[:, SENSOR] ** 2, axis=0))
    W.note('B2 标定前 新姿态残差均方根 N·m（J3–J6）', np.round(np.sqrt(np.mean((Tv - before)[:, SENSOR] ** 2, axis=0)), 2).tolist())
    W.note('B2 标定后 新姿态残差均方根 N·m（J3–J6）', np.round(rms, 3).tolist())
    W.note('B2 标定出的零点 N·m', np.round(fit['zero'][SENSOR], 2).tolist())
    W.note('B2 零点真值（零点 ÷ 增益）', [round(ZERO[j] / GAIN[j], 2) for j in SENSOR])
    assert np.all(rms < 0.35)
    fields = calibration_to_contract(slope, fit['zero'])
    W.note('B3 写入通道契约的字段（J4）', {k: round(v, 6) if isinstance(v, float) else v for k, v in fields[3].items()})
    contract = W.write_contract(fields)
    # 用通道契约换算，与真值比较一个新姿态
    from gen3_joint_admittance.channel_contract import load_contract
    ch = load_contract(contract); q = W.random_pose(); raw, w = W.measure_static(q)
    fr = W.truth.frames(q); true = W.truth.gravity(q, frames=fr) - W.truth.wrench_torque(q, W.tool_wrench(q, fr), fr)
    conv = np.array([ch[f'left_joint{j + 1}'].convert(float(raw[j])) for j in SENSOR])
    W.note('B3 契约换算值 − 真实关节力矩 N·m（J3–J6，新姿态）', np.round(conv - true[SENSOR], 3).tolist())
    assert np.all(np.abs(conv - true[SENSOR]) < 0.4)
    return cal, contract, fit['params']


# ------------------------------------------------------------------ 闭环仿真
def run(W: World, seconds, config_path, link_force=None, tool_force=None, payload=0.0, compliant=False,
        conditioner='block', torque_dropout=None, lease_until=None, lease_permit=Permit.NULL_YIELD, jitter=False,
        runtime_hash=None, bias_error=None, averaging_lag=None):
    """单臂闭环仿真。返回 (引擎, 控制器, 50 Hz 日志, 关节链, 监督器)。
    lease_until：操作者的心跳在这个时刻之后停止（模拟控制权丢失）；None 表示一直续期。
    averaging_lag：None 时把块平均值的真实时间中心告诉关节链；给一个数则强行用它（0 就是不做时间对齐，用来对照）。"""
    loaded = load_config(config_path); chain = loaded.build_chain(); nom, truth = W.nom, W.truth
    p = AdmittanceParams(tcp_speed_m_s=0.05, damping_Ns_m=300.0, tcp_accel_m_s2=0.5)
    cfg = EngineConfig(joint_accel_rad_s2=np.deg2rad(25 if compliant else 1))
    model = ArmModel(W.urdf, SIDE, joint_speed_deg_s=6.0)
    bias = BIAS + (0 if bias_error is None else np.asarray(bias_error, float))      # 两条链用的是同一份零偏
    arm = ArmChannel(model, BiasTracker(W.tool, bias), p)
    if payload: arm.set_payload(payload, [0, 0, 0.30], cfg.payload_force_margin_N)
    eng = AdmittanceEngine({SIDE: arm}, W.order, lambda pts: True, cfg)
    q_ctrl = np.array([W.Q0[n] for n in W.order]); ctl = FakeRolling(q_ctrl); armed = False
    lease = ControlLease(); lease.grant('sim-operator', SIDE, lease_permit, ctl.epoch, 0.0, 0.5, cartesian=compliant)
    dog = Watchdog({'chain': 0.1, 'collision': 0.2, 'controller': 0.2})
    sup = Supervisor(SIDE, lease, dog, loaded.permit_cap)
    li = [W.order.index(n) for n in nom.names]; ri = [W.order.index(f'right_joint{i}') for i in range(1, 8)]
    q = q_ctrl.copy(); dt = 1e-3; tau_servo = 0.015; T = p.period_s
    tool0 = model.fk(q[li])[0]; reaction = None; wrist_ext = 0.0; permit = Permit.NONE; decision = None
    tq = []; tq_t = []; truth_t = 0.0; wq_engine = []; wq_est = []; log = []; view = ctl.view(0.0); view_t = 0.0
    next_tick = 0.0; q_hist = [q[li].copy()] * 3; tau_true = None; w_true = None; M = truth.mass_matrix(q[li])
    contact = None; next_chain = 0.02; frame = 0; batches_after_fallback = 0; published = 0
    model_hash = runtime_hash or loaded.lock.urdf_sha256
    for k in range(int(round(seconds / dt))):
        t = k * dt
        cmd, _ = ctl.command(t); q = q + (cmd - q) * (dt / tau_servo); ctl.step(t); ql = q[li]
        if k % 20 == 0: view = ctl.view(0.0); view_t = t; dog.feed('controller', t)
        if k % 4 == 0:                                         # 250 Hz 更新真实力矩
            q_hist = [q_hist[1], q_hist[2], ql.copy()]
            qdd = (q_hist[2] - 2 * q_hist[1] + q_hist[0]) / (4 * dt) ** 2
            fr = truth.frames(ql); tau_ext = np.zeros(7); contact = None
            if link_force is not None:
                joint, p_link = link_force['point']; Jc, pc = truth.point_jacobian(ql, joint, p_link, fr)
                F = np.asarray(link_force['force'](t, pc), float); tau_ext = Jc.T @ F; contact = (pc, F)
            w_true = W.tool_wrench(ql, fr, tool_force(t) if tool_force else None, payload)
            if k % 20 == 0: M = truth.mass_matrix(ql, fr)
            tau_true = truth.gravity(ql, frames=fr) + M @ qdd - truth.wrench_torque(ql, w_true, fr) - tau_ext
            truth_t = t                                        # 这组力矩和腕力对应的时刻；之后的 3 ms 沿用它
        sample = W.raw_torque(tau_true)[0]
        if torque_dropout and torque_dropout[0] <= t < torque_dropout[1]: sample = np.full(7, np.nan)
        tq.append(sample); tq_t.append(truth_t)
        if k % 2 == 0:
            s = BIAS + w_true + np.r_[W.rng.normal(0, 0.15, 3), W.rng.normal(0, 0.01, 3)]
            wq_engine.append(s); wq_est.append(s)
        if t + dt >= next_chain - 1e-9:                        # 关节链，名义 50 Hz
            frame += 1; step = 0.02
            if jitter: step = 0.02 * W.rng.uniform(0.85, 1.3) if frame % 90 else 0.04     # 周期在 17–26 ms 之间抖动，每 90 帧丢一帧
            next_chain += step
            block = np.array(tq); tq = []
            raw = np.mean(block, axis=0) if conditioner == 'block' else block[-1]
            counts = np.where(np.isfinite(block).all(axis=0), len(block) if conditioner == 'block' else 1, 0)
            stamp = t + dt
            # 平均值的时间中心比块末的关节位置早多少：块平均时是各样本所对应时刻的平均，单点取样时是最后一个样本的年龄。
            # 真机上这个数是（样本数 − 1）÷ 2 个采样周期；这里力矩真值每 4 ms 才更新一次，所以按实际时刻算。
            lag = t - (float(np.mean(tq_t)) if conditioner == 'block' else tq_t[-1]); tq_t = []
            if averaging_lag is not None: lag = float(averaging_lag)
            wrench_now = np.mean(wq_est, axis=0) if conditioner == 'block' else wq_est[-1]     # 腕力与力矩用同一种取法
            inp = ChainInput(stamp, SESSION, ql.copy(), raw, counts, wrench_now, stamp, FRAME, bias, True,
                             wrist_ext, model_hash, averaging_lag_s=lag)
            wq_est = []
            reaction, js = chain.update(inp, stamp + 0.002, permit); dog.feed('chain', t)
            pose = model.fk(ql)[0]; d = js['detection']
            log.append(dict(t=stamp, mode=reaction.mode, state=js['state'], reason=js['reason'], regime=js['regime'],
                            level=None if d is None else d['level'], farthest=None if d is None else d['farthest'],
                            r=None if js['residual'] is None else js['residual'].copy(), scale=reaction.speed_scale,
                            permit=permit.name, sup=None if decision is None else decision.state,
                            tcp=np.linalg.norm(pose[:3, 3] - tool0[:3, 3]),
                            rot=np.linalg.norm(Rotation.from_matrix(pose[:3, :3] @ tool0[:3, :3].T).as_rotvec()),
                            contact=None if contact is None else contact[0].copy(),
                            force=0.0 if contact is None else float(np.linalg.norm(contact[1])), q=ql.copy(),
                            info=dict(reaction.info), status=js))
        if t >= next_tick - 1e-9:                              # 引擎，30 Hz
            next_tick += T; dog.feed('collision', t)
            if lease_until is None or t < lease_until: lease.renew('sim-operator', t)
            decision = sup.evaluate(t, view.epoch, loaded.lock.verify(model_hash, loaded.loaded_urdf_sha256, loaded.loaded_contract_sha256),
                                    chain_valid=bool(log) and log[-1]['state'] != 'UNKNOWN')
            permit = decision.permit
            if decision.state == 'ACTIVE' and not armed:           # 监督器放行之后才接管；SHADOW 状态下引擎不 arm、不发批次
                eng.arm(ctl.epoch, ctl.last_sequence, W.Q0, t); armed = True
            if not armed:
                wq_engine = []; continue
            arms = {SIDE: ArmInput(ql.copy(), 0.001, np.array(wq_engine) if wq_engine else np.zeros((0, 6)), 0.002,
                                   reaction if permit >= Permit.PAUSE_STOP else None),
                    'right': ArmInput(q[ri].copy(), 0.001, np.zeros((0, 6)), 0.0)}
            wq_engine = []
            v = ctl.view(t - view_t); v.__dict__.update({a: getattr(view, a) for a in
                                                        ('epoch', 'last_sequence', 'last_accepted', 'holding', 'stop_none', 'completed')})
            batch, st = eng.tick(t, arms, v, compliant=compliant and decision.cartesian and t > 0.2 and not decision.finalize,
                                 finalize=decision.finalize)
            if st['arms'].get(SIDE): wrist_ext = float(np.linalg.norm(st['arms'][SIDE]['force']))
            if batch is not None and decision.publish and eng.confirm_publish(t + 0.002):
                ctl.receive(batch, t + 0.002); published += 1
                if decision.state == 'FALLBACK' and not batch['final']: batches_after_fallback += 1
    eng.batches_after_fallback = batches_after_fallback; eng.published = published
    return eng, ctl, log, chain, sup


def sequence(log):
    seq = []
    for l in log:
        if not seq or seq[-1] != l['mode']: seq.append(l['mode'])
    return seq


def first_time(log, cond, t0):
    hit = next((l for l in log if l['t'] >= t0 and cond(l)), None)
    return None if hit is None else round((hit['t'] - t0) * 1e3)


def along(log, d):
    """受力点沿 d 方向的位移（mm），正值表示顺着力的方向让开。"""
    return float((log[-1]['contact'] - log[0]['contact']) @ d) * 1e3


def geometry(W: World, dyn):
    T, o, a = dyn.frames(W.q_home); mid = forearm_reference_point(dyn)
    axis = (o[4] - o[3]) / np.linalg.norm(o[4] - o[3])
    nvec = np.linalg.svd(dyn.tool_jacobian(W.q_home))[2][-1]
    v = dyn.point_jacobian(W.q_home, 3, mid)[0] @ nvec
    swivel = v - axis * (v @ axis); swivel /= np.linalg.norm(swivel)
    return dict(mid=mid, axis=axis, swivel=swivel, bend=np.cross(axis, swivel), length=float(np.linalg.norm(o[4] - o[3])),
                frames=(T, o, a))


def closed_loop(W: World, cal, contract, params):
    note = W.note; truth = W.truth; q_home = W.q_home
    # C 基线：RESIDUAL 级（有比例、零点，没有阈值）只出残差。先静止，再手推工具来回各 3 s
    push_tool = lambda t: [12, 0, 0] if 5.0 <= t < 8.0 else [-12, 0, 0] if 8.0 <= t < 11.0 else [0, 0, 0]
    thr = {}
    for mode, n_min in (('block', 16), ('single', 1)):
        base_cfg = W._write_config(f'residual_{mode}', W.evidence('RESIDUAL'), contract, params, min_valid_samples=n_min)
        eng, ctl, log, chain, _ = run(W, 12.5, base_cfg, tool_force=push_tool, compliant=True, conditioner=mode)
        assert eng.fault is None and {l['reason'] for l in log[2:]} <= {'THRESHOLDS_NOT_ADMITTED', 'VELOCITY_OUT_OF_SCOPE'}
        rows = [l for l in log if l['t'] > 1.0 and l['r'] is not None]
        t2 = force_budget_thresholds(cal, q_home, HARD_FORCE_N)
        out = {}
        for regime in ('STATIC', 'LOW_SPEED'):
            base = np.array([l['r'] for l in rows if l['regime'] == regime])
            t1 = derive_thresholds(base); out[regime] = (t1, np.fmax(t2, 3.0 * t1))
            note(f'C 一级阈值 N·m（{mode}，{regime}，{len(base)} 个样本，J3–J6）', np.round(t1[SENSOR], 2).tolist())
        thr[mode] = out
        if mode == 'block':
            note('C 基线期间各周期的结论', sorted({l['reason'] for l in log[2:]}))
            note('C 基线期间 TCP 最大位移 mm', round(max(l['tcp'] for l in log) * 1e3, 1))
    note(f'C 二级阈值 N·m（力预算 {HARD_FORCE_N:.0f} N × 参考力臂，J3–J6）', np.round(thr['block']['STATIC'][1][SENSOR], 2).tolist())
    T1 = thr['block']['STATIC'][0]
    def config(name, level='YIELD', permit='NULL_YIELD', null=True, mode='block', yield_params=None):
        return W._write_config(name, W.evidence(level, thr[mode], 20 if mode == 'block' else 1), contract, params, permit, null,
                               16 if mode == 'block' else 1, yield_params)
    full = config('full'); g = geometry(W, cal); mid = g['mid']; forearm = (3, mid)
    note('D 前臂长度 m', round(g['length'], 3))

    # D 只做影子检测（SHADOW 级）：缓慢加力，记录检出时的力；确认没有任何动作
    for mode in ('block', 'single'):
        shadow = config(f'shadow_{mode}', level='SHADOW', mode=mode)
        ramp = dict(point=forearm, force=lambda t, pc: g['bend'] * max(0.0, (t - 1.0) * 10.0))
        eng, ctl, log, chain, _ = run(W, 5.0, shadow, link_force=ramp, conditioner=mode)
        hit = next((l for l in log if l['level']), None)
        pred = detectability(cal, q_home, 3, mid, g['bend'], thr[mode]['STATIC'][0])
        note(f'D 前臂中点沿弯肘方向缓慢加力 检出时的力 N（{mode}）', None if hit is None else round(hit['force'], 1))
        note(f'D 按力臂预测的最小可检测力 N（{mode}，不含负载余量和检测延时）', round(pred[1], 1))
        assert hit is not None and set(sequence(log)) == {'NONE'} and float(np.max(np.abs(log[-1]['q'] - q_home))) < 1e-4
        if mode == 'block':
            assert hit['state'] == 'LINK' and hit['farthest'] == 4
            note('D 影子级的判定 / 动作', [f"{hit['state']}，最远越限关节 J{hit['farthest']}", sequence(log)])
    watch = config('pause_only', level='PAUSE_STOP', permit='PAUSE_STOP')
    step = dict(point=forearm, force=lambda t, pc: g['bend'] * (30.0 if t >= 1.0 else 0.0))
    eng, ctl, log, _, _ = run(W, 2.0, watch, link_force=step)
    note('D 30 N 阶跃 从加力到检出的时间 ms', first_time(log, lambda l: l['level'] and l['level'] >= 1, 1.0))

    # E 推工具：腕部传感器看到接触，连杆残差保持很小，与负载无关（F0）
    for payload in (0.0, 20.0):
        eng, ctl, log, _, _ = run(W, 5.0, full, tool_force=lambda t: [0, 25, 0] if 1 <= t < 4 else [0, 0, 0], payload=payload)
        seg = [l for l in log if 1.5 < l['t'] < 3.8]
        z = max(np.nanmax(np.abs(l['r'][SENSOR]) / T1[SENSOR]) for l in seg)
        note(f'E 推工具 25 N（负载 {payload:.0f} kg）判定', sorted({l['state'] for l in seg}))
        note(f'E 负载 {payload:.0f} kg 时 连杆残差 ÷ 一级阈值 的最大值', round(float(z), 2))
        assert {l['state'] for l in seg} == {'END'} and all(l['mode'] == 'NONE' for l in log)

    # F 让肘：斜着推前臂（让肘方向为主，带 25° 的弯肘分量，两个方向各一次；第二次加上周期抖动和丢帧）
    for sign, jit in ((1.0, False), (-1.0, True)):
        d = sign * (np.cos(np.deg2rad(25)) * g['swivel'] + np.sin(np.deg2rad(25)) * g['bend'])
        push = dict(point=forearm, force=lambda t, pc: d * (30.0 if 1.0 <= t < 4.0 else 0.0))
        eng, ctl, log, _, _ = run(W, 6.0, full, link_force=push, jitter=jit)
        tag = '正向' if sign > 0 else '反向，周期在 17–26 ms 间抖动并丢帧'
        note(f'F 斜推前臂 30 N 共 3 s（{tag}）：响应顺序', sequence(log))
        note(f'F {tag}：受力点顺着力让开 mm / TCP 最大位置偏差 mm / 姿态偏差 deg',
             [round(along(log, d), 1), round(max(l['tcp'] for l in log) * 1e3, 3), round(float(np.rad2deg(max(l['rot'] for l in log))), 4)])
        if sign > 0:
            note('F 从加力到给出让肘指令的时间 ms', first_time(log, lambda l: l['mode'] == 'NULL_YIELD', 1.0))
            note('F 从加力到受力点实际移动 0.1 mm 的时间 ms', first_time(log, lambda l: (l['contact'] - log[0]['contact']) @ d > 1e-4, 1.0))
            note('F 肘部摆动量（零空间坐标）deg', round(max(abs(l['info'].get('null_travel_deg', 0.0)) for l in log), 1))
        still = np.linalg.norm(log[-1]['q'] - log[-10]['q']) / 0.18; modes = set(sequence(log))
        assert 'NULL_YIELD' in modes and modes <= {'NONE', 'PAUSE', 'NULL_YIELD'} and sequence(log)[-1] == 'NONE'
        assert along(log, d) > 5 and max(l['tcp'] for l in log) < 1e-3 and still < 1e-4 and eng.fault is None
    # F2 只沿让肘方向推（只有 J3 有响应）：分不清是前臂还是肘部壳体，不让肘，走暂停 → 关节退让
    pure = dict(point=forearm, force=lambda t, pc: g['swivel'] * (30.0 if 1.0 <= t < 4.0 else 0.0))
    eng, ctl, log, _, _ = run(W, 6.0, full, link_force=pure)
    note('F2 只沿让肘方向推前臂 30 N：响应顺序 / 最远越限关节', [sequence(log), sorted({l['farthest'] for l in log if l['farthest']})])
    assert 'NULL_YIELD' not in sequence(log) and 'JOINT_YIELD' in sequence(log) and along(log, g['swivel']) > 2 and eng.fault is None
    # F3 让肘没有单独准入时（配置里 null_yield_admitted 为假）：同样的斜推走暂停 → 关节退让
    d = np.cos(np.deg2rad(25)) * g['swivel'] + np.sin(np.deg2rad(25)) * g['bend']
    push = dict(point=forearm, force=lambda t, pc: d * (30.0 if 1.0 <= t < 4.0 else 0.0))
    eng, ctl, log, _, _ = run(W, 6.0, config('no_null', null=False), link_force=push)
    note('F3 让肘未准入时斜推前臂 30 N：响应顺序', sequence(log)); assert 'NULL_YIELD' not in sequence(log) and 'JOINT_YIELD' in sequence(log)

    # G1 沿弯肘方向持续推：暂停 → 关节退让 → 退到上限仍有接触 → 停止并锁存
    hold = dict(point=forearm, force=lambda t, pc: g['bend'] * (30.0 if t >= 1.0 else 0.0))
    eng, ctl, log, chain, _ = run(W, 8.0, full, link_force=hold)
    note('G1 沿弯肘方向持续推 30 N：响应顺序 / 停止原因', [sequence(log), log[-1]['info'].get('stop_reason')])
    note('G1 最大退让角 deg / 受力点顺着力让开 mm',
         [round(float(np.rad2deg(np.max(np.abs(log[-1]['q'] - q_home)))), 2), round(along(log, g['bend']), 1)])
    assert sequence(log) == ['NONE', 'PAUSE', 'JOINT_YIELD', 'STOP'] and eng.fault is None
    chain.manager.clear_stop(); assert chain.manager.mode == 'NONE'

    # G2/G3 弹性障碍：40 N 走“先暂停再退让”，80 N 超过力预算直接退让
    p0 = truth.point_jacobian(q_home, 3, mid)[1]
    def spring(depth, d, origin, k=5000.0):
        return lambda t, pc: d * k * max(0.0, (depth if t >= 1.0 else 0.0) - float((pc - origin) @ d))
    for name, depth in (('G2', 0.008), ('G3', 0.016)):
        eng, ctl, log, _, _ = run(W, 6.0, full, link_force=dict(point=forearm, force=spring(depth, g['bend'], p0)))
        peak = max(l['force'] for l in log); delay = first_time(log, lambda l: l['mode'] == 'JOINT_YIELD', 1.0)
        note(f'{name} 弹性障碍（压入 {depth * 1e3:.0f} mm，5 N/mm）：响应顺序', sequence(log))
        note(f'{name} 最大接触力 → 结束时接触力 N', [round(peak, 1), round(log[-1]['force'], 1)])
        note(f'{name} 从接触到给出退让指令 ms / 到接触力下降 5% ms', [delay, first_time(log, lambda l: l['force'] < 0.95 * peak, 1.02)])
        assert sequence(log)[-1] == 'NONE' and 'JOINT_YIELD' in sequence(log) and 'STOP' not in sequence(log)
        assert log[-1]['force'] < 6.0 and eng.fault is None and (delay >= 900 if name == 'G2' else delay <= 200)

    # G4 肘部背面的切向弹性接触：只有 J3 有响应，不让肘；力臂只有 70 mm
    T, o, a = g['frames']; back = T[2][:3, :3].T @ (o[3] - 0.07 * g['axis'] - T[2][:3, 3]); pb = truth.point_jacobian(q_home, 2, back)[1]
    for depth, stops in ((0.005, False), (0.008, True)):
        eng, ctl, log, _, _ = run(W, 8.0, full, link_force=dict(point=(2, back), force=spring(depth, g['swivel'], pb)))
        note(f'G4 肘部背面切向弹性接触（压入 {depth * 1e3:.0f} mm）：响应顺序', sequence(log))
        note(f'G4 压入 {depth * 1e3:.0f} mm：最大接触力 → 结束时接触力 N / J3 退让角 deg / TCP 位置偏差 mm',
             [round(max(l['force'] for l in log), 1), round(log[-1]['force'], 1),
              round(float(np.rad2deg(abs(log[-1]['q'][2] - q_home[2]))), 2), round(max(l['tcp'] for l in log) * 1e3, 1)])
        assert 'NULL_YIELD' not in sequence(log) and 'JOINT_YIELD' in sequence(log) and ('STOP' in sequence(log)) == stops
        assert log[-1]['force'] < 12.0 and eng.fault is None
    # G5 靠近腕部的前臂接触：让肘时受力点几乎不动 → 放弃让肘 → 关节退让
    near = (3, 0.95 * cal.origins_local[4][:3, 3]); pn = truth.point_jacobian(q_home, 3, near[1])[1]
    d = np.cos(np.deg2rad(30)) * g['swivel'] + np.sin(np.deg2rad(30)) * g['bend']
    eng, ctl, log, _, _ = run(W, 9.0, full, link_force=dict(point=near, force=spring(0.004, d, pn)))
    seq = sequence(log)
    note('G5 靠近腕部的前臂弹性接触 20 N：响应顺序 / 放弃让肘的原因',
         [seq, next((l['info'].get('null_blocked') for l in log if l['info'].get('null_blocked')), None)])
    assert 'NULL_YIELD' in seq and 'JOINT_YIELD' in seq and seq.index('NULL_YIELD') < seq.index('JOINT_YIELD')
    assert seq[-1] == 'NONE' and 'STOP' not in seq and eng.fault is None and max(l['force'] for l in log) < 32.0

    # H1 末端和连杆同时有接触：暂停，持续不解除则停止（不做任何退让）
    both = dict(point=forearm, force=lambda t, pc: g['bend'] * (30.0 if t >= 2.0 else 0.0))
    eng, ctl, log, _, _ = run(W, 5.0, full, link_force=both, tool_force=lambda t: [0, 25, 0] if t >= 1 else [0, 0, 0])
    note('H1 推工具 25 N 的同时前臂受力 30 N：响应顺序 / 停止原因', [sequence(log), log[-1]['info'].get('stop_reason')])
    assert sequence(log) == ['NONE', 'PAUSE', 'STOP'] and {l['state'] for l in log if l['t'] > 2.5} == {'BOTH'}
    # H2 关节只准入到 PAUSE_STOP：暂停后直接停，手臂不动
    eng, ctl, log, _, _ = run(W, 4.0, watch, link_force=hold)
    note('H2 只准入到暂停和停止时前臂受力 30 N：响应顺序', sequence(log))
    assert sequence(log) == ['NONE', 'PAUSE', 'STOP'] and float(np.max(np.abs(log[-1]['q'] - q_home))) < 1e-3
    # H3 力矩通道中断：整条链输出 UNKNOWN，只限速；持续 0.5 s 后锁存，通道恢复也要人工复位
    eng, ctl, log, chain, _ = run(W, 3.0, full, link_force=hold, torque_dropout=(0.5, 2.0))
    lost = [l for l in log if 0.6 < l['t'] < 1.95]; after = [l for l in log if l['t'] > 2.1]
    note('H3 力矩通道中断期间（前臂同时受力 30 N）：判定 / 原因 / 响应 / 速度倍率',
         [sorted({l['state'] for l in lost}), sorted({l['reason'].split(':')[0] for l in lost}), sorted({l['mode'] for l in lost}),
          sorted({l['scale'] for l in lost})])
    note('H3 通道恢复后、人工复位前的原因', sorted({l['reason'].split(':')[0] for l in after}))
    assert {l['state'] for l in lost} == {'UNKNOWN'} and {l['mode'] for l in lost} == {'NONE'} and {l['scale'] for l in lost} == {0.3}
    assert {l['reason'].split(':')[0] for l in after} == {'CHANNEL_FAULT_LATCHED'} and float(np.max(np.abs(log[-1]['q'] - q_home))) < 1e-3
    chain.reset_health(); assert not chain.health_latched.any()

    # L 运动中的接触：手推工具使手臂运动（末端导纳），前臂中点撞上弹性障碍
    push = lambda t: [12, 0, 0] if t >= 1.0 else [0, 0, 0]
    eng, ctl, log, _, _ = run(W, 3.0, full, link_force=dict(point=forearm, force=lambda t, pc: np.zeros(3)), tool_force=push, compliant=True)
    dp = log[-1]['contact'] - log[0]['contact']; way = dp / np.linalg.norm(dp); start = log[0]['contact'].copy()
    speed = float(np.linalg.norm(log[-1]['contact'] - log[-26]['contact']) / 0.5)
    note('L 无障碍时 前臂中点的速度 mm/s / TCP 速度 mm/s', [round(speed * 1e3, 1), round((log[-1]['tcp'] - log[-26]['tcp']) / 0.5 * 1e3, 1)])
    for k in (10e3, 50e3):
        wall = dict(point=forearm, force=lambda t, pc, k=k: -way * k * max(0.0, float((pc - start) @ way) - 0.010))
        eng, ctl, log, _, _ = run(W, 5.0, full, link_force=wall, tool_force=push, compliant=True)
        t_hit = next(l['t'] for l in log if l['force'] > 0) - 0.02; hit = next(l for l in log if l['level'])
        name = f'L 障碍刚度 {k / 1e3:.0f} N/mm'
        note(f'{name}：响应顺序 / 停止原因', [sequence(log), log[-1]['info'].get('stop_reason')])
        note(f'{name}：碰到后多久检出 ms（±20）/ 检出时的力 N / 最大接触力 N / 按原速折算的总时间 ms',
             [round((hit['t'] - t_hit) * 1e3), round(hit['force'], 1), round(max(l['force'] for l in log), 1),
              round(max(l['force'] for l in log) / k / speed * 1e3)])
        assert sequence(log) == ['NONE', 'PAUSE', 'STOP'] and eng.fault is None
    wall = dict(point=forearm, force=lambda t, pc: -way * 10e3 * max(0.0, float((pc - start) @ way) - 0.010))
    eng, ctl, log, _, _ = run(W, 5.0, config('slow', yield_params={'contact_speed_scale': 0.3}), link_force=wall, tool_force=push, compliant=True)
    note('L 对照（10 N/mm，一级接触时减速到 30% 而不是暂停）：最大接触力 N', round(max(l['force'] for l in log), 1))

    # M 控制权丢失：让肘过程中操作者的心跳停止 → 租约到期 → 制动、保持、交还，之后不再发任何批次
    d = np.cos(np.deg2rad(25)) * g['swivel'] + np.sin(np.deg2rad(25)) * g['bend']
    push = dict(point=forearm, force=lambda t, pc: d * (30.0 if t >= 1.0 else 0.0))
    eng, ctl, log, _, sup = run(W, 5.0, full, link_force=push, lease_until=2.0)
    t_fb = next(l['t'] for l in log if l['sup'] == 'FALLBACK')
    rest = [l for l in log if l['t'] > t_fb + 0.6]
    drift = float(np.max(np.abs(rest[-1]['q'] - rest[0]['q'])))
    note('M 让肘中租约到期：进入退回状态的时刻 s（心跳在 2.0 s 停止，租约 0.5 s）/ 原因', [round(t_fb, 2), list(sup.fallback_reasons)])
    note('M 退回后引擎状态 / 0.6 s 之后的关节漂移 deg / 退回后发出的非终批次数',
         [eng.phase, round(float(np.rad2deg(drift)), 4), eng.batches_after_fallback])
    assert 2.4 < t_fb < 2.7 and eng.phase == 'DONE' and eng.fault is None and drift < 1e-4
    assert {l['permit'] for l in rest} == {'NONE'} and {l['mode'] for l in rest} == {'NONE'}
    # N 运行时模型哈希与冻结的不一致：链一直是 UNKNOWN，监督器不放行，手臂不动
    eng, ctl, log, _, sup = run(W, 2.0, full, link_force=hold, runtime_hash='0' * 64)
    note('N 运行时模型哈希不一致：判定 / 原因 / 监督器状态 / 发出的批次数',
         [sorted({l['state'] for l in log}), sorted({l['reason'] for l in log}), sup.state, eng.published])
    assert {l['reason'] for l in log} == {'RUNTIME_MODEL_HASH_MISMATCH'} and sup.state == 'SHADOW' and {l['mode'] for l in log} == {'NONE'}
    assert eng.published == 0 and eng.phase == 'IDLE' and float(np.max(np.abs(log[-1]['q'] - q_home))) < 1e-4

    # P LA77 零偏被持续接触污染：工具上有 8 N 的持续接触，却被当作无接触吃进了零偏。关节力矩通道应当对不上
    f_swallowed = np.array([0.0, 8.0, 0.0])
    fr = truth.frames(q_home); rs = truth.sensor_jacobian(q_home, fr)[1]; f_s = rs.T @ f_swallowed
    wrong = np.r_[f_s, np.cross(TCP_IN_SENSOR, f_s)]
    ok, after, z = bias_update_consistent(cal, q_home, np.zeros(7), np.isfinite(T1), T1, BIAS, BIAS + wrong)
    note('P 把工具上 8 N 的持续接触吃进零偏：与关节力矩是否一致 / 更新后各关节残差 ÷ 一级阈值（J3–J6）',
         [ok, np.round(z[SENSOR], 2).tolist()])
    eng, ctl, log, _, _ = run(W, 3.0, watch, tool_force=lambda t: f_swallowed, bias_error=wrong)
    note('P 带着被污染的零偏运行（接触仍在）：链的判定 / 响应顺序', [sorted({l['state'] for l in log[5:]}), sequence(log)])
    assert not ok and 'STOP' in sequence(log)
    return T1, thr['single']['STATIC'][0]


# ------------------------------------------------------------------ K 让肘保护与限幅（直接驱动状态机）
def guard_unit_tests(W: World):
    t1 = np.array([np.nan, np.nan, 0.6, 0.8, 0.35, 0.18, np.nan]); n = np.ones(7) / np.sqrt(7)
    def drive(z_of_t, seconds, **kw):
        m = ReactionManager(YieldParams(**kw), t1); seq = []; why = None; acc = []; prev = 0.0
        for k in range(int(seconds / 0.02)):
            z = z_of_t(k * 0.02); r = np.array([np.nan, np.nan, 0.2, z * 0.8, 0, 0, np.nan])
            det = dict(state='LINK', level=1, farthest=4, z=np.array([0, 0, 0.3, z, 0, 0, 0]))
            re = m.update(det, r, n, dict(tau_null=3.0, cos=0.9), 0.02)
            if not seq or seq[-1] != re.mode: seq.append(re.mode)
            why = why or re.info.get('null_blocked'); acc.append((m.s_dot - prev) / 0.02); prev = m.s_dot
        return seq, why, m, np.array(acc)
    seq, why, _, _ = drive(lambda t: 2.0 + 1.5 * t, 3.0)
    W.note('K 让肘后残差不降反升：响应顺序 / 放弃原因', [seq, why]); assert seq[:2] == ['NULL_YIELD', 'PAUSE'] and why == 'RESIDUAL_GROWING'
    seq, why, m, acc = drive(lambda t: 2.0, 3.6, null_timeout_s=60.0)
    W.note('K 接触一直跟着：放弃原因 / 摆动量 deg', [why, round(float(np.rad2deg(abs(m.null_travel))), 1)])
    assert why == 'TRAVEL_LIMIT' and abs(m.null_travel) < 0.40
    rise = np.diff(np.r_[0.0, np.abs(acc)]) / 0.02
    W.note('K 让肘的最大加速度 rad/s² / 加速度增大的最大速率 rad/s³（上限 1.0 / 10）', [round(float(np.abs(acc).max()), 3), round(float(rise.max()), 2)])
    assert np.abs(acc).max() <= 1.0 + 1e-9 and rise.max() <= 10.0 + 1e-6
    seq, why, _, _ = drive(lambda t: 2.0, 6.0, null_max_travel_rad=10.0)
    W.note('K 同上但不限幅度：放弃原因', why); assert why == 'TIMEOUT'


# ------------------------------------------------------------------ I 让肘方向判断的正确率（静态抽样）
def null_direction_study(W: World, cal, T1):
    rng = W.rng; valid = np.isfinite(T1); L = float(np.linalg.norm(cal.origins_local[4][:3, 3])); stats = {}
    axis_l4 = cal.origins_local[4][:3, 3] / L
    e1 = np.cross(axis_l4, [1.0, 0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(axis_l4, e1)
    def sample(kind, n=4000):
        s = dict(total=0, detected=0, eligible=0, correct=0, wrong=[], right=[])
        while s['total'] < n:
            q = W.random_pose(np.deg2rad([30, 25, 40, 40, 60, 40, 90]))
            if abs(np.sin(q[3])) < 0.35: continue
            fr = cal.frames(q); T, o, a = fr
            nvec = np.linalg.svd(cal.tool_jacobian(q, fr))[2][-1]
            phi = rng.uniform(0, 2 * np.pi); radial = np.cos(phi) * e1 + np.sin(phi) * e2
            if kind == 'elbow':
                joint = 2; u = rng.normal(size=3); u -= a[2] * (u @ a[2]); u /= np.linalg.norm(u)
                p = T[2][:3, :3].T @ (o[3] + 0.07 * u - T[2][:3, 3]); inward = -u
            else:
                joint = 3; p = axis_l4 * rng.uniform(0.15, 0.9) * L + (0.05 if kind == 'surface' else 0.0) * radial
                inward = -(T[3][:3, :3] @ radial)
            f = rng.normal(size=3); f /= np.linalg.norm(f)
            if f @ inward < 0: f = -f
            Jc, _ = cal.point_jacobian(q, joint, p, fr); tau = Jc.T @ (40.0 * f)
            r = np.where(valid, tau + rng.normal(0, 1, 7) * np.where(valid, T1, 0) / 5, 0.0)
            over = np.flatnonzero(valid & (np.abs(r) >= T1)); s['total'] += 1
            if over.size == 0: continue
            s['detected'] += 1
            est = null_yield_estimate(cal, q, r, valid, nvec, int(over[-1]) + 1, fr)
            if est is None or abs(est['cos']) < 0.5: continue
            s['eligible'] += 1; true = float(nvec @ tau)
            if np.sign(est['tau_null']) == np.sign(true): s['correct'] += 1; s['right'].append(abs(true))
            else: s['wrong'].append(abs(true))
        return s
    for kind, name in (('axis', '前臂轴线上'), ('surface', '前臂表面（偏离轴线 50 mm）'), ('elbow', '肘部壳体')):
        s = sample(kind); stats[kind] = s
        W.note(f'I 让肘方向抽样（{name}，40 N，{s["total"]} 次）：检出 / 满足让肘条件 / 其中方向正确', [s['detected'], s['eligible'], s['correct']])
        if s['wrong']:
            W.note(f'I {name} 真实零空间力 N·m：方向正确样本的中位数 / 判反样本的中位数 / 判反样本的最大值',
                   [round(float(np.median(s['right'])), 2), round(float(np.median(s['wrong'])), 2), round(float(np.max(s['wrong'])), 2)])
    assert stats['axis']['correct'] == stats['axis']['eligible'] and stats['elbow']['eligible'] == 0
    assert stats['surface']['correct'] >= 0.9 * stats['surface']['eligible']


# ------------------------------------------------------------------ J 可检测性
def detectability_map(W: World, cal, T1_block, T1_single, out_dir=None):
    g = geometry(W, cal); T, o, a = g['frames']; d1, d2, axis, mid = g['swivel'], g['bend'], g['axis'], g['mid']
    upper = (o[2] - o[1]); up_axis = upper / np.linalg.norm(upper)
    u1 = np.cross(up_axis, [0, 0, 1.0]); u1 /= np.linalg.norm(u1); u2 = np.cross(up_axis, u1)
    in_link = lambda k, p: T[k][:3, :3].T @ (p - T[k][:3, 3]); wrist_in4 = cal.origins_local[4][:3, 3]
    points = [('上臂中点', 1, in_link(1, o[1] + 0.5 * upper), (u1, u2)),
              ('肘部中心（J3、J4 轴线交点）', 3, np.zeros(3), (d1, d2)),
              ('肘部壳体（离上臂轴线 70 mm，切向 / 径向）', 2, in_link(2, o[3] + 0.07 * axis), (d1, axis)),
              ('前臂 1/4 处', 3, 0.25 * wrist_in4, (d1, d2)), ('前臂中点', 3, mid, (d1, d2)), ('前臂 3/4 处', 3, 0.75 * wrist_in4, (d1, d2)),
              ('腕部中心（J5、J6、J7 轴线交点）', 5, np.zeros(3), (d1, d2)),
              ('腕部壳体（离腕部中心 80 mm）', 5, in_link(5, o[5] + 0.08 * a[6]), (d1, d2))]
    # J1、J2、J7 只有驱动侧力矩。阈值取 Codex 统一损耗模型里的库仑摩擦（粗仿真初值，未经实机标定）
    friction = np.array([63.0, 86.0, np.nan, np.nan, np.nan, np.nan, 3.6])
    with_drive = np.where(np.isfinite(T1_block), T1_block, friction)
    rows = []
    for name, k, p, dirs in points:
        row = [name]
        for thr in (T1_single, T1_block, with_drive):
            fs = [detectability(cal, W.q_home, k, p, d, thr) for d in dirs]
            row.append(' / '.join('测不到' if not np.isfinite(f[1]) else f'{f[1]:.0f} N（J{f[2]}）' for f in fs))
        rows.append(row)
    lines = ['| 受力位置 | 现状：50 Hz 单点取样 | 改为 1 kHz 块平均后 | 再加上 J1、J2、J7 的驱动侧力矩（阈值取摩擦初值） |',
             '| --- | --- | --- | --- |'] + ['| ' + ' | '.join(r) + ' |' for r in rows]
    text = ('回零姿态，静止工况。每格两个数对应两个受力方向：前臂和腕部为“让肘方向 / 弯肘方向”，上臂为两个垂直于上臂的方向，'
            '肘部壳体为“切向 / 径向”。括号里是先越限的关节。阈值来自离线仿真的基线，真机上要重测。'
            '最后一列的 J1、J2、J7 阈值取 Codex 统一损耗模型里的库仑摩擦 63、86、3.6 N·m，那是粗仿真初值。')
    W.note('J 可检测性表', '\n' + text + '\n' + '\n'.join(lines))
    if out_dir:
        Path(out_dir, '可检测性表_回零姿态.md').write_text('# 各受力位置的最小可检测力（离线仿真）\n\n' + text + '\n\n' + '\n'.join(lines) + '\n', encoding='utf-8')


def main(out_dir=None, seed=7):
    W = World(seed)
    model_tests(W)
    cal, contract, params = calibration(W)
    T1b, T1s = closed_loop(W, cal, contract, params)
    guard_unit_tests(W)
    null_direction_study(W, cal, T1b)
    detectability_map(W, cal, T1b, T1s, out_dir)
    lines = [f'{k} : {v}' for k, v in W.report.items()] + ['ALL PASSED']
    if out_dir: Path(out_dir, '离线仿真输出_左臂关节链.txt').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return W.report, lines


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else None
    if out: os.makedirs(out, exist_ok=True)
    print('\n'.join(main(out)[1]))
