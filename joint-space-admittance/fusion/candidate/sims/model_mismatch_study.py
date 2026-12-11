"""两份 URDF 之间的模型失配对左臂关节链的影响（离线，不需要 ROS、MuJoCo 和真机）。

    python3 sims/model_mismatch_study.py [输出目录]

问题：新版总装模型（1124_compat）和 unified-20261112-r2 的连杆质量相差两到三倍，都没有经过真机力矩验证。
如果真实手臂更接近其中一份，而估计器拿的是另一份，会怎样？

对 J3–J6 的输出侧力矩有影响的只有 link3 及其之后的连杆，所以失配只需要替换 link3、link4
（腕部三个连杆在两份模型里用的是同一组数，仿真里的“真实”值沿用基准仿真的假设：比名义值重 30%）。

  方向一：估计器用配置里的模型（1124_compat），真实手臂的 link3、link4 取 unified-20261112-r2；
  方向二：反过来。只做静态和惯性项的分析，不跑闭环（闭环仿真的配置固定用 1124_compat）。

输出的都是仿真数字，只说明标定流程在这种量级的失配下是否还成立，不是实机结论。
"""
from __future__ import annotations

from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / 'sims'):
    if str(_p) not in sys.path: sys.path.insert(0, str(_p))

from gen3_joint_admittance.arm_dynamics import ArmDynamics, Body  # noqa: E402
from gen3_joint_admittance.joint_contact_estimator import (apply_params, calibration_to_contract, derive_thresholds,  # noqa: E402
                                                           detectability, fit_gravity, fit_scale, force_budget_thresholds)
from joint_chain_sim import (FALLBACK_PATH, GAIN, HARD_FORCE_N, SENSOR, SIDE, ZERO, World, geometry, run)  # noqa: E402

S1_GATE = np.array([0.5, 0.5, 0.2, 0.2])       # 《04》S1：留出姿态残差均方根的门槛，J3–J6
WRIST_SCALE = 1.3                               # 与基准仿真一致：腕部三个连杆的“真实”值比名义值重 30%
LINES = []


def note(key, value):
    def plain(v):
        if isinstance(v, (np.floating, np.integer)): return v.item()
        if isinstance(v, np.ndarray): return [plain(x) for x in v.tolist()]
        if isinstance(v, (list, tuple)): return [plain(x) for x in v]
        return v
    line = f'{key} : {plain(value)}'; LINES.append(line); print(line)


def models(W: World):
    """返回 (1124 名义, unified 名义)，两者的腕部连杆相同。"""
    a = W.nom
    u = ArmDynamics(FALLBACK_PATH.read_text(encoding='utf-8'), SIDE)
    return a, u


def truth_from(nominal: ArmDynamics, donor: ArmDynamics, wrist_scale=WRIST_SCALE):
    """真实手臂：link1、link2 不影响 J3–J6，原样；link3、link4 取 donor；腕部三个连杆比名义值重 30%
    （wrist_scale=1 时腕部与名义值相同，用来单独看 link3、link4 的影响）。"""
    t = nominal.with_bodies([]); bodies = []
    for i, b in enumerate(nominal.bodies):
        if i in (2, 3): d = donor.bodies[i]; bodies.append(Body(d.joint, d.mass, d.com.copy(), d.inertia.copy(), d.name))
        elif i >= 4 and wrist_scale != 1.0:
            bodies.append(Body(b.joint, b.mass * wrist_scale, b.com + np.array([0, 0.004, 0.004]), b.inertia * wrist_scale, b.name))
        else: bodies.append(b)
    t.bodies = bodies
    return t


def identifiability(W: World, dyn: ArmDynamics, n=300):
    """J3–J6 的静态重力力矩对各连杆 [m, m·cx, m·cy, m·cz] 的灵敏度（回归矩阵列的均方根，N·m 每单位参数）。
    某一列为 0，说明这个参数从 J3–J6 的静态数据里辨识不出来，标定结果里它只是先验值。"""
    Y = np.vstack([dyn.gravity_regressor(W.random_pose())[SENSOR] for _ in range(n)])
    return np.sqrt(np.mean(Y ** 2, axis=0)).reshape(len(dyn.bodies), 4)


def calibrate(W: World, nom: ArmDynamics, n_fit=16, n_val=8):
    """S1 的两步标定，不带断言。返回 dict。"""
    d_raw = []; d_ref = []
    for q in [W.q_home, W.random_pose(), W.random_pose()]:
        r0, w0 = W.measure_static(q)
        for _ in range(8):
            f = W.rng.normal(size=3); f = 30.0 * f / np.linalg.norm(f)
            r1, w1 = W.measure_static(q, f_tool=f)
            d_raw.append(r1 - r0); d_ref.append(-nom.wrench_torque(q, w1 - w0))
    slope, r2 = fit_scale(d_raw, d_ref)
    usable = np.zeros(7, bool); usable[SENSOR] = True
    def collect(n):
        P = [W.random_pose() for _ in range(n)]; M = [W.measure_static(q) for q in P]
        return np.array(P), np.array([m[0] for m in M]) * slope, np.array([m[1] for m in M])
    P, T, Wm = collect(n_fit); fit = fit_gravity(nom, P, T, Wm, usable)
    cal = apply_params(nom, fit['params'])
    Pv, Tv, Wv = collect(n_val)
    pred = np.array([cal.gravity(q) - cal.wrench_torque(q, w) for q, w in zip(Pv, Wv)]) + np.where(usable, fit['zero'], 0)
    rms = np.sqrt(np.mean((Tv - pred)[:, SENSOR] ** 2, axis=0))
    return dict(slope=slope, r2=r2, fit=fit, cal=cal, rms=rms, worst=np.abs((Tv - pred)[:, SENSOR]).max(axis=0))


def gravity_gap(W: World, nom: ArmDynamics, truth: ArmDynamics, n=300):
    d = np.array([truth.gravity(q) - nom.gravity(q) for q in (W.random_pose() for _ in range(n))])[:, SENSOR]
    return np.sqrt(np.mean(d ** 2, axis=0)), np.abs(d).max(axis=0)


def inertia_gap(W: World, cal: ArmDynamics, truth: ArmDynamics, n=300):
    """标定之后剩下的惯性项失配：每 1 rad/s² 的关节加速度在 J3–J6 上造成多大的假残差。
    返回 (单个关节加速时的最大值 4×7, 七个关节同时以 1 rad/s² 加速、符号取最坏时的中位数和最大值)。"""
    single = np.zeros((4, 7)); allj = []
    for _ in range(n):
        q = W.random_pose(); d = np.abs(truth.mass_matrix(q) - cal.mass_matrix(q))[SENSOR]
        single = np.maximum(single, d); allj.append(d.sum(axis=1))
    allj = np.array(allj)
    return single, np.median(allj, axis=0), allj.max(axis=0)


def static_study(tag, nom, truth, seeds=range(20), pure=None):
    W = World(seed=0); W.truth = truth
    rms, mx = gravity_gap(W, nom, truth)
    note(f'{tag} 不标定时 重力力矩之差 N·m（J3–J6，300 个随机姿态，均方根 / 最大）', [np.round(rms, 2), np.round(mx, 2)])
    if pure is not None:
        rms, mx = gravity_gap(W, nom, pure)
        note(f'{tag} 其中只来自 link3、link4 的部分 N·m（腕部取名义值，均方根 / 最大）', [np.round(rms, 2), np.round(mx, 2)])
    for n_fit in (16, 32):
        out = []; worst = []; ok = 0; scale_err = []; zero_err = []; mass = []
        for s in seeds:
            W = World(seed=100 + s); W.truth = truth
            c = calibrate(W, nom, n_fit=n_fit); out.append(c['rms']); worst.append(c['worst'])
            ok += bool(np.all(c['rms'] <= S1_GATE))
            scale_err.append([abs(c['slope'][j] * 1000 * GAIN[j] - 1) for j in SENSOR])
            zero_err.append([abs(c['fit']['zero'][j] - ZERO[j] / GAIN[j]) for j in SENSOR])
            mass.append([c['cal'].bodies[i].mass for i in (2, 3)])
        out = np.array(out); worst = np.array(worst)
        note(f'{tag} 标定后（{n_fit} 个姿态拟合，8 个留出，{len(out)} 组随机种子）留出姿态残差均方根 N·m：中位数 / 最大',
             [np.round(np.median(out, axis=0), 3), np.round(out.max(axis=0), 3)])
        note(f'{tag} 同上 单个留出姿态的最大残差 N·m', np.round(worst.max(axis=0), 3))
        note(f'{tag} 同上 通过 S1 门槛（0.5 / 0.5 / 0.2 / 0.2 N·m）的组数', f'{ok} / {len(out)}')
        if n_fit == 16:
            note(f'{tag} 比例的最大相对误差（J3–J6）', np.round(np.max(scale_err, axis=0), 4))
            note(f'{tag} 零点的最大误差 N·m（J3–J6）', np.round(np.max(zero_err, axis=0), 2))
            note(f'{tag} link3、link4 质量 kg：名义 / 真实 / 标定出来的范围',
                 [[round(nom.bodies[i].mass, 2) for i in (2, 3)], [round(truth.bodies[i].mass, 2) for i in (2, 3)],
                  [[round(float(np.min(mass, axis=0)[k]), 2), round(float(np.max(mass, axis=0)[k]), 2)] for k in (0, 1)]])
    W = World(seed=7); W.truth = truth; c = calibrate(W, nom)
    single, med, mxa = inertia_gap(W, c['cal'], truth)
    note(f'{tag} 标定后惯性项失配：单个关节以 1 rad/s² 加速时 J3–J6 上的假残差最大值 N·m（列为 J1–J7）', np.round(single, 3))
    note(f'{tag} 七个关节同时 1 rad/s²、符号最坏时 J3–J6 的假残差 N·m：中位数 / 最大', [np.round(med, 2), np.round(mxa, 2)])
    single0, med0, mx0 = inertia_gap(W, nom, truth)
    note(f'{tag} 对照：不标定时同一量的最大值 N·m', np.round(mx0, 2))
    return c


def closed_loop_study(nom, truth):
    """方向一的闭环：标定 → 基线 → 阈值 → 前臂中点缓慢加力。与基准仿真的 C、D 两步相同。"""
    W = World(seed=7); W.truth = truth
    c = calibrate(W, nom); cal = c['cal']
    contract = W.write_contract(calibration_to_contract(c['slope'], c['fit']['zero'])); params = c['fit']['params']
    push_tool = lambda t: [12, 0, 0] if 5.0 <= t < 8.0 else [-12, 0, 0] if 8.0 <= t < 11.0 else [0, 0, 0]
    base_cfg = W._write_config('mm_residual', W.evidence('RESIDUAL'), contract, params)
    eng, ctl, log, chain, _ = run(W, 12.5, base_cfg, tool_force=push_tool, compliant=True)
    rows = [l for l in log if l['t'] > 1.0 and l['r'] is not None]
    t2 = force_budget_thresholds(cal, W.q_home, HARD_FORCE_N); thr = {}
    for regime in ('STATIC', 'LOW_SPEED'):
        base = np.array([l['r'] for l in rows if l['regime'] == regime]); t1 = derive_thresholds(base)
        thr[regime] = (t1, np.fmax(t2, 3.0 * t1))
        note(f'方向一 闭环：一级阈值 N·m（块平均，{regime}，{len(base)} 个样本，J3–J6）', np.round(t1[SENSOR], 2))
    g = geometry(W, cal); forearm = (3, g['mid'])
    shadow = W._write_config('mm_shadow', W.evidence('SHADOW', thr), contract, params, 'NULL_YIELD', True)
    ramp = dict(point=forearm, force=lambda t, pc: g['bend'] * max(0.0, (t - 1.0) * 10.0))
    eng, ctl, log, chain, _ = run(W, 5.0, shadow, link_force=ramp)
    hit = next((l for l in log if l['level']), None)
    pred = detectability(cal, W.q_home, 3, g['mid'], g['bend'], thr['STATIC'][0])
    note('方向一 闭环：前臂中点沿弯肘方向缓慢加力 检出时的力 N / 按力臂预测 N',
         [None if hit is None else round(hit['force'], 1), round(pred[1], 1)])
    quiet = [l for l in log if 0.1 < l['t'] < 0.95]
    note('方向一 闭环：加力之前（0.1–0.95 s）的判定', sorted({l['state'] for l in quiet}))
    note('方向一 闭环：启动头几帧没有结论的原因', sorted({l['reason'].split(':')[0] for l in log if l['t'] <= 0.1 and l['state'] == 'UNKNOWN'}))
    # 无接触、空载和带 20 kg 负载各跑一遍手推工具，看有没有把模型误差当成连杆接触
    full = W._write_config('mm_full', W.evidence('YIELD', thr), contract, params, 'NULL_YIELD', True)
    for payload in (0.0, 20.0):
        eng, ctl, log, chain, _ = run(W, 12.5, full, tool_force=push_tool, compliant=True, payload=payload)
        states = sorted({l['state'] for l in log[3:]}); modes = sorted({l['mode'] for l in log[3:]})
        note(f'方向一 闭环：无连杆接触、手推工具（负载 {payload:.0f} kg）全程的判定 / 响应', [states, modes])


def main(out_dir=None):
    W = World(seed=7); a, u = models(W)
    note('对 J3–J6 有影响的连杆质量 kg（link3、link4）：1124_compat / unified-20261112-r2',
         [[round(a.bodies[i].mass, 2) for i in (2, 3)], [round(u.bodies[i].mass, 2) for i in (2, 3)]])
    note('同上 质心 m（连杆坐标系）：1124_compat', [np.round(a.bodies[i].com, 3) for i in (2, 3)])
    note('同上 质心 m（连杆坐标系）：unified-20261112-r2', [np.round(u.bodies[i].com, 3) for i in (2, 3)])
    sens = identifiability(W, a)
    note('J3–J6 静态力矩对各连杆质量 m 的灵敏度（N·m/kg，link1–link7）', np.round(sens[:, 0], 3))
    note('J3–J6 静态力矩对各连杆一阶矩 m·c 的灵敏度（N·m/(kg·m)，link1–link7，三个分量里最大的）', np.round(sens[:, 1:].max(axis=1), 2))
    # 方向一：估计器 1124，真实 unified
    static_study('方向一（估计器 1124_compat，真实取 unified）', a, truth_from(a, u), pure=truth_from(a, u, 1.0))
    # 方向二：估计器 unified，真实 1124
    static_study('方向二（估计器 unified，真实取 1124_compat）', u, truth_from(u, a), pure=truth_from(u, a, 1.0))
    closed_loop_study(a, truth_from(a, u))
    if out_dir:
        Path(out_dir).mkdir(parents=True, exist_ok=True)
        (Path(out_dir) / '离线仿真输出_模型失配.txt').write_text('\n'.join(LINES) + '\n', encoding='utf-8')
    return LINES


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else None)
