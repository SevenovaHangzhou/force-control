"""末端笛卡尔导纳离线闭环仿真（不需要 ROS 和真机）。上午交付的 test_offline.py，改成了包内导入和固定的夹具路径。

    python3 sims/cartesian_sim.py

闭环部分用 sim_support.py 里的假控制器 FakeRolling，它是按接口契约 M-09 / R-OUT-07 的文字写的，
不是真实控制器的替代。
"""
from pathlib import Path
import sys

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path: sys.path.insert(0, str(ROOT))

from gen3_joint_admittance.accepted_horizon import Horizon  # noqa: E402,F401
from gen3_joint_admittance.bias_tracker import BiasTracker, ToolModel, StaticWindow  # noqa: E402
from gen3_joint_admittance.cartesian_admittance_core import (AdmittanceParams, WrenchConditioner, linear_admittance,  # noqa: E402
                                                             angular_admittance, ArmModel, CartesianTracker, plan_horizon,
                                                             wrench_to_root_at_tcp)
from gen3_joint_admittance.admittance_engine import (AdmittanceEngine, ArmChannel, ArmInput, ControllerView,  # noqa: E402
                                                     EngineConfig, CANONICAL, SIDES)
from gen3_joint_admittance.sim_support import FakeRolling  # noqa: E402

FIX = ROOT / 'fixtures'
urdf = (FIX / 'alfav3_mobile_1124_compat.urdf').read_text(encoding='utf-8')
home = yaml.safe_load((FIX / 'home.yaml').read_text(encoding='utf-8'))['positions']
Q0 = {n: float(home[n]) for n in CANONICAL}
ORDER = [f'right_joint{i}' for i in range(1, 8)] + [f'left_joint{i}' for i in range(1, 8)]   # 契约轴序
FAST = dict(tcp_speed_m_s=0.05, damping_Ns_m=300.0, tcp_accel_m_s2=0.5)     # 申请中的参数，仅用于压力测试
R = {}
rng = np.random.default_rng(1)


def report(k, v):
    R[k] = v


# ------------------------------------------------------------------ 1 核心
def core_tests():
    model = ArmModel(urdf, 'left'); q0 = np.array([Q0[n] for n in model.names]); origin = model.fk(q0)[0]
    report('根坐标系下的重力方向', np.round(model.gravity_root, 4).tolist())
    assert abs(np.linalg.norm(model.gravity_root) - 9.80665) < 1e-9 and model.gravity_root[2] > 9.7

    def run(p, load_fn, seconds, rot=False):
        cond, lin, ang = WrenchConditioner(p), linear_admittance(p), angular_admittance(p)
        tr = CartesianTracker(model, p, origin); q = q0.copy(); log = []
        for k in range(int(seconds / p.period_s)):
            t = k * p.period_s; f = cond.step(load_fn(t))
            v = lin.step(f[:3]); w = ang.step(f[3:]) if rot else np.zeros(3)
            q = q + tr.joint_velocity(q, v, w) * p.period_s
            pose = model.fk(q)[0]
            log.append((t, np.linalg.norm(v), pose[:3, 3] - origin[:3, 3],
                        Rotation.from_matrix(pose[:3, :3] @ origin[:3, :3].T).as_rotvec()))
        return log

    p = AdmittanceParams()
    log = run(p, lambda t: np.r_[3.5, 0, 0, 0, 0, 0] + np.c_[rng.normal(0, 0.6, (16, 3)), np.zeros((16, 3))], 20)
    report('1a 残余3.5N加噪声20s 最大位移mm', max(np.linalg.norm(r[2]) for r in log) * 1e3)
    assert R['1a 残余3.5N加噪声20s 最大位移mm'] == 0

    p = AdmittanceParams(**FAST)
    log = run(p, lambda t: [10, 0, 0, 0, 0, 0] if 1 < t < 5 else [0] * 6, 8)
    d = log[-1][2]
    report('1b 推10N共4s 位移mm', np.round(d * 1e3, 3).tolist())
    report('1b 最大姿态偏差deg', float(np.rad2deg(max(np.linalg.norm(r[3]) for r in log))))
    speeds = np.array([r[1] for r in log])
    report('1b 最大加速度m/s2', float(np.max(np.abs(np.diff(speeds))) / p.period_s))
    report('1b 松手后0.3s速度mm/s', float([r[1] for r in log if r[0] > 5.3][0] * 1e3))
    assert d[0] > 0.05 and np.linalg.norm(d[1:]) < 1e-4 and R['1b 最大姿态偏差deg'] < 0.02
    assert R['1b 最大加速度m/s2'] <= 0.5 + 1e-9 and R['1b 松手后0.3s速度mm/s'] == 0

    p = AdmittanceParams(**FAST, envelope_radius_m=0.05, envelope_margin_m=0.01)
    log = run(p, lambda t: [0, 12, 0, 0, 0, 0], 6)
    report('1c 50mm包络内持续推 最远mm', max(np.linalg.norm(r[2]) for r in log) * 1e3)
    assert R['1c 50mm包络内持续推 最远mm'] <= 50.05

    c = WrenchConditioner(AdmittanceParams()); out = c.step([[45, 0, 0, 0, 0, 0]])
    assert np.isclose(np.linalg.norm(out[:3]), 30)
    try:
        for _ in range(5): c.step([[80, 0, 0, 0, 0, 0]])
        raise SystemExit('no abort')
    except ValueError as e:
        assert str(e) == 'FORCE_LIMIT'

    p = AdmittanceParams(**FAST, rot_mask=(1, 1, 1), tcp_rot_speed_rad_s=0.05)
    log = run(p, lambda t: [0, 0, 0, 0, 0, 3.0] if 1 < t < 4 else [0] * 6, 6, rot=True)
    report('1d 力矩3N·m共3s 转角deg', np.round(np.rad2deg(log[-1][3]), 3).tolist())
    report('1d TCP位置漂移mm', float(max(np.linalg.norm(r[2]) for r in log) * 1e3))
    assert np.rad2deg(log[-1][3][2]) > 3 and R['1d TCP位置漂移mm'] < 0.05

    w = wrench_to_root_at_tcp([0, 5, 0, -5 * 0.1427, 0, 0], np.eye(3), (0, 0, 0.1427))
    assert np.allclose(w, [[0, 5, 0, 0, 0, 0]])     # 作用在 TCP 的纯力，换算后力矩为零

    t, P, V = plan_horizon(100.0, q0, np.zeros(7), np.full(7, 0.002), ArmModel(urdf, 'left', 0.2), origin,
                           AdmittanceParams(), np.deg2rad(1.0))
    assert np.all(V[-1] == 0) and len(t) == len(P) == len(V)
    report('1e 轨迹点数/时长s', [len(t), round(t[-1] - t[0], 3)])


# ------------------------------------------------------------------ 2 零偏
def bias_tests():
    tool = ToolModel(3.342, np.array([0.0, 0.0, 0.0684])); bias = np.array([1.5, -2.0, 3.0, 0.05, -0.08, 0.02])
    def window(rot, t, tm=tool):
        g = rot.T @ np.array([0, 0, -9.80665])
        return StaticWindow(t, g, bias + tm.gravity_wrench(g) + rng.normal(0, 0.02, 6),
                            np.r_[np.full(3, .1), np.full(3, .01)], 2500)
    rots = [Rotation.from_euler('xyz', e, degrees=True).as_matrix() for e in
            [(0, 0, 0), (60, 0, 0), (0, 70, 0), (-50, 40, 20), (120, -30, 0), (30, 100, -40)]]
    bt = BiasTracker(tool)
    assert not bt.valid and bt.update(window(rots[0], 0), False)['reason'] == 'CONTACT_NOT_EXCLUDED'
    assert bt.update(window(rots[0], 0), True)['accepted'] and bt.valid
    res = [np.linalg.norm(bt.external(window(r, 1).mean, r.T @ np.array([0, 0, -9.80665]))[:3]) for r in rots[1:]]
    report('2a 单姿态更新后 其余5姿态合力残差N', max(res)); assert max(res) < 0.2
    for i, r in enumerate(rots[1:]): bt.update(window(r, 10 + i), True)
    v, c = bt.verdict(20); report('2b 工具未变时的判定', v); assert v == 'BIAS_ONLY'
    # 用 8 嘴时期的冻结参数去补偿现在的 10 嘴吸盘（总装模型 CAD 值 3.342 kg）
    old = ToolModel(2.6835, np.array([0.0, 0.0006, 0.0548])); bt2 = BiasTracker(old, max_step_force=50, max_step_torque=5)
    for i, r in enumerate(rots): bt2.update(window(r, i), True)
    v, c = bt2.verdict(10)
    report('2c 用旧工具参数补偿新吸盘的判定', v); report('2c 后台估计质量kg', round(c['mass_kg'], 3))
    report('2c 仅更新零偏后的跨姿态残差N', round(c['frozen_model_force_rms'], 2))
    assert v == 'REFIT_MODEL' and abs(c['mass_kg'] - 3.342) < 0.02
    bt.set_payload(20.0, [0, 0, 0.3]); assert bt.update(window(rots[0], 30), True)['reason'] == 'PAYLOAD_ATTACHED'


# ------------------------------------------------------------------ 3 引擎闭环
def simulate(seconds, hand, params, cfg=None, sides=('left',), collision=lambda pts: True, wrench_stops_at=None,
             finalize_at=None, state_period=0.02, bias_error=np.zeros(6), payload=None, compliant_from=0.2):
    cfg = cfg or EngineConfig(joint_accel_rad_s2=np.deg2rad(25))
    models = {s: ArmModel(urdf, s, joint_speed_deg_s=5.0) for s in sides}
    tool = ToolModel(3.342, np.array([0.0, 0.0, 0.0684])); true_bias = np.array([1.5, -2.0, 3.0, 0.05, -0.08, 0.02])
    ch = {s: ArmChannel(models[s], BiasTracker(tool, true_bias + bias_error), params) for s in sides}
    if payload:
        for c in ch.values(): c.set_payload(payload, [0, 0, 0.30], cfg.payload_force_margin_N)
    eng = AdmittanceEngine(ch, ORDER, collision, cfg)
    q_ctrl = np.array([Q0[n] for n in ORDER]); ctl = FakeRolling(q_ctrl)
    eng.arm(ctl.epoch, 0, Q0, 0.0)
    q = q_ctrl.copy(); dt = 0.001; tau = 0.015; T = params.period_s
    kin = {s: ArmModel(urdf, s) for s in SIDES}; idx = {s: [ORDER.index(n) for n in kin[s].names] for s in SIDES}
    origin = {s: kin[s].fk(q[idx[s]])[0] for s in SIDES}
    queue = {s: [] for s in sides}; log = []; statuses = []; view = ctl.view(0.0); view_t = 0.0
    next_tick = 0.0; next_state = 0.0; last_wrench = 0.0
    for k in range(int(seconds / dt)):
        t = k * dt
        cmd, _ = ctl.command(t); q = q + (cmd - q) * (dt / tau); ctl.step(t)
        if t >= next_state - 1e-9: view = ctl.view(0.0); view_t = t; next_state += state_period
        if k % 2 == 0 and (wrench_stops_at is None or t < wrench_stops_at):      # 500 Hz 独立样本
            for s in sides:
                rot = kin[s].fk(q[idx[s]])[2]; f = rot.T @ np.asarray(hand(t), float)
                load = tool.gravity_wrench(rot.T @ kin[s].gravity_root)
                if payload: load = load + ToolModel(payload, np.array([0, 0, 0.30])).gravity_wrench(rot.T @ kin[s].gravity_root)
                queue[s].append(true_bias + load + np.r_[f, np.cross(cfg.tcp_in_sensor_m, f)]
                                + np.r_[rng.normal(0, 0.15, 3), rng.normal(0, 0.01, 3)])
            last_wrench = t
        if t >= next_tick - 1e-9:
            next_tick += T
            arms = {s: ArmInput(q[idx[s]].copy(), 0.001, np.array(queue[s]) if s in sides and queue[s] else np.zeros((0, 6)),
                                t - last_wrench) for s in SIDES}
            for s in sides: queue[s] = []
            v = ctl.view(t - view_t); v.__dict__.update({k2: getattr(view, k2) for k2 in
                                                        ('epoch', 'last_sequence', 'last_accepted', 'holding', 'stop_none', 'completed')})
            batch, st = eng.tick(t, arms, v, compliant=t >= compliant_from, finalize=finalize_at is not None and t >= finalize_at)
            statuses.append((t, st))
            if batch is not None and eng.confirm_publish(t + 0.002):
                ctl.receive(batch, t + 0.002)
        pose = {s: kin[s].fk(q[idx[s]])[0] for s in SIDES}
        log.append((t, {s: pose[s][:3, 3] - origin[s][:3, 3] for s in SIDES},
                    {s: np.linalg.norm(Rotation.from_matrix(pose[s][:3, :3] @ origin[s][:3, :3].T).as_rotvec()) for s in SIDES}, q.copy()))
    return eng, ctl, log, statuses


def speed(log, side, t0, t1):
    a = [r for r in log if t0 <= r[0] <= t1]
    return np.linalg.norm(a[-1][1][side] - a[0][1][side]) / (a[-1][0] - a[0][0])


def engine_tests():
    p = AdmittanceParams(**FAST)
    push = lambda t: [10, 0, 0] if 1.0 <= t < 4.0 else [0, 0, 0]

    eng, ctl, log, sts = simulate(7.0, push, p, finalize_at=6.0)
    d = log[-1][1]['left']
    report('3a 推10N共3s 左臂位移mm', np.round(d * 1e3, 2).tolist())
    report('3a 最大姿态偏差deg', float(np.rad2deg(max(r[2]['left'] for r in log))))
    report('3a 右臂最大偏移mm', float(max(np.linalg.norm(r[1]['right']) for r in log) * 1e3))
    onset = next(r[0] for r in log if r[0] > 1.0 and np.linalg.norm(r[1]['left']) > 2e-5)
    report('3a 从施力到实测位移超过0.02mm的时间ms', round((onset - 1.0) * 1e3))
    report('3a 松手后0.5s的平均速度mm/s', speed(log, 'left', 4.5, 4.7) * 1e3)
    report('3a 被拒批次', len(ctl.rejects)); report('3a 结束状态', eng.phase)
    assert d[0] > 0.055 and np.linalg.norm(d[1:]) < 2e-4 and R['3a 最大姿态偏差deg'] < 0.05
    assert R['3a 右臂最大偏移mm'] < 1e-6 and R['3a 被拒批次'] == 0 and eng.phase == 'DONE'
    assert R['3a 松手后0.5s的平均速度mm/s'] < 0.02

    eng, ctl, log, sts = simulate(6.0, lambda t: [0, 0, 0], AdmittanceParams(), EngineConfig(),
                                  bias_error=np.array([2.5, 0, 0, 0, 0, 0]))
    report('3b 零偏有2.5N误差时静置6s 位移mm', float(max(np.linalg.norm(r[1]['left']) for r in log) * 1e3))
    assert R['3b 零偏有2.5N误差时静置6s 位移mm'] < 1e-3 and eng.phase == 'COMPLIANT' and not ctl.rejects

    eng, ctl, log, sts = simulate(4.0, lambda t: [0, 0, 0], AdmittanceParams(), EngineConfig(),
                                  bias_error=np.array([5.0, 0, 0, 0, 0, 0]))
    report('3c 零偏有5N误差时的状态', f"{eng.phase} / {sts[-1][1]['reason']}")
    assert eng.phase == 'HOLD' and sts[-1][1]['reason'] == 'PRECHECK_RESIDUAL'
    eng, ctl, log, sts = simulate(4.0, lambda t: [0, 0, 0], AdmittanceParams(), EngineConfig(tare_on_engage=False, precheck_residual_N=6.0),
                                  bias_error=np.array([5.0, 0, 0, 0, 0, 0]))
    assert eng.phase == 'COMPLIANT'

    eng, ctl, log, sts = simulate(4.0, lambda t: [10, 0, 0] if t >= 1.0 else [0, 0, 0], p, wrench_stops_at=2.0)
    stop_t = next(r[0] for r in log if r[0] > 2.0 and speed(log, 'left', r[0], r[0] + 0.02) < 1e-5)
    report('3d 力数据中断后 状态', eng.fault); report('3d 中断到停稳ms', round((stop_t - 2.0) * 1e3))
    assert eng.fault == 'WRENCH_STALE' and stop_t - 2.0 < 0.45

    eng, ctl, log, sts = simulate(5.0, push, p, state_period=0.05)
    skipped = sum(1 for _, s in sts if s['reason'] == 'AWAITING_ACK')
    report('3e 状态50ms一发时 跳过的周期数', skipped); report('3e 是否故障', eng.fault)
    assert eng.fault is None and skipped > 0 and log[-1][1]['left'][0] > 0.05

    wall = Q0['left_joint1']
    probe = ArmModel(urdf, 'left'); q0 = np.array([Q0[n] for n in probe.names]); x0 = probe.fk(q0)[0][0, 3]
    def collision(points):       # 虚拟墙：TCP 沿 +x 不得超过 20 mm
        return all(probe.fk(pt[:7])[0][0, 3] - x0 < 0.020 for pt in points)
    eng, ctl, log, sts = simulate(6.0, lambda t: [10, 0, 0] if 1 <= t < 3.5 else ([-10, 0, 0] if 4 <= t < 5 else [0, 0, 0]), p,
                                  collision=collision)
    far = max(r[1]['left'][0] for r in log)
    report('3f 20mm虚拟墙 最远mm', far * 1e3); report('3f 反向推1s后位置mm', log[-1][1]['left'][0] * 1e3)
    assert far < 0.0205 and eng.fault is None and log[-1][1]['left'][0] < far - 0.01

    eng, ctl, log, sts = simulate(4.0, push, p, payload=20.0)
    a = [(r[0], r[1]['left'][0]) for r in log if 1.0 <= r[0] <= 2.0][::100]
    v = np.diff([x for _, x in a]) / 0.1; acc = np.max(np.diff(v) / 0.1)
    report('3g 持20kg箱 加速度上限m/s2', round(2.0 / 23.342, 4)); report('3g 实测最大加速度m/s2', float(acc))
    assert acc < 2.0 / 23.342 * 1.3 and eng.fault is None

    for lead in (0.010, 0.030, 0.100):
        eng, ctl, log, sts = simulate(1.6, lambda t: [10, 0, 0] if t >= 1.0 else [0, 0, 0], p,
                                      EngineConfig(lead_s=lead, joint_accel_rad_s2=np.deg2rad(25)))
        onset = next(r[0] for r in log if r[0] > 1.0 and np.linalg.norm(r[1]['left']) > 2e-5)
        report(f'3i 替换提前量{round(lead * 1e3)}ms 施力到起动ms', round((onset - 1.0) * 1e3))
        assert eng.fault is None and not ctl.rejects

    eng, ctl, log, sts = simulate(5.0, lambda t: [0, 8, 0] if 1 <= t < 3 else [0, 0, 0], p, sides=('left', 'right'))
    report('3h 双臂同时柔顺 位移mm(左y,右y)', [float(round(log[-1][1][s][1] * 1e3, 1)) for s in SIDES])
    assert all(log[-1][1][s][1] > 0.025 for s in SIDES) and eng.fault is None and not ctl.rejects


def main():
    R.clear()
    core_tests(); bias_tests(); engine_tests()
    lines = [f'{k} : {v if not isinstance(v, float) else round(v, 4)}' for k, v in R.items()] + ['ALL PASSED']
    return dict(R), lines


if __name__ == '__main__':
    print('\n'.join(main()[1]))
