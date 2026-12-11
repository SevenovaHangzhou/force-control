"""末端链：滤波和积分按实际间隔计算；本进程卡顿时停止续发。"""
import numpy as np
import pytest

from gen3_joint_admittance.cartesian_admittance_core import AdmittanceParams, WrenchConditioner, linear_admittance


def _run(dts, force=10.0):
    p = AdmittanceParams(); adm = linear_admittance(p); cond = WrenchConditioner(p); t = 0.0; trace = []
    for dt in dts:
        t += dt; f = cond.step(np.array([[force, 0, 0, 0, 0, 0.0]]), dt); v = adm.step(f[:3], dt)
        trace.append((t, f[0], v[0]))
    return np.array(trace)


def test_filter_and_admittance_are_time_step_invariant():
    """同样的 1.2 s，用均匀步长、抖动步长、粗细不同的步长走，滤波输出和速度应当一致。"""
    p = AdmittanceParams(); rng = np.random.default_rng(3)
    uniform = _run([p.period_s] * 36)
    jitter = rng.uniform(0.7, 1.3, 36) * p.period_s; jitter *= 1.2 / jitter.sum()
    mixed = _run(list(jitter)); fine = _run([p.period_s / 2] * 72)
    for other in (mixed, fine):
        assert other[-1, 0] == pytest.approx(1.2, abs=1e-9)
        assert other[-1, 1] == pytest.approx(uniform[-1, 1], rel=2e-3)        # 低通后的力
        assert other[-1, 2] == pytest.approx(uniform[-1, 2], rel=2e-2)        # 导纳速度（含加速度限幅）
    assert uniform[-1, 2] > 0


def test_nominal_period_is_the_default():
    p = AdmittanceParams(); a = linear_admittance(p); b = linear_admittance(p)
    for _ in range(10):
        assert np.allclose(a.step([10.0, 0, 0]), b.step([10.0, 0, 0], p.period_s))


@pytest.mark.slow
def test_tick_overrun_stops_sending():
    """两次 tick 相隔超过 3 个周期：引擎报 TICK_OVERRUN 并停止续发，由控制器按更新超时制动。"""
    import cartesian_sim as C
    from gen3_joint_admittance.admittance_engine import AdmittanceEngine, ArmChannel, ArmInput, EngineConfig
    from gen3_joint_admittance.bias_tracker import BiasTracker, ToolModel
    from gen3_joint_admittance.cartesian_admittance_core import ArmModel
    from gen3_joint_admittance.sim_support import FakeRolling
    p = AdmittanceParams(); model = ArmModel(C.urdf, 'left')
    ch = ArmChannel(model, BiasTracker(ToolModel(3.34, np.array([0, 0, 0.07])), np.zeros(6)), p)
    eng = AdmittanceEngine({'left': ch}, C.ORDER, lambda pts: True, EngineConfig())
    q = np.array([C.Q0[n] for n in C.ORDER]); ctl = FakeRolling(q); eng.arm(ctl.epoch, 0, C.Q0, 0.0)
    li = [C.ORDER.index(n) for n in model.names]; ri = [C.ORDER.index(f'right_joint{i}') for i in range(1, 8)]
    def tick(t):
        arms = {'left': ArmInput(q[li], 0.001, np.zeros((0, 6)), 0.002), 'right': ArmInput(q[ri], 0.001, np.zeros((0, 6)), 0.0)}
        batch, st = eng.tick(t, arms, ctl.view(0.0), compliant=False)
        if batch is not None and eng.confirm_publish(t + 0.002): ctl.receive(batch, t + 0.002)
        ctl.step(t + 0.01); return st
    t = 0.0
    for _ in range(5): tick(t); t += p.period_s
    assert eng.fault is None
    st = tick(t + 4 * p.period_s)
    assert eng.fault == 'TICK_OVERRUN' and st['phase'] == 'FAULT'
    assert eng.tick(t + 5 * p.period_s, {}, ctl.view(0.0), compliant=False)[0] is None      # 之后不再发任何批次
