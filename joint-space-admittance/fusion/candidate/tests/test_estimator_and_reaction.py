"""标定换算、观测器、零偏校验、响应状态机的限幅。"""
import numpy as np
import pytest

from gen3_joint_admittance.arm_dynamics import ArmDynamics
from gen3_joint_admittance.channel_contract import TorqueChannel
from gen3_joint_admittance.joint_admittance import ReactionManager, YieldParams
from gen3_joint_admittance.joint_contact_estimator import (ContactDetector, DetectorConfig, LinkTorqueObserver,
                                                           bias_update_consistent, calibration_to_contract,
                                                           contact_reconstruction, forearm_reference_point,
                                                           null_yield_estimate)

T1 = np.array([np.nan, np.nan, 0.6, 1.0, 0.4, 0.2, np.nan])


@pytest.fixture(scope='module')
def dyn(urdf_text):
    return ArmDynamics(urdf_text, 'left')


def test_calibration_round_trips_through_codex_contract():
    """本包的标定结果（斜率、N·m 零点）写进 Codex 的契约字段后，换算结果不变，包括负斜率。"""
    slope = np.array([np.nan, np.nan, 0.00104, -0.00096, 0.001, 0.001, np.nan]); zero = np.array([0, 0, 1.5, -2.0, 0.3, 0.0, 0])
    fields = calibration_to_contract(slope, zero)
    assert fields[0] is None and fields[3] == pytest.approx(dict(scale_to_nm=0.00096, physical_sign=-1, zero_raw=-2.0 / -0.00096))
    for j, raw in ((2, 12345.0), (3, -20000.0)):
        ch = TorqueChannel(joint=f'left_joint{j + 1}', source_object='0x3B69:00', source_kind='sensor_mnm', raw_unit='mN*m',
                           rated_torque_nm=None, calibration_accepted=True, independent_validation_passed=True,
                           source_version='t', **fields[j])
        assert ch.convert(raw) == pytest.approx(slope[j] * raw - zero[j])


def test_observer_static_start_and_partial_channels(dyn, home_pose):
    usable = np.array([0, 0, 1, 1, 1, 1, 0], bool); obs = LinkTorqueObserver(dyn, usable, 15.0)
    ext = np.array([9.0, 9.0, 2.0, -3.0, 1.0, 0.5, 9.0]); tau = dyn.gravity(home_pose) - ext
    tau[~usable] = np.nan
    r = obs.update(home_pose, np.zeros(7), tau, np.zeros(6), 0.02)
    assert np.allclose(r[usable], ext[usable], atol=1e-9) and np.isnan(r[~usable]).all()      # 第一帧就是静态残差
    for dt in (0.02, 0.013, 0.031, 0.02):
        r = obs.update(home_pose, np.zeros(7), tau, np.zeros(6), dt)
    assert np.allclose(r[usable], ext[usable], atol=1e-9)
    assert np.isnan(obs.update(home_pose, np.zeros(7), tau, np.full(6, np.nan), 0.02)).all()   # 输入无效：复位，不沿用旧值
    with pytest.raises(ValueError): obs.update(home_pose, np.zeros(7), tau, np.zeros(6), 0.08)  # 增益 × 间隔 ≥ 1


def test_tool_side_force_does_not_appear_as_link_torque(dyn, home_pose):
    """F0：传感器之后的力同时进入 LA77 读数和关节力矩，连杆残差为零。"""
    obs = LinkTorqueObserver(dyn, np.ones(7, bool), 15.0)
    w = np.array([10.0, -20.0, 40.0, 1.0, -2.0, 0.5])
    tau = dyn.gravity(home_pose) - dyn.wrench_torque(home_pose, w)
    assert np.abs(obs.update(home_pose, np.zeros(7), tau, w, 0.02)).max() < 1e-9


def test_bias_update_cross_check(dyn, home_pose):
    valid = np.isfinite(T1); bias = np.array([1.0, -2.0, 3.0, 0.0, 0.0, 0.0])
    ok, after, z = bias_update_consistent(dyn, home_pose, np.zeros(7), valid, T1, bias, bias + np.array([0.2, 0.1, -0.2, 0, 0, 0]))
    assert ok and z.max() < 1.0                                         # 零点几牛的正常漂移：一致
    swallowed = np.array([0.0, 0.0, 12.0, 0.0, 0.0, 0.0])               # 12 N 的持续接触被吃进零偏
    ok, after, z = bias_update_consistent(dyn, home_pose, np.zeros(7), valid, T1, bias, bias + swallowed)
    assert not ok and z.max() > 1.0 and np.isnan(after[~valid]).all()
    assert not bias_update_consistent(dyn, home_pose, np.zeros(7), np.zeros(7, bool), T1, bias, bias)[0]   # 没有可用关节时不给“通过”


def test_detector_hysteresis_levels_and_friction_band():
    det = ContactDetector(DetectorConfig(t1=T1.copy(), t2=np.array([np.nan, np.nan, 12, 12, 4, 4, np.nan])))
    r = np.array([np.nan, np.nan, 0.0, 1.1, 0, 0, np.nan]); qd = np.zeros(7)
    assert det.update(r, qd, 0.0)['level'] == 0 and det.update(r, qd, 0.0)['state'] == 'LINK'           # 去抖两个周期
    r[3] = 0.7; assert det.update(r, qd, 0.0)['level'] == 1                                             # 高于 0.6 倍，保持
    r[3] = 0.5; assert det.update(r, qd, 0.0)['state'] == 'CLEAR'
    r[3] = 13.0; det.update(r, qd, 7.0); out = det.update(r, qd, 7.0); assert out['level'] == 2 and out['state'] == 'BOTH'
    assert det.update(np.full(7, np.nan), qd, 0.0)['state'] == 'UNKNOWN'
    banded = ContactDetector(DetectorConfig(t1=T1.copy(), friction_band=np.array([0, 0, 0, 5.0, 0, 0, 0])))
    r = np.array([np.nan, np.nan, 0.0, 4.0, 0, 0, np.nan]); banded.update(r, qd, 0.0)
    assert banded.update(r, qd, 0.0)['state'] == 'CLEAR'                                                # 摩擦带以内不算接触


def test_null_yield_direction_only_for_confirmed_forearm_contact(dyn, home_pose):
    fr = dyn.frames(home_pose); n = np.linalg.svd(dyn.tool_jacobian(home_pose, fr))[2][-1]; valid = np.isfinite(T1)
    mid = forearm_reference_point(dyn); Jc, _ = dyn.point_jacobian(home_pose, 3, mid, fr)
    v = Jc @ n; axis = fr[1][4] - fr[1][3]; axis /= np.linalg.norm(axis)
    swivel = v - axis * (v @ axis); swivel /= np.linalg.norm(swivel); bend = np.cross(axis, swivel)
    for sign in (1.0, -1.0):
        F = sign * 30.0 * (0.9 * swivel + 0.436 * bend); tau = Jc.T @ F; r = np.where(valid, tau, 0.0)
        est = null_yield_estimate(dyn, home_pose, r, valid, n, 4, fr)
        assert est is not None and abs(est['cos']) > 0.8 and np.sign(est['tau_null']) == np.sign(n @ tau)   # 与含 J1、J2 的真值同号
        assert null_yield_estimate(dyn, home_pose, r, valid, n, 3, fr) is None                               # 只有 J3 越限：不给
        assert null_yield_estimate(dyn, home_pose, r, valid, n, 6, fr) is None
    rec = contact_reconstruction(dyn, home_pose, np.zeros(7), np.zeros(7, bool), 3, mid, fr)
    assert rec is None


def _drive(manager, seconds, level=1, state='LINK', r4=3.0, dt=0.02, est=None):
    n = np.ones(7) / np.sqrt(7); modes = []; speeds = []
    for _ in range(int(seconds / dt)):
        r = np.array([np.nan, np.nan, 0.0, r4, 0, 0, np.nan])
        det = dict(state=state, level=level, farthest=4, z=np.array([0, 0, 0, abs(r4), 0, 0, 0]))
        re = manager.update(det, r, n, est, dt)
        if not modes or modes[-1] != re.mode: modes.append(re.mode)
        speeds.append(manager.qd.copy())
    return modes, np.array(speeds)


def test_joint_yield_respects_speed_accel_and_travel():
    p = YieldParams(); m = ReactionManager(p, T1)
    modes, speeds = _drive(m, 12.0, level=2, r4=20.0)
    assert modes == ['JOINT_YIELD', 'STOP'] and m.stop_reason == 'RETREAT_LIMIT'
    seg = np.r_[0.0, speeds[:np.flatnonzero(speeds[:, 3])[-1] + 1, 3]]    # 退让阶段；进入 STOP 的那一拍输出直接清零，由引擎按制动上限处理
    acc = np.diff(seg) / 0.02; growth = np.diff(np.r_[0.0, np.abs(acc)]) / 0.02
    assert seg.max() <= p.joint_speed[3] + 1e-12 and seg.max() == pytest.approx(p.joint_speed[3])
    assert np.abs(acc).max() <= p.joint_accel[3] + 1e-9
    assert growth.max() <= p.joint_accel_rise + 1e-6                     # 起步平缓：加速度增大的速率有上限
    assert np.max(np.abs(m.retreat)) <= p.max_retreat_rad + p.joint_speed[3] * 0.02
    assert np.all(speeds[:, [0, 1, 2, 4, 5, 6]] == 0)                    # 没有外力矩的关节不动


def test_yield_never_reverses_and_times_out():
    m = ReactionManager(YieldParams(yield_timeout_s=3.0, max_retreat_rad=10.0, joint_speed=np.full(7, 0.001)), T1)
    modes, speeds = _drive(m, 5.0, level=2, r4=20.0)
    assert modes == ['JOINT_YIELD', 'STOP'] and m.stop_reason == 'YIELD_TIMEOUT'
    m = ReactionManager(YieldParams(), T1); _drive(m, 0.5, level=2, r4=20.0)
    modes, speeds = _drive(m, 2.0, level=0, state='CLEAR', r4=0.0)       # 力消失：只减速到零，不往回走
    assert speeds.min() >= 0.0 and speeds[-1, 3] == 0.0 and modes[-1] == 'NONE'


def test_real_dt_is_used_for_timers():
    slow = ReactionManager(YieldParams(allow_null_yield=False), T1); fast = ReactionManager(YieldParams(allow_null_yield=False), T1)
    a, _ = _drive(slow, 0.9, dt=0.03); b, _ = _drive(fast, 0.9, dt=0.01)
    assert a == b == ['PAUSE']                                           # 0.9 s：都还没到 1 s 的升级时间，与步长无关
    a, _ = _drive(slow, 0.2, dt=0.03); b, _ = _drive(fast, 0.2, dt=0.01)
    assert a[-1] == b[-1] == 'JOINT_YIELD'
    m = ReactionManager(YieldParams(allow_joint_yield=False, allow_null_yield=False), T1)
    modes, _ = _drive(m, 1.5); assert modes == ['PAUSE', 'STOP']
    m.clear_stop(); assert m.mode == 'NONE'


def test_bias_proposal_is_committed_only_after_joint_cross_check(dyn, home_pose):
    """零偏更新分两步：先出提议，用关节力矩核对，通过才写入。"""
    from gen3_joint_admittance.bias_tracker import BiasTracker, StaticWindow, ToolModel
    tool = ToolModel(3.34, np.array([0.0, 0.0, 0.07])); g = np.array([0.0, 0.0, 9.80665]); valid = np.isfinite(T1)
    def window(extra):
        mean = tool.gravity_wrench(g) + np.array([1.0, -2.0, 3.0, 0, 0, 0]) + extra
        return StaticWindow(stamp=1.0, count=400, mean=mean, std=np.full(6, 0.01), g_s=g)
    tracker = BiasTracker(tool, np.array([1.0, -2.0, 3.0, 0, 0, 0]))
    entry = tracker.update(window(np.array([0.3, 0.0, -0.2, 0, 0, 0])), True, apply=False)
    assert entry['accepted'] and not entry['applied'] and np.allclose(tracker.bias, [1, -2, 3, 0, 0, 0])
    ok, _, _ = bias_update_consistent(dyn, home_pose, np.zeros(7), valid, T1, entry['old'], entry['new'])
    tracker.commit(entry, ok); assert ok and entry['applied'] and tracker.bias[0] == pytest.approx(1.3)
    # 7 N 的持续接触混进了“无接触”窗口：单看 LA77 会被接受（小于 8 N 的单步上限），关节力矩把它挡住
    entry = tracker.update(window(np.array([0.3, 7.0, -0.2, 0, 0, 0])), True, apply=False)
    assert entry['accepted']
    ok, _, z = bias_update_consistent(dyn, home_pose, np.zeros(7), valid, T1, entry['old'], entry['new'])
    tracker.commit(entry, ok)
    assert not ok and z.max() > 1 and entry['reason'] == 'CONTRADICTS_JOINT_TORQUE' and tracker.bias[1] == pytest.approx(-2.0)
    with pytest.raises(ValueError): tracker.commit(entry, True)
