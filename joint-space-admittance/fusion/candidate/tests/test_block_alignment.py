"""块平均力矩与块末关节状态的时间对齐（T37 M0 第 4 项，Codex 用 MuJoCo 发现）。

力矩和 LA77 是 20 个 1 kHz 样本的平均，时间中心比块末早 9.5 ms。手臂在动的时候，如果观测器把重力项和 J_sᵀ·w
取在块末姿态上，这 9.5 ms 里的变化会原样变成假残差。这里用候选自己的逆动力学造一段无接触的正弦运动来检查：
不对齐时假残差是多少，对齐之后剩多少，以及链默认用的提前量对不对。
"""
import numpy as np
import pytest

from gen3_joint_admittance.bias_tracker import ToolModel
from gen3_joint_admittance.config import load_config
from gen3_joint_admittance.joint_chain import ChainInput
from gen3_joint_admittance.joint_contact_estimator import LinkTorqueObserver
from gen3_joint_admittance.runtime_guard import Permit

T = 0.02; N = 20; TS = 1e-3; LAG = (N - 1) / 2 * TS          # 9.5 ms
AMP = 0.6 * np.deg2rad([8, 6, 10, 12, 15, 10, 20]); OMEGA = 2 * np.pi * 0.15; PHASE = np.arange(7)   # 关节速度不超过 0.2 rad/s
TOOL = ToolModel(3.34, np.array([0.0, 0.0, 0.07])); BOX = ToolModel(20.0, np.array([0.0, 0.0, 0.30]))


def _state(q0, t):
    ph = OMEGA * t + PHASE
    return q0 + AMP * np.sin(ph), AMP * OMEGA * np.cos(ph), -AMP * OMEGA ** 2 * np.sin(ph)


def _instant(dyn, q0, t):
    """t 时刻的 (不含腕力项的关节力矩, 空载腕力, 20 kg 时的腕力)。腕力只算传感器之后那部分的重力。"""
    q, qd, qdd = _state(q0, t); fr = dyn.frames(q); h = 1e-5
    Md = (dyn.mass_matrix(q + qd * h) - dyn.mass_matrix(q - qd * h)) / (2 * h)
    arm = dyn.mass_matrix(q, fr) @ qdd + Md @ qd - dyn.kinetic_gradient(q, qd) + dyn.gravity(q, frames=fr)
    g_s = dyn.sensor_jacobian(q, fr)[1].T @ dyn.gravity_root
    w0 = TOOL.gravity_wrench(g_s); w20 = w0 + BOX.gravity_wrench(g_s)
    return np.array([arm - dyn.wrench_torque(q, w, fr) for w in (w0, w20)]), np.array([w0, w20])


@pytest.fixture(scope='module')
def blocks(tmp_path_factory):
    """每 20 ms 一块：块末的 q、q̇，以及块内力矩和腕力的平均值（空载、20 kg 两组）。
    20 个等间隔样本的平均，用以块中心为中点、半宽 10 ms 的三点高斯求积代替，二阶以内与逐点平均一致。"""
    from conftest import FIX
    from gen3_joint_admittance.arm_dynamics import ArmDynamics
    dyn = ArmDynamics((FIX / 'alfav3_mobile_1124_compat.urdf').read_text(encoding='utf-8'), 'left')
    donor = {b.name: b for b in ArmDynamics((FIX / 'unified_20261112_r2_robot_alfav3_mobile.urdf').read_text(encoding='utf-8'), 'left').bodies}
    dyn.bodies = [donor[b.name] if b.name in dyn.missing else b for b in dyn.bodies]; dyn.missing = []
    import yaml
    home = yaml.safe_load((FIX / 'home.yaml').read_text(encoding='utf-8'))['positions']; q0 = np.array([home[n] for n in dyn.names])
    nodes = np.array([-np.sqrt(0.6), 0.0, np.sqrt(0.6)]) * 0.010; weights = np.array([5, 8, 5]) / 18
    out = []
    for k in range(1, 91):                                   # 1.8 s
        t_end = k * T; tau = np.zeros((2, 7)); w = np.zeros((2, 6))
        for x, a in zip(nodes, weights):
            ti, wi = _instant(dyn, q0, t_end - LAG + x); tau += a * ti; w += a * wi
        q, qd, _ = _state(q0, t_end)
        out.append(dict(t=t_end, q=q, qd=qd, tau=tau, w=w))
    return dyn, out


def _peak(dyn, blocks, payload, lag, velocity):
    obs = LinkTorqueObserver(dyn, np.ones(7, bool), 15.0); peak = np.zeros(7); q_prev = None
    for b in blocks:
        qd = b['qd'] if velocity == 'true' else (np.zeros(7) if q_prev is None else (b['q'] - q_prev) / T)
        q_prev = b['q']
        r = obs.update(b['q'], qd, b['tau'][payload], b['w'][payload], T, mean_lag_s=lag)
        if b['t'] > 0.6: peak = np.maximum(peak, np.abs(r))
    return peak


@pytest.mark.parametrize('velocity', ['true', 'difference'])
def test_observer_needs_the_averaging_lag_when_the_arm_moves(blocks, velocity):
    dyn, data = blocks
    # 不对齐：空载时 J1、J2 上是百分之几牛米，带 20 kg 时 J3 上是零点几牛米，与仿真里的一级阈值（0.6 N·m）同量级
    before0 = _peak(dyn, data, 0, 0.0, velocity); before20 = _peak(dyn, data, 1, 0.0, velocity)
    assert before0[:2].max() > 0.03 and before20[2] > 0.2
    # 对齐之后：所有关节、两种负载都在 0.01 N·m 以内
    after0 = _peak(dyn, data, 0, LAG, velocity); after20 = _peak(dyn, data, 1, LAG, velocity)
    assert after0.max() < 0.01 and after20.max() < 0.01
    assert before20[2] / after20[2] > 30


def test_block_mean_torque_needs_block_mean_wrench(blocks):
    """力矩用块平均、腕力却取块末瞬时值，两者差半个窗，带载时假残差同样很大。腕力必须和力矩在同一段时间里平均。"""
    dyn, data = blocks
    obs = LinkTorqueObserver(dyn, np.ones(7, bool), 15.0); peak = np.zeros(7)
    for b in data:
        g_s = dyn.sensor_jacobian(b['q'])[1].T @ dyn.gravity_root
        w_end = TOOL.gravity_wrench(g_s) + BOX.gravity_wrench(g_s)
        r = obs.update(b['q'], b['qd'], b['tau'][1], w_end, T, mean_lag_s=LAG)
        if b['t'] > 0.6: peak = np.maximum(peak, np.abs(r))
    assert peak[2] > 0.2


def _chain_peak(calibrated, blocks, name, **over):
    dyn, data = blocks
    loaded = load_config(calibrated(name)); chain = loaded.build_chain(); peak = np.zeros(7); lags = set(); states = set()
    for b in data:
        raw = np.full(7, np.nan); raw[2:6] = b['tau'][1][2:6] * 1000.0          # 夹具里的契约：0.001 N·m 每原始单位
        fields = dict(stamp_s=100.0 + b['t'], producer_instance_id='unit-session', q=b['q'].copy(), raw_torque=raw,
                      valid_samples=np.array([0, 0, 20, 20, 20, 20, 0]), wrench=b['w'][1], wrench_stamp_s=100.0 + b['t'],
                      wrench_frame='left_ft_sensor_link', wrench_bias=np.zeros(6), wrench_bias_valid=True,
                      wrist_force_ext_N=0.0, runtime_model_sha256=loaded.lock.urdf_sha256)
        fields.update(over)
        _, status = chain.update(ChainInput(**fields), 100.0 + b['t'] + 0.002, Permit.NONE)
        if b['t'] > 0.6:
            assert status['residual'] is not None, status['reason']
            peak = np.fmax(peak, np.abs(status['residual'])); lags.add(round(status['averaging_lag_s'], 6)); states.add(status['state'])
    return peak, lags, states


def test_chain_aligns_by_default_and_reports_the_lag(calibrated, blocks):
    """链的实际输入：块末位置、差分速度、两个块平均值，带 20 kg。默认按 20 个有效样本推出 9.5 ms。"""
    peak, lags, states = _chain_peak(calibrated, blocks, 'aligned')
    assert lags == {0.0095} and np.nanmax(peak) < 0.01 and states == {'CLEAR'}
    forced, lags0, _ = _chain_peak(calibrated, blocks, 'unaligned', averaging_lag_s=0.0)
    assert lags0 == {0.0} and forced[2] > 0.2                # 强行不对齐：J3 上的假残差是对齐后的几十倍


def test_single_sample_blocks_use_no_lag(calibrated, feeder, home_pose):
    loaded = load_config(calibrated('single', timing__min_valid_samples=1)); chain = loaded.build_chain(); f = feeder(loaded, home_pose)
    status = None
    for _ in range(4):
        inp, now = f.frame(valid_samples=np.array([0, 0, 1, 1, 1, 1, 0])); _, status = chain.update(inp, now, Permit.NONE)
    assert status['averaging_lag_s'] == 0.0
    inp, now = f.frame(valid_samples=np.array([0, 0, 1, 1, 1, 1, 0]), averaging_lag_s=0.003); _, status = chain.update(inp, now, Permit.NONE)
    assert status['averaging_lag_s'] == pytest.approx(0.003)


def test_wrench_and_torque_blocks_must_share_the_time_window(calibrated, feeder, home_pose):
    """默认只容许 2 ms 的时间戳差。带载运动时两者每差 1 ms 就有百分之几牛米的假残差，20 ms 的旧容差会放过超过一级阈值的误差。"""
    loaded = load_config(calibrated('sync')); chain = loaded.build_chain(); f = feeder(loaded, home_pose)
    for _ in range(4):
        inp, now = f.frame(); _, status = chain.update(inp, now, Permit.NONE)
    assert status['state'] == 'CLEAR'
    inp, now = f.frame(); inp.wrench_stamp_s -= 0.001; assert chain.update(inp, now, Permit.NONE)[1]['state'] == 'CLEAR'
    inp, now = f.frame(); inp.wrench_stamp_s -= 0.005
    assert chain.update(inp, now, Permit.NONE)[1]['reason'] == 'WRENCH_NOT_SYNCHRONOUS'


def test_default_candidate_config_uses_the_tight_sync_tolerance():
    import json
    from pathlib import Path
    cfg = json.loads((Path(__file__).resolve().parents[1] / 'config' / 'left_arm_joint_chain.candidate.json').read_text(encoding='utf-8'))
    assert cfg['timing']['wrench_sync_tolerance_s'] == 0.002
