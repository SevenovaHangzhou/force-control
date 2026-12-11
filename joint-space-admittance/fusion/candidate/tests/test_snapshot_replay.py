"""回放：2026-11-26 的真机静态快照（每轴 20 个样本，约 0.1 s 一个）。

只能用来核对三件事：通道的量化台阶、未标定时链必须拒绝给结论、恒为零的通道会被判为卡死。
快照没有 J1、J2、J7 的位置，也没有 LA77 读数，不能用来算残差。
"""
import json

import numpy as np
import pytest

from gen3_joint_admittance.config import load_config

LEFT = {3: 13, 4: 14, 5: 15, 6: 16}          # 关节 → 环位
RIGHT = {3: 21, 4: 22, 5: 23, 6: 24}


@pytest.fixture(scope='module')
def snapshot(fixtures_dir):
    path = fixtures_dir / 'joint_torque_static_snapshot_20261126.json'
    if not path.is_file():
        pytest.skip('现场快照随内部证据归档')
    return json.loads(path.read_text(encoding='utf-8'))


def test_torque_steps_follow_output_encoder_counts(snapshot):
    """力矩读数随位置计数成台阶变化：J3、J4 约 1.2 N·m/计数，J5 约 0.74，J6 约 0.28。"""
    expected = {3: 1.21, 4: 1.20, 5: 0.74, 6: 0.275}
    for joint, ring in LEFT.items():
        a = np.array(snapshot['samples'][str(ring)], float); pos, torque = a[:, 0], a[:, 1] / 1000.0
        slope = abs(np.polyfit(pos, torque, 1)[0])
        assert slope == pytest.approx(expected[joint], rel=0.05)
        assert 0.8 < pos.std() < 1.6                                   # 抖动约一到一个半计数


def test_right_j3_j4_read_zero(snapshot):
    for joint in (3, 4):
        torque = np.array(snapshot['samples'][str(RIGHT[joint])], float)[:, 1]
        assert np.all(torque == 0)
    for joint in (5, 6):
        assert np.ptp(np.array(snapshot['samples'][str(RIGHT[joint])], float)[:, 1]) > 0


def test_uncalibrated_chain_refuses_real_data(snapshot, feeder, home_pose):
    """用交接包原样的契约回放真机数据：没有比例、零点、符号的验收，链不给任何数值结论。"""
    from pathlib import Path
    loaded = load_config(Path(__file__).resolve().parents[1] / 'config' / 'left_arm_joint_chain.candidate.json')
    chain = loaded.build_chain(); f = feeder(loaded, home_pose)
    samples = {j: np.array(snapshot['samples'][str(r)], float) for j, r in LEFT.items()}
    for k in range(20):
        raw = np.full(7, np.nan)
        for j in LEFT: raw[j - 1] = samples[j][k, 1]
        inp, now = f.frame(raw_torque=raw, dt=0.02)
        reaction, status = chain.update(inp, now)
        assert status['state'] == 'UNKNOWN' and status['reason'] == 'NO_ADMITTED_JOINTS'
        assert status['residual'] is None and reaction.mode == 'NONE' and reaction.speed_scale == 1.0


def test_constant_zero_channel_is_flagged_stuck(snapshot, calibrated, feeder, home_pose):
    """把右臂 J4 恒为零的读数喂给一条已准入的通道：2 s 后判为卡死，整条链输出 UNKNOWN。"""
    loaded = load_config(calibrated(level='SHADOW')); chain = loaded.build_chain(); f = feeder(loaded, home_pose)
    zeros = np.array(snapshot['samples'][str(RIGHT[4])], float)[:, 1]
    reasons = []
    for k in range(130):
        inp, now = f.frame()
        raw = inp.raw_torque.copy(); raw[3] = zeros[k % len(zeros)]; inp.raw_torque = raw
        _, status = chain.update(inp, now); reasons.append(status['reason'])
    assert reasons[-1].startswith('CHANNEL_FAULT_LATCHED:left_joint4')
    assert any(r.startswith('TORQUE_CHANNEL_CONSTANT:left_joint4') for r in reasons)
    first = next(i for i, r in enumerate(reasons) if r.startswith('TORQUE_CHANNEL_CONSTANT'))
    assert 95 <= first <= 105                                          # 约 2 s
