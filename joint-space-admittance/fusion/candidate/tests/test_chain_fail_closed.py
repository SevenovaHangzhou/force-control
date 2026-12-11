"""关节链：任何一项检查不过都输出 UNKNOWN；许可不到位时不产生动作。"""
import numpy as np
import pytest

from gen3_joint_admittance.config import load_config
from gen3_joint_admittance.runtime_guard import Permit


def _settle(chain, f, n=6, permit=Permit.NULL_YIELD, **kw):
    out = None
    for _ in range(n):
        inp, now = f.frame(**kw); out = chain.update(inp, now, permit)
    return out


def test_clear_then_link_contact_then_release(calibrated, feeder, home_pose):
    loaded = load_config(calibrated()); chain = loaded.build_chain(); f = feeder(loaded, home_pose)
    inp, now = f.frame(); _, status = chain.update(inp, now, Permit.NULL_YIELD)
    assert status['reason'] == 'WARMUP'
    reaction, status = _settle(chain, f)
    assert status['state'] == 'CLEAR' and status['regime'] == 'STATIC' and reaction.mode == 'NONE' and status['valid_for_detection']
    ext = np.array([0, 0, 0.0, 5.0, 0, 0, 0])
    reaction, status = _settle(chain, f, n=20, tau_ext=ext)
    assert status['state'] == 'LINK' and status['detection']['farthest'] == 4 and reaction.mode == 'PAUSE'
    assert status['residual'][3] == pytest.approx(5.0, abs=0.05)
    assert status['external_torque_nm'][3] == pytest.approx(-5.0, abs=0.05)      # Codex 的符号：实测 − 预测
    reaction, status = _settle(chain, f, n=40)
    assert status['state'] == 'CLEAR' and reaction.mode == 'NONE'


def test_contact_present_at_startup_is_seen_immediately(calibrated, feeder, home_pose):
    loaded = load_config(calibrated()); chain = loaded.build_chain(); f = feeder(loaded, home_pose)
    ext = np.array([0, 0, 0.0, 5.0, 0, 0, 0]); states = []
    for _ in range(4):
        inp, now = f.frame(tau_ext=ext); states.append(chain.update(inp, now, Permit.PAUSE_STOP)[1])
    assert states[0]['reason'] == 'WARMUP' and states[0]['residual'][3] == pytest.approx(5.0, abs=0.05)
    assert states[2]['state'] == 'LINK'                                           # 去抖两个周期


@pytest.mark.parametrize('override, reason', [
    (dict(runtime_model_sha256='f' * 64), 'RUNTIME_MODEL_HASH_MISMATCH'),
    (dict(runtime_model_sha256=''), 'RUNTIME_MODEL_HASH_MISSING'),
    (dict(producer_instance_id=''), 'MISSING_PRODUCER_INSTANCE'),
    (dict(wrench_frame='left_tool0'), 'WRENCH_FRAME_MISMATCH'),
    (dict(wrench_bias_valid=False), 'WRENCH_BIAS_INVALID'),
    (dict(wrist_force_ext_N=float('nan')), 'WRIST_FORCE_INVALID'),
    (dict(wrench=np.full(6, np.nan)), 'NONFINITE_INPUT'),
    (dict(q=np.zeros(6)), 'WRONG_SHAPE'),
    (dict(valid_samples=np.array([0, 0, 20, 3, 20, 20, 0])), 'TOO_FEW_VALID_SAMPLES:left_joint4'),
    (dict(averaging_lag_s=-0.001), 'AVERAGING_LAG_INVALID'),
    (dict(averaging_lag_s=0.06), 'AVERAGING_LAG_INVALID'),
    (dict(averaging_lag_s=0.021), None),
    (dict(averaging_lag_s=float('nan')), 'AVERAGING_LAG_INVALID'),
    (dict(averaging_lag_s=0.0095), None),
    (dict(temperature_c=None), None),
])
def test_invalid_inputs_give_unknown(calibrated, feeder, home_pose, override, reason):
    loaded = load_config(calibrated()); chain = loaded.build_chain(); f = feeder(loaded, home_pose)
    _settle(chain, f)
    inp, now = f.frame(**override); reaction, status = chain.update(inp, now, Permit.NULL_YIELD)
    if reason is None:
        assert status['state'] == 'CLEAR'; return
    assert status['state'] == 'UNKNOWN' and status['reason'] == reason and not status['valid_for_detection']
    assert reaction.mode == 'NONE' and reaction.speed_scale == 0.3                 # 链在回路里时只限速


def test_time_faults_and_wrench_sync(calibrated, feeder, home_pose):
    loaded = load_config(calibrated()); chain = loaded.build_chain(); f = feeder(loaded, home_pose)
    _settle(chain, f)
    inp, now = f.frame(); assert chain.update(inp, now + 0.2, Permit.NONE)[1]['reason'] == 'STALE_OR_FUTURE_DATA'
    inp, now = f.frame(); chain.update(inp, now, Permit.NONE)
    inp.stamp_s -= 0.0; assert chain.update(inp, now, Permit.NONE)[1]['reason'] == 'SOURCE_TIME_NOT_INCREASING'
    inp, now = f.frame(); inp.wrench_stamp_s -= 0.05
    assert chain.update(inp, now, Permit.NONE)[1]['reason'] == 'WRENCH_NOT_SYNCHRONOUS'
    inp, now = f.frame(dt=0.3); assert chain.update(inp, now, Permit.NONE)[1]['reason'] == 'WARMUP'      # 断流后重新起步
    f.session = 'other'; inp, now = f.frame(); assert chain.update(inp, now, Permit.NONE)[1]['reason'] == 'WARMUP'


def test_velocity_pose_and_temperature_scope(calibrated, feeder, home_pose):
    loaded = load_config(calibrated(validity__temperature_range_c=[15.0, 45.0],
                                    validity__q_min_rad=(home_pose - 0.5).tolist(), validity__q_max_rad=(home_pose + 0.5).tolist()))
    chain = loaded.build_chain(); f = feeder(loaded, home_pose)
    _settle(chain, f, temperature_c=30.0)
    inp, now = f.frame(temperature_c=None); assert chain.update(inp, now)[1]['reason'] == 'TEMPERATURE_MISSING'
    inp, now = f.frame(temperature_c=60.0); assert chain.update(inp, now)[1]['reason'] == 'TEMPERATURE_OUT_OF_RANGE'
    f.q = f.q + np.array([0, 0, 0, 0.002, 0, 0, 0]); inp, now = f.frame(temperature_c=30.0)
    assert chain.update(inp, now)[1]['regime'] == 'LOW_SPEED'                      # 0.1 rad/s
    f.q = f.q + np.array([0, 0, 0, 0.01, 0, 0, 0]); inp, now = f.frame(temperature_c=30.0)
    assert chain.update(inp, now)[1]['reason'] == 'VELOCITY_OUT_OF_SCOPE'          # 0.5 rad/s，没验证过
    f.q = home_pose + np.array([0, 0, 0, 0.6, 0, 0, 0]); _settle(chain, f, n=2, temperature_c=30.0)
    inp, now = f.frame(temperature_c=30.0); assert chain.update(inp, now)[1]['reason'] == 'POSE_OUT_OF_VALIDATED_RANGE'


@pytest.mark.parametrize('level, permit, expected_modes', [
    ('RESIDUAL', Permit.NULL_YIELD, {'NONE'}),          # 只有残差，没有阈值
    ('SHADOW', Permit.NULL_YIELD, {'NONE'}),            # 影子：检出但不动作
    ('PAUSE_STOP', Permit.NULL_YIELD, {'PAUSE', 'STOP'}),
    ('YIELD', Permit.NONE, {'NONE'}),                   # 关节准入了，但没有许可
    ('YIELD', Permit.PAUSE_STOP, {'PAUSE', 'STOP'}),
    ('YIELD', Permit.JOINT_YIELD, {'PAUSE', 'JOINT_YIELD', 'STOP'}),
])
def test_actions_are_bounded_by_level_and_permit(calibrated, feeder, home_pose, level, permit, expected_modes):
    loaded = load_config(calibrated(level=level, thresholds=level != 'RESIDUAL')); chain = loaded.build_chain()
    f = feeder(loaded, home_pose); _settle(chain, f, permit=permit)
    ext = np.array([0, 0, 0.0, 5.0, 0, 0, 0]); modes = set(); moved = False; states = set()
    for _ in range(450):
        inp, now = f.frame(tau_ext=ext); reaction, status = chain.update(inp, now, permit)
        modes.add(reaction.mode); states.add(status['state'])
        moved |= reaction.joint_velocity is not None and bool(np.any(reaction.joint_velocity != 0))
    assert modes - {'NONE'} <= expected_modes and (modes == {'NONE'}) == (expected_modes == {'NONE'})
    assert moved == ('JOINT_YIELD' in expected_modes)
    if level == 'RESIDUAL': assert states == {'UNKNOWN'} and status['reason'] == 'THRESHOLDS_NOT_ADMITTED' and status['residual'] is not None
    else: assert 'LINK' in states


def test_joint_yield_moves_only_admitted_joints(calibrated, feeder, home_pose, tmp_path):
    import json
    path = calibrated(permit='JOINT_YIELD'); raw = json.loads(path.read_text(encoding='utf-8'))
    raw['evidence']['left_joint4']['max_level'] = 'PAUSE_STOP'                      # J4 可以触发，但不许动
    path2 = tmp_path / 'j4_no_move.json'; path2.write_text(json.dumps(raw), encoding='utf-8')
    loaded = load_config(path2); chain = loaded.build_chain(); f = feeder(loaded, home_pose); _settle(chain, f)
    ext = np.array([0, 0, 3.0, 5.0, 0, 0, 0]); velocity = np.zeros(7)
    for _ in range(120):
        inp, now = f.frame(tau_ext=ext); reaction, _ = chain.update(inp, now, Permit.JOINT_YIELD)
        if reaction.joint_velocity is not None: velocity = np.maximum(velocity, np.abs(reaction.joint_velocity))
    assert velocity[2] > 0 and velocity[3] == 0 and np.all(velocity[[0, 1, 4, 5, 6]] == 0)


def test_null_yield_requires_separate_admission(calibrated, feeder, home_pose):
    loaded = load_config(calibrated(null=False)); chain = loaded.build_chain(); f = feeder(loaded, home_pose); _settle(chain, f)
    ext = np.array([0, 0, 4.0, 2.0, 0, 0, 0]); modes = set()
    for _ in range(40):
        inp, now = f.frame(tau_ext=ext); modes.add(chain.update(inp, now, Permit.NULL_YIELD)[0].mode)
    assert 'NULL_YIELD' not in modes
