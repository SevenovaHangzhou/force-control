"""影子数据行与按范围的离线判定。"""
import numpy as np

from gen3_joint_admittance.config import load_config
from gen3_joint_admittance.runtime_guard import Permit
from gen3_joint_admittance.shadow_record import JOINT_NAMES, analyze_scope, shadow_row

SCOPE = [f'left_joint{i}' for i in (3, 4, 5, 6)]
ON = dict(zip(SCOPE, (0.6, 1.0, 0.4, 0.2))); OFF = {k: 0.6 * v for k, v in ON.items()}


def _collect(calibrated, feeder, home_pose, windows):
    """windows：[(阶段, 帧数, 外力矩, 被测关节, 期望符号)]。期望符号按 Codex 的 实测 − 预测。"""
    loaded = load_config(calibrated(level='SHADOW')); chain = loaded.build_chain(); f = feeder(loaded, home_pose)
    scope = [n in SCOPE for n in loaded.admission.names]; rows = []
    for phase, frames, ext, joint, sign in windows:
        for k in range(frames):
            inp, now = f.frame(tau_ext=ext); _, status = chain.update(inp, now, Permit.NONE)
            if status['reason'] == 'WARMUP' or (phase in ('load', 'release') and k < 12): continue      # 去掉建立和回落的过程
            rows.append(shadow_row('left', scope, inp.stamp_s, inp.producer_instance_id, status, phase,
                                   test_joint=joint, expected_sign=sign, contact_expected=phase == 'load'))
    return rows


def _full_protocol():
    w = [('baseline', 300, None, None, None)]
    for j, name in zip((2, 3, 4, 5), SCOPE):
        for sign in (1, -1):
            ext = np.zeros(7); ext[j] = -sign * 3.0 * ON[name]            # 实测 − 预测 = −τ_ext
            w += [('load', 40, ext, name, sign), ('release', 40, None, None, None)]
    return w


def test_rows_follow_codex_contract_and_scope(calibrated, feeder, home_pose):
    rows = _collect(calibrated, feeder, home_pose, [('baseline', 20, None, None, None)])
    row = rows[-1]
    assert row['kind'] == 'joint' and row['phase'] == 'baseline' and row['scope_joints'] == SCOPE
    assert len(row['measured_torque_nm']) == 14 and len(row['channel_valid']) == 14
    idx = [JOINT_NAMES.index(n) for n in SCOPE]
    assert all(row['channel_valid'][i] for i in idx) and not any(row['channel_valid'][i] for i in range(14) if i not in idx)
    assert all(row['measured_torque_nm'][i] is None for i in range(14) if i not in idx)   # 范围外不写数，不拿 0 充数
    assert row['state'] == 'CLEAR' and row['parameters_hash']


def test_scope_analysis_passes_full_protocol(calibrated, feeder, home_pose):
    result = analyze_scope(_collect(calibrated, feeder, home_pose, _full_protocol()), SCOPE, ON, OFF)
    assert result['data_status'] == 'PASS', result['errors']
    assert set(result['not_evaluated']) == set(JOINT_NAMES) - set(SCOPE)
    m = result['metrics']; assert m['baseline_false_alarm_rows'] == 0 and m['release_rows_still_in_contact'] == 0
    assert len(m['load_windows']) == 8 and all(w['detected_fraction'] > 0.9 for w in m['load_windows'].values())
    assert m['load_windows']['left_joint4:+1']['signed_peak_nm'] > 2.5


def test_scope_analysis_failures(calibrated, feeder, home_pose):
    rows = _collect(calibrated, feeder, home_pose, _full_protocol())
    assert analyze_scope([], SCOPE, ON, OFF)['data_status'] == 'WAITING_DATA'
    assert analyze_scope(rows, SCOPE, {**ON, 'left_joint4': None}, OFF)['data_status'] == 'BLOCKED_CONFIGURATION'
    missing = [r for r in rows if not (r['phase'] == 'load' and r['test_joint'] == 'left_joint5' and r['expected_sign'] == -1)]
    assert 'left_joint5:-1:INSUFFICIENT_LOAD_SAMPLES' in analyze_scope(missing, SCOPE, ON, OFF)['errors']
    wrong_sign = [dict(r, expected_sign=-r['expected_sign']) if r['phase'] == 'load' and r['test_joint'] == 'left_joint3' else r for r in rows]
    assert any(e.startswith('left_joint3') and e.endswith('THRESHOLD_NOT_REACHED') for e in analyze_scope(wrong_sign, SCOPE, ON, OFF)['errors'])
    session = [dict(r, producer_instance_id='other') if i > 50 else r for i, r in enumerate(rows)]
    assert analyze_scope(session, SCOPE, ON, OFF)['data_status'] == 'FAIL'
    unsafe = [dict(r, stop_path_ready=False) if i == 5 else r for i, r in enumerate(rows)]
    assert 'ROW_5_STOP_PATH_READY_FALSE' in analyze_scope(unsafe, SCOPE, ON, OFF)['errors']
    noisy = [dict(r) for r in rows]; i4 = JOINT_NAMES.index('left_joint4')
    noisy[10]['measured_torque_nm'] = list(noisy[10]['measured_torque_nm']); noisy[10]['measured_torque_nm'][i4] += 2.0
    assert 'left_joint4:BASELINE_EXCEEDS_THRESHOLD' in analyze_scope(noisy, SCOPE, ON, OFF)['errors']
    short = [r for r in rows if r['phase'] != 'baseline'] + []
    assert analyze_scope(short, SCOPE, ON, OFF)['data_status'] == 'WAITING_DATA'
