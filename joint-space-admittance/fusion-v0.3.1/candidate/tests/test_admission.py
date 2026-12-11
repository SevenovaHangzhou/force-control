"""逐关节准入：缺任何一项证据都停在较低的级别。"""
import json

import pytest

from gen3_joint_admittance.channel_contract import load_contract
from gen3_joint_admittance.config import load_config
from gen3_joint_admittance.joint_admission import AdmissionTable, JointEvidence, Level, evaluate_joint


def test_codex_contract_as_delivered_admits_nothing(fixtures_dir):
    """Codex 交接包里的 v3 契约：左 J3–J6 有通道，但零点、符号、标定接受、独立验证都没有，只能记录原始值。"""
    contract = load_contract(fixtures_dir / 'channel_contract_v3_pdo_verified.json')
    evidence = {f'left_joint{i}': JointEvidence(in_scope=True, max_level=Level.YIELD) for i in range(1, 8)}
    table = AdmissionTable('left', contract, evidence, model_lock_ok=True)
    assert [l.name for l in table.levels] == ['RAW_ONLY'] * 7
    assert 'DRIVE_SIDE_CHANNEL_NOT_SUPPORTED' in table.reasons[0]            # J1：只有驱动侧力矩
    assert {'MISSING_ZERO', 'MISSING_PHYSICAL_SIGN', 'CALIBRATION_NOT_ACCEPTED',
            'INDEPENDENT_VALIDATION_NOT_PASSED'} <= set(table.reasons[3])   # J4


def test_default_candidate_config_is_fail_closed():
    from pathlib import Path
    loaded = load_config(Path(__file__).resolve().parents[1] / 'config' / 'left_arm_joint_chain.candidate.json')
    assert not loaded.lock_reasons and loaded.permit_cap.name == 'NONE'
    assert [l.name for l in loaded.admission.levels] == ['REJECTED', 'REJECTED', 'RAW_ONLY', 'RAW_ONLY', 'RAW_ONLY', 'RAW_ONLY', 'REJECTED']
    chain = loaded.build_chain()
    assert not chain.residual_mask.any() and not chain.move_mask.any()


def test_levels_rise_only_with_evidence(calibrated):
    loaded = load_config(calibrated())
    assert [l.name for l in loaded.admission.levels] == ['REJECTED', 'REJECTED', 'YIELD', 'YIELD', 'YIELD', 'YIELD', 'REJECTED']
    channel = loaded.admission.channels[3]
    full = loaded.admission.evidence[3]
    steps = [
        (dict(in_scope=False), Level.REJECTED, 'OUT_OF_SCOPE'),
        (dict(block_average_verified=False), Level.RESIDUAL, 'BLOCK_AVERAGE_NOT_VERIFIED'),
        (dict(sample_rate_hz=None), Level.RESIDUAL, 'SAMPLE_RATE_NOT_VERIFIED'),
        (dict(resolution_nm=None), Level.RESIDUAL, 'RESOLUTION_NOT_VERIFIED'),
        (dict(thresholds={}), Level.RESIDUAL, 'THRESHOLDS_NOT_FROZEN'),
        (dict(baseline_report=None), Level.RESIDUAL, 'BASELINE_REPORT_MISSING'),
        (dict(shadow_report=' '), Level.SHADOW, 'SHADOW_ACCEPTANCE_MISSING'),
        (dict(stop_test_report=None), Level.PAUSE_STOP, 'STOP_TEST_MISSING'),
        (dict(yield_test_report=None), Level.PAUSE_STOP, 'YIELD_TEST_MISSING'),
        (dict(max_level=Level.SHADOW), Level.SHADOW, 'CAPPED_BY_MAX_LEVEL'),
    ]
    for change, expected, reason in steps:
        ev = JointEvidence(**{**full.__dict__, **change})
        level, reasons = evaluate_joint(channel, ev, True)
        assert level == expected and reason in reasons, (change, level, reasons)
    level, reasons = evaluate_joint(channel, full, model_lock_ok=False)
    assert level == Level.RAW_ONLY and reasons == ('MODEL_LOCK_FAILED',)


def test_hash_mismatch_demotes_every_joint(calibrated, tmp_path):
    path = calibrated()
    raw = json.loads(path.read_text(encoding='utf-8')); raw['model']['urdf_sha256'] = '0' * 64
    bad = tmp_path / 'bad.json'; bad.write_text(json.dumps(raw), encoding='utf-8')
    loaded = load_config(bad)
    assert 'LOADED_MODEL_HASH_MISMATCH' in loaded.lock_reasons
    assert max(loaded.admission.levels) <= Level.RAW_ONLY


@pytest.mark.parametrize('mutation, message', [
    (lambda c: c.update(extra=1), 'unknown fields in config'),
    (lambda c: c['timing'].update(typo=1), 'unknown fields in timing'),
    (lambda c: c.pop('validity'), 'missing section validity'),
    (lambda c: c['evidence'].update(right_joint3={'in_scope': True}), 'outside this side'),
    (lambda c: c['evidence']['left_joint4'].update(thresholds={'STATIC': [2.0, 1.0]}), 'invalid thresholds'),
    (lambda c: c['evidence']['left_joint4'].update(max_level='FULL'), 'unknown max_level'),
    (lambda c: c['response'].update(permit_cap='ANYTHING'), 'unknown permit_cap'),
    (lambda c: c['observer'].update(gain_rad_s=30.0), 'observer gain too high'),
])
def test_config_rejects_malformed_input(calibrated, tmp_path, mutation, message):
    raw = json.loads(calibrated().read_text(encoding='utf-8')); mutation(raw)
    path = tmp_path / 'm.json'; path.write_text(json.dumps(raw), encoding='utf-8')
    with pytest.raises(ValueError, match=message): load_config(path)
