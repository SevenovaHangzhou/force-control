"""影子数据：按 Codex 的规范化采集契约写行，并按“范围内的关节”做离线判定（无 I/O、无 ROS）。

Codex 的 admittance_acceptance 要求 14 轴全部有效、全部冻结阈值才给结论。先做左臂 J3–J6 时这个条件满足不了，
所以这里按范围判定：范围内的关节沿用它的指标定义（基线均值/标准差/P99、加载窗口的带符号峰值），
范围外的关节明确标为未评估。字段名与它保持一致，便于日后合并。

符号：行里的 measured − predicted 就是 Codex 的 external_torque，等于 −τ_ext（执行器为抵抗外力多出的力矩）。
"""
from __future__ import annotations

from collections import defaultdict
import math
from statistics import fmean
from typing import Mapping, Sequence

import numpy as np

JOINT_NAMES = tuple(f'{side}_joint{i}' for side in ('left', 'right') for i in range(1, 8))


def _list14(side, values):
    out = [None] * 14; offset = 0 if side == 'left' else 7
    for j, v in enumerate(values):
        out[offset + j] = None if (v is None or (isinstance(v, float) and not math.isfinite(v))) else v
    return out


def shadow_row(side: str, scope: Sequence[bool], stamp_s: float, session: str, status: Mapping, phase: str, *,
               source_valid=True, collision_ok=True, stop_path_ready=True,
               test_joint=None, expected_sign=None, contact_expected=False) -> dict:
    """由 JointChain.update() 的 status 生成一行。没有残差的周期（UNKNOWN 且无数值）不写力矩。"""
    r = status.get('residual'); tau = status.get('torque_nm'); qd = status.get('velocity_rad_s')
    have = r is not None and tau is not None
    measured = [float(tau[j]) if have and scope[j] and np.isfinite(tau[j]) else None for j in range(7)]
    predicted = [float(tau[j] + r[j]) if have and scope[j] and np.isfinite(r[j]) else None for j in range(7)]
    valid = [bool(have and scope[j] and np.isfinite(r[j])) for j in range(7)]
    names = [f'{side}_joint{j + 1}' for j in range(7)]
    return dict(kind='joint', stamp_s=float(stamp_s), producer_instance_id=session, phase=phase,
                source_valid=bool(source_valid), collision_ok=bool(collision_ok), stop_path_ready=bool(stop_path_ready),
                measured_torque_nm=_list14(side, measured), predicted_torque_nm=_list14(side, predicted),
                joint_velocity_rad_s=_list14(side, [float(v) for v in qd] if qd is not None else [None] * 7),
                channel_valid=_list14(side, valid), model_valid=have, calibration_valid=have,
                test_joint=test_joint, expected_sign=expected_sign, contact_expected=bool(contact_expected),
                scope_joints=[n for n, s in zip(names, scope) if s], state=status.get('state'),
                reason=status.get('reason'), regime=status.get('regime'), parameters_hash=status.get('parameters_hash'))


def _percentile(values, probability):
    x = sorted(values); k = (len(x) - 1) * probability; lo = math.floor(k); hi = math.ceil(k)
    return x[lo] if lo == hi else x[lo] + (x[hi] - x[lo]) * (k - lo)


def analyze_scope(rows: Sequence[Mapping], scope_joints: Sequence[str], threshold_on_nm: Mapping[str, float],
                  threshold_off_nm: Mapping[str, float], *, minimum_phase_samples=10, minimum_baseline_duration_s=5.0,
                  low_speed_velocity_rad_s=0.2) -> dict:
    """范围内关节的影子验收判定。返回 dict(data_status, errors, metrics, not_evaluated)。"""
    scope = list(scope_joints)
    if not scope or any(j not in JOINT_NAMES for j in scope): raise ValueError('invalid scope')
    not_evaluated = [j for j in JOINT_NAMES if j not in scope]
    if not rows: return dict(data_status='WAITING_DATA', errors=['NO_SAMPLES'], metrics={}, not_evaluated=not_evaluated)
    errors = []
    for j in scope:
        on, off = threshold_on_nm.get(j), threshold_off_nm.get(j)
        if on is None or off is None: errors.append(f'{j}:THRESHOLD_NOT_FROZEN')
        elif not (0 <= float(off) < float(on)): errors.append(f'{j}:INVALID_HYSTERESIS')
    if errors: return dict(data_status='BLOCKED_CONFIGURATION', errors=errors, metrics={}, not_evaluated=not_evaluated)
    index = [JOINT_NAMES.index(j) for j in scope]
    stamps = []; sessions = set(); parsed = []; phases = defaultdict(list)
    for n, row in enumerate(rows):
        if row.get('kind') != 'joint': errors.append(f'ROW_{n}_KIND_MISMATCH')
        stamp = row.get('stamp_s')
        if not isinstance(stamp, (int, float)) or not math.isfinite(stamp): errors.append(f'ROW_{n}_INVALID_STAMP'); continue
        stamps.append(float(stamp)); sessions.add(row.get('producer_instance_id'))
        for flag in ('source_valid', 'collision_ok', 'stop_path_ready'):
            if row.get(flag) is not True: errors.append(f'ROW_{n}_{flag.upper()}_FALSE')
        try:
            m, p, v, ok = (row['measured_torque_nm'], row['predicted_torque_nm'], row['joint_velocity_rad_s'], row['channel_valid'])
            if any(ok[i] is not True for i in index): raise ValueError('SCOPE_CHANNEL_INVALID')
            if row.get('model_valid') is not True or row.get('calibration_valid') is not True: raise ValueError('MODEL_OR_CALIBRATION_INVALID')
            residual = {j: float(m[i]) - float(p[i]) for j, i in zip(scope, index)}
            speed = max(abs(float(v[i])) for i in index)
            if not all(math.isfinite(x) for x in residual.values()) or not math.isfinite(speed): raise ValueError('NONFINITE')
        except (KeyError, TypeError, ValueError) as exc:
            errors.append(f'ROW_{n}_{str(exc) or type(exc).__name__}'); continue
        item = dict(row=row, residual=residual, speed=speed, stamp=float(stamp)); parsed.append(item)
        phases[str(row.get('phase'))].append(item)
    if len(stamps) == len(rows) and any(b <= a for a, b in zip(stamps, stamps[1:])): errors.append('SOURCE_TIME_NOT_STRICTLY_INCREASING')
    if len(sessions) > 1 or None in sessions or '' in sessions: errors.append('PRODUCER_INSTANCE_CHANGED_OR_MISSING')
    if errors: return dict(data_status='FAIL', errors=sorted(set(errors)), metrics={}, not_evaluated=not_evaluated)

    baseline = phases['baseline']; failures = []
    if len(baseline) < minimum_phase_samples:
        return dict(data_status='WAITING_DATA', errors=['INSUFFICIENT_PHASE_BASELINE'],
                    metrics=dict(baseline_samples=len(baseline)), not_evaluated=not_evaluated)
    if max(item['speed'] for item in parsed) > low_speed_velocity_rad_s: failures.append('VELOCITY_OUT_OF_SCOPE')
    by_joint = {}; false_alarm_rows = 0
    for j in scope:
        values = [item['residual'][j] for item in baseline]; mean = fmean(values)
        by_joint[j] = dict(mean_nm=mean, std_nm=math.sqrt(fmean([(v - mean) ** 2 for v in values])),
                           abs_p99_nm=_percentile([abs(v) for v in values], 0.99),
                           abs_max_nm=max(abs(v) for v in values), threshold_on_nm=float(threshold_on_nm[j]))
        if by_joint[j]['abs_max_nm'] >= float(threshold_on_nm[j]): failures.append(f'{j}:BASELINE_EXCEEDS_THRESHOLD')
    for item in baseline:
        if item['row'].get('state') not in (None, 'CLEAR', 'END'): false_alarm_rows += 1
    if false_alarm_rows: failures.append('FALSE_ALARM_IN_BASELINE')
    duration = baseline[-1]['stamp'] - baseline[0]['stamp']
    if duration < minimum_baseline_duration_s: failures.append('BASELINE_TOO_SHORT')

    windows = defaultdict(list)
    for item in phases['load']:
        row = item['row']; joint, sign = row.get('test_joint'), row.get('expected_sign')
        if joint not in scope or sign not in (-1, 1) or row.get('contact_expected') is not True:
            failures.append('INVALID_LOAD_WINDOW_LABEL'); continue
        windows[(joint, int(sign))].append(item)
    load = {}
    for j in scope:
        for sign in (-1, 1):
            values = windows[(j, sign)]; key = f'{j}:{sign:+d}'
            if len(values) < minimum_phase_samples: failures.append(f'{key}:INSUFFICIENT_LOAD_SAMPLES'); continue
            peak = max(sign * item['residual'][j] for item in values)
            detected = sum(1 for item in values if item['row'].get('state') in ('LINK', 'BOTH'))
            load[key] = dict(sample_count=len(values), signed_peak_nm=peak, threshold_on_nm=float(threshold_on_nm[j]),
                             detected_fraction=detected / len(values),
                             other_scope_joint_peak_nm=max((abs(item['residual'][k]) for item in values for k in scope if k != j), default=0.0))
            if peak < float(threshold_on_nm[j]): failures.append(f'{key}:THRESHOLD_NOT_REACHED')
            elif detected == 0: failures.append(f'{key}:NOT_DETECTED_BY_CHAIN')
    released = [item for item in phases['release'] if item['row'].get('state') not in (None, 'CLEAR', 'END')]
    metrics = dict(baseline_duration_s=duration, baseline_by_joint=by_joint, baseline_false_alarm_rows=false_alarm_rows,
                   maximum_joint_speed_rad_s=max(item['speed'] for item in parsed), load_windows=load,
                   release_rows_still_in_contact=len(released))
    return dict(data_status='PASS' if not failures else 'FAIL', errors=sorted(set(failures)), metrics=metrics,
                not_evaluated=not_evaluated)
