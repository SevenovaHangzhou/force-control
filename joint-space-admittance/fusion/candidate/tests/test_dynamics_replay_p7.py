"""回放：用 Codex 的 P7 仿真数据（MuJoCo 4.0.0，unified-20261112-r2 + 16 姿态拟合的工具）核对本包的动力学模型。

两边是各自独立的实现：P7 的力矩分项来自 MuJoCo，本包的来自 arm_dynamics.py 的显式公式。
数据是原文件每 10 行取 1 行、只留左臂列的副本，来源和哈希见 fixtures/PROVENANCE.json。
"""
import csv

import numpy as np
import pytest

from gen3_joint_admittance.arm_dynamics import ArmDynamics

FILES = ['p7_DEV_A_LOW_left_decimated.csv', 'p7_DEV_B_MEDIUM_left_decimated.csv',
         'p7_DEV_C_HIGH_left_decimated.csv', 'p7_VAL_D_HELD_OUT_left_decimated.csv']


@pytest.fixture(scope='module')
def whole_arm(fixtures_dir):
    d = ArmDynamics((fixtures_dir / 'p7_dynamics_fitted_payload.urdf').read_text(encoding='utf-8'), 'left')
    return d.with_bodies([d.distal])          # P7 的模型是整臂带工具；本包平时在传感器处分界，这里把工具并回去


@pytest.mark.parametrize('name', FILES)
def test_torque_terms_match_mujoco(fixtures_dir, whole_arm, name):
    rows = list(csv.reader(open(fixtures_dir / name, encoding='utf-8'))); header = rows[0]; data = np.array(rows[1:], float)
    col = lambda prefix: [header.index(f'{prefix}_left_joint{i}') for i in range(1, 8)]
    worst = dict(gravity=0.0, gravity_981=0.0, inertia=0.0, velocity=0.0); peak = dict(gravity=0.0, inertia=0.0, velocity=0.0)
    for r in data[::3]:
        q, qd, qdd = r[col('q_rad')], r[col('qd_rad_s')], r[col('qdd_rad_s2')]
        fr = whole_arm.frames(q); g = whole_arm.gravity(q, frames=fr); M = whole_arm.mass_matrix(q, fr)
        h = 1e-6; Mdot = (whole_arm.mass_matrix(q + h * qd) - whole_arm.mass_matrix(q - h * qd)) / (2 * h)
        c = Mdot @ qd - whole_arm.kinetic_gradient(q, qd)                 # C(q,q̇)·q̇
        ref = {key: r[col(f'tau_{key}_nm')] for key in peak}
        for key, mine in (('gravity', g), ('inertia', M @ qdd), ('velocity', c)):
            worst[key] = max(worst[key], float(np.abs(mine - ref[key]).max())); peak[key] = max(peak[key], float(np.abs(ref[key]).max()))
        worst['gravity_981'] = max(worst['gravity_981'], float(np.abs(g * 9.81 / 9.80665 - ref['gravity']).max()))
    assert peak['gravity'] > 30.0                                         # 数据确实有内容
    assert worst['inertia'] < 1e-5 and worst['velocity'] < 1e-5           # 惯性项和速度项：一致到数值精度
    # 重力项相差万分之三：P7 的仿真用的是 MuJoCo 默认的 9.81，本包和 unified_gravity_loss.json 用的是 9.80665。
    # 按 9.81 换算后同样一致到数值精度。
    assert 0.005 < worst['gravity'] < 0.03 and worst['gravity_981'] < 1e-5


def test_new_assembly_model_has_same_kinematics_as_unified(fixtures_dir):
    """新版总装模型缺腕部三个连杆的质量，配置里借用 unified 模型的值。前提是两个模型的运动学一致。"""
    new = ArmDynamics((fixtures_dir / 'alfav3_mobile_1124_compat.urdf').read_text(encoding='utf-8'), 'left')
    old = ArmDynamics((fixtures_dir / 'unified_20261112_r2_robot_alfav3_mobile.urdf').read_text(encoding='utf-8'), 'left')
    assert new.missing == ['left_link5', 'left_link6', 'left_link7'] and old.missing == []
    rng = np.random.default_rng(0)
    for _ in range(40):
        q = rng.uniform(np.maximum(old.lower, new.lower), np.minimum(old.upper, new.upper))
        a = old.frames(q)[0][6] @ old.sensor_in_link7; b = new.frames(q)[0][6] @ new.sensor_in_link7
        assert np.abs(a - b).max() < 5e-6
