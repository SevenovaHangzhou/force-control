"""两份 URDF 的连杆质量相差两到三倍时，S1 的静态标定是否还成立（离线，几秒）。
完整数字见 sims/model_mismatch_study.py 的输出。"""
import numpy as np
import pytest


@pytest.fixture(scope='module')
def study():
    import model_mismatch_study as S
    W = S.World(seed=7); a, u = S.models(W)
    return S, W, a, u


def test_link3_link4_mass_is_not_identifiable_from_j3_j6(study):
    """J3–J6 的静态力矩只看得到 link3、link4 的一阶矩，看不到它们的质量；腕部三个连杆的质量看得到。
    所以静态标定分不出两份模型谁的连杆质量对，标定结果里 link3、link4 的质量只是先验值。"""
    S, W, a, u = study
    sens = S.identifiability(W, a, n=60)
    assert np.all(sens[:4, 0] < 1e-9) and np.all(sens[4:, 0] > 1.0)
    assert np.all(sens[:2, 1:] < 1e-9) and np.all(sens[2:, 1:].max(axis=1) > 1.0)


@pytest.mark.parametrize('direction', ['estimator_1124', 'estimator_unified'])
def test_static_calibration_absorbs_urdf_disagreement(study, direction):
    S, W, a, u = study
    nom, donor = (a, u) if direction == 'estimator_1124' else (u, a)
    truth = S.truth_from(nom, donor)
    rms0, _ = S.gravity_gap(S.World(seed=0), nom, S.truth_from(nom, donor, 1.0), n=60)
    assert rms0[1] > 1.5                                   # 不标定时 J4 上差 2 N·m 以上的量级
    for seed in (101, 102, 103):
        Wk = S.World(seed=seed); Wk.truth = truth
        c = S.calibrate(Wk, nom)
        assert np.all(c['rms'] <= S.S1_GATE), (direction, seed, c['rms'])
        assert all(abs(c['slope'][j] * 1000 * S.GAIN[j] - 1) < 0.03 for j in S.SENSOR)
        # link3、link4 的质量没有被数据改动
        assert np.allclose([c['cal'].bodies[i].mass for i in (2, 3)], [nom.bodies[i].mass for i in (2, 3)], atol=1e-6)


def test_inertia_mismatch_survives_static_calibration(study):
    """静态标定之后，质量的分歧还留在惯性项里：J4 上每 1 rad/s² 约 0.2–0.4 N·m。"""
    S, W, a, u = study
    worst = []
    for nom, donor in ((a, u), (u, a)):
        Wk = S.World(seed=7); Wk.truth = S.truth_from(nom, donor)
        c = S.calibrate(Wk, nom)
        _, _, mx = S.inertia_gap(Wk, c['cal'], Wk.truth, n=80)
        worst.append(mx)
    worst = np.array(worst)
    assert 0.1 < worst[:, 1].min() and worst[:, 1].max() < 0.6      # J4
    assert worst[:, 2:].max() < 0.05                                 # J5、J6 基本不受影响
