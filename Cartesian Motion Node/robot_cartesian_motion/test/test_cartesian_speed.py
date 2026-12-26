"""High-speed line following on bent, redundant revolute arms, without ROS."""
import xml.etree.ElementTree as ET
import threading

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from robot_cartesian_motion.cartesian.real_collision import CollisionPolicy
from robot_cartesian_motion.cartesian.real_model import ArtifactMink
from robot_cartesian_motion.cartesian.real_distance import RealDistanceSource
from robot_cartesian_motion.cartesian.real_source import RealRollingSource
from test_cartesian_runtime import robot, SETTINGS  # noqa: F401 - shared pytest fixture


@pytest.fixture
def bent_arms(robot):
    xml, parameters, positions = robot
    root = ET.fromstring(xml)
    axes = ('0 0 1', '0 1 0', '1 0 0', '0 1 0', '1 0 0', '0 1 0', '0 0 1')
    for side, y in (('left', -1.), ('right', 1.)):
        for i, axis in enumerate(axes, 1):
            joint = root.find(f"joint[@name='{side}_joint{i}']")
            joint.set('type', 'revolute')
            joint.find('axis').set('xyz', axis)
            joint.find('origin').set('xyz', f'.12 {y if i == 1 else 0} 0')
            positions[f'{side}_joint{i}'] = (.2, .4, -.2, -.8, .2, .6, .1)[i - 1]
            root.find(f"link[@name='{side}_link{i}']/collision/geometry/sphere").set('radius', '.01')
    model = ArtifactMink(ET.tostring(root, encoding='unicode'), parameters, settings=SETTINGS,
        mesh_lookup=lambda _: None, collision_policy=CollisionPolicy(**SETTINGS['collision']))
    return model, positions


@pytest.mark.parametrize('speed', [5., 20., 50.])
@pytest.mark.parametrize('sign', [-1., 1.])
def test_fast_translation_keeps_line_and_selected_speed(bent_arms, speed, sign):
    model, positions = bent_arms
    source = RealRollingSource(model, positions, 'left')
    chain = model.chains['left']
    indices = [model.names.index(n) for n in chain.names]
    start = chain.fk(source.anchor.q[indices])[:3, 3]
    knots = [source.anchor]
    actual_speeds, transverse = [], []
    for batch in range(5):
        anchor = knots[-1]
        tail = source.rollout(anchor, [anchor.time_ns + i * 20_000_000 for i in range(1, 21)],
                              [0., sign * speed / 1000., 0.])
        source.validate([anchor, *tail])
        knots.extend(tail)
    for knot in knots[50:]:
        pose, jac = chain.fk_jacobian(knot.q[indices])
        actual_speeds.append(np.linalg.norm(jac[:3] @ knot.v[indices]) * 1000)
        transverse.append(np.linalg.norm((pose[:3, 3] - start)[[0, 2]]) * 1000)
    assert .8 * speed < np.mean(actual_speeds) < 1.05 * speed
    assert max(actual_speeds) < 1.05 * speed
    assert max(transverse) < .1


@pytest.mark.parametrize('side', ['left', 'right'])
def test_fast_absolute_target_converges_and_preserves_bounded_dynamics(bent_arms, side):
    model, positions = bent_arms
    source = RealDistanceSource(model, positions, side)
    chain = model.chains[side]
    indices = [model.names.index(n) for n in chain.names]
    start = chain.fk([positions[n] for n in chain.names])
    target = start[:3, 3] + np.array([0., .08, 0.])
    source.prepare_pose({'kind': 'move_pose', 'target_xyz_mm': target * 1000,
        'target_rpy_deg': Rotation.from_matrix(start[:3, :3]).as_euler('xyz', degrees=True),
        'speed_mm_s': 50., 'speed_deg_s': 3.}, threading.Event())
    assert source.info['max_path_error_mm'] < .01
    knots = [source.at(t) for t in range(0, source.end_ns + 1, 20_000_000)]
    for offset in range(0, len(knots) - 1, 64):
        source.validate(knots[offset:offset + 65])
    speeds = []
    for knot in knots:
        _, jac = chain.fk_jacobian(knot.q[indices])
        speeds.append(np.linalg.norm(jac[:3] @ knot.v[indices]))
    assert max(speeds) <= .0505
    assert chain.fk(source.endpoint[indices])[:3, 3] == pytest.approx(target, abs=1e-5)
    assert np.max(np.abs(knots[-1].v)) == 0
