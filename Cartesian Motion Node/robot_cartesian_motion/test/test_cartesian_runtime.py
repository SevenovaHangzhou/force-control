"""Synthetic two-arm robot: no ROS, external robot files or motor transport."""
from copy import deepcopy
import threading
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from robot_cartesian_motion.cartesian.arm_layout import ArmLayout
from robot_cartesian_motion.cartesian.errors import JogError
from robot_cartesian_motion.cartesian.observer import ReadOnlyJog
from robot_cartesian_motion.cartesian.real_collision import CollisionPolicy
from robot_cartesian_motion.cartesian.real_model import ArtifactMink
from robot_cartesian_motion.cartesian.real_source import RealRollingSource
from robot_cartesian_motion.cartesian.real_distance import RealDistanceSource
from robot_cartesian_motion.cartesian.current_stream import CurrentStream
from robot_cartesian_motion.cartesian.pose_input import pose_command

SETTINGS = {'base_frame': 'mount_frame', 'direction_frame': 'body_frame',
            'arms': {'left': 'left_tcp', 'right': 'right_tcp'},
            'collision': {'minimum_distance_m': .03, 'detection_distance_m': .12, 'gain': .05}}


def test_readonly_collision_policy_cannot_be_used_for_motion(robot):
    from robot_cartesian_motion.cartesian.runtime import Runtime
    xml, parameters, _ = robot
    with pytest.raises(JogError, match='未配置碰撞策略'):
        Runtime(xml, parameters['joints'], parameters, SETTINGS | {'collision': None}, lambda _: None)


def test_observation_does_not_relax_motion_joint_contract(robot):
    xml, parameters, _ = robot
    names = parameters['joints'][:7] + ['unknown_lift']
    with pytest.raises(JogError):
        ArmLayout(xml, names, SETTINGS, observation_only=True)
    with pytest.raises(JogError):
        ArmLayout(xml, names, SETTINGS)


@pytest.fixture
def robot():
    root = ET.Element('robot', name='analytic')
    for name in ('body_frame', 'mount_frame'):
        ET.SubElement(root, 'link', name=name)
    joint = ET.SubElement(root, 'joint', name='mount', type='fixed')
    ET.SubElement(joint, 'parent', link='body_frame')
    ET.SubElement(joint, 'child', link='mount_frame')
    for side, y in (('left', -.07), ('right', .07)):
        axes = ('1 0 0', '0 1 0', '0 0 1', '1 0 0', '0 1 0', '0 0 1', '0 0 1')
        parent = 'mount_frame'
        for i, axis in enumerate(axes, 1):
            name = f'{side}_link{i}'
            link = ET.SubElement(root, 'link', name=name)
            inertia = ET.SubElement(link, 'inertial')
            ET.SubElement(inertia, 'mass', value='1')
            ET.SubElement(inertia, 'inertia', ixx='1', iyy='1', izz='1', ixy='0', ixz='0', iyz='0')
            shape = ET.SubElement(ET.SubElement(link, 'collision'), 'geometry')
            ET.SubElement(shape, 'sphere', radius='.04')
            visual = ET.SubElement(ET.SubElement(link, 'visual'), 'geometry')
            ET.SubElement(visual, 'sphere', radius='.04')
            joint = ET.SubElement(root, 'joint', name=f'{side}_joint{i}',
                                  type='prismatic' if i < 4 else 'revolute')
            ET.SubElement(joint, 'parent', link=parent)
            ET.SubElement(joint, 'child', link=name)
            ET.SubElement(joint, 'axis', xyz=axis)
            ET.SubElement(joint, 'origin', xyz=f'.12 {y if i == 1 else 0} 0')
            ET.SubElement(joint, 'limit', lower='-2', upper='2', velocity='1')
            parent = name
        ET.SubElement(root, 'link', name=side + '_tcp')
        joint = ET.SubElement(root, 'joint', name=side + '_tip', type='fixed')
        ET.SubElement(joint, 'parent', link=parent)
        ET.SubElement(joint, 'child', link=side + '_tcp')
    names = [f'{side}_joint{i}' for side in ('right', 'left') for i in range(1, 8)]
    parameters = {'joints': names, 'joint_position_lower': [-2.] * 14,
                  'joint_position_upper': [2.] * 14, 'joint_velocity_limits': [1.] * 14,
                  'joint_acceleration_limits': [2.] * 14,
                  'stop_deceleration': [3.] * 14,
                  'stop_jerk': [3.] * 14,
                  'position_margins': [.05] * 14,
                  'replace_lead_ms': 4, 'max_horizon_ms': 600, 'buffer_capacity': 64}
    return ET.tostring(root, encoding='unicode'), parameters, {n: 0. for n in names}


@pytest.fixture
def collision_model(robot):
    xml, parameters, positions = robot
    return ArtifactMink(xml, parameters, settings=SETTINGS, mesh_lookup=lambda _: None,
                        collision_policy=CollisionPolicy(**SETTINGS['collision'])), positions


@pytest.fixture
def observer(robot):
    xml, parameters, positions = robot
    jog = ReadOnlyJog(xml, None, joint_names=parameters['joints'], settings=SETTINGS)
    sample = {'readonly': True, 'domain_id': None, 'source_valid': True,
              'model_sha256': jog.planner.chain.model_hash,
              'observed': {'positions': positions}, 'receive_age_s': {'positions': .01}}
    assert jog.ingest(sample)
    return jog, sample, None


@pytest.mark.parametrize('sides', [('left',), ('right',), ('left', 'right')])
def test_live_joint_order_selects_complete_arms_and_keeps_peer_collision_feedback(robot, sides):
    xml, parameters, positions = robot
    p = deepcopy(parameters)
    indices = [i for i, n in enumerate(p['joints']) if n.split('_')[0] in sides]
    for key, values in p.items():
        if isinstance(values, list):
            p[key] = [values[i] for i in indices]
    model = ArtifactMink(xml, p, settings=SETTINGS, mesh_lookup=lambda _: None,
                         collision_policy=CollisionPolicy(**SETTINGS['collision']))
    assert set(model.chains) == set(sides)
    assert model.collision.counts['between_arms'] == 49
    assert len(model.required_feedback_names) == 14
    model.configuration(positions)
    with pytest.raises(JogError, match='缺少'):
        model.configuration({n: v for n, v in positions.items() if n != 'left_joint1'})
    with pytest.raises(JogError):
        ArmLayout(xml, p['joints'][:-1], SETTINGS)


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('direction', [(.0005, 0, 0), (0, .0005, 0), (0, 0, .0005)])
def test_more_than_256_points_use_bounded_continuous_c2_windows(collision_model, side, direction):
    model, positions = collision_model
    stream = CurrentStream(RealRollingSource(model, positions, side), model.parameters, 10**9)
    stream.acknowledge(snapshot())
    now = 880_000_000
    total = 0
    for seq in range(1, 17):
        old = list(stream.committed)
        window = stream.propose(now, np.asarray(direction))
        total += len(window['points'])
        stream.sent({'send_result': 0, 'rolling': snapshot(seq)})
        assert stream.propose(now, np.asarray(direction)) is None
        stream.acknowledge(snapshot(seq))
        if old:
            anchor = next(k for k in old if k.time_ns == stream.committed[-21].time_ns)
            for key in ('q', 'v', 'a'):
                assert np.array_equal(getattr(anchor, key), getattr(stream.committed[-21], key))
        assert len(stream.committed) < 64
        now += 40_000_000
    assert total > 256 and stream.replacements == 15
    frozen = [i for i, n in enumerate(model.names) if n not in model.chains[side].names]
    assert np.array_equal(stream.committed[-1].q[frozen], stream.source.initial[frozen])


def snapshot(sequence=0, phase=2):
    return {'controller': {'epoch': 7, 'state': 1, 'last_sequence': sequence,
                            'last_result': 0, 'stop_reason': 0},
            'state_age_s': .01, 'phase': phase, 'last_sent_sequence': sequence}


@pytest.mark.parametrize('side', ['left', 'right'])
def test_relative_and_absolute_pose_share_the_same_tcp_frame(collision_model, side):
    model, positions = collision_model
    source = RealDistanceSource(model, positions, side)
    initial = model.chains[side].fk([positions[n] for n in model.chains[side].names])
    target = (initial[:3, 3] * 1000 + [1., 0, 0]).tolist()
    command = pose_command('move_pose', {'frame': SETTINGS['base_frame'],
                            'target_xyz_mm': target, 'speed_mm_s': 5.}, SETTINGS['base_frame'])
    source.prepare_pose(command, threading.Event())
    final = source.at(source.end_ns)
    curve = model.chains[side].fk(final.q[source.indices])
    assert curve[:3, 3] * 1000 == pytest.approx(target, abs=.01)
    assert np.array_equal(final.v, np.zeros(14))
    rotation = RealDistanceSource(model, positions, side)
    command = pose_command('move_rpy', {'frame': 'j7', 'relative_rpy_deg': [.5, 0, 0],
                            'speed_deg_s': 5.}, SETTINGS['base_frame'])
    rotation.prepare_pose(command, threading.Event())
    end = rotation.at(rotation.end_ns)
    assert model.chains[side].fk(end.q[rotation.indices])[:3, 3] == pytest.approx(initial[:3, 3], abs=1e-6)


def test_overlapping_geometry_is_rejected_before_generating_windows(collision_model):
    model, positions = collision_model
    with pytest.raises(JogError) as exc:
        RealRollingSource(model, positions | {'left_joint2': .1}, 'left')
    assert exc.value.code == 'real_collision'


def test_joint_target_large_body_stl_preserves_extreme_vertices():
    from robot_cartesian_motion.cartesian.collision_model import _body_stl
    count = 200_001
    triangles = np.zeros(count, dtype=[('normal', '<f4', 3), ('points', '<f4', (3, 3)), ('attr', '<u2')])
    triangles['points'][0] = np.eye(3)
    triangles['points'][-1, 0] = (-2, 0, 0)
    raw = bytes(80) + count.to_bytes(4, 'little') + triangles.tobytes()
    compact = _body_stl(raw)
    assert int.from_bytes(compact[80:84], 'little') == 4
    vertices = np.frombuffer(compact, triangles.dtype, offset=84)['points'].reshape(-1, 3)
    assert set(map(tuple, vertices)) == {(1, 0, 0), (0, 1, 0), (0, 0, 1), (-2, 0, 0)}
    with pytest.raises(JogError, match='长度错误'):
        _body_stl(raw[:-1])
