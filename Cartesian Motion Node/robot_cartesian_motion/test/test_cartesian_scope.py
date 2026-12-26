"""The JTC scope can hold a lift while Rolling commands exactly one or two arms."""
from copy import deepcopy
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from robot_cartesian_motion.arm.model import load_arm_model
from robot_cartesian_motion.arm.console_types import ConsoleError
from robot_cartesian_motion.cartesian.errors import JogError
from robot_cartesian_motion.cartesian.real_source import RealRollingSource
from robot_cartesian_motion.cartesian.runtime import Runtime
from test_cartesian_runtime import robot as robot, SETTINGS


@pytest.fixture
def lift_robot(robot):
    xml, parameters, positions = robot
    root = ET.fromstring(xml)
    mount = root.find("joint[@name='mount']")
    mount.set('type', 'prismatic')
    ET.SubElement(mount, 'axis', xyz='0 0 1')
    ET.SubElement(mount, 'limit', lower='-1', upper='1', velocity='.1')
    inertia = ET.SubElement(root.find("link[@name='mount_frame']"), 'inertial')
    ET.SubElement(inertia, 'mass', value='1')
    ET.SubElement(inertia, 'inertia', ixx='1', iyy='1', izz='1', ixy='0', ixz='0', iyz='0')
    return ET.tostring(root, encoding='unicode'), parameters, positions | {'mount': .2}


@pytest.mark.parametrize('sides', [('left',), ('right',), ('left', 'right')])
def test_single_and_dual_arm_rolling_keep_lift_out_of_commands(lift_robot, sides):
    xml, parameters, positions = lift_robot
    p = deepcopy(parameters)
    indices = [i for i, n in enumerate(parameters['joints']) if n.split('_')[0] in sides]
    for key, value in p.items():
        if isinstance(value, list):
            p[key] = [value[i] for i in indices]
    scope = p['joints'] + ['mount']
    runtime = Runtime(xml, scope, p, SETTINGS, lambda _: None)
    try:
        model = runtime.keyboard.model
        assert model.names == tuple(p['joints'])
        assert model.held_joint_names == ('mount',)
        assert 'mount' in model.required_feedback_names
        source = RealRollingSource(model, positions, sides[0])
        lift = model.qpos['mount']
        assert source.config.q[lift] == .2
        knots = source.rollout(source.anchor, [20_000_000, 40_000_000], np.array([.0005, 0., 0.]))
        assert all(len(k.q) == len(p['joints']) for k in knots)
        assert source.config.q[lift] == .2
        with pytest.raises(JogError, match='mount'):
            model.configuration({n: v for n, v in positions.items() if n != 'mount'})
    finally:
        runtime.close()


@pytest.mark.parametrize('change', ['reordered', 'unknown', 'duplicate', 'missing_arm_joint'])
def test_auxiliary_support_does_not_relax_arm_mapping(lift_robot, change):
    xml, parameters, _ = lift_robot
    names = list(parameters['joints']) + ['mount']
    p = deepcopy(parameters)
    if change == 'reordered':
        p['joints'][0], p['joints'][1] = p['joints'][1], p['joints'][0]
    elif change == 'unknown':
        p['joints'][0] = 'unknown'
    elif change == 'duplicate':
        p['joints'][0] = p['joints'][1]
    else:
        p['joints'].remove('right_joint1')  # Even a prismatic arm joint cannot be treated as a lift.
    with pytest.raises(JogError) as exc:
        Runtime(xml, names, p, SETTINGS, lambda _: None)
    assert exc.value.code == 'real_axes'


def test_latest_rolling_window_includes_the_lift_as_axis_fifteen(lift_robot):
    xml, parameters, positions = lift_robot
    names = parameters['joints'] + ['mount']
    p = deepcopy(parameters)
    p['joints'] = names
    p['joint_position_lower'] += [-1.0]
    p['joint_position_upper'] += [1.0]
    p['joint_velocity_limits'] += [.1]
    p['joint_acceleration_limits'] += [1.0]
    p['stop_deceleration'] += [1.0]
    p['stop_jerk'] += [1.0]
    p['position_margins'] += [.001]
    runtime = Runtime(xml, names, p, SETTINGS, lambda _: None)
    try:
        model = runtime.keyboard.model
        assert model.axis_count == 15
        assert model.bounds[:2, -1] == pytest.approx([-.999, .999])
        source = RealRollingSource(model, positions, 'left')
        knots = source.rollout(source.anchor, [20_000_000, 40_000_000], np.array([.001, 0, 0]))
        assert all(k.q[-1] == .2 and k.v[-1] == 0 for k in knots)
    finally:
        runtime.close()
def test_lift_feedback_blocks_takeover_when_missing(lift_robot):
    from types import SimpleNamespace
    xml, parameters, positions = lift_robot
    runtime = Runtime(xml, parameters['joints'] + ['mount'], parameters, SETTINGS, lambda _: None)
    try:
        runtime.observer.ingest({'readonly': True, 'domain_id': None, 'source_valid': True,
            'model_sha256': runtime.observer.planner.chain.model_hash,
            'observed': {'positions': {n: v for n, v in positions.items() if n != 'mount'}},
            'receive_age_s': {'positions': .01}})
        entry = SimpleNamespace(compatible=True, received_at=time.monotonic(), status={
            'lease': 'you', 'motion_enabled': True, 'motion_ready': True,
            'control_authority': {'phase': 'leased'}})
        state = runtime.keyboard.status(entry)
        assert not state['can_arm'] and 'mount' in ';'.join(state['arming_blockers'])
        assert state['held_joint_names'] == ['mount']
    finally:
        runtime.close()
