"""Reach estimates check only a continuous local prefix and never send commands."""
import asyncio
from copy import deepcopy

import mink
import pytest

from robot_cartesian_motion.cartesian.errors import JogError
from robot_cartesian_motion.cartesian.reach_estimate import estimate
from robot_cartesian_motion.cartesian.reach_preview import run as preview, same_positions, position_tolerances
from robot_cartesian_motion.cartesian.real_collision import CollisionPolicy
from robot_cartesian_motion.cartesian.real_model import ArtifactMink
from robot_cartesian_motion.cartesian.runtime import Runtime
from robot_cartesian_motion.arm.model import load_arm_model
from test_cartesian_runtime import robot as robot, SETTINGS
from test_cartesian_scope import lift_robot as lift_robot


def make(robot):
    xml, parameters, positions = robot
    return ArtifactMink(xml, parameters, settings=SETTINGS, mesh_lookup=lambda _: None,
        collision_policy=CollisionPolicy(**SETTINGS['collision'])), positions


def test_rays_find_peer_collision_and_keep_other_arm_frozen(robot, monkeypatch):
    model, positions = make(robot)
    checked = []
    original = model.collision.check_curve
    def check(curve, config):
        for name in model.chains['right'].names:
            assert config.q[model.qpos[name]] == positions[name]
        checked.append(curve)
        return original(curve, config)
    monkeypatch.setattr(model.collision, 'check_curve', check)
    result = estimate(model, positions, 'left', cap_m=.05)
    rays = {ray['axis']: ray for ray in result['rays']}
    assert checked and len(rays) == 6
    assert 29 <= rays['y+']['length_mm'] <= 30
    assert rays['y+']['reason'] == 'collision_margin'
    for axis in ('x+', 'x-', 'y-', 'z+', 'z-'):
        assert rays[axis]['length_mm'] == pytest.approx(50)
        assert rays[axis]['capped'] and rays[axis]['reason'] == 'search_cap'
    assert result['origin_mm'] == pytest.approx([840, -70, 0])


def test_rejected_interval_is_never_skipped_to_a_distant_solution(robot, monkeypatch):
    model, positions = make(robot)
    def blocked(curve, config):
        if curve(1)[model.names.index('left_joint1')] > .012:
            raise JogError('real_collision', 'blocked interval')
    monkeypatch.setattr(model.collision, 'check_curve', blocked)
    ray = estimate(model, positions, 'left', cap_m=.03)['rays'][0]
    assert 11.5 <= ray['length_mm'] <= 12
    assert ray['reason'] == 'real_collision' and not ray['capped']


def test_solver_failure_and_budget_are_not_claimed_as_mechanical_limits(robot, monkeypatch):
    model, positions = make(robot)
    def fail(*args, **kwargs):
        raise mink.NoSolutionFound('daqp')
    monkeypatch.setattr(mink, 'solve_ik', fail)
    result = estimate(model, positions, 'right', cap_m=.02)
    assert all(ray['length_mm'] == 0 and ray['reason'] == 'ik_boundary' for ray in result['rays'])
    result = estimate(model, positions, 'left', ray_budget_s=0)
    assert all(ray['length_mm'] == 0 and ray['reason'] == 'budget' for ray in result['rays'])


def test_lift_snapshot_and_real_spawn_worker(lift_robot):
    xml, parameters, positions = lift_robot
    runtime = Runtime(xml, parameters['joints']+['mount'], parameters, SETTINGS, lambda _: None)
    try:
        required = runtime.keyboard.model.required_feedback_names
        captured = {n: positions[n] for n in required}
        result = asyncio.run(preview(runtime.reach_spec, captured, 'left', lambda: True))
        assert result['ok'] and len(result['rays']) == 6
        assert result['frame'] == 'mount_frame'
        assert positions['mount'] == .2
        tolerance = position_tolerances(xml)
        assert same_positions(positions, captured, tolerance)
        assert not same_positions(positions | {'mount': .201}, captured, tolerance)
        assert not same_positions(positions | {'mount': float('nan')}, captured, tolerance)
        with pytest.raises(JogError, match='已取消'):
            asyncio.run(preview(runtime.reach_spec, captured, 'left', lambda: False))
    finally:
        runtime.close()


def test_display_snapshot_accepts_encoder_jitter_but_not_cumulative_motion_or_lift_motion():
    xml = '<robot><joint name="arm" type="revolute"/><joint name="lift" type="prismatic"/></robot>'
    tolerances = position_tolerances(xml)
    captured = {'arm': .1, 'lift': .2}
    assert same_positions({'arm': .10009, 'lift': .20000015}, captured, tolerances)
    assert not same_positions({'arm': .1003, 'lift': .2}, captured, tolerances)
    assert not same_positions({'arm': .1, 'lift': .20001}, captured, tolerances)
    assert not same_positions(captured, captured, {})
    assert not same_positions({'lift': .2}, captured, tolerances)
