"""Offline plan, derivative and read-only envelope regressions. No ROS graph."""
import json
import math
import threading
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation

from robot_cartesian_motion.acceleration_monitor import AccelerationMonitor, PlanTrace
from robot_cartesian_motion.arm.console import ArmConsole
from robot_cartesian_motion.cartesian.acceleration import tcp_acceleration
from robot_cartesian_motion.cartesian.envelope import directional_reserves, serial_bias
from robot_cartesian_motion.cartesian.errors import JogError
from robot_cartesian_motion.cartesian.real_distance import RealDistanceSource
from robot_cartesian_motion.motion import Command, DualMotionRunner, Limits
from test_cartesian_runtime import collision_model, robot, SETTINGS  # noqa: F401
from test_cartesian_speed import bent_arms  # noqa: F401


@pytest.mark.parametrize('option', ['max_linear_acceleration_mps2', 'max_angular_acceleration_deg_s2'])
def test_config_rejects_invalid_acceleration(option):
    for value in (0, -1, True, math.inf, math.nan):
        with pytest.raises(ValueError):
            Limits(**{option: value})


@pytest.mark.parametrize('fixture', ['collision_model', 'bent_arms'])
def test_tcp_derivatives_and_bias_match_independent_differentiation(fixture, request):
    model, positions = request.getfixturevalue(fixture)
    rng = np.random.default_rng(30)
    for chain in model.chains.values():
        q = np.array([positions[n] for n in chain.names])
        v, a = rng.uniform(-.4, .4, (2, 7))
        _, jac = chain.fk_jacobian(q)
        h = 1e-5
        bias = (chain.fk_jacobian(q+h*v)[1] - chain.fk_jacobian(q-h*v)[1]) @ v / (2*h)
        np.testing.assert_allclose(serial_bias(jac, v), bias, atol=1e-9)
        actual = tcp_acceleration(chain, q[None], v[None], a[None])[0]
        np.testing.assert_allclose(actual, jac @ a + bias, atol=1e-9)


def test_envelope_extrema_match_linear_program_with_nonzero_reference_and_bias():
    rng = np.random.default_rng(18130)
    limits = rng.uniform(.5, 2, 7)
    for jac in [np.eye(6, 7), *rng.normal(size=(8, 6, 7))]:
        bias = rng.uniform(-.1, .1, 6)
        reference = jac @ (limits * rng.uniform(-.9, .9, 7)) + bias
        axes = directional_reserves(jac, bias, limits, reference, list('abcdefg'))
        for axis, d in zip(axes, np.eye(6)):
            for sign, key in ((1, 'lower'), (-1, 'upper')):
                lp = linprog([0.]*7 + [sign], A_eq=np.column_stack((jac, -d)),
                             b_eq=reference-bias, bounds=list(zip(-limits, limits)) + [(None, None)])
                assert lp.success and axis[key] == pytest.approx(lp.x[-1], abs=1e-8)
            assert axis['symmetric'] == min(-axis['lower'], axis['upper'])
            assert axis['joints']


def test_envelope_rejects_singular_outside_and_invalid_inputs():
    args = [np.zeros(6), np.ones(7), np.zeros(6), list('abcdefg')]
    with pytest.raises(JogError, match='奇异'):
        directional_reserves(np.zeros((6, 7)), *args)
    args[2][0] = 2
    with pytest.raises(JogError, match='超出'):
        directional_reserves(np.eye(6, 7), *args)
    args[1][0] = np.nan
    with pytest.raises(JogError, match='无效'):
        directional_reserves(np.eye(6, 7), *args)


def plan(model, positions, side='left', mm=5., angle=.5, limits=Limits()):
    chain = model.chains[side]
    start = chain.fk([positions[n] for n in chain.names])
    target = start[:3, 3] + [0., mm/1000, 0.]
    orientation = Rotation.from_matrix(start[:3, :3]) * Rotation.from_rotvec([0, 0, math.radians(angle)])
    command = Command(side, chain.base, tuple(target), tuple(orientation.as_euler('xyz', degrees=True)), .05, 5.)
    begin = {'positions': positions, 'hold_reference': {'positions': positions}}
    return DualMotionRunner._plan_arm(model, begin, side, command, threading.Event(), limits)


@pytest.mark.parametrize('side,mm,angle', [('left', 5., 0.), ('right', 0., 1.), ('left', 4., .5)])
def test_fitted_tcp_respects_configured_limits_at_1ms(bent_arms, side, mm, angle):
    model, positions = bent_arms
    limits = Limits(max_linear_acceleration_mps2=.05, max_angular_acceleration_deg_s2=10.)
    source = plan(model, positions, side, mm, angle, limits)
    assert source.end_ns % 20_000_000 == 0
    times = np.arange(source.end_ns // 1_000_000 + 1) / 1000
    derivatives = [source.curve(times, order)[:, source.indices] for order in range(3)]
    tcp = tcp_acceleration(model.chains[side], *derivatives)
    linear, angular = np.linalg.norm(tcp.reshape(-1, 2, 3), axis=2).max(axis=0)
    assert linear <= source.info['linear_bound_mps2'] + 1e-9 <= .05 + 1e-9
    assert math.degrees(angular) <= source.info['angular_bound_deg_s2'] + 1e-8 <= 10. + 1e-8
    for values in derivatives[1:]:
        np.testing.assert_allclose(values[[0, -1]], 0, atol=1e-8)


def test_ratio_retime_preserves_rolling_grid_and_reserve(collision_model):
    model, positions = collision_model
    model.bounds[3, model.names.index('left_joint2')] = .07
    source = plan(model, positions, mm=5., angle=0)
    assert 0 < source.info['retime_count'] <= 2
    assert 1 < source.info['duration_s']/source.info['initial_duration_s'] < 1.5
    knots = [source.at(t) for t in range(0, source.end_ns+1, 20_000_000)]
    source.validate(knots)
    assert max(abs(k.a[source.indices[1]]) for k in knots) <= .07 * .98
    assert 'left_joint2' in source.info['limiter']


def test_budget_and_cancellation_before_retime(collision_model, monkeypatch):
    model, positions = collision_model
    with pytest.raises(JogError, match='600 秒'):
        plan(model, positions, limits=Limits(max_linear_acceleration_mps2=1e-12))
    from robot_cartesian_motion.cartesian import real_distance
    cancel = threading.Event()
    def retry(*_):
        cancel.set()
        return 1.1, '测试', {}
    monkeypatch.setattr(real_distance, 'fitted_limits', retry)
    with pytest.raises(JogError, match='取消'):
        RealDistanceSource(model, positions, 'left').prepare('x+', 1., 10., cancel)


def setup_monitor(model):
    console = ArmConsole()
    console.set_model(NS(source_xml=model.xml, source_sha256='test-model'))
    console.bound_parameters = model.parameters
    bridge = NS(rolling_parameters=model.parameters, rolling_parameters_at=time.monotonic(),
                model_at=time.monotonic())
    return AccelerationMonitor(console, bridge, SETTINGS, Limits(), PlanTrace())


def test_stale_and_partial_velocity_never_reuse_a_prior_envelope(bent_arms):
    model, positions = bent_arms
    monitor = setup_monitor(model)
    names = list(reversed(model.names))
    q, v = [positions[n] for n in names], [0.]*len(names)
    receive = monitor.console.receive_joints
    stamp = 10**9
    receive(names, q, v, stamp)
    assert len(monitor.snapshot(stamp)['arms']['right']['axes']) == 6
    assert '过期' in monitor.snapshot(stamp+300_000_000)['reason']
    for ns, velocities, reason in [(stamp, v, '重复'), (stamp-1, v, '倒退'), (0, v, '时间戳'),
                                   (stamp+1, [], '缺失'), (stamp+2, v[1:], '不完整')]:
        receive(names, q, velocities, ns)
        data = monitor.snapshot(stamp+5)
        assert reason in data['reason'] and not data['arms']
        assert not monitor.console.robot.velocities
    v[names.index('left_joint1')] = np.nan
    receive(names, q, v, stamp+3)
    result = monitor.snapshot(stamp+5)
    assert '非有限' in result['arms']['left']['reason']
    assert result['arms']['right']['axes']
    json.dumps(result, allow_nan=False)
    receive([names[0]]*len(q), q, v, stamp+4)
    assert '重复' in monitor.snapshot(stamp+5)['reason']


def test_reference_is_aligned_to_feedback_and_discarded_on_cancel(bent_arms):
    model, positions = bent_arms
    source = plan(model, positions)
    monitor = setup_monitor(model)
    origin, elapsed = 10**9, 100_000_000
    cancel = threading.Event()
    monitor.trace.begin(origin, {'left': source}, cancel)
    point = source.at(elapsed)
    monitor.console.receive_joints(model.names, point.q, point.v, origin+elapsed)
    data = monitor.snapshot(origin+elapsed+50_000_000, busy=True)
    assert data['shadow'] and data['plans']['left']['duration_s'] > 0
    assert not data['arms']['right']['tracking']
    expected = tcp_acceleration(model.chains['left'], *[x[None, source.indices] for x in (point.q, point.v, point.a)])
    assert data['arms']['left']['linear_reference_mps2'] == pytest.approx(np.linalg.norm(expected[0, :3]))
    cancel.set()
    assert '停车' in monitor.snapshot(origin+elapsed)['reason']
    monitor.trace.end()
    assert not monitor.snapshot(origin+elapsed)['arms']['left']['tracking']
    monitor.bridge.rolling_parameters_at = -math.inf
    assert '过期' in monitor.snapshot(origin+elapsed)['reason']


def test_summary_separates_arms_and_counts_invalid_samples(bent_arms):
    from robot_cartesian_motion.acceleration_monitor import ObservationSummary
    model, positions = bent_arms
    monitor = setup_monitor(model)
    origin = 10**9
    arms = {side: plan(model, positions, side) for side in ('left', 'right')}
    monitor.trace.begin(origin, arms, threading.Event())
    summary = ObservationSummary()
    assert summary.update(monitor.snapshot(origin)) is None
    q = [positions[n] for n in model.names]
    monitor.console.receive_joints(model.names, q, [0.] * len(q), origin)
    assert summary.update(monitor.snapshot(origin)) is None
    monitor.trace.record_window(elapsed_ms=120., compute_ms=5., lead_ms=98., required_ms=50)
    monitor.trace.end()
    rows = summary.update(monitor.snapshot(origin))
    for side in arms:
        assert rows[side]['rolling']['min_lead_ms'] == 98.
        assert rows[side]['samples'] == rows[side]['unavailable'] == 1
        assert rows[side]['linear_mps2']['joints'][0].startswith(side)
        assert rows[side]['angular_rad_s2']['symmetric'] > 0
    assert not summary.update(monitor.snapshot(origin))
    json.dumps(rows, allow_nan=False)


def test_velocity_diagnostics_do_not_gate_position_feedback(bent_arms):
    model, positions = bent_arms
    monitor = setup_monitor(model)
    c = monitor.console
    q = [positions[n] for n in model.names]
    stamp = 10**9
    c._clock = lambda: 1.
    c.receive_joints(model.names, q, [0.] * len(q), stamp)
    c._clock = lambda: 1.02
    c.receive_joints(model.names, q, [], stamp)
    assert c.robot.feedback_at == 1.02 and c.robot.positions == positions
    assert not c.robot.velocities and '重复' in c.robot.velocity_error


def test_ros_feedback_to_shadow_publisher_without_a_sender(bent_arms):
    from sensor_msgs.msg import JointState
    from robot_cartesian_motion.arm.ros_bridge import RosBridge
    from robot_cartesian_motion.node import CartesianMotionNode
    from robot_cartesian_motion.acceleration_monitor import ObservationSummary
    model, positions = bent_arms
    monitor = setup_monitor(model)
    bridge = monitor.bridge
    bridge.console = monitor.console
    stamp = 12_345_678_901
    bridge.get_clock = lambda: NS(now=lambda: NS(nanoseconds=stamp))
    msg = JointState()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    msg.name = list(model.names)
    msg.position = [float(positions[name]) for name in msg.name]
    msg.velocity = [0.] * len(msg.name)
    RosBridge._joint_states(bridge, msg)
    messages = []
    node = NS(_monitor=monitor, _acceleration=NS(publish=messages.append), _busy=False,
              _summary=ObservationSummary(), runner=NS(blocked=False), dual_runner=NS(blocked=False))
    CartesianMotionNode._observe_acceleration(node)
    data = json.loads(messages[-1].data)
    assert data['stamp_ns'] == stamp
    assert len(data['arms']['right']['axes']) == len(data['arms']['left']['axes']) == 6
    msg.header.stamp.nanosec += 1
    msg.velocity = []
    RosBridge._joint_states(bridge, msg)
    CartesianMotionNode._observe_acceleration(node)
    assert '速度反馈缺失' in json.loads(messages[-1].data)['reason']


@pytest.mark.parametrize('small', [2e-11, 5e-11, 3e-10, -5e-10, 2e-9])
def test_null_vector_with_tiny_component_does_not_lose_feasible_witness(small):
    # A tiny projection of the redundant joint onto Y created a false residual
    # at the two extreme values, despite this well-conditioned Jacobian.
    jac = np.column_stack((np.eye(6), [1., small, 0., 0., 0., 0.]))
    axes = directional_reserves(jac, np.zeros(6), np.ones(7), np.zeros(6), list('abcdefg'))
    assert axes[1]['lower'] == pytest.approx(-1 - abs(small), abs=1e-13)
    assert axes[1]['upper'] == pytest.approx(1 + abs(small), abs=1e-13)


def test_singular_guard_and_low_but_nonzero_margin():
    jac = np.eye(6, 7)
    metrics = {}
    jac[0, 0] = 2e-6
    args = jac, np.zeros(6), np.ones(7), np.zeros(6), list('abcdefg')
    result = directional_reserves(*args, metrics=metrics)
    assert metrics['sigma_min'] == pytest.approx(2e-6)
    assert result[0]['symmetric'] == pytest.approx(2e-6)
    jac[0, 0] = 5e-7
    with pytest.raises(JogError) as error:
        directional_reserves(*args, metrics=metrics)
    assert error.value.code == 'envelope_singular'
    assert metrics['sigma_min'] == pytest.approx(5e-7)


def test_consecutive_goals_without_an_idle_poll_do_not_mix_summaries(bent_arms):
    from robot_cartesian_motion.acceleration_monitor import ObservationSummary
    model, positions = bent_arms
    summary = ObservationSummary()
    monitor = setup_monitor(model)
    q = [positions[n] for n in model.names]
    left, right = (plan(model, positions, side) for side in ('left', 'right'))
    for i, source in enumerate((left, right), 1):
        origin = i * 10**9
        monitor.trace.begin(origin, {source.side: source}, threading.Event())
        monitor.console.receive_joints(model.names, q, [0.] * len(q), origin + 1)
        sample = monitor.snapshot(origin + 1, busy=True)
        assert sample['snapshot_ms'] >= 0 and sample['feedback_age_ms'] >= 0
        previous = summary.update(sample)
        if i == 1:
            assert previous is None
        else:
            assert set(previous) == {'left'} and previous['left']['samples'] == 1
        monitor.trace.end()
    last = summary.update(monitor.snapshot(origin + 1))
    assert set(last) == {'right'} and last['right']['samples'] == 1


def test_fresh_prestart_feedback_excluded_from_goal_statistics(bent_arms):
    from robot_cartesian_motion.acceleration_monitor import ObservationSummary
    model, positions = bent_arms
    monitor = setup_monitor(model)
    summary = ObservationSummary()
    origin = 10**9
    monitor.trace.begin(origin, {'left': plan(model, positions)}, threading.Event())
    monitor.console.receive_joints(model.names, [positions[n] for n in model.names],
                                    [0.] * len(model.names), origin - 100_000_000)
    data = monitor.snapshot(origin)
    assert not data['arms']['left']['tracking']
    summary.update(data)
    monitor.trace.end()
    assert summary.update(monitor.snapshot(origin))['left']['samples'] == 0
