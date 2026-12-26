"""Regression cases for batched cubic checks, worker isolation and send deadlines."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import threading
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.interpolate import CubicHermiteSpline, CubicSpline, PPoly

from robot_cartesian_motion.acceleration_monitor import PlanTrace
from robot_cartesian_motion.cartesian.cubic import stationary_points
from robot_cartesian_motion.cartesian.current_stream import CurrentStream
from robot_cartesian_motion.cartesian.errors import JogError
from robot_cartesian_motion.cartesian.real_distance import RealDistanceSource
from robot_cartesian_motion.cartesian.rolling_stream import Knot, validate_window
from robot_cartesian_motion.motion import Limits, MotionRunner, _wait_plans
from test_cartesian_runtime import collision_model, robot  # noqa: F401


@pytest.mark.parametrize('axes', [7, 14, 15])
def test_cubic_extrema_match_scalar_polynomial_roots(axes):
    rng = np.random.default_rng(18130 + axes)
    t = np.cumsum(rng.uniform(.002, .15, 26))
    curve = CubicSpline(t, rng.normal(size=(len(t), axes)))
    _, values = stationary_points(curve)
    for i, duration in enumerate(np.diff(t)):
        for j in range(axes):
            coeff = curve.c[:, i, j]
            points = [0., duration]
            roots = np.roots(np.polyder(coeff))
            exact = np.polyval(coeff, points + [r.real for r in roots if r.imag == 0 and 0 < r.real < duration])
            found = np.r_[np.polyval(coeff, points), values[:, i, j]]
            np.testing.assert_allclose([min(found), max(found)], [min(exact), max(exact)], atol=1e-11)


def test_linear_constant_and_widely_separated_derivative_roots():
    # Include a nearly quadratic polynomial with a small root that would
    # disappear by cancellation in the textbook quadratic formula.
    curve = PPoly(np.array([[0., 0., 0., 1e-17, 1.],
                            [0., 0., -1., -1., -1.5],
                            [0., 1., 1., 1., .75],
                            [2., 0., 0., 0., 0.]])[:, None, :], [0., 1.])
    times, values = stationary_points(curve)
    assert np.isfinite(times).all() and np.isfinite(values).all()
    assert values[:, 0, 0].tolist() == [2., 2.]
    np.testing.assert_allclose(times[:, 0, 2:4].max(axis=0), [.5, .5])
    np.testing.assert_allclose(values[:, 0, 2:4].max(axis=0), [.25, .25])
    np.testing.assert_allclose(times[:, 0, -1], [.5, .5])


def test_violation_order_prefers_earliest_segment_then_axis():
    q = np.zeros((3, 7))
    q[0, 4], q[0, 2] = 2., -2.
    curve = CubicSpline([0., 1., 2.], q)
    knots = [Knot(i * 10**9, q[i], curve(i, 1), curve(i, 2)) for i in range(3)]
    knots[-1].a[0] += 1.
    with pytest.raises(JogError) as err:
        validate_window(knots, -1., 1., 100., 100., 100.)
    assert err.value.details['quantity'] == 'position_lower'
    assert err.value.details['segment'] == 0 and err.value.details['axis'] == 2


def test_collision_planners_have_independent_mink_workspaces(collision_model):
    model, positions = collision_model
    left, right = [RealDistanceSource(model, positions, side) for side in ('left', 'right')]
    assert left.config.data is not right.config.data
    a, b = left.limits[-1], right.limits[-1]
    assert a is not b and sorted(a.geom_id_pairs) == sorted(b.geom_id_pairs) == model.collision.pairs
    for name, buffer in vars(a).items():
        if isinstance(buffer, np.ndarray) and buffer.flags.writeable:
            assert not np.shares_memory(buffer, getattr(b, name))


@pytest.mark.parametrize('speed,depth,code', [(.2, 12, None), (.22, 12, 'real_collision'),
                                               (.2, 0, 'collision_uncertain')])
def test_midpoint_clear_but_subdivision_required(collision_model, speed, depth, code):
    model, positions = collision_model
    collision = model.collision
    collision.policy = replace(collision.policy, max_subdivision_depth=depth)
    # Displacement speed*t*(1-t)^2 peaks at t=1/3. Endpoints and the first
    # midpoint are clear, yet at speed=.22 one inter-arm pair crosses 30 mm.
    v = np.zeros((2, len(model.names)))
    v[0, model.names.index('left_joint2')] = speed
    curve = CubicHermiteSpline([0., 1.], np.zeros_like(v), v)
    if code:
        with pytest.raises(JogError) as err:
            collision.check_curve(curve, model.configuration(positions))
        assert err.value.code == code
    else:
        result = collision.check_curve(curve, model.configuration(positions))
        assert result['interval_checks'] > 1 and result['distance_queries'] > 0


def test_planner_failure_cancels_and_drains_peer():
    cancelled, running, finished = threading.Event(), threading.Event(), threading.Event()

    def peer():
        running.set()
        if cancelled.wait(2.):
            finished.set()

    def reject():
        assert running.wait(1.)
        raise JogError('mink_infeasible', 'test')

    with ThreadPoolExecutor(2) as pool:
        futures = {'left': pool.submit(peer), 'right': pool.submit(reject)}
        with pytest.raises(JogError, match='test'):
            _wait_plans(futures, lambda: None, time.monotonic(), cancelled)
        assert finished.is_set()


@pytest.mark.parametrize('cancel', [False, True])
def test_unsafe_or_cancelled_first_window_is_not_dispatched(cancel):
    event, sent = threading.Event(), []
    stream = NS(source=NS(end_ns=10**9), parameters={'replace_lead_ms': 50}, sequence=0,
                pending=None, final_sent=False, finished=False, acknowledge=lambda _: None)
    runner = MotionRunner(NS(publish=sent.append), Limits())

    def propose(*args, **kwargs):
        if cancel:
            event.set()
        return {'replace_from': {'sec': 1, 'nanosec': 50_000_000}}
    stream.propose = propose
    with ThreadPoolExecutor(1) as pool, pytest.raises(JogError) as error:
        runner._stream(pool, stream, {}, lambda: {'rolling': {'ros_time_ns': 10**9}},
                       time.monotonic(), event)
    assert not sent
    assert error.value.code == ('cancelled' if cancel else 'rolling_late')
    if not cancel:
        assert '50.00 ms' in str(error.value)


@pytest.mark.parametrize('change,code', [('epoch', 'rolling_interrupted'),
                                          ('stale', 'rolling_stale'), ('stop', 'rolling_stopped')])
def test_state_change_during_preflight_prevents_publish(change, code):
    sent = []
    runner = MotionRunner(NS(publish=sent.append), Limits())
    params = {'replace_lead_ms': 50, 'max_horizon_ms': 800}
    stream = CurrentStream(NS(end_ns=10**9), params, 1_120_000_000)
    state = {'ros_time_ns': 10**9, 'phase': 0, 'state_age_s': .01,
             'controller': {'epoch': 7, 'last_sequence': 0, 'last_result': 0}}

    def propose(*args, **kwargs):
        if change == 'epoch':
            state['controller']['epoch'] += 1
        elif change == 'stale':
            state['state_age_s'] = .21
        else:
            state['phase'] = 4
        return {'replace_from': {'sec': 1, 'nanosec': 120_000_000}}

    stream.propose = propose
    with ThreadPoolExecutor(1) as pool, pytest.raises(JogError) as err:
        runner._stream(pool, stream, {}, lambda: {'rolling': state}, time.monotonic(), threading.Event())
    assert not sent and err.value.code == code


def test_rolling_timing_is_immutable_and_resets_on_the_next_goal():
    trace = PlanTrace()
    sources = {'left': NS(info={'duration_s': 1.}), 'right': NS(info={'duration_s': 2.})}

    def record(elapsed, compute, lead):
        trace.record_window(elapsed_ms=elapsed, compute_ms=compute, lead_ms=lead, required_ms=50)

    trace.begin(10**9, sources, threading.Event())
    record(120., 3., 108.)
    previous = trace.state[1]
    record(162., 7., 84.)
    trace.end()
    for side in sources:
        assert previous[side]['rolling']['count'] == 1
        assert trace.state[1][side]['rolling'] == {
            'first_send_ms': 120., 'max_compute_ms': 7., 'min_lead_ms': 84., 'required_ms': 50, 'count': 2}
    trace.begin(2*10**9, {'left': sources['left']}, threading.Event())
    record(41., 3., 116.)
    assert trace.state[1]['left']['rolling']['count'] == 1
    assert trace.state[1]['right']['rolling']['count'] == 2
