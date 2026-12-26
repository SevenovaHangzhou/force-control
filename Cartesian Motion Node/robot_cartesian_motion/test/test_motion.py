"""Offline motion transport: actual Mink paths, fake controller ACKs, no ROS/DDS."""
from copy import deepcopy
import math
import threading
import time
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.interpolate import CubicHermiteSpline

from robot_cartesian_motion.cartesian.errors import JogError
from robot_cartesian_motion.cartesian.real_collision import CollisionPolicy
from robot_cartesian_motion.cartesian.real_model import ArtifactMink
from robot_cartesian_motion.gateway import Gateway
from robot_cartesian_motion.motion import Command, DualCommand, Limits, MotionRunner


def request(**kwargs):
    return NS(**({'arm': 'left', 'frame_id': 'mount', 'xyz': [.84, -.07, .008],
                 'rpy': [0., 0., 0.], 'v': 0., 'angular_velocity': 0.} | kwargs))


def test_units_and_defaults_are_explicit_and_speed_values_are_not_ui_gears():
    command = Command.parse(request(), Limits())
    assert command.v == .01 and command.angular_velocity == 3.
    assert command.pose()['target_xyz_mm'] == [840., -70., 8.]
    assert command.pose()['speed_mm_s'] == 10.
    assert command.pose()['speed_deg_s'] == 3.
    assert Command.parse(request(v=.0123, angular_velocity=2.7), Limits()).v == .0123


@pytest.mark.parametrize('values', [dict(arm='both'), dict(frame_id=''), dict(xyz=[0., math.nan, 0.]),
    dict(rpy=[math.inf, 0., 0.]), dict(rpy=[181., 0., 0.]), dict(v=-1.), dict(v=.1),
    dict(v=math.nan), dict(angular_velocity=-1.), dict(angular_velocity=6.)])
def test_invalid_targets_never_reach_a_transport(values):
    with pytest.raises(JogError):
        Command.parse(request(**values), Limits())


def test_dual_command_parses_two_targets_with_independent_speed_limits():
    request = NS(frame_id='mount', left_xyz=[.84, -.07, .01], left_rpy=[0., 0., 0.],
                 left_v=.02, left_angular_velocity=2., right_xyz=[.84, .07, .02],
                 right_rpy=[1., 2., 3.], right_v=.03, right_angular_velocity=4.)
    command = DualCommand.parse(request, Limits())
    assert command.left.arm == 'left' and command.right.arm == 'right'
    assert command.left.v == .02 and command.right.v == .03
    assert command.left.xyz == (.84, -.07, .01)
    assert command.right.rpy == (1., 2., 3.)


def test_invalid_defaults_are_not_silently_clamped():
    with pytest.raises(ValueError):
        Limits(default_v=.06)
    with pytest.raises(ValueError):
        Limits(stop_timeout_s=math.nan)


@pytest.fixture
def model():
    root = ET.Element('robot', name='offline')
    ET.SubElement(root, 'link', name='mount')
    for side, y in (('left', -.07), ('right', .07)):
        parent = 'mount'
        for i, axis in enumerate(('1 0 0', '0 1 0', '0 0 1', '1 0 0', '0 1 0', '0 0 1', '0 0 1'), 1):
            name = f'{side}_link{i}'
            link = ET.SubElement(root, 'link', name=name)
            inertia = ET.SubElement(link, 'inertial')
            ET.SubElement(inertia, 'mass', value='1')
            ET.SubElement(inertia, 'inertia', ixx='1', iyy='1', izz='1', ixy='0', ixz='0', iyz='0')
            shape = ET.SubElement(ET.SubElement(link, 'collision'), 'geometry')
            ET.SubElement(shape, 'sphere', radius='.04')
            joint = ET.SubElement(root, 'joint', name=f'{side}_joint{i}', type='prismatic' if i < 4 else 'revolute')
            ET.SubElement(joint, 'parent', link=parent)
            ET.SubElement(joint, 'child', link=name)
            ET.SubElement(joint, 'axis', xyz=axis)
            ET.SubElement(joint, 'origin', xyz=f'.12 {y if i == 1 else 0} 0')
            ET.SubElement(joint, 'limit', lower='-2', upper='2', velocity='1')
            parent = name
    names = [f'{side}_joint{i}' for side in ('right', 'left') for i in range(1, 8)]
    parameters = {'joints': names, 'joint_position_lower': [-2.] * 14,
        'joint_position_upper': [2.] * 14, 'joint_velocity_limits': [1.] * 14,
        'joint_acceleration_limits': [2.] * 14,
        'stop_deceleration': [3.] * 14,
        'stop_jerk': [3.] * 14, 'position_margins': [.05] * 14,
        'replace_lead_ms': 4, 'max_horizon_ms': 600, 'buffer_capacity': 64}
    settings = {'base_frame': 'mount', 'direction_frame': 'mount',
        'arms': {'left': 'left_link7', 'right': 'right_link7'},
        'collision': {'minimum_distance_m': .03, 'detection_distance_m': .12, 'gain': .05}}
    return ArtifactMink(ET.tostring(root, encoding='unicode'), parameters, settings=settings,
        mesh_lookup=lambda _: None, collision_policy=CollisionPolicy(**settings['collision']))


class FakeGateway:
    def __init__(self, model, *, fault=None, confirm=True):
        self.model, self.fault, self.confirm = model, fault, confirm
        self.windows = []
        self.points = {}
        self.final_at = None
        self.phase, self.sequence = 0, 0
        self.did_stop = self.released = False
        self.command = None
        self.on_sample = lambda: None

    def snapshot(self):
        if self.final_at is not None and time.monotonic_ns() >= self.final_at:
            self.phase = 3
        return {'phase': self.phase, 'ros_time_ns': time.monotonic_ns(), 'state_age_s': 0.,
            'last_sent_sequence': self.sequence, 'controller': {'epoch': 7, 'last_sequence': self.sequence,
                'last_result': 0, 'state': 0 if self.phase in (0, 3) else 1, 'stop_reason': 6 if self.phase == 3 else 0}}

    def open(self, command, cancelled):
        self.command = command
        positions = dict.fromkeys(self.model.names, 0.)
        return self.model, {'parameters': deepcopy(self.model.parameters), 'positions': positions,
            'rolling': self.snapshot(), 'hold_reference': {'positions': positions}}

    def sample(self, *, check=True):
        if self.fault and self.sequence >= 2 and check:
            raise JogError(self.fault, 'fake controller rejection')
        self.on_sample()
        now = time.monotonic_ns()
        points = sorted(self.points.items())
        if points:
            times = [t / 1e9 for t, _ in points]
            curve = CubicHermiteSpline(times, [p['positions'] for _, p in points],
                [p['velocities'] for _, p in points])
            q = curve(min(times[-1], max(times[0], now / 1e9)))
        else:
            q = np.zeros(len(self.model.names))
        chain = self.model.chains[self.command.arm]
        pose, _ = chain.fk_jacobian([q[self.model.names.index(n)] for n in chain.names])
        from scipy.spatial.transform import Rotation
        return {'rolling': self.snapshot(), 'actual_xyz': pose[:3, 3].tolist(),
                'actual_rpy': Rotation.from_matrix(pose[:3, :3]).as_euler('xyz', degrees=True).tolist()}

    def publish(self, window):
        self.windows.append(window)
        self.sequence += 1
        self.phase = 2
        start = window['replace_from']['sec'] * 10**9 + window['replace_from']['nanosec']
        self.points = {t: p for t, p in self.points.items() if t < start}
        for point in window['points']:
            at = point['time_from_start']['sec'] * 10**9 + point['time_from_start']['nanosec']
            self.points[start + at] = point
        if window['final']:
            self.final_at = max(self.points)
        return {'send_result': 0, 'rolling': self.snapshot()}

    def stop(self):
        self.did_stop = True

    def stopped(self):
        return self.confirm

    def release(self):
        self.released = True


@pytest.mark.parametrize('side', ['left', 'right'])
def test_absolute_goal_streams_more_than_256_points_and_verifies_measured_target(model, side):
    gateway = FakeGateway(model)
    runner = MotionRunner(gateway, Limits())
    result = runner.execute(Command.parse(request(arm=side, xyz=[.84, -.07 if side == 'left' else .07, .008]), Limits()), threading.Event())
    assert result.success, result
    assert result.stopped and gateway.released
    assert sum(len(w['points']) for w in gateway.windows) > 256
    assert max(len(w['points']) for w in gateway.windows) <= 64
    assert gateway.windows[-1]['final']
    assert result.position_error_m < 1e-5


def test_cancel_streams_a_zero_velocity_tail_without_reaching_original_target(model):
    gateway = FakeGateway(model)
    cancel = threading.Event()
    gateway.on_sample = lambda: cancel.set() if gateway.sequence >= 2 else None
    result = MotionRunner(gateway, Limits()).execute(Command.parse(request(), Limits()), cancel)
    assert not result.success and result.error_code == 'cancelled' and result.stopped
    assert gateway.released and gateway.windows[-1]['final']
    assert gateway.windows[-1]['points'][-1]['velocities'] == [0.] * 14
    assert result.position_error_m > .001


def test_rejection_stops_publication_and_reports_original_error(model):
    gateway = FakeGateway(model, fault='rolling_rejected')
    result = MotionRunner(gateway, Limits()).execute(Command.parse(request(), Limits()), threading.Event())
    assert result.error_code == 'rolling_rejected' and not result.success
    assert len(gateway.windows) == 2 and gateway.did_stop and gateway.released


def test_unconfirmed_stop_fences_all_following_goals(model):
    gateway = FakeGateway(model, fault='rolling_rejected', confirm=False)
    runner = MotionRunner(gateway, Limits(stop_timeout_s=.02))
    command = Command.parse(request(), Limits())
    result = runner.execute(command, threading.Event())
    assert result.error_code == 'stop_unconfirmed' and not result.stopped and not gateway.released
    count = len(gateway.windows)
    assert runner.execute(command, threading.Event()).error_code == 'stop_unconfirmed'
    assert len(gateway.windows) == count


def test_cancel_during_preflight_sends_no_window(model, monkeypatch):
    from robot_cartesian_motion import motion
    original = motion.RealDistanceSource.prepare_pose
    cancel = threading.Event()
    gateway = FakeGateway(model)

    def prepare(source, command, cancelled):
        cancel.set()
        return original(source, command, cancelled)

    monkeypatch.setattr(motion.RealDistanceSource, 'prepare_pose', prepare)
    result = MotionRunner(gateway, Limits()).execute(Command.parse(request(), Limits()), cancel)
    assert result.error_code == 'cancelled' and result.stopped
    assert gateway.windows == [] and gateway.released


def test_target_mismatch_cannot_be_reported_as_a_success(model):
    gateway = FakeGateway(model)
    original = gateway.sample

    def shifted(**kwargs):
        state = original(**kwargs)
        state['actual_xyz'][0] += .01
        return state

    gateway.sample = shifted
    result = MotionRunner(gateway, Limits()).execute(Command.parse(request(xyz=[.84, -.07, .001]), Limits()), threading.Event())
    assert result.error_code == 'target_not_reached' and not result.success and result.stopped


def test_finite_goal_survives_preflight_longer_than_keyboard_watchdog(model, monkeypatch):
    from robot_cartesian_motion import motion
    original = motion.RealDistanceSource.prepare_pose

    def prepare(source, command, cancelled):
        time.sleep(.5)
        return original(source, command, cancelled)

    monkeypatch.setattr(motion.RealDistanceSource, 'prepare_pose', prepare)
    gateway = FakeGateway(model)
    result = MotionRunner(gateway, Limits()).execute(Command.parse(request(xyz=[.84, -.07, .001], rpy=[0., 0., .1]), Limits()), threading.Event())
    assert result.success and result.orientation_error_deg <= .5


@pytest.mark.parametrize('count', [0, 2, 3])
def test_competing_or_undiscovered_publisher_is_rejected_before_open(count):
    gateway = Gateway(None, None, None, None, lambda: count)
    with pytest.raises(JogError) as caught:
        gateway.open(Command.parse(request(), Limits()), threading.Event())
    assert caught.value.code == 'publisher_conflict'
    assert not gateway.acquired
