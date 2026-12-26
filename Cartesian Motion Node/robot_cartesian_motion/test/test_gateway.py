"""Admission and release through the production ArmConsole/RollingOutput adapter."""
import threading
import time
from types import SimpleNamespace as NS

import pytest

from robot_cartesian_motion.arm.console import ArmConsole
from robot_cartesian_motion.arm.model import load_arm_model
from robot_cartesian_motion.arm.rolling_output import RollingOutput
from robot_cartesian_motion.cartesian.errors import JogError
from robot_cartesian_motion.gateway import Gateway
from robot_cartesian_motion.motion import Command, Limits
from test_motion import model, request  # noqa: F401


def test_production_gateway_retains_hold_anchor_and_resource_until_terminal(model, tmp_path):
    class Sender:
        Phase = NS(START_TIMED_OUT=6, INTERRUPTED=7, COMPLETED=3, STOPPED=4, REJECTED=5)
        SendResult = NS(SENT=0)
        AXIS_COUNT, MAX_POINTS, HOLDING, STATE_MAX_AGE_S = 14, 256, 0, .2
        POINTS_BOUNDED = True
        phase, sequence = 0, 0

        def status(self):
            return {'phase': self.phase, 'ros_time_ns': time.monotonic_ns(), 'last_sent_sequence': self.sequence}

        def reset(self):
            return self.phase == 0

        def send(self, _):
            self.sequence += 1
            self.phase = 2
            return 0

    console = ArmConsole()
    console.set_model(load_arm_model(model.xml, model.names))
    positions = dict.fromkeys(model.names, 0.)
    console.update(positions=positions, feedback_at=time.monotonic(), enable_state='ENABLED', enable_at=time.monotonic())
    console.idle_probe = lambda _: True
    state = NS(epoch=2, state=0, last_sequence=0, last_result=0, stop_reason=0)
    evidence = NS(rolling_active=True, jtc_active=False, lock=threading.Lock(), clock=time.monotonic,
                  rolling=state, rolling_at=time.monotonic())
    bridge = NS(_readback=NS(evidence=evidence), rolling_parameters=model.parameters,
        rolling_parameters_at=time.monotonic(), rolling_hold=NS(query=lambda _: positions.copy()))
    console.bound_parameters = bridge.rolling_parameters
    bridge.model_at = evidence.controllers_at = time.monotonic()
    sender = Sender()
    console.jog_output = RollingOutput(console, bridge, sender)
    count = 1
    gateway = Gateway(console, bridge, {'base_frame': 'mount', 'direction_frame': 'mount',
        'arms': {'left': 'left_link7', 'right': 'right_link7'},
        'collision': {'minimum_distance_m': .03, 'detection_distance_m': .12, 'gain': .05}},
        lambda _: None, lambda: count)
    _, begin = gateway.open(Command.parse(request(), Limits()), threading.Event())
    assert gateway.acquired and not gateway.stopped()
    assert begin['hold_reference']['positions'] == positions
    assert gateway.sample()['actual_xyz'] == pytest.approx([.84, -.07, 0.])
    at = time.monotonic_ns() + 120_000_000
    window = {'replace_from': {'sec': at // 10**9, 'nanosec': at % 10**9}, 'final': True,
        'points': [{'time_from_start': {'sec': 0, 'nanosec': t},
                    'positions': [0.] * 14, 'velocities': [0.] * 14} for t in (0, 20_000_000)]}
    result = gateway.publish(window)
    assert result['send_result'] == 0
    assert model.parameters['replace_lead_ms'] <= result['lead_ms'] <= 120.
    count = 2
    with pytest.raises(JogError, match='发布者'):
        gateway.publish(window)
    assert sender.sequence == 1
    gateway.stop()
    assert not gateway.stopped()
    sender.phase = 3
    assert gateway.stopped()
    gateway.release()
    assert not gateway.acquired and console.authority.owner() is None
