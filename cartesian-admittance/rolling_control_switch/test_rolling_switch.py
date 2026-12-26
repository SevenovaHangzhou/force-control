"""Exercise service ordering and fail-before-start behavior without systemd or ROS."""
import copy
import io
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch
import rolling_switch as rs

CFG = {'targets': {'motion': {'unit': 'motion.service', 'publisher': 'alfa_motion_executor'},
                   'cartesian': {'unit': 'cartesian.service', 'publisher': 'operator_jog_rolling_sender', 'cpu': 27}}}
TYPE = 'robot_motion_interfaces/msg/RollingJointTargetBatch'


def writer(key):
    return {'node': CFG['targets'][key]['publisher'], 'namespace': '/', 'type': TYPE, 'gid': key}


class System:
    def __init__(self, source='cartesian'):
        self.selected = source
        self.calls = []

    def states(self):
        return {k: {'ActiveState': 'active' if k == self.selected else 'inactive', 'MainPID': '5'}
                for k in CFG['targets']}

    def change(self, operation, target):
        self.calls.append((operation, target))
        self.selected = target if operation == 'start' else None


class Feedback:
    def __init__(self, system):
        self.system = system
        self.blocked = False

    def writers(self):
        return [writer(self.system.selected)] if self.system.selected else []

    def idle(self, source):
        if self.blocked:
            raise rs.SwitchError('busy')

    def report(self):
        return {'stationary': True, 'writers': self.writers()}


def immediate(probe, condition, description, **kwargs):
    if not condition():
        raise rs.SwitchError(description)


class Handoff(unittest.TestCase):
    def test_dual_arm_target_matches_current_publisher_only(self):
        template = json.loads(Path(__file__).with_name('site.example.json').read_text())
        self.assertIn('/cartesian_motion/move_dual/_action/status', template['action_status_topics'])
        states = System().states()
        old = writer('cartesian')
        with self.assertRaises(rs.SwitchError):
            rs.identify(states, [old], template)
        current = dict(old, node='cartesian_rolling_sender')
        self.assertEqual(rs.identify(states, [current], template), 'cartesian')

    def test_cartesian_cpu_mismatch_is_not_reported_as_complete(self):
        system = System('motion')
        audit = Mock()
        with patch.object(rs.Path, 'read_text', return_value='Cpus_allowed_list:\t0-3\n'):
            with self.assertRaisesRegex(rs.SwitchError, 'CPU affinity'):
                rs.switch(CFG, 'cartesian', system, Feedback(system), audit, wait=immediate)
        self.assertEqual(system.calls, [('stop', 'motion'), ('start', 'cartesian')])
        self.assertNotIn('complete', [call.args[0] for call in audit.write.call_args_list])

    def test_dual_action_blocks_stopping_cartesian_even_when_stationary(self):
        system = System('cartesian')
        probe = rs.Probe.__new__(rs.Probe)
        probe.monitor = Mock(policy={'readiness_max_age_s': 2.5})
        probe.monitor.stationary.return_value = True
        probe.node = Mock()
        probe.invalid = ''
        probe.readiness = (time.monotonic(), Obj(blockers=[]))
        probe.active_goals = {'/cartesian_motion/move_dual/_action/status': [2]}
        probe.writers = lambda: [writer('cartesian')]
        with self.assertRaisesRegex(rs.SwitchError, 'Action is still active'):
            rs.switch(CFG, 'motion', system, probe, Mock(), wait=immediate)
        self.assertEqual(system.calls, [])

    def test_switch_orders_stop_then_start(self):
        system = System()
        rs.switch(CFG, 'motion', system, Feedback(system), Mock(), wait=immediate)
        self.assertEqual(system.calls, [('stop', 'cartesian'), ('start', 'motion')])
        self.assertEqual(system.selected, 'motion')

    def test_motion_to_cartesian_checks_verified_cpu(self):
        system = System('motion')
        with patch.object(rs.Path, 'read_text', return_value='Cpus_allowed_list:\t27\n'):
            rs.switch(CFG, 'cartesian', system, Feedback(system), Mock(), wait=immediate)
        self.assertEqual(system.calls, [('stop', 'motion'), ('start', 'cartesian')])

    def test_rejects_duplicate_or_unmanaged_writer(self):
        system = System()
        for pubs in ([writer('cartesian'), writer('motion')], [writer('motion')]):
            fb = Feedback(system)
            fb.writers = lambda: pubs
            with self.assertRaises(rs.SwitchError):
                rs.switch(CFG, 'motion', system, fb, Mock(), wait=immediate)
            self.assertEqual(system.calls, [])

    def test_busy_does_not_stop_anything(self):
        system = System()
        fb = Feedback(system)
        fb.blocked = True
        with self.assertRaises(rs.SwitchError):
            rs.switch(CFG, 'motion', system, fb, Mock(), wait=immediate)
        self.assertEqual(system.calls, [])

    def test_source_stop_failure_never_starts_target(self):
        system = System()
        def failed(operation, target):
            system.calls.append((operation, target))
            raise rs.SwitchError('stop failure')
        system.change = failed
        with self.assertRaises(rs.SwitchError):
            rs.switch(CFG, 'motion', system, Feedback(system), Mock(), wait=immediate)
        self.assertEqual(system.calls, [('stop', 'cartesian')])

    def test_graph_not_released_never_starts_target(self):
        system = System()
        fb = Feedback(system)
        fb.writers = lambda: [writer('cartesian')]
        with self.assertRaises(rs.SwitchError):
            rs.switch(CFG, 'motion', system, fb, Mock(), wait=immediate)
        self.assertEqual(system.calls, [('stop', 'cartesian')])

    def test_failed_target_has_no_automatic_restart(self):
        system = System()
        real = system.change
        def failed(operation, target):
            if operation == 'start':
                system.calls.append((operation, target))
                raise rs.SwitchError('start failed')
            real(operation, target)
        system.change = failed
        with self.assertRaises(rs.SwitchError):
            rs.switch(CFG, 'motion', system, Feedback(system), Mock(), wait=immediate)
        self.assertIsNone(system.selected)
        self.assertEqual(system.calls, [('stop', 'cartesian'), ('start', 'motion')])

    def test_same_target_leaves_active_job_untouched(self):
        system = System()
        fb = Feedback(system)
        fb.blocked = True
        rs.switch(CFG, 'cartesian', system, fb, Mock(), wait=immediate)
        self.assertEqual(system.calls, [])

    def test_changed_state_during_preflight_rejected(self):
        system = System()
        fb = Feedback(system)
        original = fb.report
        def race():
            result = original()
            system.selected = 'motion'
            return result
        fb.report = race
        with self.assertRaises(rs.SwitchError):
            rs.switch(CFG, 'motion', system, fb, Mock(), wait=immediate)
        self.assertEqual(system.calls, [])

    def test_unowned_writer_blocks_start(self):
        with self.assertRaises(rs.SwitchError):
            rs.identify(System(None).states(), [writer('motion')], CFG)

    def test_dry_run_never_authenticates_or_changes_services(self):
        system = System()
        system.authenticate = Mock()
        fb = Feedback(system)
        fb.spin = Mock()
        fb.close = Mock()
        args = Obj(target='motion', dry_run=True, config=Path('site.json'))
        with patch('rolling_switch.argparse.ArgumentParser.parse_args', return_value=args), \
             patch('rolling_switch.load_site', return_value=CFG), \
             patch('rolling_switch.Systemd', return_value=system), \
             patch('rolling_switch.Probe', return_value=fb), \
             patch('sys.stdout', new_callable=io.StringIO):
            self.assertEqual(rs.main(), 0)
        self.assertEqual(system.calls, [])
        system.authenticate.assert_not_called()

    def test_idle_uses_real_no_operation_semantics(self):
        probe = rs.Probe.__new__(rs.Probe)
        probe.monitor = Mock(policy={'joint_max_age_s': .5, 'readiness_max_age_s': 2.5})
        probe.monitor.stationary.return_value = True
        probe.node = Mock()
        probe.invalid = ''
        probe.active_goals = {}
        probe.readiness = (time.monotonic(), Obj(blockers=[]))
        probe.rolling = (time.monotonic(), Obj(state=0, HOLDING=0))
        probe.jtc = None
        arms = [Obj(participating=False, phase=0, IDLE=0) for _ in range(2)]
        msg = Obj(simulated=False, active_operation_known=False, hold_observation_valid=True,
                  configuration_held=True, left=arms[0], right=arms[1])
        probe.motion = (time.monotonic(), msg)
        probe.idle('motion')
        msg.active_operation_known = True
        with self.assertRaisesRegex(rs.SwitchError, 'Motion is not idle'):
            probe.idle('motion')
        msg.active_operation_known = False
        probe.rolling[1].state = 2
        with self.assertRaisesRegex(rs.SwitchError, 'HOLDING'):
            probe.idle('motion')


if __name__ == '__main__':
    unittest.main()
