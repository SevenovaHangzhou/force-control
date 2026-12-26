"""Localhost only, simulated Motion parameters and actual net-wrench server on a fixture."""
import time
import unittest

import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import Bool

from bench_pipeline import ARMS
from la77_net_wrench.contact import RUNNING
from la77_net_wrench.contact_node import ContactDetector
from la77_wrench_interfaces.msg import ContactStatus
import test_ros_stream


class ContactGraph(unittest.TestCase):
    def setUp(self):
        self.fx = test_ros_stream.GraphTest('test_stream')
        self.addCleanup(self.fx.doCleanups)
        self.fx.setUp()
        self.server = self.fx.server
        self.exe = self.fx.executor
        self.motion = rclpy.create_node('alfa_curobo_motion', use_global_arguments=False)
        self.addCleanup(self.motion.destroy_node)
        self.motion.declare_parameter(RUNNING, False)
        self.motion.declare_parameter('active_arm','right')
        self.motion.declare_parameter('suction_mode','side')
        self.exe.add_node(self.motion)
        self.values = {'left': [],'right': []}
        self.status = []
        self.fx.peer.create_subscription(ContactStatus, '/motion/contact/status', self.status.append, 10)
        for s in self.values:
            self.fx.peer.create_subscription(Bool,'/motion/contact/'+s+'/seated',
                                             lambda m, side=s: self.values[side].append(m.data),50)
        # Compatibility path for the original mode/lease tests below.
        self.settings = dict(side_threshold_n=4., top_threshold_n=8.,
                             invert_force_direction=False, direction_check=False,
                             filter_window_ms=0., contact_confirm_ms=0.)
        self.forces = {'left':(0.,0.,0.), 'right':(3.,4.,0.)}
        self.write_timer = self.fx.peer.create_timer(.004, self.write)

    def start(self, **kwargs):
        cfg=dict(self.settings, **kwargs)
        self.detector = ContactDetector(use_global_arguments=False,parameter_overrides=[
            Parameter(k,value=v) for k,v in cfg.items()])
        self.exe.add_node(self.detector)
        self.addCleanup(self.detector.destroy_node)
        self.addCleanup(self.detector.close, self.exe)

    def set_motion(self, **items):
        self.assertTrue(self.motion.set_parameters_atomically(
            [Parameter(k,value=v) for k,v in items.items()]).successful)

    def write(self):
        ring = self.fx.ring
        ring.stamp = time.time_ns()-1000000
        changes = {}
        for arm, xyz in self.forces.items():
            root = arm+'_wrist/'
            changes[root+'sample_counter_raw'] = ring.seq
            x,y,z = xyz
            for k, v in enumerate((x,y,z-ARMS[arm][1]*9.80665,500.,0.,0.),1):
                changes[root+'channel_'+str(k)+'_raw'] = v*10000
        ring.write(**changes)

    def check_status(self, left, right):
        self.assertTrue(self.status)
        msg = self.status[-1]
        for arm, result in [('left', left), ('right', right)]:
            self.assertEqual(getattr(msg, arm+'_valid'), result is not None)
            self.assertEqual(getattr(msg, arm+'_success'), result is True)
            stamp = getattr(msg, arm+'_stamp_ns')
            if result is None:
                self.assertEqual(stamp, 0)
            else:
                self.assertGreater(stamp, 0)

    def test_direction_defaults_and_threshold_update(self):
        self.settings = {}
        self.forces = {'left': (0.,0.,-11.), 'right': (0.,0.,11.)}
        self.start()
        self.assertEqual(self.detector.config['side_threshold_n'],10.)
        self.assertEqual(self.detector.config['top_threshold_n'],10.)
        self.set_motion(**{RUNNING: True})
        self.fx.spin(.55)
        self.check_status(True, False)
        self.forces = {'left': (15.,0.,-2.), 'right': (1.,2.,-12.)}
        self.fx.spin(.20)
        self.check_status(False, True)
        self.assertFalse(self.values['left'][-1])
        self.assertTrue(self.values['right'][-1])
        self.assertTrue(self.detector.set_parameters(
            [Parameter('side_threshold_n', value=13.)])[0].successful)
        self.fx.spin(.09)
        self.check_status(False, False)
        self.set_motion(**{RUNNING: False})
        self.fx.spin(.15)
        self.check_status(None, None)

    def test_fixed_direction_rejects_tangential(self):
        self.settings = {}
        self.forces = {'left': (0.,0.,-13.), 'right': (30.,0.,-3.)}
        self.start(mode='top')
        self.set_motion(**{RUNNING: True})
        self.fx.spin(.5)
        self.assertEqual(set(self.detector.force_topics), {'external_wrench'})
        self.check_status(True, False)

    def test_status_distinguishes_unseated_from_one_stale_wrist(self):
        self.start()
        self.forces = {'left': (0.,0.,0.), 'right': (0.,0.,0.)}
        self.set_motion(**{RUNNING: True})
        self.fx.spin(.4)
        self.check_status(False, False)
        n = len(self.status)
        self.forces = {'left': (5.,0.,0.), 'right': (0.,0.,-11.)}
        self.fx.spin(.16)
        self.assertGreater(len(self.status), n+2)
        self.check_status(True, True)
        del self.forces['left']  # Freeze only the left sample counter.
        self.fx.spin(.1)
        self.check_status(None, True)
        self.forces['left'] = (1.,0.,0.)
        self.fx.spin(.12)
        self.check_status(False, True)

    def test_defaults_need_only_running_and_choose_per_arm(self):
        self.motion.undeclare_parameter('active_arm')
        self.motion.undeclare_parameter('suction_mode')
        self.forces['left'] = (0.,0.,-5.)
        self.start()
        self.assertEqual(self.detector.watch.keys, [RUNNING])
        self.assertEqual(self.detector.watch.client.srv_name, '/alfa_curobo_motion/get_parameters')
        self.fx.spin(.15)
        self.assertFalse(self.server.active)
        self.assertFalse(self.status)
        self.set_motion(**{RUNNING:True})
        self.fx.spin(.45)
        self.assertEqual(self.server.active, {'left','right'})
        self.assertFalse(self.values['left'])
        self.assertGreater(self.values['right'].count(True), 2)
        self.assertEqual(self.detector.observed['left'].mode, 'top')
        self.assertEqual(self.detector.observed['right'].mode, 'side')
        self.check_status(False, True)
        key = self.detector.lease.key
        self.forces = {'left': (5.,0.,-.2), 'right': (0.,0.,-5.)}
        self.fx.spin(.18)
        self.assertTrue(self.values['left'][-1])
        self.assertFalse(self.values['right'][-1])
        self.check_status(True, False)
        self.forces['right'] = (0.,0.,-11.)
        self.fx.spin(.18)
        self.assertTrue(self.values['right'][-1])
        self.assertEqual(key, self.detector.lease.key)
        self.check_status(True, True)
        self.set_motion(**{RUNNING:False})
        self.fx.spin(.18)
        self.assertFalse(self.detector.subs)
        self.assertFalse(self.server.leases.entries)
        self.assertEqual([v[-1] for v in self.values.values()], [False, False])
        self.check_status(None, None)
        n = len(self.status)
        sizes = [len(v) for v in self.values.values()]
        self.fx.spin(.15)
        self.assertEqual(len(self.status), n)
        self.assertEqual(sizes, [len(v) for v in self.values.values()])

    def test_off_start_hold_renew_and_stop(self):
        self.start(arm_parameter='active_arm',mode_parameter='suction_mode')
        self.fx.spin(.2)
        self.assertFalse(self.server.leases.entries)
        self.assertFalse(self.detector.subs)
        self.set_motion(**{RUNNING:True})
        self.fx.spin(.33)
        self.assertEqual(self.server.active,{'right'})
        self.check_status(None, True)
        self.assertGreater(self.values['right'].count(True),2)
        key = self.detector.lease.key
        self.fx.spin(.7)
        self.assertIn(key,self.server.leases.entries)
        self.assertTrue(self.values['right'][-1])
        self.assertFalse(self.values['left'])
        self.set_motion(**{RUNNING:False})
        self.fx.spin(.15)
        self.assertFalse(self.values['right'][-1])
        self.assertFalse(self.server.leases.entries)
        self.assertFalse(self.detector.subs)
        n=len(self.values['right'])
        self.fx.spin(.2)
        self.assertEqual(len(self.values['right']),n)

    def test_mode_threshold_and_both(self):
        self.set_motion(**{RUNNING:True},active_arm='both',suction_mode='top_suction')
        self.forces['left']=(0.,0.,11.)
        self.start(arm_parameter='active_arm',mode_parameter='suction_mode')
        self.fx.spin(.36)
        self.assertEqual(self.server.active,{'left','right'})
        self.assertGreater(self.values['left'].count(True),2)
        self.assertFalse(self.values['right'])
        key = self.detector.lease.key
        self.set_motion(suction_mode='horizontal_side')
        self.fx.spin(.24)
        self.assertEqual(key, self.detector.lease.key)
        self.assertTrue(self.values['right'][-1])
        self.assertFalse(self.detector.set_parameters([Parameter('side_threshold_n',value=-1.)])[0].successful)
        self.assertTrue(self.detector.set_parameters([Parameter('side_threshold_n',value=5.)])[0].successful)
        self.fx.spin(.1)
        self.assertFalse(self.values['right'][-1])
        self.assertTrue(self.values['left'][-1])
        self.set_motion(active_arm='right',suction_mode='unknown')
        self.fx.spin(.2)
        self.assertFalse(self.server.active)
        self.assertFalse(self.values['left'][-1])

    def test_source_stall_and_motion_loss(self):
        self.start(arm_parameter='',arm='right',mode_parameter='',mode='side')
        self.set_motion(**{RUNNING:True})
        self.fx.spin(.32)
        self.assertTrue(self.values['right'][-1])
        self.write_timer.cancel()
        self.fx.spin(.09)
        self.assertFalse(self.values['right'][-1])
        self.write_timer.reset()
        self.fx.spin(.08)
        self.assertTrue(self.values['right'][-1])
        self.exe.remove_node(self.motion)
        self.fx.spin(.55)
        self.check_status(None, None)
        self.assertFalse(self.values['right'][-1])
        self.assertFalse(self.server.leases.entries)

    def test_rearm_requires_new_frames_and_wrong_arm_ignored(self):
        self.start(arm_parameter='active_arm',mode_parameter='suction_mode')
        self.set_motion(**{RUNNING:True})
        self.fx.spin(.3)
        self.assertTrue(self.values['right'][-1])
        self.set_motion(active_arm='left')
        self.fx.spin(.28)
        self.assertEqual(self.server.active,{'left'})
        self.assertFalse(self.values['right'][-1])
        self.assertFalse(self.values['left'])
        self.forces['left']=(6.,0.,0.)
        self.fx.spin(.12)
        self.assertTrue(self.values['left'][-1])
        self.set_motion(**{RUNNING:False})
        self.fx.spin(.12)
        self.assertFalse(self.values['left'][-1])
        n=len(self.values['left'])
        self.forces['left']=(0.,0.,0.)
        self.set_motion(**{RUNNING:True})
        self.fx.spin(.26)
        self.assertEqual(len(self.values['left']),n)
        self.assertEqual(self.server.active,{'left'})

    def test_stop_during_acquire_releases_late_result(self):
        self.start()
        self.fx.spin(.18)
        self.exe.remove_node(self.server)
        self.set_motion(**{RUNNING:True})
        self.fx.spin(.13)
        self.assertIsNotNone(self.detector.lease.pending)
        self.set_motion(**{RUNNING:False})
        self.fx.spin(.06)
        self.exe.add_node(self.server)
        self.fx.spin(.26)
        self.assertFalse(self.values['right'])
        self.assertFalse(self.detector.subs)
        self.assertFalse(self.server.leases.entries)

    def test_stopping_keeps_other_client(self):
        another=self.fx.get('right')
        self.start()
        self.set_motion(**{RUNNING:True})
        self.fx.spin(.3)
        self.assertEqual(self.server.leases.count('right'),2)
        self.detector.close(self.exe)
        self.assertEqual(set(self.server.leases.entries),{another})


if __name__ == '__main__':
    unittest.main()
