"""Offline localhost Motion, real lease server and synthetic force source."""
import json
from pathlib import Path
import unittest
import yaml

import test_ros_contact
from la77_net_wrench.contact import RUNNING


class DeltaGraph(unittest.TestCase):
    def setUp(self):
        self.fx = test_ros_contact.ContactGraph('test_defaults_need_only_running_and_choose_per_arm')
        self.addCleanup(self.fx.doCleanups)
        self.fx.setUp()
        self.cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'contact-delta.yaml').read_text())
        self.cfg = self.cfg['/la77_contact_detector']['ros__parameters']

    def test_motion_stages(self):
        fx=self.fx
        fx.start(**self.cfg)
        fx.fx.spin(.18)
        self.assertFalse(fx.status)
        fx.set_motion(**{RUNNING:True})
        fx.fx.spin(.4)
        self.assertEqual(fx.server.active,{'left','right'})
        self.assertEqual(set(fx.detector.force_topics),{'external_wrench'})
        fx.forces={'left': (21.,0.,0.), 'right':(0.,0.,-15.)}
        fx.fx.spin(.16)
        fx.check_status(True,True)
        fx.set_motion(**{RUNNING:False})
        fx.fx.spin(.2)
        self.assertFalse(fx.server.leases.entries)
        self.assertFalse(fx.detector.subs)
        fx.set_motion(**{RUNNING:True})
        fx.fx.spin(.4)
        fx.check_status(False,False)
        self.assertFalse(fx.detector.last_true)

    def test_late_join(self):
        fx=self.fx
        fx.set_motion(**{RUNNING:True})
        fx.start(**self.cfg)
        fx.fx.spin(.4)
        fx.fx.spin(.2)
        msg = fx.status[-1]
        self.assertTrue(msg.left_valid and not msg.left_success)
        self.assertTrue(msg.right_valid and not msg.right_success)

if __name__=='__main__':
    unittest.main()
