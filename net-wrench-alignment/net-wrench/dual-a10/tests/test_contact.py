"""Pure logic checks. The forces here are synthetic test inputs, not field settings."""
import math
import unittest

import numpy as np

from la77_net_wrench.contact import Contact, resolve_motion, positive
from la77_net_wrench.kinematics import SensorGravity


class ContactTests(unittest.TestCase):
    def setUp(self):
        self.c = Contact('right', .03, .35)
        self.now = 1000000000
        self.c.validity(True, 10.)

    def feed(self, xyz=(3.,4.,0.), stamp=None, frame='right_ft_sensor_link'):
        self.c.sample(stamp or self.now, frame, xyz, self.now, 10.)

    def test_norm_and_strict_boundary(self):
        self.feed()
        self.assertEqual(self.c.force_n,5.)
        self.assertTrue(self.c.above(4.99,self.now,10.))
        self.assertIs(self.c.above(5.,self.now,10.), False)
        self.assertFalse(self.c.above(5.01,self.now,10.))

    def test_mode_and_arm(self):
        self.assertEqual(resolve_motion(True, 'both', 'auto'), ('both', 'auto'))
        for arm in ('left','right','both'):
            for mode in ('side','horizontal_side','side_suction'):
                self.assertEqual(resolve_motion(True,arm,mode),(arm,'side'))
            self.assertEqual(resolve_motion(True,arm,'top_suction'),(arm,'top'))
        for running in (False,1,None,'true'):
            self.assertIsNone(resolve_motion(running,'left','side'))
        self.assertIsNone(resolve_motion(True,'other','top'))
        self.assertIsNone(resolve_motion(True,'right','unknown'))

    def test_downward_dominance_and_reaction(self):
        for xyz, expected in [((3.,4.,-5.1),'top'), ((3.,4.,-5.),'side'),
                              ((5.,0.,-.1),'side'), ((0.,0.,6.),'side')]:
            self.c.clear(0, 'auto')
            self.c.validity(True,10.)
            self.feed(xyz, frame='base_footprint')
            self.assertEqual(self.c.mode, expected)
            self.assertEqual(self.c.force_n, math.hypot(*xyz))
        self.c = Contact('left', .03, .35, invert_force_direction=True)
        self.c.clear(0, 'auto')
        self.c.validity(True,10.)
        self.feed((0.,0.,6.), frame='base_footprint')
        self.assertEqual(self.c.mode, 'top')
        self.assertFalse(self.c.above(6.,self.now,10.))

    def test_auto_rejects_sensor_frame_and_invalid_forces(self):
        self.c.clear(0, 'auto')
        self.c.validity(True,10.)
        self.feed((0.,0.,-9.))
        self.assertFalse(self.c.above(1., self.now, 10.))
        self.feed((0.,0.,-9.),frame='base_footprint')
        self.assertTrue(self.c.above(8., self.now, 10.))
        self.now += 1
        self.feed((0.,0.,float('nan')),frame='base_footprint')
        self.assertFalse(self.c.above(1., self.now, 10.))

    def test_rotating_wrist_uses_matching_sample(self):
        xml = """<robot><joint name="q" type="revolute"><parent link="base_footprint"/>
        <child link="wrist"/><axis xyz="0 1 0"/></joint>
        <joint name="tip" type="fixed"><parent link="wrist"/><child link="ft"/>
        <origin rpy="0 0 1.5707963267948966"/></joint></robot>"""
        model = SensorGravity(xml, 'ft')
        pos = {'q': np.array([0., math.pi/2, -.7])}
        np.testing.assert_allclose(model.force_base(pos, 1, [0.,-5.,0.]), [0.,0.,-5.], atol=1e-12)
        for i, sensed in enumerate(model.gravity(pos)):
            np.testing.assert_allclose(model.force_base(pos, i, sensed), [0.,0.,-9.80665], atol=1e-12)

    def test_bad_thresholds(self):
        for val in (0.,-1.,float('nan'),float('inf'),True):
            with self.assertRaises(ValueError):
                positive(val,'threshold')

    def test_bad_samples(self):
        for kwargs in (dict(stamp=self.now-30000001), dict(stamp=self.now+1),
                       dict(xyz=(float('inf'),0.,1.)), dict(xyz=(0.,float('nan'),1.)),
                       dict(frame='left_ft_sensor_link')):
            self.c.clear(0)
            self.c.validity(True,10.)
            self.feed(**kwargs)
            self.assertFalse(self.c.above(1.,self.now,10.))

    def test_stale_and_replayed(self):
        self.feed()
        self.assertIsNone(self.c.above(1.,self.now,10.04))
        self.assertIsNone(self.c.above(1.,self.now+31000000,10.))
        self.feed()
        self.assertFalse(self.c.above(1.,self.now,10.))

    def test_invalid_and_new_interval(self):
        self.feed()
        self.c.validity(False,10.)
        self.c.validity(True,10.)
        self.assertFalse(self.c.above(1.,self.now,10.))
        self.c.clear(self.now)
        self.c.validity(True,10.)
        self.feed(stamp=self.now-1)
        self.assertFalse(self.c.above(1.,self.now,10.))


class CompressionTests(unittest.TestCase):
    def setUp(self):
        self.c = Contact('left', .03, .35, True, direction_check=True,
                         filter_window_ms=40., contact_confirm_ms=50.)
        self.c.clear(0, 'auto')
        self.c.validity(True, 10.)

    def pair(self, ms, wrist=(0., 0., -12.), base=(0., 0., 12.), threshold=8.):
        stamp = 1_000_000_000 + ms * 1_000_000
        now = 10. + ms / 1000.
        inputs = [(self.c.sensor_frame, wrist), ('base_footprint', base)]
        if ms % 20:
            inputs.reverse()
        for frame, xyz in inputs:
            self.c.sample(stamp, frame, xyz, stamp, now)
        return self.c.above(threshold, stamp, now)

    def test_window_and_confirmation_use_source_time(self):
        for ms in range(0, 40, 10):
            self.assertIsNone(self.pair(ms))
        for ms in range(40, 90, 10):
            self.assertIs(self.pair(ms), False)
        self.assertIs(self.c.above(8., 1_095_000_000, 10.095), False)
        self.assertIs(self.pair(90), True)
        self.assertEqual(self.c.mode, 'top')
        self.assertIs(self.pair(100, threshold=11.), False)
        self.assertIsNone(self.c.above(11., 1_131_000_000, 10.131))
        self.assertIsNone(self.pair(140))
        self.c.validity(False, 10.15)
        self.c.validity(True, 10.16)
        self.assertIsNone(self.pair(180))

    def test_wrist_direction_and_strict_boundaries(self):
        for force, expected in [((0., 0., -8.), False), ((0., 0., 12.), False),
                                ((12., 0., -1.), False), ((9., 0., -9.), False),
                                ((4., 0., -7.), True), ((0., 0., -8.1), True)]:
            with self.subTest(force=force):
                self.c.clear(0, 'auto')
                self.c.validity(True, 10.)
                for ms in range(0, 100, 10):
                    result = self.pair(ms, force, (math.hypot(*force), 0., 0.))
                self.assertEqual(self.c.mode, 'side')
                self.assertIs(result, expected)

    def test_pairing_and_changed_mode(self):
        self.c.sample(100, 'base_footprint', (0., 0., 12.), 100, 10.)
        self.c.sample(101, self.c.sensor_frame, (0., 0., -12.), 101, 10.)
        self.assertEqual(self.c.last_ns, 0)
        for ms in range(0, 100, 10):
            result = self.pair(ms)
        self.assertIs(result, True)
        for ms in range(100, 140, 10):
            result = self.pair(ms, base=(12., 0., 0.))
        self.assertEqual(self.c.mode, 'side')
        self.assertIs(result, False)
        for ms in range(140, 190, 10):
            result = self.pair(ms, base=(12., 0., 0.))
        self.assertIs(result, True)
        self.c.sample(1_190_000_000, self.c.sensor_frame, (0., 0., -12.), 1_190_000_000, 10.19)
        self.assertIsNone(self.c.above(8., 1_211_000_000, 10.211))

    def test_bad_window_or_confirmation(self):
        for key in ('filter_window_ms', 'contact_confirm_ms'):
            for value in (-1., float('inf'), float('nan'), True):
                with self.assertRaises(ValueError):
                    Contact('left', .03, .35, **{key: value})


if __name__ == '__main__':
    unittest.main()
