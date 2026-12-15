import math
import unittest

from check_rpz_arm_policy import check_report, pressure_axis


class SurfaceModeTest(unittest.TestCase):
    def setUp(self):
        self.params = {'forward': {'axis_reference': [1., 0., 0.], 'up_reference': [0., 0., -1.]}}

    def test_legacy_side(self):
        self.assertEqual(check_report(self.params, {}), (1., 0., 0.))

    def test_top_and_mismatches(self):
        self.params['surface_mode'] = 'top_suction'
        with self.assertRaisesRegex(ValueError, 'TOP_AXIS'):
            pressure_axis(self.params)
        self.params['forward']['axis_reference'] = [0., 0., 1.]
        with self.assertRaisesRegex(ValueError, 'MODE_MISMATCH'):
            check_report(self.params, {'surface_mode': 'horizontal_side'})
        status = dict(surface_mode='top_suction', pressure_axis_reference_x='0',
                      pressure_axis_reference_y='0', pressure_axis_reference_z='1')
        self.assertEqual(check_report(self.params, status), (0., 0., 1.))
        status['pressure_axis_reference_z'] = '-1'
        with self.assertRaisesRegex(ValueError, 'AXIS_MISMATCH'):
            check_report(self.params, status)

    def test_legacy_top_estimator_and_tilt_bound(self):
        self.params['forward']['estimate_top_stiffness'] = True
        for degrees in (10, 16):
            angle = math.radians(degrees)
            self.params['forward']['axis_reference'] = [math.sin(angle), 0., math.cos(angle)]
            if degrees == 10:
                self.assertEqual(pressure_axis(self.params)[0], 'top_suction')
            else:
                with self.assertRaisesRegex(ValueError, 'TOP_AXIS'):
                    pressure_axis(self.params)

    def test_side_rejects_top_estimation(self):
        self.params['surface_mode'] = 'horizontal_side'
        self.params['forward']['estimate_top_stiffness'] = True
        with self.assertRaisesRegex(ValueError, 'ESTIMATOR'):
            pressure_axis(self.params)


if __name__ == '__main__':
    unittest.main()
