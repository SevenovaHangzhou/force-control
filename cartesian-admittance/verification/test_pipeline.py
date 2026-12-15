"""Regression checks against a temporary Runtime-LOG ring, never a live source."""
from pathlib import Path
import tempfile
import unittest

import numpy as np

from bench_pipeline import Fixture
from la77_net_wrench.source import SourceFault


class PipelineTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.ring = Fixture(Path(directory.name))
        self.addCleanup(self.ring.close)

    def read(self):
        return self.ring.source.read(self.ring.stamp)[1]

    def test_independent_wrist_clocks_and_ordered_joints(self):
        for i in range(9):
            self.ring.write(**{'left_wrist/sample_counter_raw': i // 2,
                               'right_wrist/sample_counter_raw': i // 3,
                               'left_wrist/channel_1_raw': 10*i, 'right_wrist/channel_3_raw': -i,
                               'left_joint2/position': i / 10, 'right_joint4/position': -i / 10})
        data = self.read()
        for side, stride in [('left', 2), ('right', 3)]:
            rows = data[side]
            indexes = np.arange(0, 9, stride)
            np.testing.assert_array_equal(rows['stamp_ns'], 1_001_000_000 + indexes * 1_000_000)
            column = 1 if side == 'left' else 3
            sign = 1 if side == 'left' else -1
            np.testing.assert_array_equal(rows['joints'][:, column], sign*indexes/10)
            np.testing.assert_array_equal(rows['raw_counts'][:, 0 if side == 'left' else 2],
                                          indexes * (10 if side == 'left' else -1))
            old = self.ring.model.compensate(side, rows['raw_counts'], rows['positions'])
            for expected, actual in zip(old, self.ring.model.compensate_rows(side, rows)):
                np.testing.assert_array_equal(expected, actual)
        self.ring.write(**{'right_wrist/sample_counter_raw': 3})
        new = self.read()
        self.assertEqual(new['left']['stamp_ns'].size, 0)
        self.assertTrue(new['left']['valid'])
        self.assertEqual(new['right']['stamp_ns'].tolist(), [self.ring.stamp])

    def test_fault_inside_duplicate_is_not_filtered(self):
        self.ring.write()
        self.ring.write(**{'right_wrist/status_code_raw': 1})
        self.ring.write(**{'right_wrist/status_code_raw': 0})
        with self.assertRaisesRegex(SourceFault, 'right.*seq=2'):
            self.read()

    def test_nonfinite_velocity_is_rejected(self):
        self.ring.write(**{'right_joint1/velocity': float('nan')})
        with self.assertRaisesRegex(SourceFault, 'finite=False'):
            self.read()

    def test_stale_bus_and_repeated_wrist_are_distinct(self):
        self.ring.source.age_s = .002
        self.ring.write()
        self.read()
        for i in range(1, 4):
            self.ring.write(**{'left_wrist/sample_counter_raw': i})
            rows = self.read()
        self.assertTrue(rows['left']['valid'])
        self.assertFalse(rows['right']['valid'])
        with self.assertRaisesRegex(SourceFault, 'stopped advancing'):
            self.ring.source.read(self.ring.stamp+3_000_000)

    def test_counter_regression(self):
        self.ring.write(**{'left_wrist/sample_counter_raw': 4})
        self.read()
        self.ring.write(**{'left_wrist/sample_counter_raw': 3})
        with self.assertRaisesRegex(SourceFault, 'regressed: left'):
            self.read()

    def test_time_regression_at_batch_boundary(self):
        self.ring.write()
        self.read()
        self.ring.stamp -= 1_000_000
        self.ring.write()
        with self.assertRaisesRegex(SourceFault, 'Source time regressed'):
            self.read()

    def test_overwritten_ring_stops_inference(self):
        for _ in range(self.ring.slots + 1):
            self.ring.write()
        with self.assertRaisesRegex(SourceFault, 'ring lost'):
            self.read()


if __name__ == '__main__':
    unittest.main()
