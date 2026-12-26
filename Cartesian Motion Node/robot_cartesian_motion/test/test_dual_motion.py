"""Dual-arm planning primitives share one full-axis time base."""

import numpy as np

from robot_cartesian_motion.cartesian.dual_source import SynchronizedDualSource
from robot_cartesian_motion.cartesian.rolling_stream import Knot


class DummyArmSource:
    def __init__(self, model, side, end_ns):
        self.model = model
        self.parameters = {}
        self.axis_count = 4
        self.indices = [0, 1] if side == 'left' else [2, 3]
        self.initial = np.zeros(4)
        self.anchor = Knot(0, self.initial.copy(), self.initial.copy(), self.initial.copy())
        self.end_ns = end_ns
        self.stop_until_ns = end_ns

    def at(self, at):
        q = self.initial.copy()
        q[self.indices] = min(1., at / self.end_ns)
        return Knot(at, q, np.zeros(4), np.zeros(4))

    def rollout(self, anchor, times, velocity):
        return [self.at(time) for time in times]

    def stop_rollout(self, anchor, times):
        return [self.at(time) for time in times]


def test_dual_source_merges_both_arm_axes_and_synchronizes_end_time():
    model = object()
    source = SynchronizedDualSource(DummyArmSource(model, 'left', 100),
                                    DummyArmSource(model, 'right', 200))
    assert source.end_ns == 200
    np.testing.assert_allclose(source.at(100).q, [1., 1., .5, .5])
    np.testing.assert_allclose(source.at(200).q, np.ones(4))
    rollout = source.rollout(source.anchor, [20, 40], np.zeros(6))
    source.stop_rollout(source.anchor, [20, 40])
    assert source.stop_until_ns == 200
    assert [tuple(k.time_ns for k in rollout)] == [(20, 40)]
    assert rollout[-1].q.shape == (4,)
