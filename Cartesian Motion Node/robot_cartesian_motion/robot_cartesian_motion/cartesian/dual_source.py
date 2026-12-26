"""Synchronized full-axis source built from two independently planned arm sources."""

import numpy as np

from .errors import JogError
from .rolling_stream import Knot, validate_window


class SynchronizedDualSource:
    """Merge two arm-local Mink paths on one common 15-axis time base.

    Each arm source owns its own Mink configuration and runs in its own planning
    worker. The merged source is the only object visible to CurrentStream, so
    every Rolling window contains both arm paths and the shared auxiliary axes.
    """

    def __init__(self, left, right):
        if left.model is not right.model or left.axis_count != right.axis_count:
            raise JogError('dual_model', '双臂规划必须使用同一个 15 轴模型')
        self.left, self.right = left, right
        self.model = left.model
        self.parameters = left.parameters
        self.axis_count = left.axis_count
        self.left_indices = tuple(left.indices)
        self.right_indices = tuple(right.indices)
        if set(self.left_indices) & set(self.right_indices):
            raise JogError('dual_axes', '左右臂规划轴集合重叠')
        self.initial = left.initial.copy()
        self.anchor = self._merge(left.anchor, right.anchor, 0)
        self.end_ns = max(left.end_ns, right.end_ns)
        self.stop_knots = None
        self.stop_until_ns = None

    def _merge(self, left, right, at):
        q = left.q.copy()
        v = left.v.copy()
        a = left.a.copy()
        q[list(self.right_indices)] = right.q[list(self.right_indices)]
        v[list(self.right_indices)] = right.v[list(self.right_indices)]
        a[list(self.right_indices)] = right.a[list(self.right_indices)]
        return Knot(int(at), q, v, a)

    def _at(self, source, at):
        return source.at(min(int(at), source.end_ns))

    def at(self, at):
        at = int(at)
        return self._merge(self._at(self.left, at), self._at(self.right, at), at)

    def rollout(self, anchor, times, velocity):
        left = self.left.rollout(anchor, times, velocity)
        right = self.right.rollout(anchor, times, velocity)
        return [self._merge(a, b, t) for a, b, t in zip(left, right, times)]

    def stop_rollout(self, anchor, times):
        left = self.left.stop_rollout(anchor, times)
        right = self.right.stop_rollout(anchor, times)
        self.stop_until_ns = max(self.left.stop_until_ns, self.right.stop_until_ns)
        return [self._merge(a, b, t) for a, b, t in zip(left, right, times)]

    def validate(self, knots):
        curve = validate_window(knots, self.model.bounds[0], self.model.bounds[1],
                                self.model.bounds[2], self.model.bounds[3], np.inf,
                                joint_names=self.model.names)
        self.model.collision.check_curve(curve, self.left.config)
        return curve
