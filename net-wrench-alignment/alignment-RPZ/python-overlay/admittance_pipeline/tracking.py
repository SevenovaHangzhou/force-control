"""Cartesian pose tracking with signed base-frame twist feedforward.

The private stream is a constrained servo target, not an exact-time waypoint
contract. r2 owns C2 joint continuity, collision checks and Rolling acceptance.
"""
import mink
import numpy as np
from scipy.spatial.transform import Rotation

from integ_operator_web.cartesian.real_source import RealRollingSource
from .core import array, positive


class TrackingSource(RealRollingSource):
    def __init__(self, model, positions, side, settings, *, held_positions=None):
        super().__init__(model, positions, side, response_s=positive(settings['response_s'], 'response_s'),
                         held_positions=held_positions)
        self.gain = array(settings['pose_gain'], 6, 'pose_gain')
        self.cap = array(settings['max_twist'], 6, 'max_tracking_twist')
        if np.any(self.gain <= 0) or np.any(self.cap <= 0):
            raise ValueError('INVALID_TRACKING_PARAMETERS')
        self.base_position = self.config.data.body(model.chains[side].base).xpos.copy()
        self.target = None

    def set_target(self, result):
        self.target = result

    def tracking_target(self, knot, at, dt, current, j7, velocity, world_velocity):
        if self.target is None:
            raise ValueError('NO_CARTESIAN_TARGET')
        r = self.target
        p = self.world_rotation.T @ (current.translation() - self.base_position)
        rotation = self.world_rotation.T @ current.rotation().as_matrix()
        target_rotation = Rotation.from_quat(r.target_quaternion).as_matrix()
        error = np.r_[np.asarray(r.target_xyz) - p,
                      Rotation.from_matrix(target_rotation @ rotation.T).as_rotvec()]
        feedforward = np.r_[r.linear_velocity, r.angular_velocity]
        twist = np.clip(feedforward + self.gain * error, -self.cap, self.cap)
        next_p = self.base_position + self.world_rotation @ (p + twist[:3] * dt)
        next_r = self.world_rotation @ Rotation.from_rotvec(twist[3:] * dt).as_matrix() @ rotation
        return mink.SE3.from_rotation_and_translation(mink.SO3.from_matrix(next_r), next_p)
