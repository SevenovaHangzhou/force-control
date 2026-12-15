"""Validate the atomic result and convert finite targets without losing its anchor."""
from collections import namedtuple
from dataclasses import fields
import math
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from .core import Result, array, positive


_keys = tuple(f.name for f in fields(Result))
_Snapshot = namedtuple('_Snapshot', _keys)


def from_message(message):
    # ROS array fields own mutable storage; do not retain aliases across callbacks.
    return _Snapshot(*(v if type(v) in (int, float, str, bool) else tuple(v)
                       for v in (getattr(message, k) for k in _keys)))


def validate(result, core, now_ns):
    if not result.valid or not result.session_id or result.sequence <= 0:
        raise ValueError('INVALID_SUGGESTION')
    expected = (core.arm, core.cfg['base_frame'], core.cfg['tcp_frame'], core.model_id,
                core.config_id, core.cfg['calibration_id'], core.cfg['payload_id'])
    actual = (result.arm, result.frame_id, result.tcp_frame, result.model_id,
              result.config_id, result.calibration_id, result.payload_id)
    if actual != expected:
        raise ValueError('SUGGESTION_IDENTITY_MISMATCH')
    if not (0 < result.source_ns <= now_ns <= result.valid_until_ns
            and result.source_ns < result.target_ns
            and result.valid_until_ns - result.source_ns <= round(core.age * 1e9)
            and result.target_ns - result.source_ns == round(core.horizon * 1e9)):
        raise ValueError('SUGGESTION_STALE_OR_BAD_TIME')
    # This core's model and limits are fixed at configuration. A new snapshot
    # (including _replace) always takes the full FK path. Never cache mutable Result.
    if type(result) is _Snapshot and result is getattr(core, '_verified_target', None):
        return result
    if list(result.joint_names) != list(core.chain.names):
        raise ValueError('JOINT_ORDER_MISMATCH')
    q0, q1 = core.chain.validate(result.q0), core.chain.validate(result.q1)
    dq = array(result.qdot1, len(q1), 'qdot1')
    if not np.allclose(q0 + dq * core.horizon, q1, atol=1e-9, rtol=0):
        raise ValueError('PREDICTION_HORIZON_MISMATCH')
    t0, _ = core.chain.fk_jacobian(q0)
    t1, j1 = core.chain.fk_jacobian(q1)
    for name, pose in [('anchor', t0), ('target', t1)]:
        xyz = array(getattr(result, name + '_xyz'), 3, name + '_xyz')
        quat = array(getattr(result, name + '_quaternion'), 4, name + '_quaternion')
        if abs(np.linalg.norm(quat) - 1) > 1e-8:
            raise ValueError('NONUNIT_QUATERNION')
        if (not np.allclose(xyz, pose[:3, 3], atol=1e-9, rtol=0)
                or not np.allclose(Rotation.from_quat(quat).as_matrix(), pose[:3, :3], atol=1e-9, rtol=0)):
            raise ValueError('POSE_FK_MISMATCH')
    if (not np.allclose(array(result.delta_xyz, 3, 'delta_xyz'), t1[:3, 3]-t0[:3, 3], atol=1e-9, rtol=0)
            or not np.allclose(Rotation.from_euler('xyz', array(result.delta_rpy, 3, 'delta_rpy')).as_matrix(),
                               t1[:3, :3] @ t0[:3, :3].T, atol=1e-9, rtol=0)):
        raise ValueError('DELTA_ANCHOR_MISMATCH')
    twist = np.r_[array(result.linear_velocity, 3, 'linear_velocity'),
                  array(result.angular_velocity, 3, 'angular_velocity')]
    if not np.allclose(j1 @ dq, twist, atol=1e-9, rtol=0) or np.any(np.abs(dq) > core.speed + 1e-12):
        raise ValueError('TARGET_TWIST_MISMATCH')
    for name in ('net_wrench', 'requested_twist'):
        array(getattr(result, name), 6, name)
    if type(result) is _Snapshot:
        core._verified_target = result
    return result


def finite_goal(result, core, now_ns, linear_cap, angular_cap_deg):
    validate(result, core, now_ns)
    linear_cap = positive(linear_cap, 'linear_cap')
    angular_cap_deg = positive(angular_cap_deg, 'angular_cap_deg')
    rotation = Rotation.from_quat(result.target_quaternion)
    delta = Rotation.from_euler('xyz', result.delta_rpy)
    if np.linalg.norm(result.delta_xyz) <= 1e-12 and delta.magnitude() <= 1e-12:
        return None
    # The finite r2 API is Euler-only. Refuse a non-unique representation rather
    # than relying on scipy's warning and silently selecting a gimbal branch.
    if abs(rotation.as_matrix()[2, 0]) >= 1. - 1e-10:
        raise ValueError('FINITE_RPY_SINGULARITY')
    return SimpleNamespace(arm=result.arm, frame_id=result.frame_id, xyz=list(result.target_xyz),
        rpy=rotation.as_euler('xyz', degrees=True).tolist(), v=linear_cap,
        angular_velocity=angular_cap_deg)


class LatestTarget:
    """One bounded slot, no replay queue. A started stream binds its source session."""
    def __init__(self):
        self.latest = None
        self.last_sequence = 0
        self.session = None

    def accept(self, result):
        if self.session is not None and result.session_id != self.session:
            raise ValueError('SOURCE_SESSION_CHANGED')
        if self.latest is not None and result.session_id == self.latest.session_id:
            if result.sequence <= self.last_sequence or result.source_ns <= self.latest.source_ns:
                raise ValueError('REPLAY_OR_OUT_OF_ORDER')
        self.latest, self.last_sequence = result, result.sequence

    def bind(self, session):
        if self.latest is None or self.latest.session_id != session:
            raise ValueError('SOURCE_SESSION_MISMATCH')
        self.session = session

    def release(self):
        self.session = None
