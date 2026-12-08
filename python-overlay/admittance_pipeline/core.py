"""Stateful six-axis admittance, damped Jacobian and FK. No ROS or hardware I/O.

Inputs are already qualified SI net wrenches at the sensor origin. Static raw
count conversion, gravity and bias remain owned by integ_wrench_compensation.
All control parameters are explicit; this module has no machine defaults.
"""
from dataclasses import dataclass, asdict
from hashlib import sha256
import json
import math
import uuid

import numpy as np
from scipy.spatial.transform import Rotation
from integ_operator_web.cartesian.model import Chain


def model_digest(xml):
    # Same normalized textual identity as the received C++ compensation backend.
    return sha256(xml.replace('\r\n', '\n').replace('\r', '\n').strip().encode()).hexdigest()


def array(value, count, name):
    result = np.asarray(value, dtype=float)
    if result.shape != (count,) or not np.isfinite(result).all():
        raise ValueError('INVALID_' + name.upper())
    return result


def positive(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError('INVALID_' + name.upper())
    return float(value)


@dataclass
class Result:
    arm: str
    session_id: str
    sequence: int
    sample_counter: int
    source_ns: int
    target_ns: int
    valid_until_ns: int
    frame_id: str
    tcp_frame: str
    model_id: str
    config_id: str
    calibration_id: str
    payload_id: str
    valid: bool
    reason: str
    joint_names: list
    q0: list
    q1: list
    qdot1: list
    anchor_xyz: list
    anchor_quaternion: list
    target_xyz: list
    target_quaternion: list
    delta_xyz: list
    delta_rpy: list
    linear_velocity: list
    angular_velocity: list
    net_wrench: list
    requested_twist: list
    limited: bool

    def dictionary(self):
        return asdict(self)


class Admittance:
    def __init__(self, xml, config):
        self.cfg = config
        self.arm = config['arm']
        if self.arm not in ('left', 'right'):
            raise ValueError('INVALID_ARM')
        self.model_id = model_digest(xml)
        if config['model_sha256'] != self.model_id:
            raise ValueError('MODEL_MISMATCH')
        self.config_id = sha256(json.dumps(config, sort_keys=True, allow_nan=False).encode()).hexdigest()
        margin = config['joint_margin_rad']
        if not isinstance(margin, (float, int)) or not math.isfinite(margin) or margin < 0:
            raise ValueError('INVALID_JOINT_MARGIN')
        self.chain = Chain(xml, config['base_frame'], config['tcp_frame'], margin=margin)
        self.sensor = Chain(xml, config['base_frame'], config['sensor_frame'], margin=margin)
        if self.chain.names != self.sensor.names or list(self.chain.names) != config['joint_names']:
            raise ValueError('SENSOR_TCP_CHAIN_MISMATCH')
        if not config['calibration_id'] or not config['payload_id']:
            raise ValueError('CALIBRATION_AND_PAYLOAD_ID_REQUIRED')
        p = config['admittance']
        self.mass = array(p['mass'], 6, 'mass')
        self.damping = array(p['damping'], 6, 'damping')
        self.stiffness = array(p['stiffness'], 6, 'stiffness')
        self.deadband = array(p['deadband'], 6, 'deadband')
        self.force_norm_deadband = p.get('force_norm_deadband_N')
        if self.force_norm_deadband is not None:
            self.force_norm_deadband = positive(self.force_norm_deadband, 'force_norm_deadband_N')
            if np.any(self.deadband[:3] != 0):
                raise ValueError('FORCE_NORM_AND_AXIS_DEADBANDS_ARE_EXCLUSIVE')
        self.max_wrench = array(p['max_wrench'], 6, 'max_wrench')
        self.max_twist = array(p['max_twist'], 6, 'max_twist')
        if (np.any(self.mass <= 0) or np.any(self.damping <= 0) or np.any(self.stiffness < 0)
                or np.any(self.deadband < 0) or np.any(self.max_wrench <= self.deadband)
                or np.any(self.max_twist <= 0)):
            raise ValueError('INVALID_ADMITTANCE_PARAMETERS')
        self.axes = array(p['enabled_axes'], 6, 'enabled_axes')
        if not np.isin(self.axes, [0, 1]).all():
            raise ValueError('INVALID_ENABLED_AXES')
        self.cutoff = positive(p['filter_hz'], 'filter_hz')
        self.dls = positive(p['dls_damping'], 'dls_damping')
        self.minimum_sigma = positive(p['minimum_sigma'], 'minimum_sigma')
        self.horizon = positive(config['prediction_horizon_s'], 'horizon')
        self.age = positive(config['max_source_age_s'], 'source_age')
        self.max_dt = positive(config['max_sample_dt_s'], 'sample_dt')
        self.displacement_limit = array(p['max_state_displacement'], 6, 'max_state_displacement')
        n = len(self.chain.names)
        self.speed = array(config['joint_velocity_limits'], n, 'joint_velocity_limits')
        if np.any(self.speed <= 0) or np.any(self.speed > self.chain.velocity):
            raise ValueError('INVALID_JOINT_SPEED')
        if np.any(self.displacement_limit <= 0):
            raise ValueError('INVALID_STATE_DISPLACEMENT')
        self.reset()

    def reset(self):
        self.session = uuid.uuid4().hex
        self.sequence = 0
        self.previous_ns = self.previous_counter = None
        self.filtered, self.offset, self.velocity = (np.zeros(6) for _ in range(3))

    def step(self, *, wrench, q, stamp_ns, counter, now_ns, frame_id, qualified=True):
        if not qualified:
            self.reset()
            raise ValueError('NET_WRENCH_UNQUALIFIED')
        if (frame_id != self.cfg['sensor_frame'] or not 0 <= now_ns - stamp_ns <= self.age * 1e9
                or stamp_ns <= 0 or not isinstance(counter, int) or not 0 <= counter <= 0xFFFFFFFF):
            self.reset()
            raise ValueError('SOURCE_INVALID_OR_STALE')
        w = array(wrench, 6, 'wrench')
        q0 = self.chain.validate(q)
        if self.previous_ns is not None:
            if counter == self.previous_counter:
                raise ValueError('DUPLICATE_SAMPLE')
            dt = (stamp_ns - self.previous_ns) / 1e9
            if counter < self.previous_counter or not 0 < dt <= self.max_dt:
                self.reset()
                raise ValueError('SOURCE_DISCONTINUITY')
        else:
            dt = None
        t0, jac = self.chain.fk_jacobian(q0)
        ts, _ = self.sensor.fk_jacobian(q0)
        force = ts[:3, :3] @ w[:3]
        torque = ts[:3, :3] @ w[3:] - np.cross(t0[:3, 3] - ts[:3, 3], force)
        net = np.r_[force, torque]
        if np.any(np.abs(net) > self.max_wrench):
            self.reset()
            raise ValueError('WRENCH_LIMIT')
        self.previous_ns, self.previous_counter = stamp_ns, counter
        if dt is None:
            self.filtered = net.copy()
            raise ValueError('PRIMING')
        self.filtered += -math.expm1(-2 * math.pi * self.cutoff * dt) * (net - self.filtered)
        demand = np.sign(self.filtered) * np.maximum(np.abs(self.filtered) - self.deadband, 0.) * self.axes
        translation_in_deadband = False
        if self.force_norm_deadband is not None:
            magnitude = float(np.linalg.norm(self.filtered[:3]))
            # A radial deadband keeps the force direction and is continuous at
            # the threshold. Torque retains its existing independent deadband.
            scale = max(0., 1. - self.force_norm_deadband / magnitude) if magnitude > 0 else 0.
            demand[:3] = self.filtered[:3] * scale * self.axes[:3]
            translation_in_deadband = magnitude <= self.force_norm_deadband
        # Backward Euler for M*xdd + D*xd + K*x = wrench. Stable for positive M,D,K.
        requested = ((self.mass * self.velocity + dt * (demand - self.stiffness * self.offset))
                     / (self.mass + dt * self.damping + dt * dt * self.stiffness)) * self.axes
        if translation_in_deadband:
            # Do not keep a translational request from the virtual momentum or
            # spring after the filtered resultant force returns to the deadband.
            requested[:3] = 0.
        requested = np.clip(requested, -self.max_twist, self.max_twist)
        if np.linalg.svd(jac, compute_uv=False)[-1] < self.minimum_sigma:
            self.reset()
            raise ValueError('SINGULARITY')
        dq = jac.T @ np.linalg.solve(jac @ jac.T + self.dls**2 * np.eye(6), requested)
        scale = max(1., float(np.max(np.abs(dq) / self.speed)))
        dq /= scale
        # Uniform scaling preserves the chosen joint direction at the boundary.
        travel = dq * self.horizon
        room = np.where(travel >= 0, self.chain.upper - q0, q0 - self.chain.lower)
        ratio = np.divide(room, np.abs(travel), out=np.ones_like(room), where=np.abs(travel) > 0)
        factor = min(1., float(np.min(ratio)))
        dq *= max(0., factor)
        q1 = q0 + dq * self.horizon
        t1, j1 = self.chain.fk_jacobian(q1)
        achieved = j1 @ dq
        next_offset = self.offset + achieved * dt
        if np.any(np.abs(next_offset) > self.displacement_limit):
            self.reset()
            raise ValueError('ADMITTANCE_STATE_LIMIT')
        self.offset, self.velocity = next_offset, achieved.copy()
        self.sequence += 1
        delta_rotation = t1[:3, :3] @ t0[:3, :3].T
        return Result(self.arm, self.session, self.sequence, counter, stamp_ns,
            stamp_ns + round(self.horizon * 1e9), stamp_ns + round(self.age * 1e9),
            self.cfg['base_frame'], self.cfg['tcp_frame'], self.model_id, self.config_id,
            self.cfg['calibration_id'], self.cfg['payload_id'], True, 'VALID', list(self.chain.names), q0.tolist(),
            q1.tolist(), dq.tolist(), t0[:3, 3].tolist(),
            Rotation.from_matrix(t0[:3, :3]).as_quat().tolist(), t1[:3, 3].tolist(),
            Rotation.from_matrix(t1[:3, :3]).as_quat().tolist(), (t1[:3, 3] - t0[:3, 3]).tolist(),
            Rotation.from_matrix(delta_rotation).as_euler('xyz').tolist(),
            achieved[:3].tolist(), achieved[3:].tolist(), net.tolist(), requested.tolist(),
            scale > 1. or factor < 1.)
