"""Single or paired RPZ shadow targets in one Mink solve. No controller or command transport."""
from dataclasses import dataclass
import math
import time

import mink
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.interpolate import CubicHermiteSpline

from .core import array, positive, model_digest


@dataclass(frozen=True)
class Candidate:
    joint_names: tuple
    velocity_rad_s: tuple
    q0: tuple
    q1: tuple
    requested_tcp: tuple
    achieved_tcp: tuple
    achieved_cup: tuple
    solve_us: float
    check_us: float


class ArmMink:
    """Resolve an RPZ velocity at a measured pose, never a DLS joint target."""

    def __init__(self, model, params, sensor, settings, *, side):
        if side not in ('left','right'):
            raise ValueError('BAD_ARM')
        self.model = model
        self.side = side
        self.names = tuple(model.names)
        self.chain = model.chains[side]
        if (len(self.names) != 15 or len(set(self.names)) != 15
                or len(model.layout.auxiliary_names) != 1 or set(model.chains) != {'left', 'right'}
                or len(self.chain.names) != 7 or tuple(sensor.names) != tuple(self.chain.names)
                or sensor.rotation_frame != self.chain.rotation_frame):
            raise ValueError('SERVO_LAYOUT_MISMATCH')
        if model.collision is None or not model.collision.pairs:
            raise ValueError('SERVO_COLLISION_REQUIRED')
        if (self.chain.base != params['reference_frame'] or self.chain.base != sensor.base
                or sensor.tip != params['input_frame']):
            raise ValueError('SERVO_FRAME_MISMATCH')
        self.model_id = model_digest(model.xml)
        self.params = params
        self.dt = positive(settings['prediction_horizon_s'], 'prediction_horizon_s')
        self.damping = positive(settings['qp_damping'], 'qp_damping')
        self.minimum_sigma = positive(settings['minimum_sigma'], 'minimum_sigma')
        self.caps = array(settings['tcp_twist_limit'], 6, 'tcp_caps')
        self.speed = array(settings['joint_velocity_limits'], 7, 'speed')
        self.index = [self.names.index(j) for j in self.chain.names]
        self.hold = [i for i in range(15) if i not in self.index]
        self.hold_tol = array(settings['held_tolerance'], 15, 'held_tolerance')
        self.anchor_tol = array(settings['anchor_joint_tolerance'], 7, 'anchor_joint_tolerance')
        if (np.any(self.speed <= 0) or np.any(self.speed > model.bounds[2,self.index])
                or np.any(self.caps <= 0) or np.any(self.hold_tol <= 0) or np.any(self.anchor_tol <= 0)):
            raise ValueError('SERVO_LIMITS')
        self.dofs = [model.dofs[n] for n in self.chain.names]
        self.task = mink.FrameTask(self.chain.tip, 'body', position_cost=1., orientation_cost=1.)
        cup = np.eye(4)
        cup[:3,3] = array(params['r_sc_m'], 3, 'r_sc')
        cup[:3,:3] = Rotation.from_quat(array(params['q_c_s_xyzw'], 4, 'q_c_s')).as_matrix().T
        self.tcp_cup = np.linalg.inv(self.chain.end_to_tcp) @ sensor.end_to_tcp @ cup
        self.axis = array(params['forward']['axis_reference'], 3, 'axis')
        if abs(np.linalg.norm(self.axis)-1.) > 1e-6:
            raise ValueError('BAD_PRESSURE_AXIS')
        self.axis = self.axis/np.linalg.norm(self.axis)
        self.single = MinkGroup([self])
        self.frozen = self.single.frozen

    def solve(self, positions, held, anchor, linear, omega):
        targets = {self.side: (anchor, linear, omega)}
        return self.single.solve(positions, held, targets)[self.side]

    def prepare(self, config, q, anchor, linear, omega):
        dt = self.dt
        w = array(omega, 3, 'omega')
        if (not math.isfinite(linear) or abs(linear) > self.params['forward']['max_speed_mps']
                or np.linalg.norm(w) > self.params['policy']['max_angular_speed'] or w[2] != 0):
            raise ValueError('RPZ_VELOCITY_LIMIT')
        if np.any(abs(q[self.index]-array(anchor, 7, 'anchor')) > self.anchor_tol):
            raise ValueError('SERVO_ANCHOR_MISMATCH')
        body = config.data.body(self.chain.base)
        world = body.xmat.reshape(3,3).copy()
        frame = config.get_transform_frame_to_world(self.chain.tip, 'body')
        rotate = frame.rotation().as_matrix()
        tcp_r = world.T @ rotate
        offset = tcp_r @ self.tcp_cup[:3,3]
        angular = tcp_r @ self.tcp_cup[:3,:3] @ w
        tcp = np.r_[linear*self.axis - np.cross(angular,offset), angular]
        if np.any(abs(tcp) > self.caps):
            raise ValueError('SERVO_TCP_REQUEST_LIMIT')
        local_jac = config.get_frame_jacobian(self.chain.tip, 'body')[:, self.dofs]
        jac = np.vstack((tcp_r @ local_jac[:3], tcp_r @ local_jac[3:]))
        if np.linalg.svd(jac, compute_uv=False)[-1] < self.minimum_sigma:
            raise ValueError('SERVO_SINGULARITY')
        target_r = Rotation.from_rotvec(world @ angular * dt).as_matrix() @ rotate
        target_p = frame.translation() + world @ tcp[:3]*dt
        self.task.set_target(mink.SE3.from_rotation_and_translation(mink.SO3.from_matrix(target_r),target_p))
        return tcp, jac, offset

    def check(self, velocity, jac, offset):
        rates = velocity[self.dofs]
        if np.any(abs(rates) > self.speed+1.e-9):
            raise ValueError('SERVO_SPEED_LIMIT')
        achieved = jac @ rates
        cup = np.r_[achieved[:3]+np.cross(achieved[3:],offset), achieved[3:]]
        if (np.any(abs(achieved) > self.caps + 1e-9)
                or np.linalg.norm(cup[:3]) > self.params['forward']['max_speed_mps'] + 1e-9
                or np.linalg.norm(cup[3:]) > self.params['policy']['max_angular_speed'] + 1e-9):
            raise ValueError('SERVO_ACHIEVED_TWIST_LIMIT')
        return rates, achieved, cup


class RightMink(ArmMink):
    """Original right-only fixture API."""
    def __init__(self, model, params, sensor, settings):
        super().__init__(model, params, sensor, settings, side='right')
        self.right = self.chain


class MinkGroup:
    """One measured configuration, collision policy and QP for all moving arms."""
    def __init__(self, arms):
        first = arms[0]
        self.model, self.dt, self.damping = first.model, first.dt, first.damping
        self.arms = {a.side:a for a in arms}
        if len(self.arms) != len(arms) or any(
                a.model is not self.model or a.dt != self.dt or a.damping != self.damping for a in arms):
            raise ValueError('SERVO_GROUP_MISMATCH')
        active = {d for a in arms for d in a.dofs}
        if len(active) != 7*len(arms):
            raise ValueError('SERVO_AXIS_OVERLAP')
        self.frozen = sorted(set(range(self.model.model.nv))-active)
        self.hold = sorted(set(range(15))-{i for a in arms for i in a.index})
        self.hold_tol = np.minimum.reduce([a.hold_tol for a in arms])
        self.freeze = mink.DofFreezingTask(self.model.model, self.frozen)
        speeds = dict(zip(self.model.names, self.model.bounds[2]))
        for arm in arms:
            speeds.update(zip(arm.chain.names, arm.speed))
        self.limits = [mink.ConfigurationLimit(self.model.model),
                       mink.VelocityLimit(self.model.model, speeds),self.model.collision.limit]
        # The collision model bounds each geometry's displacement over a joint
        # interval. Reuse those bounds only when the axis order matches exactly.
        collision = self.model.collision
        self.pair_motion = None
        if (tuple(getattr(collision, 'names', ())) == tuple(self.model.names)
                and hasattr(collision,'motion_weights')):
            weights = np.asarray(collision.motion_weights)
            pairs = np.asarray(collision.pairs, dtype=int)
            if (weights.ndim == 2 and weights.shape[1] == len(self.model.names)
                    and np.isfinite(weights).all() and np.all(weights >= 0)):
                self.pair_motion = weights[pairs[:,0]] + weights[pairs[:,1]]

    def _check_step(self, config, q, q1, separation):
        collision = self.model.collision
        # This predictor is a line. Each joint's maximum excursion from the
        # measured start is exactly abs(q1-q), even for a held axis.
        if self.pair_motion is not None and separation is not None and math.isfinite(separation):
            policy = collision.policy
            travel = np.max(self.pair_motion @ np.abs(q1-q))
            if separation > policy.minimum_distance_m + travel + policy.numerical_tolerance_m:
                return
        slope = (q1-q)/self.dt
        curve = CubicHermiteSpline([0.,self.dt], [q,q1], [slope,slope])
        collision.check_curve(curve, config)

    def solve(self, positions, held, targets):
        if set(targets) != set(self.arms):
            raise ValueError('MISSING_GROUP_TARGET')
        model, dt = self.model, self.dt
        q = array([positions[n] for n in model.names], 15, 'feedback')
        hold = array([held[n] for n in model.names], 15, 'hold')
        if np.any(abs(q[self.hold]-hold[self.hold]) > self.hold_tol[self.hold]):
            raise ValueError('SERVO_HELD_AXIS_DRIFT')
        config = model.configuration(positions)
        separation = model.collision.check_configuration(config)
        prepared = {s:a.prepare(config,q,*targets[s]) for s,a in self.arms.items()}
        start = time.perf_counter_ns()
        velocity = mink.solve_ik(config, [a.task for a in self.arms.values()], dt, solver='daqp',
                                 damping=self.damping, safety_break=True, limits=self.limits,
                                 constraints=[self.freeze], primal_tol=1e-10, dual_tol=1e-10)
        solved = time.perf_counter_ns()
        if not np.isfinite(velocity).all() or np.max(abs(velocity[self.frozen])) > 1e-9:
            raise ValueError('SERVO_FREEZE_VIOLATION')
        q1 = q.copy()
        checks = {}
        for s,a in self.arms.items():
            checks[s] = a.check(velocity,*prepared[s][1:])
            q1[a.index] += checks[s][0]*dt
        if np.any(q1 < model.bounds[0]) or np.any(q1 > model.bounds[1]):
            raise ValueError('SERVO_POSITION_LIMIT')
        # A one-step predictor only. This is not a certified Servo braking envelope.
        self._check_step(config,q,q1,separation)
        end = time.perf_counter_ns()
        return {s:Candidate(tuple(a.chain.names),tuple(checks[s][0]),tuple(q[a.index]),tuple(q1[a.index]),
                            tuple(prepared[s][0]),tuple(checks[s][1]),tuple(checks[s][2]),
                            (solved-start)/1e3,(end-solved)/1e3) for s,a in self.arms.items()}
