"""Right-arm, one-QP shadow candidate. Does not import a controller or publish commands."""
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


class RightMink:
    """Resolve an RPZ velocity at a measured pose, never a DLS joint target."""

    def __init__(self, model, params, sensor, settings):
        self.model = model
        self.names = tuple(model.names)
        self.right = model.chains['right']
        if (len(self.names) != 15 or len(set(self.names)) != 15
                or len(model.layout.auxiliary_names) != 1 or set(model.chains) != {'left', 'right'}
                or len(self.right.names) != 7 or tuple(sensor.names) != tuple(self.right.names)
                or sensor.rotation_frame != self.right.rotation_frame):
            raise ValueError('SERVO_LAYOUT_MISMATCH')
        if model.collision is None or not model.collision.pairs:
            raise ValueError('SERVO_COLLISION_REQUIRED')
        if (self.right.base != params['reference_frame'] or self.right.base != sensor.base
                or sensor.tip != params['input_frame']):
            raise ValueError('SERVO_FRAME_MISMATCH')
        self.model_id = model_digest(model.xml)
        self.params = params
        self.dt = positive(settings['prediction_horizon_s'], 'prediction_horizon_s')
        self.damping = positive(settings['qp_damping'], 'qp_damping')
        self.minimum_sigma = positive(settings['minimum_sigma'], 'minimum_sigma')
        self.caps = array(settings['tcp_twist_limit'], 6, 'tcp_caps')
        self.speed = array(settings['joint_velocity_limits'], 7, 'speed')
        self.index = [self.names.index(j) for j in self.right.names]
        self.hold = [i for i in range(15) if i not in self.index]
        self.hold_tol = array(settings['held_tolerance'], 15, 'held_tolerance')
        self.anchor_tol = array(settings['anchor_joint_tolerance'], 7, 'anchor_joint_tolerance')
        if (np.any(self.speed <= 0) or np.any(self.speed > model.bounds[2,self.index])
                or np.any(self.caps <= 0) or np.any(self.hold_tol <= 0) or np.any(self.anchor_tol <= 0)):
            raise ValueError('SERVO_LIMITS')
        self.dofs = [model.dofs[n] for n in self.right.names]
        self.frozen = sorted(set(range(model.model.nv))-set(self.dofs))
        self.freeze = mink.DofFreezingTask(model.model, self.frozen)
        self.task = mink.FrameTask(self.right.tip, 'body', position_cost=1., orientation_cost=1.)
        speeds = dict(zip(self.names, model.bounds[2]))
        speeds.update(zip(self.right.names, self.speed))
        self.limits = [mink.ConfigurationLimit(model.model), mink.VelocityLimit(model.model, speeds),
                       model.collision.limit]
        cup = np.eye(4)
        cup[:3,3] = array(params['r_sc_m'], 3, 'r_sc')
        cup[:3,:3] = Rotation.from_quat(array(params['q_c_s_xyzw'], 4, 'q_c_s')).as_matrix().T
        self.tcp_cup = np.linalg.inv(self.right.end_to_tcp) @ sensor.end_to_tcp @ cup
        self.axis = array(params['forward']['axis_reference'], 3, 'axis')
        if abs(np.linalg.norm(self.axis)-1.) > 1e-6:
            raise ValueError('BAD_PRESSURE_AXIS')
        self.axis = self.axis/np.linalg.norm(self.axis)

    def solve(self, positions, held, anchor, linear, omega):
        model, dt = self.model, self.dt
        w = array(omega, 3, 'omega')
        if (not math.isfinite(linear) or abs(linear) > self.params['forward']['max_speed_mps']
                or np.linalg.norm(w) > self.params['policy']['max_angular_speed'] or w[2] != 0):
            raise ValueError('RPZ_VELOCITY_LIMIT')
        q = array([positions[n] for n in self.names], 15, 'feedback')
        hold = array([held[n] for n in self.names], 15, 'hold')
        if np.any(abs(q[self.hold]-hold[self.hold]) > self.hold_tol[self.hold]):
            raise ValueError('SERVO_HELD_AXIS_DRIFT')
        if np.any(abs(q[self.index]-array(anchor, 7, 'anchor')) > self.anchor_tol):
            raise ValueError('SERVO_ANCHOR_MISMATCH')
        config = model.configuration(positions)
        model.collision.check_configuration(config)
        body = config.data.body(self.right.base)
        world = body.xmat.reshape(3,3).copy()
        frame = config.get_transform_frame_to_world(self.right.tip, 'body')
        rotate = frame.rotation().as_matrix()
        tcp_r = world.T @ rotate
        offset = tcp_r @ self.tcp_cup[:3,3]
        angular = tcp_r @ self.tcp_cup[:3,:3] @ w
        tcp = np.r_[linear*self.axis - np.cross(angular,offset), angular]
        if np.any(abs(tcp) > self.caps):
            raise ValueError('SERVO_TCP_REQUEST_LIMIT')
        local_jac = config.get_frame_jacobian(self.right.tip, 'body')[:, self.dofs]
        jac = np.vstack((tcp_r @ local_jac[:3], tcp_r @ local_jac[3:]))
        if np.linalg.svd(jac, compute_uv=False)[-1] < self.minimum_sigma:
            raise ValueError('SERVO_SINGULARITY')
        target_r = Rotation.from_rotvec(world @ angular * dt).as_matrix() @ rotate
        target_p = frame.translation() + world @ tcp[:3]*dt
        self.task.set_target(mink.SE3.from_rotation_and_translation(mink.SO3.from_matrix(target_r),target_p))
        start = time.perf_counter_ns()
        velocity = mink.solve_ik(config, [self.task], dt, solver='daqp', damping=self.damping,
                                 safety_break=True, limits=self.limits, constraints=[self.freeze],
                                 primal_tol=1e-10, dual_tol=1e-10)
        solved = time.perf_counter_ns()
        if not np.isfinite(velocity).all() or np.max(abs(velocity[self.frozen])) > 1e-9:
            raise ValueError('SERVO_FREEZE_VIOLATION')
        rates = velocity[self.dofs]
        if np.any(abs(rates) > self.speed+1.e-9):
            raise ValueError('SERVO_SPEED_LIMIT')
        q1 = q.copy()
        q1[self.index] += rates * dt
        if np.any(q1 < model.bounds[0]) or np.any(q1 > model.bounds[1]):
            raise ValueError('SERVO_POSITION_LIMIT')
        achieved = jac @ rates
        cup = np.r_[achieved[:3]+np.cross(achieved[3:],offset), achieved[3:]]
        if (np.any(abs(achieved) > self.caps + 1e-9)
                or np.linalg.norm(cup[:3]) > self.params['forward']['max_speed_mps'] + 1e-9
                or np.linalg.norm(cup[3:]) > self.params['policy']['max_angular_speed'] + 1e-9):
            raise ValueError('SERVO_ACHIEVED_TWIST_LIMIT')
        # A one-step predictor only. This is not a certified Servo braking envelope.
        slope = (q1-q)/dt
        curve = CubicHermiteSpline([0.,dt], [q,q1], [slope,slope])
        model.collision.check_curve(curve, config)
        end = time.perf_counter_ns()
        return Candidate(tuple(self.right.names),tuple(rates),tuple(q[self.index]),tuple(q1[self.index]),
                         tuple(tcp),tuple(achieved),tuple(cup),(solved-start)/1e3,(end-solved)/1e3)
