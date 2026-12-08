"""Joint Rolling targets for two Cartesian tasks in one constrained Mink solve."""
from copy import copy

import mink
import numpy as np
from qpsolvers import solve_qp
from scipy.spatial.transform import Rotation

from integ_operator_web.cartesian.errors import JogError
from integ_operator_web.cartesian.real_source import RealRollingSource, acceleration_bounds
from integ_operator_web.cartesian.rolling_stream import Knot
from .core import array, positive


class DualTrackingSource(RealRollingSource):
    sides = ("left", "right")

    def __init__(self, model, positions, settings, *, held_positions=None):
        super().__init__(model, positions, "left", response_s=positive(settings["response_s"], "response_s"),
                         held_positions=held_positions)
        self.gain = array(settings["pose_gain"], 6, "pose_gain")
        self.cap = array(settings["max_twist"], 6, "max_tracking_twist")
        if np.any(self.gain <= 0) or np.any(self.cap <= 0):
            raise ValueError("INVALID_TRACKING_PARAMETERS")
        self.arm_tasks = {
            side: mink.FrameTask(model.chains[side].tip, "body", position_cost=1., orientation_cost=1.)
            for side in self.sides
        }
        names = {name for side in self.sides for name in model.chains[side].names}
        self.indices = [i for i, name in enumerate(model.names) if name in names]
        frozen = [index for name, index in model.dofs.items() if name not in names]
        self.freeze = mink.DofFreezingTask(model.model, frozen) if frozen else None
        self.targets = None
        self.holding = set()
        self.brakes = {}
        self.axis_indices = {
            side: [model.names.index(name) for name in model.chains[side].names]
            for side in self.sides
        }
        self.frozen_dofs = frozen

    def set_targets(self, targets, holding=()):
        if set(targets) != set(self.sides):
            raise ValueError("BOTH_CARTESIAN_TARGETS_REQUIRED")
        for side, target in targets.items():
            chain = self.model.chains[side]
            if (target.arm, target.frame_id, target.tcp_frame) != (side, chain.base, chain.tip):
                raise ValueError("DUAL_TARGET_FRAME_MISMATCH")
        self.targets = dict(targets)
        requested = set(holding)
        if not self.holding <= requested <= set(self.sides):
            raise ValueError("INVALID_HOLD_TRANSITION")
        self.holding = requested

    def rollout(self, anchor, times, velocity):
        for side in self.holding - self.brakes.keys():
            indices = self.axis_indices[side]
            v, a = np.zeros(self.axis_count), np.zeros(self.axis_count)
            v[indices], a[indices] = anchor.v[indices], anchor.a[indices]
            brake = copy(self)
            brake.stop_knots = None
            brake.stop_rollout(Knot(anchor.time_ns, anchor.q.copy(), v, a), times)
            self.brakes[side] = brake
        # Use the installed Rolling source's C2 splice model with two frame tasks.
        # Its single-arm rollout has no overridable task hook on the IPC.
        config, knot, result = self.config, anchor, []
        projection = np.eye(self.model.model.nv)[self.vadr]
        for at in times:
            dt = (at - knot.time_ns) / 1e9
            q = config.q.copy()
            q[self.qadr] = knot.q
            config.update(q)
            tasks = self.ik_tasks(knot, at, dt)
            problem = mink.build_ik(config, tasks, dt, limits=self.limits,
                                    constraints=[self.freeze] if self.freeze is not None else [])
            base = np.zeros(self.model.model.nv)
            base[self.vadr] = knot.v * dt + knot.a * dt**2 / 3
            scale = dt**2 / 6
            lower, upper = acceleration_bounds(knot, dt, self.speed_limits, self.acceleration_limits)
            constraints = np.vstack((problem.G, projection, -projection))
            bounds = np.r_[(problem.h - problem.G @ base) / scale, upper, -lower]
            objective_base = np.zeros(self.model.model.nv)
            objective_base[self.vadr] = (knot.v + .5 * self.response * knot.a) * dt
            equality = None if problem.A is None else (problem.b - problem.A @ base) / scale
            solution = solve_qp(problem.P, (problem.P @ objective_base + problem.q) / (self.response * dt),
                                constraints, bounds, problem.A, equality, solver="daqp",
                                primal_tol=1e-10, dual_tol=1e-10)
            if solution is None or not np.isfinite(solution).all():
                raise JogError("mink_infeasible", "Dual-arm constrained solve failed")
            acceleration = solution[self.vadr]
            position = knot.q + knot.v * dt + (knot.a / 3 + acceleration / 6) * dt**2
            velocity = knot.v + .5 * (knot.a + acceleration) * dt
            knot = Knot(at, position, velocity, acceleration)
            result.append(knot)
        return result

    def ik_tasks(self, knot, at, dt):
        if self.targets is None:
            raise ValueError("BOTH_CARTESIAN_TARGETS_REQUIRED")
        displacements = dict.fromkeys(self.frozen_dofs, 0.0)
        tasks = [self.posture]
        for side in self.sides:
            if side in self.holding:
                brake = self.brakes[side]
                goal = brake.stop_knots[min(at, brake.stop_until_ns)]
                for i in self.axis_indices[side]:
                    displacements[self.vadr[i]] = goal.q[i] - knot.q[i]
                continue
            chain = self.model.chains[side]
            target = self.targets[side]
            current = self.config.get_transform_frame_to_world(chain.tip, "body")
            base = self.config.data.body(chain.base)
            world = base.xmat.reshape(3, 3)
            p = world.T @ (current.translation() - base.xpos)
            r = world.T @ current.rotation().as_matrix()
            desired_r = Rotation.from_quat(target.target_quaternion).as_matrix()
            error = np.r_[array(target.target_xyz, 3, "target_xyz") - p,
                          Rotation.from_matrix(desired_r @ r.T).as_rotvec()]
            feedforward = np.r_[array(target.linear_velocity, 3, "linear_velocity"),
                                array(target.angular_velocity, 3, "angular_velocity")]
            twist = np.clip(feedforward + self.gain * error, -self.cap, self.cap)
            next_p = base.xpos + world @ (p + twist[:3] * dt)
            next_r = world @ Rotation.from_rotvec(twist[3:] * dt).as_matrix() @ r
            self.arm_tasks[side].set_target(mink.SE3.from_rotation_and_translation(
                mink.SO3.from_matrix(next_r), next_p))
            tasks.append(self.arm_tasks[side])
        self.freeze = mink.DofFreezingTask(self.model.model, list(displacements)) if displacements else None
        if self.freeze is not None:
            # Mink uses J * delta_q = -error for equality constraints.
            self.freeze.compute_error = lambda _: -np.array(
                [displacements[i] for i in self.freeze.dof_indices])
        return tasks
