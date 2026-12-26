"""Preflight a finite Mink path and stream its C2 cubics through CurrentStream."""
import math

import mink
import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.spatial.transform import Rotation

from .errors import JogError
from .commands import DIRECTIONS
from .real_source import RealRollingSource
from .rolling_stream import Knot

MAX_DISTANCE_MM = 100.


def distance_command(body, mapping):
    distance = body.get('distance_mm')
    if type(distance) not in (int, float) or not math.isfinite(distance) or not 0 < distance <= MAX_DISTANCE_MM:
        raise JogError('bad_distance', f'单次距离必须大于 0 且不超过 {MAX_DISTANCE_MM:g} mm')
    if body.get('robot_direction') not in mapping or any(k in body for k in ('robot_rotation', 'speed_deg_s')):
        raise JogError('bad_direction', '定距移动只接受机器人本体前后左右上下方向')
    return float(distance)


class RealDistanceSource(RealRollingSource):
    def prepare(self, direction, distance_mm, speed_mm_s, cancelled):
        direction_local = np.asarray(DIRECTIONS[self.model.direction_maps[self.side][direction]])
        target_position = self.position + self.world_rotation @ direction_local * distance_mm / 1000
        self._prepare_target(target_position, self.rotation, speed_mm_s, .5, cancelled)

    def prepare_pose(self, command, cancelled):
        target_position, target_rotation = self.position.copy(), self.rotation
        if command['kind'] == 'move_rpy':
            # Extrinsic xyz increment composed in the initial J7 local frame.
            delta = Rotation.from_euler('xyz', command['relative_rpy_deg'], degrees=True).as_matrix()
            target_rotation = self.j7_rotation @ mink.SO3.from_matrix(delta) @ self.j7_to_tcp
        else:
            if 'target_xyz_mm' in command:
                origin = self.config.data.body(self.model.chains[self.side].base).xpos.copy()
                target_position = origin + self.world_rotation @ (np.array(command['target_xyz_mm']) / 1000)
            if 'target_rpy_deg' in command:
                local = Rotation.from_euler('xyz', command['target_rpy_deg'], degrees=True).as_matrix()
                target_rotation = mink.SO3.from_matrix(self.world_rotation @ local)
        distance_mm = float(np.linalg.norm(target_position-self.position)*1000)
        angle_deg = float(np.rad2deg(np.linalg.norm((self.rotation.inverse() @ target_rotation).log())))
        if distance_mm > MAX_DISTANCE_MM + 1e-8:
            raise JogError('bad_distance', f'绝对目标距起点 {distance_mm:.3f} mm，单次路径最多 {MAX_DISTANCE_MM:g} mm')
        if distance_mm < 1e-6 and angle_deg < 1e-6:
            raise JogError('pose_unchanged', '目标与当前 TCP 位姿相同，无需移动')
        self._prepare_target(target_position, target_rotation, command['speed_mm_s'], command['speed_deg_s'], cancelled)

    def _prepare_target(self, target_position, target_rotation, speed_mm_s, speed_deg_s, cancelled):
        distance_mm = float(np.linalg.norm(target_position-self.position)*1000)
        rotation_vector = (self.rotation.inverse() @ target_rotation).log()
        angle_deg = float(np.rad2deg(np.linalg.norm(rotation_vector)))
        # Shortest SO(3) path avoids Euler wrap jumps. Both components share a
        # quintic progress law with zero endpoint velocity and acceleration.
        duration = max(1.875 * distance_mm / speed_mm_s, 1.875 * angle_deg / speed_deg_s)
        count = max(10, math.ceil(duration / .02))
        if count > 30000:
            raise JogError('bad_distance', '目标路径超过 600 秒预算，请减小移动量或提高速度档位')
        times = np.arange(count + 1) * .02

        def desired_pose(now):
            s = now / times[-1]
            progress = 10*s**3 - 15*s**4 + 6*s**5
            return (self.position + (target_position-self.position) * progress,
                    self.rotation @ mink.SO3.exp(rotation_vector * progress))

        rows = [self.initial.copy()]
        for now in times[1:]:
            if cancelled.is_set():
                raise JogError('input_cancelled', '定距规划已取消，未发布运动')
            desired, rotation = desired_pose(now)
            self.task.set_target(mink.SE3.from_rotation_and_translation(rotation, desired))
            # A single differential IK step leaves curvature error on revolute
            # arms at higher speeds. Refine the waypoint on the same 20 ms
            # publication grid; validate/retime the complete fitted curve below.
            for _ in range(3):
                if cancelled.is_set():
                    raise JogError('input_cancelled', '定距规划已取消，未发布运动')
                try:
                    velocity = mink.solve_ik(self.config, [self.task, self.posture], .02, solver='daqp',
                                             limits=self.limits, constraints=[self.freeze])
                except mink.NoSolutionFound as exc:
                    raise JogError('mink_infeasible', '目标位姿 Mink 求解没有可行解') from exc
                self.config.integrate_inplace(velocity, .02)
                actual = self.config.get_transform_frame_to_world(self.model.chains[self.side].tip, 'body')
                if (np.linalg.norm(actual.translation() - desired) < 1e-7
                        and np.linalg.norm((rotation.inverse() @ actual.rotation()).log()) < 1e-6):
                    break
            rows.append(self.config.q[self.qadr].copy())
        rows = np.asarray(rows)
        other = [i for i in range(self.axis_count) if i not in self.indices]
        rows[:, other] = self.initial[other]
        zero = np.zeros(self.axis_count)
        # Two free interior interpolation sites allow v=a=0 at both endpoints.
        # Every polynomial break remains on the 20 ms publication grid.
        keep = np.ones(len(times), dtype=bool)
        keep[[1, -2]] = False
        knots = np.r_[[times[0]]*4, times[1:-1], [times[-1]]*4]
        self.curve = make_interp_spline(times[keep], rows[keep], k=3, t=knots,
                         bc_type=([(1, zero), (2, zero)], [(1, zero), (2, zero)]), axis=0)
        self.end_ns = round(times[-1] * 1e9)
        # Verify the actual fitted path, including the two free sites and midpoints.
        error = rotation_error = 0.
        for now in np.arange(2*count + 1) * .01:
            if cancelled.is_set():
                raise JogError('input_cancelled', '定距规划已取消，未发布运动')
            q = self.config.q.copy()
            q[self.qadr] = self.curve(now)
            self.config.update(q)
            actual = self.config.get_transform_frame_to_world(self.model.chains[self.side].tip, 'body')
            desired, rotation = desired_pose(now)
            error = max(error, float(np.linalg.norm(actual.translation() - desired)))
            rotation_error = max(rotation_error, float(np.linalg.norm((rotation.inverse() @ actual.rotation()).log())))
        if error > 1e-5 or rotation_error > 1e-4:
            raise JogError('distance_unreachable', '目标位姿或插值路径未收敛，未发布运动',
                           details={'path_error_mm': error*1000, 'rotation_error_rad': rotation_error})
        # Slow the entire geometric path when needed; never enlarge model limits.
        for attempt in range(6):
            path = [self.at(round(t*1e9)) for t in self.curve.t[3:-3]]
            try:
                for start in range(0, len(path)-1, 64):
                    if cancelled.is_set():
                        raise JogError('input_cancelled', '定距规划已取消，未发布运动')
                    self.validate(path[start:start+65])
                break
            except JogError as exc:
                if exc.code not in ('rolling_dynamics', 'rolling_stopping_envelope') or attempt == 5:
                    raise
                self.curve.t *= 2
                self.end_ns *= 2
                if self.end_ns > 600*10**9:
                    raise JogError('bad_distance', '满足动态限制所需时长超过 600 秒预算') from exc
        self.endpoint = self.at(self.end_ns).q.copy()
        self.info = {'distance_mm': distance_mm, 'angle_deg': angle_deg, 'speed_deg_s': speed_deg_s, 'duration_s': self.end_ns/1e9,
                     'speed_mm_s': speed_mm_s, 'max_path_error_mm': error*1000,
                     'max_orientation_error_deg': float(np.rad2deg(rotation_error))}

    def at(self, at):
        time_s = min(at, self.end_ns)/1e9
        if at >= self.end_ns:
            return Knot(at, np.asarray(self.curve(time_s)), np.zeros(self.axis_count), np.zeros(self.axis_count))
        if at == 0:
            return self.anchor
        return Knot(at, np.asarray(self.curve(time_s)), np.asarray(self.curve(time_s, 1)),
                    np.asarray(self.curve(time_s, 2)))

    def rollout(self, anchor, times, _velocity):
        return [self.at(t) for t in times]
