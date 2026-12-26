"""Finite motion lifecycle independent of ROS callbacks and keyboard watchdogs."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
import os
import time

import numpy as np
from scipy.spatial.transform import Rotation

from robot_cartesian_motion.cartesian.current_stream import CurrentStream
from robot_cartesian_motion.cartesian.errors import JogError
from robot_cartesian_motion.cartesian.real_distance import RealDistanceSource
from robot_cartesian_motion.cartesian.dual_source import SynchronizedDualSource


@dataclass(frozen=True)
class Limits:
    default_v: float = .01
    default_angular_velocity: float = 3.
    max_v: float = .05
    max_angular_velocity: float = 5.
    position_tolerance_m: float = .001
    orientation_tolerance_deg: float = .5
    stop_timeout_s: float = 5.
    planning_cpu: int = 0  # 0 means no affinity override in offline tests. The node defaults this to 27.

    def __post_init__(self):
        for name, value in vars(self).items():
            if name == 'planning_cpu':
                if type(value) is not int or value < 0:
                    raise ValueError('planning_cpu must be a non-negative CPU index')
                continue
            if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
                raise ValueError('Motion limits must be finite and positive')
        if self.default_v > self.max_v or self.default_angular_velocity > self.max_angular_velocity:
            raise ValueError('Default speeds must not exceed the configured maxima')


@dataclass(frozen=True)
class Command:
    arm: str
    frame_id: str
    xyz: tuple
    rpy: tuple
    v: float
    angular_velocity: float

    @classmethod
    def parse(cls, request, limits):
        if request.arm not in ('left', 'right') or not request.frame_id.strip():
            raise JogError('bad_target', 'arm 必须为 left/right，并明确填写 frame_id')
        values = []
        for name in ('xyz', 'rpy'):
            vector = tuple(getattr(request, name))
            if len(vector) != 3 or any(isinstance(v, bool) or not math.isfinite(v) for v in vector):
                raise JogError('bad_target', f'{name} 必须为三个有限数值')
            values.append(vector)
        if any(abs(v) > 180 for v in values[1]):
            raise JogError('bad_target', 'RPY 使用度，各项必须在 [-180, 180] 内')
        speeds = []
        for key, default, maximum in (
            ('v', limits.default_v, limits.max_v),
            ('angular_velocity', limits.default_angular_velocity, limits.max_angular_velocity),
        ):
            value = getattr(request, key)
            if isinstance(value, bool) or not math.isfinite(value) or value < 0 or value > maximum:
                raise JogError('bad_speed', f'{key} 必须在 [0, {maximum:g}] 内；0 表示使用默认值')
            speeds.append(default if value == 0 else float(value))
        return cls(request.arm, request.frame_id, *values, *speeds)

    def pose(self):
        return {'kind': 'move_pose', 'frame': self.frame_id,
                'target_xyz_mm': [v * 1000 for v in self.xyz],
                'target_rpy_deg': list(self.rpy), 'speed_mm_s': self.v * 1000,
                'speed_deg_s': self.angular_velocity}


@dataclass
class Outcome:
    success: bool = False
    error_code: str = ''
    message: str = ''
    stopped: bool = False
    position_error_m: float = math.nan
    orientation_error_deg: float = math.nan


def validate_planning_cpu(cpu):
    if cpu <= 0:
        return
    try:
        available = os.sched_getaffinity(0)
    except AttributeError as exc:
        raise ValueError('当前系统不支持规划线程 CPU 绑定') from exc
    if cpu not in available:
        raise ValueError(f'规划 CPU {cpu} 不在当前进程可用集合 {sorted(available)} 中')


def bind_planning_thread(cpu):
    if cpu <= 0:
        return
    os.sched_setaffinity(0, {cpu})


class MotionRunner:
    def __init__(self, gateway, limits):
        self.gateway, self.limits = gateway, limits
        validate_planning_cpu(limits.planning_cpu)
        self.blocked = False

    def execute(self, command, cancelled, feedback=lambda _: None):
        if self.blocked:
            return Outcome(error_code='stop_unconfirmed', message='上次运动未确认停车，拒绝新目标')
        outcome = Outcome()
        stream = None
        stage = 'preparing'
        started = time.monotonic()
        last = None

        def sample(check=True):
            nonlocal last
            last = self.gateway.sample(check=check)
            feedback({'stage': stage, 'message': stage,
                      'actual_xyz': last['actual_xyz'], 'actual_rpy': last['actual_rpy'],
                      'sequence': stream.sequence if stream else 0,
                      'progress': (min(1., max(0., (last['rolling']['ros_time_ns'] - stream.origin)
                                               / source.end_ns)) if stream else 0.)})
            return last

        def wait_plan(pool, function, *args, **kwargs):
            future = pool.submit(function, *args, **kwargs)
            try:
                while not future.done():
                    sample()
                    if time.monotonic() - started > 660:
                        cancelled.set()
                        raise JogError('planning_timeout', '规划和执行超过 660 秒预算')
                    time.sleep(.02)
                return future.result()
            except BaseException:
                cancelled.set()
                # Drain the running solver before the next goal may reuse its model.
                try:
                    future.result()
                except Exception:
                    pass
                raise

        try:
            if cancelled.is_set():
                raise JogError('cancelled', '目标在启动前已取消')
            model, begin = self.gateway.open(command, cancelled)
            with ThreadPoolExecutor(max_workers=1, thread_name_prefix='cartesian-plan',
                                    initializer=bind_planning_thread, initargs=(self.limits.planning_cpu,)) as pool:
                stage = 'planning'
                source = wait_plan(pool, RealDistanceSource, model, begin['positions'], command.arm,
                                   held_positions=begin['hold_reference']['positions'])
                wait_plan(pool, source.prepare_pose, command.pose(), cancelled)
                if cancelled.is_set():
                    raise JogError('cancelled', '规划已取消，未发布轨迹')
                current = sample()
                stream = CurrentStream(source, begin['parameters'], current['rolling']['ros_time_ns'] + 120_000_000)
                deadline = time.monotonic() + source.end_ns / 1e9 + 10
                while True:
                    stage = 'decelerating' if cancelled.is_set() else 'moving'
                    snapshot = sample()['rolling']
                    stream.acknowledge(snapshot)
                    if stream.finished:
                        break
                    if time.monotonic() > deadline:
                        raise JogError('motion_timeout', 'Rolling 未在目标时间内结束')
                    finishing = cancelled.is_set()
                    window = wait_plan(pool, stream.propose, snapshot['ros_time_ns'], np.zeros(6), finishing=finishing)
                    if window is not None:
                        if cancelled.is_set() and not finishing:
                            stream.proposed = None  # Publish a checked braking tail on the next iteration.
                            continue
                        now = sample()['rolling']['ros_time_ns']
                        start = window['replace_from']['sec'] * 10**9 + window['replace_from']['nanosec']
                        if start - now <= begin['parameters']['replace_lead_ms'] * 10**6:
                            raise JogError('rolling_late', '求解完成后未来接缝提前量不足，未发布')
                        stream.sent(self.gateway.publish(window))
                    time.sleep(1 / 30)
            stage = 'settling'
            outcome.error_code = 'cancelled' if cancelled.is_set() else ''
            outcome.message = '已取消，等待停车确认' if cancelled.is_set() else '轨迹结束，等待实测停稳'
        except Exception as exc:
            outcome.error_code = getattr(exc, 'code', type(exc).__name__)
            if cancelled.is_set() and outcome.error_code == 'input_cancelled':
                outcome.error_code = 'cancelled'
            outcome.message = str(exc)
        finally:
            # Stopping ceases future windows. RT-Control owns timeout braking;
            # only fresh terminal + standstill evidence permits another goal.
            try:
                self.gateway.stop()
                deadline = time.monotonic() + self.limits.stop_timeout_s
                while True:
                    if self.gateway.stopped():
                        outcome.stopped = True
                        break
                    if time.monotonic() >= deadline:
                        break
                    time.sleep(.02)
                if outcome.stopped:
                    if last is not None:
                        last = self.gateway.sample(check=False)
                        outcome.position_error_m = float(np.linalg.norm(np.array(last['actual_xyz']) - command.xyz))
                        actual = Rotation.from_euler('xyz', last['actual_rpy'], degrees=True)
                        target = Rotation.from_euler('xyz', command.rpy, degrees=True)
                        outcome.orientation_error_deg = math.degrees((actual.inv() * target).magnitude())
                    if not outcome.error_code:
                        if (outcome.position_error_m <= self.limits.position_tolerance_m
                                and outcome.orientation_error_deg <= self.limits.orientation_tolerance_deg):
                            outcome.success, outcome.message = True, '目标完成，实测位姿及停稳检查通过'
                        else:
                            outcome.error_code, outcome.message = 'target_not_reached', '轨迹已结束，实测 TCP 尚未达到配置容差'
                    self.gateway.release()
                else:
                    self.blocked = True
                    outcome.error_code, outcome.message = 'stop_unconfirmed', outcome.message + '；停车未确认，节点已禁止新目标'
            except Exception as exc:
                self.blocked = True
                outcome.error_code, outcome.message = 'stop_unconfirmed', f'{outcome.message}；停车检查失败：{exc}'
        return outcome

@dataclass(frozen=True)
class DualCommand:
    left: Command
    right: Command

    @classmethod
    def parse(cls, request, limits):
        from types import SimpleNamespace
        frame_id = request.frame_id
        return cls(
            Command.parse(SimpleNamespace(arm='left', frame_id=frame_id, xyz=request.left_xyz,
                rpy=request.left_rpy, v=request.left_v,
                angular_velocity=request.left_angular_velocity), limits),
            Command.parse(SimpleNamespace(arm='right', frame_id=frame_id, xyz=request.right_xyz,
                rpy=request.right_rpy, v=request.right_v,
                angular_velocity=request.right_angular_velocity), limits),
        )


@dataclass
class DualOutcome:
    success: bool = False
    error_code: str = ''
    message: str = ''
    stopped: bool = False
    left_actual_xyz: tuple = (0., 0., 0.)
    right_actual_xyz: tuple = (0., 0., 0.)
    left_position_error_m: float = math.nan
    right_position_error_m: float = math.nan
    left_orientation_error_deg: float = math.nan
    right_orientation_error_deg: float = math.nan


class DualMotionRunner:
    """Run two Mink planners in parallel, then stream one synchronized window."""

    def __init__(self, gateway, limits):
        self.gateway, self.limits = gateway, limits
        validate_planning_cpu(limits.planning_cpu)
        self.blocked = False

    def execute(self, command, cancelled, feedback=lambda _: None):
        if self.blocked:
            return DualOutcome(error_code='stop_unconfirmed', message='上次运动未确认停车，拒绝新目标')
        outcome = DualOutcome()
        stream = None
        source = None
        stage = 'preparing'
        started = time.monotonic()
        last = None

        def sample(check=True):
            nonlocal last
            last = self.gateway.sample(check=check)
            arms = last['actual_by_arm']
            feedback({'stage': stage, 'message': stage,
                      'left_actual_xyz': arms['left']['xyz'],
                      'right_actual_xyz': arms['right']['xyz'],
                      'progress': (min(1., max(0., (last['rolling']['ros_time_ns'] - stream.origin)
                                               / source.end_ns)) if stream else 0.),
                      'sequence': stream.sequence if stream else 0})
            return last

        def wait_plan(pool, function, *args, **kwargs):
            future = pool.submit(function, *args, **kwargs)
            try:
                while not future.done():
                    sample()
                    if time.monotonic() - started > 660:
                        cancelled.set()
                        raise JogError('planning_timeout', '双臂规划和执行超过 660 秒预算')
                    time.sleep(.02)
                return future.result()
            except BaseException:
                cancelled.set()
                try:
                    future.result()
                except Exception:
                    pass
                raise

        def wait_dual_plan(pool, model, begin):
            commands = {'left': command.left, 'right': command.right}
            futures = {
                side: pool.submit(self._plan_arm, model, begin, side, commands[side], cancelled)
                for side in ('left', 'right')
            }
            try:
                while not all(future.done() for future in futures.values()):
                    sample()
                    if time.monotonic() - started > 660:
                        cancelled.set()
                        raise JogError('planning_timeout', '双臂规划和执行超过 660 秒预算')
                    time.sleep(.02)
                return {side: future.result() for side, future in futures.items()}
            except BaseException:
                cancelled.set()
                for future in futures.values():
                    try:
                        future.result()
                    except Exception:
                        pass
                raise

        try:
            if cancelled.is_set():
                raise JogError('cancelled', '目标在启动前已取消')
            model, begin = self.gateway.open_dual({'left': command.left, 'right': command.right}, cancelled)
            with ThreadPoolExecutor(max_workers=2, thread_name_prefix='cartesian-plan',
                                    initializer=bind_planning_thread, initargs=(self.limits.planning_cpu,)) as pool:
                stage = 'planning_left_right'
                planned = wait_dual_plan(pool, model, begin)
                source = SynchronizedDualSource(planned['left'], planned['right'])
                if cancelled.is_set():
                    raise JogError('cancelled', '双臂规划已取消，未发布轨迹')
                current = sample()
                stream = CurrentStream(source, begin['parameters'], current['rolling']['ros_time_ns'] + 120_000_000)
                deadline = time.monotonic() + source.end_ns / 1e9 + 10
                while True:
                    stage = 'decelerating' if cancelled.is_set() else 'moving'
                    snapshot = sample()['rolling']
                    stream.acknowledge(snapshot)
                    if stream.finished:
                        break
                    if time.monotonic() > deadline:
                        raise JogError('motion_timeout', 'Rolling 未在双臂目标时间内结束')
                    finishing = cancelled.is_set()
                    window = wait_plan(pool, stream.propose, snapshot['ros_time_ns'], np.zeros(6), finishing=finishing)
                    if window is not None:
                        if cancelled.is_set() and not finishing:
                            stream.proposed = None
                            continue
                        now = sample()['rolling']['ros_time_ns']
                        start = window['replace_from']['sec'] * 10**9 + window['replace_from']['nanosec']
                        if start - now <= begin['parameters']['replace_lead_ms'] * 10**6:
                            raise JogError('rolling_late', '双臂求解完成后未来接缝提前量不足，未发布')
                        stream.sent(self.gateway.publish(window))
                    time.sleep(1 / 30)
            stage = 'settling'
            outcome.error_code = 'cancelled' if cancelled.is_set() else ''
            outcome.message = '已取消，等待双臂停车确认' if cancelled.is_set() else '双臂轨迹结束，等待实测停稳'
        except Exception as exc:
            outcome.error_code = getattr(exc, 'code', type(exc).__name__)
            outcome.message = str(exc)
        finally:
            try:
                self.gateway.stop()
                deadline = time.monotonic() + self.limits.stop_timeout_s
                while True:
                    if self.gateway.stopped():
                        outcome.stopped = True
                        break
                    if time.monotonic() >= deadline:
                        break
                    time.sleep(.02)
                if outcome.stopped:
                    if last is not None:
                        last = self.gateway.sample(check=False)
                        arms = last['actual_by_arm']
                        for side, target in (('left', command.left), ('right', command.right)):
                            actual = arms[side]
                            setattr(outcome, f'{side}_actual_xyz', tuple(actual['xyz']))
                            position_error = float(np.linalg.norm(np.array(actual['xyz']) - target.xyz))
                            rotation = Rotation.from_euler('xyz', actual['rpy'], degrees=True)
                            desired = Rotation.from_euler('xyz', target.rpy, degrees=True)
                            setattr(outcome, f'{side}_position_error_m', position_error)
                            setattr(outcome, f'{side}_orientation_error_deg',
                                    math.degrees((rotation.inv() * desired).magnitude()))
                    if not outcome.error_code:
                        errors = (outcome.left_position_error_m, outcome.right_position_error_m,
                                  outcome.left_orientation_error_deg, outcome.right_orientation_error_deg)
                        if (max(errors[0:2]) <= self.limits.position_tolerance_m
                                and max(errors[2:]) <= self.limits.orientation_tolerance_deg):
                            outcome.success, outcome.message = True, '双臂目标完成，实测位姿及停稳检查通过'
                        else:
                            outcome.error_code, outcome.message = 'target_not_reached', '双臂轨迹结束，实测 TCP 尚未达到配置容差'
                    self.gateway.release()
                else:
                    self.blocked = True
                    outcome.error_code, outcome.message = 'stop_unconfirmed', outcome.message + '；停车未确认，节点已禁止新目标'
            except Exception as exc:
                self.blocked = True
                outcome.error_code, outcome.message = 'stop_unconfirmed', f'{outcome.message}；停车检查失败：{exc}'
        return outcome

    @staticmethod
    def _plan_arm(model, begin, side, command, cancelled):
        source = RealDistanceSource(model, begin['positions'], side,
            held_positions=begin['hold_reference']['positions'])
        source.prepare_pose(command.pose(), cancelled)
        return source
