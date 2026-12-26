"""Keyboard input and Mink planning; publication belongs to the primary console."""
import asyncio
import json
import logging
import math
import secrets
import time
import threading

import numpy as np

from .cartesian_input import velocity_command, ANGULAR_SPEED_OPTIONS_DEG_S
from .completed_hold import CompletedHold
from .current_stream import CurrentStream
from .errors import JogError
from .exit_monitor import ExitMonitor, stop_code
from .pose_input import pose_command
from .real_distance import RealDistanceSource, distance_command, MAX_DISTANCE_MM
from .failure import describe, matching_detail
from .latency import Latency, PROFILES
from .real_source import RealRollingSource


class RealKeyboard:
    def __init__(self, model, jog, *, timing_profile="baseline", exit_log=None):
        if timing_profile not in PROFILES:
            raise ValueError("Unknown Rolling timing profile")
        self.timing_profile = timing_profile
        self.latency = Latency()
        self.ack_started = None
        self.press_started = None
        self.first_ack = False
        self.model, self.jog = model, jog
        self.entry, self.epoch = None, ''
        self.seq = self.heartbeat_seq = -1
        self.input_at = -math.inf
        self.task = None
        self.starting = False
        self.finishing = False
        self.velocity = np.zeros(6)
        self.stream = None
        self.result = '等待节点控制权和 Rolling 就绪'
        self.fault = ''
        self.failure_latched = False
        self.monitor = ExitMonitor(exit_log)
        self.cancel_plan = threading.Event()
        self.distance = None
        self.last_exit = None
        self.last_input = None
        self.timings = {}
        self.stage = 'idle'
        self.completed_hold = CompletedHold(model.names)
        self.anchor_source = 'measured_feedback'

    def status(self, entry):
        # Diagnostics and public ACKs use independent ROS subscriptions. A late
        # diagnostic may enrich a stopped run, but only with that exact epoch/seq.
        if (self.entry is entry and not self.epoch and self.task is None and not self.starting
                and self.last_exit and self.last_exit.get('source') == 'planner'
                and not self.last_exit.get('details')):
            snapshot = entry.status.get('rolling') or {}
            detail = matching_detail(snapshot)
            previous = self.last_exit.get('rolling', {}).get('controller') or {}
            if detail and (detail['epoch'], detail['sequence']) == (previous.get('epoch'), previous.get('last_sequence')):
                self.last_exit['details'] = detail
                self.last_exit['message'] += '；' + describe(detail) if describe(detail) else ''
                self.fault = self.result = self.last_exit['message']
                self.monitor.enrich(self.last_exit)
        state = self.jog.state('', '')
        fresh = entry.compatible and time.monotonic() - entry.received_at <= .75
        mine = fresh and entry.status.get('lease') == 'you'
        owned = self.entry is entry and bool(self.epoch)
        authority = entry.status.get('control_authority', {})
        busy = self.starting or self.task is not None or authority.get('phase') in ('moving', 'stopping')
        state.update(mode='real-rolling', readonly=False, input_mode='continuous',
            rolling_joint_names=list(self.model.names),
            held_joint_names=list(dict.fromkeys((*self.model.held_joint_names, *self.model.layout.auxiliary_names))),
            distance_supported=True, pose_supported=True, pose_frame=self.jog.planner.chain.base,
            max_distance_mm=MAX_DISTANCE_MM,
            distance_move=self.distance, rotation_supported=True, angular_speed_options_deg_s=list(ANGULAR_SPEED_OPTIONS_DEG_S),
            armed=owned, epoch=self.epoch if owned else '', busy=busy, stopping=self.finishing,
            result=self.result, fault=self.fault,
            diagnostics={'last_exit': self.last_exit, 'last_input': self.last_input,
                         'monitor': self.monitor.snapshot(limit=20, compact=True),
                         'stage': self.stage, 'timings_ms': dict(self.timings),
                         'anchor_source': self.anchor_source,
                         'latency_ms': self.latency.snapshot(),
                         'timing': self.latency.assessment(self.model.parameters, self.timing_profile)},
            blockers=['碰撞余量为候选配置；躯干、头部及环境障碍物未纳入约束',
                      'TCP 和现场方向尚需实机低速核验'],
            publication={'mode': 'rolling', 'backend': 'real_mink_rolling', 'continuous': True,
                         'feedback_source': 'hardware_joint_states',
                         'sequence': self.stream.sequence if self.stream else 0,
                         'replacements': self.stream.replacements if self.stream else 0,
                         'motion_enabled': bool(entry.status.get('motion_enabled'))})
        missing = [n for n in self.model.required_feedback_names if n not in self.jog.positions]
        arming = []
        if not fresh:
            arming.append('运动节点身份或连接状态未确认')
        elif not mine:
            arming.append('请先获取节点控制权')
        if busy:
            arming.append('运动或停车处理中')
        if not state['feedback_fresh']:
            arming.append('机械臂反馈未就绪或已超时')
        if not entry.status.get('motion_enabled'):
            arming.append('运动节点未开放末端运动接口')
        if not entry.status.get('motion_ready'):
            arming.append('运动节点未就绪，请检查使能、控制器和故障状态')
        if missing:
            reason = '求解与碰撞检查缺少实测反馈：' + ', '.join(missing)
            arming.insert(0, reason)
            state['blockers'].insert(0, reason)
        state['arming_blockers'] = arming
        state['can_arm'] = not arming
        return state

    def require(self, entry, body):
        if time.monotonic() - self.input_at > .4:
            self.epoch = ''
        if self.entry is not entry or not self.epoch or body.get('epoch') != self.epoch:
            raise JogError('epoch_expired', '键盘接管已失效')
        if not entry.compatible or time.monotonic() - entry.received_at > .75 or entry.status.get('lease') != 'you':
            raise JogError('authority_lost', '运动节点未确认本页持有机械臂控制权')
        key = 'heartbeat_seq' if body.get('_action') == 'heartbeat' else 'seq'
        seq = body.get('seq')
        if type(seq) is not int or seq <= getattr(self, key):
            raise JogError('stale_command', '输入序号已过期')
        setattr(self, key, seq)

    async def command(self, action, entry, body, rpc):
        owned = self.entry is entry and bool(self.epoch)
        try:
            return await self._command(action, entry, body, rpc)
        except Exception as exc:
            if self.entry is entry and (action in ('velocity', 'move', 'move_rpy', 'move_pose') or action == 'heartbeat' and owned):
                self.failure_latched = True
                self.record_exit({'source': 'request', 'stage': self.stage,
                    'code': getattr(exc, 'code', type(exc).__name__), 'message': str(exc),
                    'details': getattr(exc, 'details', None), 'input': self.last_input})
                if not self.task:
                    self.epoch = ''
                    self.fault = self.result = str(exc)
            raise

    async def _command(self, action, entry, body, rpc):
        if action == 'select_arm':
            if self.epoch or self.task is not None:
                raise JogError('busy', '切换机械臂前请停止并退出键盘接管')
            return self.jog.dispatch(action, '', body)
        if action == 'stop':
            if self.entry is entry:
                self.record_input(action, body)
                reason = body.get('reason')
                await self.stop(rpc, reason[:200] if isinstance(reason, str) and reason
                                else '已退出键盘接管；等待控制器停车确认')
            return {'stopping': self.task is not None}
        if action == 'arm':
            readiness = self.status(entry)
            if not readiness['can_arm'] or self.task is not None:
                raise JogError('not_ready', '；'.join(readiness['arming_blockers']) or '等待运动任务结束')
            self.record_input(action, body)
            self.failure_latched = False
            self.entry, self.epoch = entry, secrets.token_urlsafe(24)
            self.seq = self.heartbeat_seq = -1
            self.input_at, self.fault = time.monotonic(), ''
            return {'epoch': self.epoch}
        self.require(entry, {**body, '_action': action})
        if action in ('velocity', 'move', 'move_rpy', 'move_pose', 'halt'):
            self.record_input(action, body)
        self.input_at = time.monotonic()
        if action == 'heartbeat':
            return {}
        if action == 'halt':
            if self.distance:
                self.cancel_plan.set()
            self.finishing = self.task is not None
            self.epoch = secrets.token_urlsafe(24)
            self.seq = self.heartbeat_seq = -1
            return {'epoch': self.epoch, 'stopping': self.finishing}
        if action not in ('velocity', 'move', 'move_rpy', 'move_pose'):
            raise JogError('bad_request', '支持连续点动、相对 RPY 和绝对 TCP 位姿移动')
        finite = None
        if action in ('move_rpy', 'move_pose'):
            command = pose_command(action, body, self.jog.planner.chain.base)
            finite = command.copy()
            velocity = np.zeros(6)
        else:
            velocity, command = velocity_command(body, self.model.direction_maps[self.jog.selected_arm])
            if action == 'move':
                distance = distance_command(body, self.model.direction_maps[self.jog.selected_arm])
                command.update(continuous=False, distance_mm=distance)
                finite = {'kind': 'move', 'robot_direction': body['robot_direction'],
                          'distance_mm': distance, 'speed_mm_s': command['speed_mm_s']}
        if self.task is not None and (finite is not None or self.distance is not None):
            raise JogError('busy', '单次移动执行期间不能插入其他运动；请先停止')
        if self.finishing:
            raise JogError('stopping', '请等待当前减速尾段完成')
        if self.starting:
            raise JogError('busy', '上一条连续移动启动尚未确认')
        if self.task is not None and not np.allclose(
                velocity / np.linalg.norm(velocity), self.velocity / np.linalg.norm(self.velocity),
                atol=1e-12, rtol=0):
            raise JogError('busy', '切换平移或旋转方向前，请先松键并等待减速停止')
        self.velocity = velocity
        if self.task is None:
            # Reserve the primary resource before planning; all windows use this
            # same WebSocket. No client-side lease grants command admission.
            generation = self.epoch
            self.distance = None
            self.failure_latched = False
            self.starting = True
            requested_at = self.press_started = time.monotonic()
            self.first_ack = False
            try:
                begin = await rpc('begin_motion', {'model_sha256': self.jog.planner.chain.model_hash,
                                                 'joint_names': entry.status['runtime_identity']['joint_names']})
                begin_at = time.monotonic()
            finally:
                self.starting = False
                self.latency.add('begin_rpc', (time.monotonic() - requested_at) * 1000)
            if self.epoch != generation:
                await rpc('stop', {})
                raise JogError('input_cancelled', '松键或退出接管已取消这次移动')
            for name, value in self.model.parameters.items():
                if name in begin['parameters'] and value != begin['parameters'][name]:
                    await rpc('stop', {})
                    raise JogError('runtime_limits_changed', '运行 Rolling 参数与采集的 artifact 不一致')
            self.cancel_plan.clear()
            self.distance = {**finite, 'phase': 'planning'} if finite else None
            self.task = asyncio.create_task(self.run(entry, begin, rpc, begin_at))
        if finite:
            self.result = '单次移动路径预检中；完成预检后执行'
        else:
            self.result = (f"Mink → Rolling 连续旋转 · {command['speed_deg_s']:g} °/s"
                           if 'speed_deg_s' in command else
                           f"Mink → Rolling 连续移动 · {command['speed_mm_s']:g} mm/s")
        return command

    def record_exit(self, event):
        self.last_exit = self.monitor.record({'ts': time.time(), **event})
        logging.getLogger(__name__).warning('jog_exit %s', json.dumps(self.last_exit, ensure_ascii=False))

    async def run(self, entry, begin, rpc, begin_at):
        snapshot = begin['rolling']
        try:
            self.timings = {}
            self.stream = None
            self.ack_started = None
            self.stage = 'source'
            source_at = time.monotonic()
            cached = self.completed_hold.take(entry, snapshot)
            reference = begin.get('hold_reference')
            held = reference['positions'] if reference is not None else cached
            self.anchor_source = ('controller_hold' if reference is not None else
                                  'completed_final' if held is not None else 'measured_feedback')
            source = await self.plan(RealDistanceSource if self.distance else RealRollingSource, self.model, begin['positions'],
                                     self.jog.selected_arm, held_positions=held)
            self.latency.add('source', (time.monotonic() - source_at) * 1000)
            if self.distance:
                self.stage = 'distance_planning'
                if self.distance['kind'] == 'move':
                    await self.plan(source.prepare, self.distance['robot_direction'], self.distance['distance_mm'],
                                    self.distance['speed_mm_s'], self.cancel_plan)
                else:
                    await self.plan(source.prepare_pose, self.distance, self.cancel_plan)
                if self.cancel_plan.is_set() or self.finishing:
                    raise JogError('input_cancelled', '单次移动规划已取消，未发布运动')
                self.distance.update(source.info, phase='moving')
                self.result = f"单次移动中 · {source.info['distance_mm']:.3f} mm / {source.info['angle_deg']:.3f}° · {source.info['duration_s']:.2f} s"
            clock_at = time.monotonic()
            initial_ms, lead_ms = PROFILES[self.timing_profile]
            # Finite preflight runs before any window is published. Its origin
            # starts after planning, using the same ROS clock extrapolation.
            delay = round((clock_at - begin_at)*1e9) if self.distance else 0
            self.stream = CurrentStream(source, begin['parameters'],
                begin['rolling']['ros_time_ns'] + delay + initial_ms * 1_000_000, lead_ns=lead_ms * 1_000_000)
            snapshot, snapshot_at = begin['rolling'], begin_at
            while True:
                self.stage = 'feedback'
                if not self.epoch or time.monotonic() - self.input_at > .4:
                    raise JogError('input_timeout', '键盘输入保活超时')
                if not entry.compatible or time.monotonic() - max(entry.received_at, begin_at) > .2:
                    raise JogError('authority_stale', '节点控制权状态已过期')
                if entry.status.get('lease') != 'you':
                    raise JogError('authority_lost', '节点控制权已丢失')
                # begin_motion resets the sender and can switch the controller epoch.
                # A status cached before its reply still describes the previous run.
                if entry.received_at > snapshot_at and entry.status.get('rolling'):
                    snapshot, snapshot_at = entry.status['rolling'], entry.received_at
                pending = self.stream.pending
                self.stream.acknowledge(snapshot)
                if pending is not None and self.stream.pending is None and self.ack_started is not None:
                    self.latency.add('ack', (time.monotonic() - self.ack_started) * 1000)
                    if not self.first_ack and self.press_started is not None:
                        self.latency.add('key_to_ack', (time.monotonic() - self.press_started) * 1000)
                        self.first_ack = True
                    self.ack_started = None
                if self.stream.finished:
                    self.completed_hold.capture(entry, self.stream, snapshot)
                    self.result = '单次移动完成；等待停稳确认' if self.distance and not self.finishing else '减速尾段执行完成；等待停稳确认'
                    self.record_exit({'source': 'planner', 'stage': 'completed',
                        'code': 'completed', 'message': self.result, 'motion': self.distance,
                        'sequence': self.stream.sequence, 'replacements': self.stream.replacements})
                    break
                now_ros = snapshot['ros_time_ns'] + round((time.monotonic() - snapshot_at) * 1e9)
                self.stage = 'planning'
                planned_at = time.monotonic()
                window = await self.plan(self.stream.propose, now_ros, self.velocity.copy(), finishing=self.finishing)
                if window is not None:
                    self.latency.add('window_plan', (time.monotonic() - planned_at) * 1000)
                    start = window['replace_from']['sec'] * 10**9 + window['replace_from']['nanosec']
                    remaining = (start - now_ros) / 1e6 - (time.monotonic() - planned_at) * 1000
                    self.latency.add('replacement_lead' if self.stream.committed else 'initial_lead', remaining)
                    if remaining <= begin['parameters']['replace_lead_ms']:
                        raise JogError('rolling_late', f'规划完成后接缝仅余 {remaining:.3f} ms，未发布',
                                       details={'source': 'client_timing', 'remaining_ms': round(remaining, 3),
                                                'required_ms': begin['parameters']['replace_lead_ms']})
                    self.stage = 'window_rpc'
                    sent_at = time.monotonic()
                    try:
                        reply = await rpc('window', {'window': window})
                    finally:
                        self.timings['window_rpc'] = round((time.monotonic() - sent_at) * 1000, 3)
                        self.latency.add('window_rpc', self.timings['window_rpc'])
                    if not self.stream.committed and self.press_started is not None:
                        self.latency.add('key_to_publish', (sent_at - self.press_started) * 1000)
                    self.stream.sent(reply)
                    self.ack_started = sent_at
                    snapshot, snapshot_at = reply['rolling'], time.monotonic()
                self.stage = 'waiting'
                next_at = clock_at + 1 / 30
                await asyncio.sleep(max(0., next_at - time.monotonic()))
                self.latency.add('loop_interval', (time.monotonic() - clock_at) * 1000)
                clock_at = time.monotonic()
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self.failure_latched = True
            self.fault = self.result = str(exc) or f'{self.stage}: {type(exc).__name__}'
            self.record_exit({'ts': time.time(), 'source': 'planner', 'stage': self.stage,
                'code': getattr(exc, 'code', type(exc).__name__), 'message': self.fault,
                'details': getattr(exc, 'details', None), 'latency_ms': self.latency.snapshot(),
                'input_age_ms': round((time.monotonic() - self.input_at) * 1000, 3),
                'primary_age_ms': round((time.monotonic() - entry.received_at) * 1000, 3),
                'timings_ms': dict(self.timings), 'rolling': snapshot,
                'sequence': self.stream.sequence if self.stream else 0,
                'replacements': self.stream.replacements if self.stream else 0,
                'motion': self.distance, 'input': self.last_input})
            self.epoch = ''
            try:
                await rpc('stop', {})
            except Exception:
                pass  # Primary disconnect fencing and RT timeout retain responsibility.
        finally:
            self.task = None
            self.finishing = False
            self.stage = 'idle'
            self.distance = None

    async def plan(self, function, *args, **kwargs):
        started = time.monotonic()
        task = asyncio.create_task(asyncio.to_thread(function, *args, **kwargs))
        try:
            return await asyncio.shield(task)
        except asyncio.CancelledError:
            # A running QP cannot be cancelled. Drain it before another command
            # can reuse the model, and never publish its abandoned result.
            try:
                await task
            except Exception:
                pass
            raise
        finally:
            elapsed = round((time.monotonic() - started) * 1000, 3)
            self.timings['planning'] = elapsed
            self.timings['max_planning'] = max(elapsed, self.timings.get('max_planning', 0))

    def record_input(self, action, body):
        events = body.get('input_events', [])
        if not isinstance(events, list):
            events = []
        clean = []
        for event in events[-24:]:
            if not isinstance(event, dict):
                continue
            values = {k: v for k, v in event.items() if k in
                      ('type', 'code', 'repeat', 'trusted', 'at_ms', 'focused', 'hidden')
                      and (type(v) is bool or type(v) in (int, float) and math.isfinite(v)
                           or isinstance(v, str) and len(v) <= 32)}
            clean.append(values)
        reason = body.get('reason')
        self.last_input = {'ts': time.time(), 'action': action,
                           'reason': reason[:200] if isinstance(reason, str) else '', 'events': clean}
        logging.getLogger(__name__).warning('jog_input %s', json.dumps(self.last_input, ensure_ascii=False))

    async def stop(self, rpc, reason, *, code=None):
        self.cancel_plan.set()
        if not self.failure_latched and (self.epoch or self.task is not None or self.starting):
            self.record_exit({'ts': time.time(), 'source': 'browser_or_disconnect',
                              'code': code or stop_code(reason),
                              'message': reason, 'stage': self.stage,
                              'timings_ms': dict(self.timings), 'input': self.last_input})
        self.epoch, self.result = '', reason
        task = self.task
        if task is not None:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
        self.finishing = False
        await rpc('stop', {})
