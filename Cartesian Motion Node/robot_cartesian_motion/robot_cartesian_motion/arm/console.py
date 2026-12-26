"""One resource shared between Action and local operator sessions."""
from contextlib import contextmanager
import math
import threading
import time
from types import SimpleNamespace

from .authority import ArmAuthority
from .console_types import ConsoleError, STATE_STALE_S


class ArmConsole:
    def __init__(self, publisher_count=lambda: 1):
        self.publisher_count = publisher_count
        self._clock = time.monotonic
        self.authority = ArmAuthority(3.)
        self._lock = self.authority.lock
        self._last_stamp_ns = 0
        self.robot = SimpleNamespace(positions={}, velocities={}, feedback_stamp_ns=0,
                                     velocity_error='等待关节反馈', feedback_at=-math.inf, enable_at=-math.inf,
                                     enable_state='UNKNOWN')
        self.model = self.jog_output = None
        self.config = SimpleNamespace(max_feedback_age=.2)
        self.idle_probe = lambda since: False
        self._mode_busy = self._jog_busy = self._authority_unknown = False
        self._authority_outcome_at = -math.inf
        self.controller = ''
        self.error = '等待 Rolling 参数和机器人模型'
        self.bound_parameters = None

    @property
    def joint_names(self):
        return tuple(j.name for j in self.model.joints) if self.model else ()

    def set_model(self, model):
        with self._lock:
            self.model = model
            self.error = ''

    def update(self, **values):
        with self._lock:
            vars(self.robot).update(values)

    def receive_joints(self, names, positions, velocities, stamp_ns):
        """Keep q and dq from exactly one message. Never reuse old dq for diagnostics."""
        with self._lock:
            state = self.robot
            state.velocities = {}
            state.feedback_stamp_ns = 0
            if not names or len(names) != len(positions) or len(set(names)) != len(names):
                state.velocity_error = '关节名称重复或位置反馈不完整'
                return
            now = self._clock()
            if now - state.feedback_at > self.config.max_feedback_age:
                self._last_stamp_ns = 0
            # Preserve the existing position channel's receipt clock. Timestamp
            # and velocity quality below gate only the read-only observer.
            state.positions = dict(zip(names, positions))
            state.feedback_at = now
            if 0 < stamp_ns <= self._last_stamp_ns:
                state.velocity_error = '关节时间戳重复或倒退'
                return
            if stamp_ns <= 0:
                state.velocity_error = '关节反馈缺少时间戳'
                return
            self._last_stamp_ns = state.feedback_stamp_ns = stamp_ns
            if len(velocities) != len(names):
                state.velocity_error = '关节速度反馈缺失或不完整'
                return
            state.velocities = dict(zip(names, velocities))
            state.velocity_error = ''

    def _permit_for(self, connection):
        owner = self.authority.owner()
        return owner if owner and owner.client == connection else None

    def _sync_authority(self):
        if self.jog_output:
            self.jog_output.poll()
        owner = self.authority.owner()
        if self._jog_busy or self._mode_busy:
            return
        since = max(self.authority.changed_at, self._authority_outcome_at)
        if self._authority_unknown or not self.idle_probe(since):
            if owner is None:
                self.authority.invalidate_runtime()
            return
        if owner is None:
            self.authority.confirm_runtime_idle()
        elif self.authority.phase in ('moving', 'stopping'):
            self.authority.finish_motion(owner)

    def poll_authority(self):
        with self._lock:
            self._sync_authority()

    def can_stream(self):
        b = self.jog_output.bridge
        e = b._readback.evidence
        return (self.publisher_count() == 1 and e.rolling_active and not e.jtc_active
                and self._clock() - e.controllers_at <= STATE_STALE_S
                and self._clock() - e.rolling_at <= .2
                and self._clock() - b.model_at <= STATE_STALE_S
                and not self.error and b.rolling_parameters == self.bound_parameters
                and all(math.isfinite(self.robot.positions.get(j, math.nan))
                        for j in self.joint_names))

    @contextmanager
    def reserve_begin(self):
        with self._lock:
            if self._mode_busy or self._jog_busy or not self.can_stream():
                raise ConsoleError('rolling_busy', 'Rolling 尚未就绪或存在其他发布者')
            self._mode_busy = True
        try:
            yield
        finally:
            with self._lock:
                self._mode_busy = False

    def _reserve_motion(self, connection):
        if not self.can_stream() or not self.idle_probe(-math.inf):
            raise ConsoleError('authority_unverified', '未确认 Rolling 空闲')
        self.authority.begin_motion(self._permit_for(connection))
