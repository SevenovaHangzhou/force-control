"""Single active arm stream, no action cancel/restart loop and no auto-enable."""
import time
import numpy as np

from integ_operator_web.cartesian.current_stream import CurrentStream
from robot_cartesian_motion.motion import Command, Outcome
from .contracts import validate
from .core import array, positive, model_digest
from .tracking import TrackingSource
from .timing import CycleClock


class StreamRunner:
    def __init__(self, gateway, settings):
        self.gateway, self.settings = gateway, settings
        self.blocked = False
        self.timing = {}
        for key in ('period_s', 'stop_timeout_s', 'initial_lead_s', 'spacing_s', 'replace_lead_s', 'horizon_s'):
            positive(settings[key], key)

    def timing_status(self):
        return {stage: clock.stats() for stage, clock in self.timing.copy().items()}

    def execute(self, core, get_target, cancel, report=lambda _: None, *, retained=False):
        self.timing = {}
        if self.blocked:
            return Outcome(error_code='stop_unconfirmed', message='Previous stop was not confirmed')
        outcome = Outcome()
        stream = None
        reason = ''
        try:
            first = get_target()
            if first is None or cancel.is_set():
                raise ValueError('CANCELLED_BEFORE_ACQUIRE')
            command = Command(first.arm, first.frame_id, tuple(first.target_xyz), (0., 0., 0.), 0., 0.)
            model, begin = self.gateway.resume() if retained else self.gateway.open(command, cancel)
            if core.model_id != model_digest(model.xml):
                raise ValueError('RUNTIME_MODEL_MISMATCH')
            if model.chains[first.arm].tip != first.tcp_frame:
                raise ValueError('RUNTIME_TCP_MISMATCH')
            source = TrackingSource(model, begin['positions'], first.arm, self.settings,
                                    held_positions=begin['hold_reference']['positions'])
            initial = self.gateway.sample()['rolling']['ros_time_ns']
            ns = lambda key: round(self.settings[key] * 1e9)
            current_initial = ns('initial_lead_s')
            current_lead = ns('replace_lead_s')
            fast = self.settings.get('short_lead_candidate', False)
            rolling_min = begin['parameters']['replace_lead_ms'] * 10**6
            rolling_max = begin['parameters']['max_horizon_ms'] * 10**6
            if fast:
                if (50_000_000 > rolling_min and
                        50_000_000 + ns('spacing_s') + ns('horizon_s') <= rolling_max):
                    current_initial, current_lead = 70_000_000, 50_000_000
                else:
                    fast = False
                    report({'stage': 'short_lead_fallback', 'reason': 'controller_timing_limits'})
            stream = CurrentStream(source, begin['parameters'], initial + current_initial,
                spacing_ns=ns('spacing_s'), lead_ns=current_lead, horizon_ns=ns('horizon_s'))
            last_publish = None
            session = first.session_id
            stopping_since = None
            expiry_retries = 0
            clock = CycleClock(self.settings['period_s'])
            self.timing = {'approach': clock}
            while True:
                # 先取本轮目标，再取校验时钟，避免新一帧被误判为未来帧。
                result = get_target()
                snapshot = self.gateway.sample()['rolling']
                stream.acknowledge(snapshot)
                if stream.finished:
                    break
                if not cancel.is_set():
                    try:
                        validate(result, core, snapshot['ros_time_ns'])
                        if result.session_id != session:
                            raise ValueError('SOURCE_SESSION_CHANGED')
                        with self.gateway.console._lock:
                            actual = [self.gateway.console.robot.positions[n] for n in core.chain.names]
                        tolerance = array(self.settings['anchor_joint_tolerance'], len(actual), 'anchor_tolerance')
                        if np.any(tolerance <= 0) or np.any(np.abs(np.asarray(actual)-result.q0) > tolerance):
                            raise ValueError('ACTUAL_ANCHOR_MISMATCH')
                        source.set_target(result)
                    except Exception as exc:
                        reason = str(exc)
                        if reason == 'SUGGESTION_STALE_OR_BAD_TIME' and result is not None:
                            age = (snapshot['ros_time_ns'] - result.source_ns) / 1e6
                            reason = f'RPZ_TARGET_TIME_AT_PLANNING_START age_ms={age:.1f}'
                        cancel.set()
                if cancel.is_set() and stopping_since is None:
                    stopping_since = time.monotonic()
                if stopping_since and time.monotonic() - stopping_since > self.settings['stop_timeout_s']:
                    raise ValueError('BRAKING_WINDOW_TIMEOUT')
                finishing = cancel.is_set()
                planning_started = time.monotonic_ns()
                try:
                    window = stream.propose(snapshot['ros_time_ns'], np.zeros(6), finishing=finishing)
                except Exception as exc:
                    if not fast or getattr(exc, 'code', None) != 'rolling_late':
                        raise
                    now = self.gateway.sample()['rolling']['ros_time_ns']
                    window = None
                    lead_fallback = 'rolling_late'
                else:
                    lead_fallback = None
                    if window is not None:
                        now = self.gateway.sample()['rolling']['ros_time_ns']
                        start = window['replace_from']['sec'] * 10**9 + window['replace_from']['nanosec']
                        if fast and start-now <= rolling_min:
                            lead_fallback = 'planning_too_late'
                if lead_fallback is not None:
                    fast = False
                    stream.proposed = None
                    stream.lead = ns('replace_lead_s')
                    if not stream.committed and stream.pending is None:
                        stream.origin = now + ns('initial_lead_s')
                    report({'stage': 'short_lead_fallback', 'reason': lead_fallback})
                    continue
                planning_ms = (time.monotonic_ns()-planning_started)/1e6
                if window is not None:
                    if not finishing:
                        try:
                            # A checked window belongs to the exact target it used.
                            # If the computation outlives that target, discard the
                            # entire window and replan once from a fresh sample.
                            if now > result.valid_until_ns:
                                latest = get_target()
                                retry_now = self.gateway.sample()['rolling']['ros_time_ns']
                                if (expiry_retries == 0 and not cancel.is_set() and latest is not None
                                        and latest.session_id == session and latest.source_ns > result.source_ns):
                                    validate(latest, core, retry_now)
                                    expiry_retries += 1
                                    stream.proposed = None
                                    # Before the first send, no controller owns this time origin.
                                    if not stream.committed and stream.pending is None:
                                        stream.origin = retry_now + ns('initial_lead_s')
                                    report({'stage': 'replanning_expired_target',
                                            'age_ms': (now - result.source_ns) / 1e6})
                                    continue
                                raise ValueError(
                                    f'RPZ_TARGET_EXPIRED_AFTER_PLANNING age_ms={(now-result.source_ns)/1e6:.1f}')
                            validate(result, core, now)
                            if cancel.is_set():
                                stream.proposed = None
                                continue
                            if get_target().session_id != session:
                                raise ValueError('SOURCE_SESSION_CHANGED')
                        except Exception as exc:
                            stream.proposed = None
                            reason = str(exc)
                            cancel.set()
                            continue
                    start = window['replace_from']['sec'] * 10**9 + window['replace_from']['nanosec']
                    now = self.gateway.sample()['rolling']['ros_time_ns']
                    clock.check_send(window, now, begin['parameters']['replace_lead_ms'],
                                     () if finishing else (result,))
                    if not finishing and cancel.is_set():
                        stream.proposed = None
                        continue
                    stream.sent(self.gateway.publish(window))
                    published = time.monotonic_ns()
                    report({'stage': 'rolling_batch', 'sequence': stream.sequence,
                            'source_stamp_ns': result.source_ns if result else None,
                            'publish_stamp_ns': now,
                            'planning_ms': round(planning_ms, 3),
                            'batch_interval_ms': round((published-last_publish)/1e6, 3)
                                if last_publish is not None else None,
                            'replace_lead_ms': (start-now)/1e6})
                    last_publish = published
                    expiry_retries = 0
                report({'stage': 'stopping' if finishing else 'tracking',
                        'source_sequence': result.sequence if result else 0,
                        'rolling_sequence': stream.sequence})
                clock.wait(None if finishing else cancel)
            outcome.message = reason or 'Requested stream stop completed'
            outcome.error_code = reason
        except Exception as exc:
            outcome.message = str(exc)
            outcome.error_code = getattr(exc, 'code', None) or (
                'PLANNING_TOO_LATE' if outcome.message == 'PLANNING_TOO_LATE' else type(exc).__name__)
        finally:
            try:
                self.gateway.stop()
                deadline = time.monotonic() + self.settings['stop_timeout_s']
                while time.monotonic() < deadline:
                    if self.gateway.stopped():
                        outcome.stopped = True
                        break
                    time.sleep(.02)
                if outcome.stopped:
                    self.gateway.release()
                    outcome.success = not bool(outcome.error_code)
                else:
                    self.blocked = True
                    outcome.error_code = 'stop_unconfirmed'
            except Exception as exc:
                self.blocked = True
                outcome.error_code, outcome.message = 'stop_unconfirmed', str(exc)
        return outcome
