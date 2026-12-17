"""RPZ-side Servo protocol rehearsal. No ROS entities, writer, or mode switch."""
import time
from dataclasses import asdict

import numpy as np

from .core import array


IDENTITY = ('task_id', 'epoch', 'session_id', 'source_session_id', 'model_id',
            'scene_id', 'payload_id', 'calibration_id', 'origin_id')


def positive_ns(t):
    return type(t) is int and t > 0


def matches(data, identity):
    return all(type(data.get(k)) is type(v) and data[k] == v for k, v in identity.items())


def verify_stop(ack, trace, held, capacity, *, identity, request_id, group, p, side_holds=None):
    """Audit a complete 15-axis write trace once; no interpolation of missing samples."""
    names = tuple(group.model.names)
    if (not matches(ack,identity) or ack.get('request_id') != request_id
            or ack.get('command_held') is not True or ack.get('measured_stopped') is not True):
        raise ValueError('STOP_UNCONFIRMED')
    if (not matches(trace,identity) or not isinstance(trace.get('trace_id'),str)
            or not trace['trace_id'] or type(capacity) is not int
            or trace.get('complete') is not True or trace.get('final') is not True
            or tuple(trace['joint_names']) != names or not isinstance(trace['samples'], list)
            or not 2 <= len(trace['samples']) <= capacity):
        raise ValueError('TRACE_INCOMPLETE')
    samples = trace['samples']
    seq = samples[0]['write_sequence']
    previous_time = -1
    for i, row in enumerate(samples):
        t = row['relative_ns']
        if (not positive_ns(row['write_sequence']) or row['write_sequence'] != seq+i
                or row.get('written') is not True or type(t) is not int
                or (i == 0 and t != 0) or t <= previous_time):
            raise ValueError('TRACE_GAP')
        previous_time = t
    q = np.asarray([r['q'] for r in samples], dtype=float)
    v = np.asarray([r['v'] for r in samples], dtype=float)
    if (q.shape != (len(samples),15) or v.shape != q.shape
            or not np.isfinite(q).all() or not np.isfinite(v).all()):
        raise ValueError('TRACE_INVALID_VECTOR')
    bounds = group.model.bounds
    if np.any(q < bounds[0]) or np.any(q > bounds[1]) or np.any(abs(v) > bounds[2]):
        raise ValueError('TRACE_LIMIT')
    if np.any(v[0]) or not np.array_equal(q[0], [p[n] for n in names]):
        raise ValueError('TRACE_P_MISMATCH')
    if np.any(v[:,group.hold]) or np.any(q[:,group.hold] != q[0,group.hold]):
        raise ValueError('TRACE_HOLD_CHANGED')
    tolerances = group.hold_tol.copy()
    for side, solver in group.arms.items():
        indices = solver.index
        if side_holds and side in side_holds:
            first, anchor = side_holds[side]
            if (not positive_ns(first) or not seq <= first < seq+len(samples)
                    or np.any(v[first-seq:,indices]) or np.any(q[first-seq:,indices] != anchor)):
                raise ValueError('TRACE_SIDE_HOLD_CHANGED:'+side)
            tolerances[indices] = np.minimum(tolerances[indices],solver.anchor_tol)
        else:
            tolerances[indices] = solver.anchor_tol
    if (np.any(v[-1]) or not positive_ns(ack.get('last_write_sequence'))
            or ack['last_write_sequence'] != seq+len(samples)-1 or ack.get('trace_id')!=trace['trace_id']
            or not np.array_equal(q[-1], [held[n] for n in names])):
        raise ValueError('TRACE_Q_MISMATCH')
    measured = array(ack['measured_q'],15,'measured_q')
    if np.any(abs(measured-q[-1])>tolerances):
        raise ValueError('TRACE_FEEDBACK_MISMATCH')
    return dict(zip(names,q[-1].tolist())), dict(zip(names,measured.tolist()))


class ServoShadow:
    """One instance per session; events are records, never execution permission."""
    def __init__(self, solver, binding, p, now):
        self.solver = solver
        self.identity = {k: binding[k] for k in IDENTITY}
        if (not positive_ns(binding['epoch']) or not positive_ns(now)
                or not all(isinstance(v, str) and v.strip() for k,v in self.identity.items() if k!='epoch')
                or binding['model_id'] != solver.model_id or tuple(binding['joint_names']) != solver.names):
            raise ValueError('BAD_SERVO_BINDING')
        self.p = dict(zip(solver.names, array([p[n] for n in solver.names], 15, 'p')))
        self.state = 'READY'
        self.started = self.last_time = now
        self.seq = self.stamp = self.until = 0
        self.stop_event = None
        self.attached = self.contact = False
        self.terminal = self.measured_q = None

    def record(self, event, **data):
        return dict(self.identity, shadow_only=True, event=event, **data)

    def stop(self, reason, *, fault=False):
        if fault:
            self.state = 'FAULT'
        if self.stop_event is not None:
            return self.record('STOP_LATCHED', reason=reason)
        if not fault:
            self.state = 'STOPPING'
        self.stop_event = self.record('STOP', reason=reason, last_sequence=self.seq,
                                      request_id=self.identity['session_id']+':stop')
        return self.stop_event.copy()

    def tick(self, now, *, feedback_ok, permit_ok, suction_lost=False, cancel=False):
        # This is also called by an independent timer when input has stopped.
        if not positive_ns(now) or now < self.last_time:
            return self.stop('CLOCK_REGRESSED', fault=True)
        self.last_time = now
        if feedback_ok is not True or suction_lost or cancel:
            return self.stop('SUCTION_LOST' if suction_lost else
                             'CANCELLED' if cancel else 'FEEDBACK_INVALID', fault=True)
        if self.state in ('TRACKING','READY') and permit_ok is not True:
            return self.stop('PERMIT_REVOKED', fault=True)
        if self.state == 'TRACKING' and now >= self.until:
            return self.stop('TARGET_EXPIRED', fault=True)
        return None

    def process_event(self, kind):
        if self.state == 'FAULT':
            return self.record('STOP_LATCHED')
        if kind == 'CONTACT' and self.stop_event is None:
            self.contact = True
            return self.record('CONTACT')
        if kind == 'SUCTION_CONFIRMED':
            if not self.contact:
                return self.record('REJECTED', reason='SUCTION_BEFORE_CONTACT')
            self.attached = True
            return self.stop(kind)
        if kind == 'SEATED' and self.contact:
            return self.stop(kind)
        return self.stop(kind, fault=True)

    def from_rpz(self, snapshot, permit, now):
        """Adapter for the actual alignment/status KeyValue dictionary, not CartesianSuggestion."""
        prepared = self.prepare_rpz(snapshot, permit, now)
        if isinstance(prepared, dict):
            return prepared
        return self._solve(*prepared, now)

    def prepare_rpz(self, snapshot, permit, now):
        """Validate one arm without consuming its sequence until the complete group passes."""
        from rpz_stream_math import demand
        if self.stop_event is not None:
            return self.record('STOP_LATCHED')
        if not isinstance(snapshot, dict) or not isinstance(permit, dict):
            return self.stop('MALFORMED_INPUT', fault=True)
        if not matches(snapshot, self.identity):
            return self.record('REJECTED', reason='WRONG_SESSION')
        try:
            fields = snapshot['status']
            if str(fields['session']) != self.identity['source_session_id']:
                return self.record('REJECTED', reason='WRONG_SOURCE')
            if (snapshot.get('arm') != self.solver.side or tuple(snapshot['joint_names']) != self.solver.names
                    or snapshot.get('valid') is not True):
                return self.stop('INVALID_CURRENT_FRAME', fault=True)
            if fields['phase'] == 'FAULT' or fields['bias_owner'] != 'r6':
                return self.stop('RPZ_SOURCE_FAILED', fault=True)
            bad = self.tick(now, feedback_ok=snapshot.get('feedback_ok'), permit_ok=permit.get('valid'))
            if bad:
                return bad
            if fields['reason'] == 'WAIT_NEW_SAMPLE':
                return self.tick(now, feedback_ok=snapshot.get('feedback_ok'),
                                 permit_ok=permit.get('valid')) or self.record('NO_NEW_SAMPLE')
            # RPZ's output sequence does not advance during a deadband hold.
            # Use the independent, exact-stamp sensor sample counter throughout.
            seq, stamp = snapshot['sample_counter'], int(fields['source_stamp_ns'])
            if not positive_ns(seq) or not positive_ns(stamp):
                return self.stop('INVALID_RPZ_SEQUENCE', fault=True)
            if stamp < self.started or stamp <= self.stamp or seq <= self.seq:
                return self.record('REJECTED', reason='REPLAY')
            if stamp > now or now >= stamp+round(self.solver.params['command_ttl_ms']*1e6):
                return self.record('REJECTED', reason='FUTURE_OR_EXPIRED')
            if not positive_ns(snapshot['joint_stamp_ns']) or stamp != snapshot['joint_stamp_ns']:
                return self.stop('UNPAIRED_FEEDBACK', fault=True)
            if fields.get('contact_reported') == 'true':
                self.contact = True
            if fields.get('search_limit_held') == 'true':
                return self.stop('BOX_NOT_FOUND', fault=True)
            if fields.get('seated_reported') == 'true':
                return self.process_event('SEATED')
            if fields['reason'] in ('SUCTION_HOLD', 'RETURN_MONITOR', 'VALVE_HOLD'):
                return self.stop(fields['reason'])
            stamp, _, linear, angular = demand(fields, now, self.solver.params, dual_hold=True)
            expiry = stamp+round(self.solver.params['command_ttl_ms']*1e6)
            if fields['output_valid'] == 'true':
                expiry = min(expiry, int(fields['expires_at_ns']))
            frame = dict(snapshot, source_ns=stamp, sequence=seq, linear_mps=linear,
                         omega_cup_rad_s=angular, valid_until_ns=expiry)
            return self.prepare(frame, permit, now)
        except (KeyError, ValueError, TypeError, OverflowError, AttributeError):
            return self.stop('INVALID_RPZ_INPUT', fault=True)

    def project(self, frame, permit, now, *, elapsed_ns=None):
        prepared = self.prepare(frame, permit, now)
        if isinstance(prepared, dict):
            return prepared
        return self._solve(*prepared, now, elapsed_ns=elapsed_ns)

    def prepare(self, frame, permit, now):
        if self.stop_event is not None:
            return self.record('STOP_LATCHED')
        if not matches(frame, self.identity):
            return self.record('REJECTED', reason='WRONG_SESSION')
        seq, stamp, expiry = (frame.get(k) for k in ('sequence','source_ns','valid_until_ns'))
        if not all(positive_ns(x) for x in (seq, stamp, expiry, now)):
            return self.stop('BAD_STAMP', fault=True)
        bad = self.tick(now, feedback_ok=frame.get('feedback_ok'), permit_ok=permit.get('valid'))
        if bad:
            return bad
        if seq <= self.seq or stamp <= self.stamp or stamp < self.started:
            return self.record('REJECTED', reason='REPLAY')
        if stamp > now or now >= expiry:
            return self.record('REJECTED', reason='FUTURE_OR_EXPIRED')
        if (frame.get('valid') is not True or frame.get('arm')!=self.solver.side
                or tuple(frame.get('joint_names', ())) != self.solver.names):
            return self.stop('INVALID_CURRENT_FRAME', fault=True)
        if (not matches(permit, self.identity) or not positive_ns(permit.get('sequence'))
                or permit['sequence'] != seq or not isinstance(permit.get('permit_id'), str)
                or not permit['permit_id'].strip() or not positive_ns(permit.get('brake_ns'))
                or not positive_ns(permit.get('until_ns')) or not positive_ns(permit.get('from_ns'))
                or not permit['from_ns'] <= now < permit['until_ns']):
            return self.stop('INVALID_PERMIT', fault=True)
        ttl = round(self.solver.params['command_ttl_ms']*1e6)
        until = min(expiry, stamp+ttl, permit['until_ns']-permit['brake_ns'])
        if now >= until:
            return self.stop('INSUFFICIENT_BRAKING_TIME', fault=True)
        return frame, permit, until

    @staticmethod
    def check_velocity(rates, permit):
        lo = array(permit['lower_rad_s'],7,'permit_lower')
        hi = array(permit['upper_rad_s'],7,'permit_upper')
        if np.any(rates < lo) or np.any(rates > hi):
            raise ValueError('VELOCITY_OUTSIDE_PERMIT')

    def consume(self, frame, until):
        self.seq, self.stamp, self.until = frame['sequence'], frame['source_ns'], until
        self.state = 'TRACKING'

    def _solve(self, frame, permit, until, now, *, elapsed_ns=None):
        start = time.monotonic_ns()
        try:
            result = self.solver.solve(frame['positions'], self.p, frame['anchor'],
                                       frame['linear_mps'], frame['omega_cup_rad_s'])
            # Check this candidate against the declared per-frame admissible box.
            self.check_velocity(result.velocity_rad_s, permit)
        except Exception as exc:
            return self.stop(str(exc) or type(exc).__name__, fault=True)
        elapsed = time.monotonic_ns()-start if elapsed_ns is None else elapsed_ns
        if type(elapsed) is not int or elapsed<0 or now+elapsed>=until:
            return self.stop('EXPIRED_AFTER_SOLVE', fault=True)
        self.consume(frame, until)
        return self.record('TARGET', sequence=self.seq, source_ns=self.stamp, valid_until_ns=until,
                           permit_id=permit['permit_id'], **asdict(result))

    def finish(self, ack, trace, held, capacity):
        """Check the successful-write witness before considering a fixed-p/2 request."""
        if self.state != 'STOPPING' or not self.stop_event or not matches(ack,self.identity):
            raise ValueError('STOP_SESSION_MISMATCH')
        try:
            self.terminal, self.measured_q = verify_stop(
                ack, trace, held, capacity, identity=self.identity,
                request_id=self.stop_event['request_id'], group=self.solver.single, p=self.p)
        except (KeyError, ValueError, TypeError, IndexError, OverflowError, AttributeError):
            self.state = 'FAULT'
            raise
        self.state = 'HOLD'

    def fixed_p_candidate(self):
        if not self.attached or self.state != 'HOLD':
            raise ValueError('SUCTION_AND_HOLD_REQUIRED')
        return self.record('Q_VERIFIED', p=self.p.copy(), q=self.terminal.copy(),
                           q_measured=self.measured_q.copy(),
                           protocol='fixed-p/2', handoff_ready=False)
