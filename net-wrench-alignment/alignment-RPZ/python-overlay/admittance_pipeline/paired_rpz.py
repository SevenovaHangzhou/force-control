"""Offline, atomic RPZ decisions for two independent loads. No Servo transport."""
from dataclasses import fields
import time

import numpy as np

from .core import array
from .mink_servo import Candidate, MinkGroup
from .servo_shadow import matches, positive_ns, verify_stop


SIDES = ('left','right')
_CANDIDATE_KEYS = tuple(f.name for f in fields(Candidate))


class PairedRPZ:
    """Both measurements and permissions must cover the same joint solution."""
    def __init__(self, left, right, *, task_kind, max_skew_ns):
        if task_kind != 'independent_boxes':
            raise ValueError('COUPLED_LOAD_POLICY_REQUIRED')
        if not positive_ns(max_skew_ns):
            raise ValueError('INVALID_PAIR_SKEW')
        self.arms = dict(left=left, right=right)
        self.key = {k:v for k,v in left.identity.items()
                    if k not in ('source_session_id','calibration_id','payload_id')}
        if (not matches(right.identity,self.key) or left.p != right.p
                or left.solver.side != 'left' or right.solver.side != 'right'
                or any(arm.state != 'READY' for arm in self.arms.values())):
            raise ValueError('PAIR_BINDING_MISMATCH')
        self.group = MinkGroup([left.solver,right.solver])
        self.hold = left.p.copy()
        self.max_skew_ns = max_skew_ns
        self.seq = 0
        self.stopped = False
        self.until = 0
        self.last_time = max(arm.started for arm in self.arms.values())
        self.pending = {}
        self.frozen = set()
        self.side_holds = {}
        self.state = 'READY'
        self.terminal = self.measured_q = None
        self.stop_id = self.key['session_id']+':stop'
        self.sources = {s:{k:arm.identity[k] for k in ('source_session_id','calibration_id','payload_id')}
                        for s,arm in self.arms.items()}
        self.output_names = tuple(n for n in self.group.model.names if n not in self.group.model.layout.auxiliary_names)

    def record(self, event, **fields):
        return dict(self.key, shadow_only=True, event=event, side='both',
                    sequence=self.seq, **fields)

    def bindings(self):
        return {s:info.copy() for s,info in self.sources.items()}

    def stop(self, reason, *, normal=False):
        event = 'STOP_LATCHED' if self.stopped else 'STOP'
        if not normal:
            self.state = 'FAULT'
        elif not self.stopped:
            self.state = 'STOPPING'
        self.stopped = True
        return self.record(event,reason=reason,request_id=self.stop_id,arm_bindings=self.bindings())

    def tick(self, now, *, feedback_ok, permit_ok, suction_lost=False, cancel=False):
        if not positive_ns(now) or now < self.last_time:
            return self.stop('CLOCK_REGRESSED')
        self.last_time = now
        if feedback_ok is not True or suction_lost or cancel:
            return self.stop('SUCTION_LOST' if suction_lost else 'CANCELLED' if cancel else 'FEEDBACK_INVALID')
        if self.stopped:
            return self.record('STOP_LATCHED') if self.state=='FAULT' else None
        if self.until and now >= self.until:
            return self.stop('PAIR_EXPIRED')
        for side,arm in self.arms.items():
            problem = arm.tick(now,feedback_ok=feedback_ok,permit_ok=permit_ok,
                               suction_lost=suction_lost,cancel=cancel)
            if problem:
                return self.stop(side+':'+problem['reason'])
        return None

    def side_event(self, side, event):
        if self.stopped:
            if self.state != 'FAULT' and event == 'SUCTION_CONFIRMED' and self.arms[side].contact:
                self.arms[side].attached = True
                return self.record('OBSERVED', arm=side, reason=event)
            if event in ('BOX_NOT_FOUND','SUCTION_LOST','FAULT'):
                return self.stop(side+':'+event)
            return self.record('STOP_LATCHED')
        arm = self.arms[side]
        result = arm.process_event(event)
        if result['event'] == 'REJECTED':
            return self.record('REJECTED', reason=result['reason'])
        if arm.state == 'FAULT':
            return self.stop(side+':'+event)
        if arm.state == 'STOPPING':
            return self.request_hold(side)
        return self.record('OBSERVED', arm=side)

    def request_hold(self, side):
        if all(arm.state in ('STOPPING','HOLD') for arm in self.arms.values()):
            return self.stop('BOTH_SIDES_DONE',normal=True)
        if side in self.frozen:
            return self.record('SIDE_HELD', arm=side)
        request = self.key['session_id']+':hold:'+side
        self.pending[side] = request
        return self.record('SIDE_HOLD', arm=side, request_id=request)

    def confirm_hold(self, ack, now=None):
        if now is not None:
            issue = self.tick(now,feedback_ok=True,permit_ok=True)
            if issue:
                return issue
        if not isinstance(ack,dict):
            return self.record('REJECTED',reason='WRONG_HOLD_ACK')
        side = ack.get('arm')
        if (self.stopped or side not in self.pending or not matches(ack,self.arms[side].identity)
                or ack.get('request_id')!=self.pending[side]):
            return self.record('REJECTED',reason='WRONG_HOLD_ACK')
        if ack.get('command_held') is not True or ack.get('measured_stopped') is not True:
            return self.stop('HOLD_UNCONFIRMED')
        arm=self.arms[side]
        try:
            held=array(ack['q'],7,'side_hold')
            measured=array(ack['measured_q'],7,'side_measured')
            if np.any(abs(held-measured)>arm.solver.hold_tol[arm.solver.index]):
                return self.stop('HELD_AXIS_DRIFT')
        except (KeyError, ValueError, TypeError):
            return self.stop('INVALID_HOLD_ACK')
        first = ack.get('first_held_write_sequence')
        if first is not None and not positive_ns(first):
            return self.stop('INVALID_HOLD_SEQUENCE')
        # Legacy HOLD_ACK can exercise tracking but cannot certify the final trace.
        self.side_holds[side] = (first, held.copy())
        self.hold.update(zip(arm.solver.chain.names,held))
        self.frozen.add(side)
        del self.pending[side]
        arm.state='HOLD'
        return self.record('SIDE_HELD',arm=side)

    def finish(self, ack, trace, held, capacity):
        if (self.state != 'STOPPING' or not isinstance(ack,dict)
                or not matches(ack,self.key) or ack.get('request_id') != self.stop_id):
            return self.record('REJECTED',reason='WRONG_STOP_ACK')
        if (not isinstance(trace,dict) or ack.get('arm_bindings') != self.sources
                or trace.get('arm_bindings') != self.sources):
            return self.stop('TRACE_SOURCE_MISMATCH')
        try:
            self.terminal,self.measured_q = verify_stop(
                ack,trace,held,capacity,identity=self.key,request_id=self.stop_id,
                group=self.group,p=self.arms['left'].p,side_holds=self.side_holds)
        except (KeyError,ValueError,TypeError,IndexError,OverflowError,AttributeError) as exc:
            return self.stop(str(exc) or 'INVALID_STOP_TRACE')
        self.state='HOLD'
        return self.record('HOLD', trace_id=trace['trace_id'], handoff_ready=False)

    def fixed_p_candidate(self):
        if self.state != 'HOLD' or not all(a.attached for a in self.arms.values()):
            return self.record('REJECTED',reason='SUCTION_AND_HOLD_REQUIRED')
        return self.record('Q_VERIFIED',p=self.arms['left'].p.copy(),q=self.terminal.copy(),
                           q_measured=self.measured_q.copy(),arm_bindings=self.bindings(),
                           protocol='fixed-p/2',handoff_ready=False)

    def frame(self, snapshots, permits, now):
        if self.stopped:
            return self.record('STOP_LATCHED')
        issue = self.tick(now, feedback_ok=True, permit_ok=True)
        if issue:
            return issue
        if not isinstance(snapshots,dict) or not isinstance(permits,dict):
            return self.stop('MALFORMED_PAIR')
        if set(snapshots)!=set(SIDES) or set(permits)!=set(SIDES):
            return self.stop('INCOMPLETE_PAIR')
        try:
            return self._frame(snapshots,permits,now)
        except Exception as exc:
            return self.stop(str(exc) or type(exc).__name__)

    def _frame(self, snapshots, permits, now):
        started=time.monotonic_ns()
        prepared={}
        ignored=None
        for side,arm in self.arms.items():
            row=snapshots[side]
            fields=row['status']
            if (not matches(row,arm.identity) or str(fields['session'])!=arm.identity['source_session_id']):
                ignored='WRONG_SOURCE'
                continue
            if side in self.frozen or side in self.pending:
                if (row['arm']!=side or row['valid'] is not True or row['feedback_ok'] is not True
                        or fields['phase']=='FAULT' or fields['bias_owner']!='r6'
                        or not 0 <= now-int(fields['source_stamp_ns']) < round(arm.solver.params['command_ttl_ms']*1e6)
                        or row['joint_stamp_ns']!=int(fields['source_stamp_ns'])
                        or tuple(row['joint_names'])!=arm.solver.names
                        or not matches(permits[side],arm.identity) or permits[side].get('valid') is not True):
                    return self.stop('HELD_SOURCE_INVALID:'+side)
                if (not positive_ns(row['sample_counter']) or row['sample_counter'] <= arm.seq
                        or row['joint_stamp_ns'] <= arm.stamp):
                    ignored = 'HELD_SOURCE_REPLAY'
                    continue
                if fields.get('in_hold_window')!='true' and fields.get('reason')!='SUCTION_HOLD':
                    return self.stop('SEAT_LOST:'+side)
                continue
            checked=arm.prepare_rpz(row,permits[side],now)
            if isinstance(checked,dict):
                if arm.state=='FAULT':
                    return self.stop(side+':'+checked['reason'])
                if arm.state=='STOPPING':
                    self.pending[side]=self.key['session_id']+':hold:'+side
                else:
                    ignored=checked.get('reason',checked['event'])
            else:
                prepared[side]=checked
        if self.pending:
            return self.request_hold(next(iter(self.pending)))
        if ignored:
            return self.record('REJECTED',reason=ignored)
        if not prepared:
            return self.stop('BOTH_SIDES_DONE',normal=True)
        times={s:snapshots[s]['joint_stamp_ns'] for s in SIDES}
        if abs(times['left']-times['right'])>self.max_skew_ns:
            return self.stop('PAIR_TIME_SKEW')
        latest=max(SIDES,key=times.get)
        positions=snapshots[latest]['positions']
        if times['left']==times['right'] and any(
                snapshots['left']['positions'][n]!=snapshots['right']['positions'][n]
                for n in self.group.model.names):
            return self.stop('INCONSISTENT_SHARED_FEEDBACK')
        group = self.group if len(prepared)==2 else self.arms[next(iter(prepared))].solver.single
        targets = {s:(f['anchor'],f['linear_mps'],f['omega_cup_rad_s']) for s,(f,_,_) in prepared.items()}
        until = min(v[2] for v in prepared.values())
        for s in self.frozen:
            p=permits[s]
            if (not positive_ns(p.get('from_ns')) or not positive_ns(p.get('until_ns'))
                    or not positive_ns(p.get('brake_ns')) or not p['from_ns']<=now<p['until_ns']
                    or not p.get('permit_id') or p['sequence']!=snapshots[s]['sample_counter']):
                return self.stop('HELD_PERMIT_INVALID')
            until=min(until,p['until_ns']-p['brake_ns'],
                      times[s]+round(self.arms[s].solver.params['command_ttl_ms']*1e6))
        if now>=until:
            return self.stop('PAIR_EXPIRED')
        results=group.solve(positions,self.hold,targets)
        speeds={n:0. for a in self.arms.values() for n in a.solver.chain.names}
        for side,result in results.items():
            self.arms[side].check_velocity(result.velocity_rad_s,permits[side])
            speeds.update(zip(result.joint_names,result.velocity_rad_s))
        for side in self.frozen:
            self.arms[side].check_velocity(np.zeros(7),permits[side])
        if now+time.monotonic_ns()-started>=until:
            return self.stop('PAIR_EXPIRED_AFTER_SOLVE')
        for side,(f,_,_) in prepared.items():
            self.arms[side].consume(f,until)
        for side in self.frozen:
            self.arms[side].seq = snapshots[side]['sample_counter']
            self.arms[side].stamp = times[side]
        self.until = until
        self.state = 'TRACKING'
        self.seq+=1
        return self.record('TARGET',joint_names=list(self.output_names),velocity_rad_s=[speeds[n] for n in self.output_names],
            valid_until_ns=until, sources={s:dict(source_ns=times[s],sequence=snapshots[s]['sample_counter'],
            source_session_id=self.arms[s].identity['source_session_id'],permit_id=permits[s]['permit_id'])
            for s in SIDES},held_sides=sorted(self.frozen),
            arms={s:{k:getattr(r,k) for k in _CANDIDATE_KEYS} for s,r in results.items()})
