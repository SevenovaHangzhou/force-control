"""Synthetic only: real Rolling interpolation and request/receipt logic, no ROS graph."""
import json
import math
from types import SimpleNamespace as NS
import threading
import time
import unittest
from unittest.mock import Mock

import numpy as np
from integ_operator_web.cartesian.rolling_stream import Knot, validate_window
from admittance_pipeline.return_path import AcceptedPath, ReturnLimits, endpoint_errors
from admittance_pipeline.return_session import ReturnSession
from admittance_pipeline.dual_stream_runner import DualStreamRunner
from admittance_pipeline.dual_execution import DualExecution

DT = 20_000_000
LIMITS = ReturnLimits(.001, .5, .5, .1, 2., 64)


def curve(points):
    return validate_window(points, -2., 2., 1., 3., np.inf)


def approach(axes=7):
    zero = np.zeros(axes)
    out = [Knot(0, zero.copy(), zero.copy(), zero.copy())]
    # Non-collinear bends, with all P and contact endpoint derivatives zero.
    for axis in (0, 3, 1):
        for scale in (1., 0., -1., 0.):
            a = zero.copy()
            a[axis] = scale
            prev = out[-1]
            dt = DT * 1e-9
            out.append(Knot(prev.time_ns+DT, prev.q+prev.v*dt+(prev.a/3+a/6)*dt**2,
                            prev.v+(prev.a+a)*dt/2, a))
    return out


def ack(trace, points, final):
    stream = NS(pending=3, committed=points, final_sent=final)
    stream.acknowledge = lambda _: setattr(stream, 'pending', None)
    trace.acknowledge(stream, {})


def owner(sides):
    node = NS(lock=threading.RLock(), task='task', sides=sides, accepting=True, stage='TRACKING',
              search_holds=set(), end_reason='', sessions=dict.fromkeys(sides, 4), now=lambda: 100,
              suction_confirmed=dict.fromkeys(sides, 90), fresh_ns=10,
              reports={s:dict(source_stamp_ns=99, session=4, reason='SUCTION_HOLD',
                              phase='ALIGNING') for s in sides},
              targets={s:NS(latest=NS(source_ns=99, valid_until_ns=120)) for s in sides})
    session = node.return_session = ReturnSession(node, LIMITS)

    def approve(raw):
        data = json.loads(raw)
        session.accept_clearance(dict(data, accepted=True))

    def monitor(operation, ending):
        assert operation == 'monitor' and ending
        for report in node.reports.values():
            report['reason'] = 'RETURN_MONITOR'
    node.send_plan, node.call_both = approve, monitor
    return node


class Backtrack(unittest.TestCase):
    def test_pairing_only_requires_participating_sessions(self):
        for sides in [('left',), ('right',), ('left','right')]:
            n = owner(sides)
            for s in sides:
                n.targets[s].latest.session_id = s+'-1'
            n.cores = {}
            n.runner = NS(check_pair=lambda pair, cores, sessions, now: sessions)
            self.assertEqual(DualExecution.paired(n), {s:s+'-1' for s in sides})

    def test_replaced_suffix_and_cartesian_attitude(self):
        for axes in (7, 14):
            points = approach(axes)
            trace = AcceptedPath(DT, 64)
            ack(trace, points[:5]+[Knot(5*DT, np.ones(axes), np.zeros(axes), np.zeros(axes))], False)
            ack(trace, points[3:], True)
            back = trace.reverse(NS(validate=curve))
            a, b = curve(points), curve(back.points)
            times = np.linspace(0, back.end_ns*1e-9, 101)
            for derivative in (0, 1, 2):
                np.testing.assert_allclose(a(times[::-1], derivative)*(-1)**derivative,
                                           b(times, derivative), atol=1e-9)
            np.testing.assert_array_equal(back.points[-1].q, points[0].q)

    def test_no_incomplete_or_moving_return(self):
        trace = AcceptedPath(DT, 64)
        with self.assertRaisesRegex(ValueError, 'GAP'):
            ack(trace, approach()[2:], True)
        ack(trace, approach()[:5], False)
        with self.assertRaisesRegex(ValueError, 'INCOMPLETE'):
            trace.reverse(None)
        ack(trace, approach()[4:7], True)
        with self.assertRaisesRegex(ValueError, 'MOVING'):
            trace.reverse(None)
        with self.assertRaisesRegex(ValueError, 'CAPACITY'):
            ack(AcceptedPath(DT, 4), approach(), True)

    def test_confirmation_barrier_loss_and_timeout(self):
        node = owner(('left', 'right'))
        s = node.return_session
        del node.suction_confirmed['left']
        self.assertFalse(s.should_finish())
        self.assertFalse(s.can_return())
        s.waiting_since = time.monotonic()-2.
        self.assertTrue(s.should_finish())
        self.assertEqual(node.end_reason, 'RETURN_SUCTION_TIMEOUT')
        node = owner(('right',))
        node.return_session.guard()
        node.return_session.abort.set()
        with self.assertRaisesRegex(ValueError, 'ABORTED'):
            node.return_session.guard()

    def test_clearance_is_bound_to_exact_path_and_task(self):
        n = owner(('left',))
        s = n.return_session
        n.stage = 'RETURN_CHECK'
        s.requested_ns, s.path_id = 99, 'hash'
        msg = dict(task_id=n.task, path_id='hash', stamp_ns=100, accepted=True)
        for wrong in [dict(task_id='old'), dict(path_id='old'), dict(stamp_ns=98)]:
            s.accept_clearance(dict(msg, **wrong))
            self.assertIsNone(s.clearance)
        s.accept_clearance(dict(msg, accepted=False))
        s.accept_clearance(msg)
        self.assertFalse(s.clearance)

    def test_return_needs_current_monitored_feedback_for_each_side(self):
        for bad in (dict(reason='SUCTION_HOLD'), dict(phase='FAULT'), dict(session=3),
                    dict(source_stamp_ns=10)):
            n = owner(('left','right'))
            n.stage = 'RETURNING_TO_P'
            for report in n.reports.values():
                report['reason'] = 'RETURN_MONITOR'
            n.return_session.guard()
            n.reports['right'].update(bad)
            with self.assertRaisesRegex(ValueError, 'RETURN_INPUT_INVALID:right'):
                n.return_session.guard()

    def test_endpoint_needs_both_position_and_rotation(self):
        def fk(q):
            t = np.eye(4)
            c, s = math.cos(q[1]), math.sin(q[1])
            t[:2,:2] = ((c,-s),(s,c))
            t[0,3] = q[0]
            return t, None
        model = NS(chains={'left': NS(names=['x','r'], fk_jacobian=fk)})
        for x, angle in ((.002, 0.), (0., .02)):
            with self.assertRaisesRegex(ValueError, 'POSE_MISMATCH'):
                endpoint_errors(model, dict(x=x,r=angle), dict(x=0.,r=0.), ['left'], LIMITS, [.1,.1])

    def test_rolling_return_single_and_dual(self):
        for sides in [('right',), ('left',), ('left','right')]:
            node = owner(sides)
            points = approach(len(sides)*7)
            trace = AcceptedPath(DT, 64)
            ack(trace, points, True)
            path = trace.reverse(NS(validate=curve))
            names = [s+str(i) for s in sides for i in range(7)]
            current = dict(zip(names, points[-1].q))
            p = dict(zip(names, points[0].q))
            def fk(q):
                m = np.eye(4)
                m[:3,3] = q[:3]
                return m, None
            model = NS(names=names, chains={s:NS(names=[s+str(i) for i in range(7)],
                                                    fk_jacobian=fk) for s in sides})
            snap = dict(ros_time_ns=10**9, phase=0, state_age_s=0.,
                        controller=dict(epoch=7,last_sequence=0,last_result=0))
            def publish(window):
                self.assertTrue(window['final'])
                current.update(zip(names, window['points'][-1]['positions']))
                snap['controller']['last_sequence'] = 1
                snap['phase'] = 3
                return dict(send_result=0, rolling=dict(last_sent_sequence=1))
            begin = dict(positions=current, hold_reference=dict(positions=current),
                         parameters=dict(replace_lead_ms=50, max_horizon_ms=600, buffer_capacity=100))
            gateway = NS(console=NS(_lock=threading.RLock(),robot=NS(positions=current)),
                         resume=lambda: (model,begin), sample=lambda: dict(rolling=snap),
                         stopped=lambda: True, stop=Mock(), publish=publish)
            settings = dict(period_s=.001,stop_timeout_s=.1,initial_lead_s=.12,spacing_s=.02,
                            replace_lead_s=.1,horizon_s=.4,anchor_joint_tolerance=[.1]*7)
            runner = DualStreamRunner(gateway, settings)
            runner.sides = sides
            runner._retrace(path, model, 'model', p, node.return_session, lambda _: None)
            self.assertEqual(current, p)
            self.assertTrue(node.return_session.result['returned_to_p'])
            self.assertFalse(node.return_session.result['handoff_ready'])
            self.assertEqual(node.stage,'P_HOLDING')

    def test_no_handoff_until_stopped_and_closed(self):
        for stopped, arrived, closed in [(False,True,True), (True,False,True), (True,True,False),
                                         (True,True,True)]:
            n = owner(('right',))
            n.progress = {'holding_stamp_ns':105}
            n.finished = []
            n.get_logger = Mock()
            n.get_pair = n.get_holding = n.report_progress = n.qualified = n.wait_until = Mock()
            n.cores = {}
            n.paired = lambda: {'right': NS(session_id='1')}
            n.targets['right'].bind = Mock()
            n.cancel = threading.Event()
            n.runner = NS(blocked=False, execute_pair=lambda *a, **kw: NS(
                stopped=stopped, success=True, error_code=''))
            n.return_session.result['returned_to_p'] = arrived
            n.details = lambda *_: {}
            n.publish_result = Mock()
            def call(operation, **kw):
                if operation == 'stop' and not closed:
                    raise ValueError('STOP_FAILED')
            n.call_both = call
            DualExecution.run_task(n, n.task)
            self.assertEqual(n.publish_result.call_args.kwargs['handoff_ready'], stopped and arrived and closed)


if __name__ == '__main__':
    unittest.main()
