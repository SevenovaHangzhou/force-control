"""Synthetic only: real Rolling interpolation and request/receipt logic, no ROS graph."""
import json
import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "python-overlay"))
from types import SimpleNamespace as NS
import threading
import time
import unittest
from unittest.mock import Mock

import numpy as np
from integ_operator_web.cartesian.rolling_stream import Knot, validate_window
from admittance_pipeline.return_path import LoadedPath, ReturnLimits, endpoint_errors, request_context, check_frozen
from admittance_pipeline.return_session import ReturnSession
from admittance_pipeline.motion_handoff import MotionHandoff
try:
    from admittance_pipeline.dual_stream_runner import DualStreamRunner
    from admittance_pipeline.dual_execution import DualExecution
except ModuleNotFoundError as exc:
    if exc.name not in ('rclpy','diagnostic_msgs','mink','robot_rt_control_interfaces','geometry_msgs'):
        raise
    DualStreamRunner = DualExecution = None

DT = 20_000_000
LIMITS = ReturnLimits(.001, .5, .5, .1, 2., 64, .16, .16, .05, .001, .05)


def curve(points):
    return validate_window(points, -2., 2., 1., 3., np.inf)


def model_for(sides):
    def fk(q):
        pose = np.eye(4)
        pose[:3, 3] = q[:3]
        return pose, np.eye(6, 7)
    chains = {s:NS(names=[s+str(i) for i in range(7)], base="base", tip=s+"_tcp",
                   fk_jacobian=fk) for s in sides}
    names = [name for arm in chains.values() for name in arm.names] + ["updown"]
    return NS(names=names, chains=chains)


def owner(sides):
    node = NS(lock=threading.RLock(), task='task', sides=sides, accepting=True, stage='TRACKING',
              search_holds=set(), end_reason='', sessions=dict.fromkeys(sides, 4), now=lambda: 100,
              suction_confirmed=dict.fromkeys(sides, 90), fresh_ns=10,
              reports={s:dict(source_stamp_ns=99, session=4, reason='SUCTION_HOLD',
                              phase='ALIGNING') for s in sides},
              targets={s:NS(latest=NS(source_ns=99, valid_until_ns=120)) for s in sides})
    session = node.return_session = ReturnSession(node, LIMITS)

    session.context = request_context(dict(protocol="fixed-p/2", scene_id="s", payload_id="box",
        destination_id="dst", extraction={s:dict(frame="base", delta_m=[0.,0.,.0005]) for s in sides}),
        sides, LIMITS)
    def plan(raw):
        session.accept_carry(dict(json.loads(raw), state="READY", start_checked=True,
                                  plan_id="carry", valid_until_ns=10**10))
    node.send_carry = plan

    def approve(raw):
        data = json.loads(raw)
        session.accept_clearance(dict(data, accepted=True, clear_until_ns=10**10))

    def monitor(operation, ending):
        assert operation == 'monitor' and ending
        for report in node.reports.values():
            report['reason'] = 'RETURN_MONITOR'
    node.send_plan, node.call_both = approve, monitor
    return node


class FixedP(unittest.TestCase):
    def make_handoff(self):
        handoff = MotionHandoff("task", lambda: 100, lambda *_: None,
                                lambda _: ([], 200), lambda _: 200, lambda *_: True)
        handoff.key = {"protocol": "fixed-p/2", "task_id": "task", "p_id": "p",
                       "scene_id": "scene", "payload_id": "box", "destination_id": "dst",
                       "model_id": "model"}
        handoff.request = dict(handoff.key, loaded_sides=["right"])
        handoff.path_id = "path"
        handoff.plan_id = "plan"
        handoff.trajectory = ["trajectory"]
        handoff.until = handoff.clear_until = 200
        result = {"task_id": "task", "status": "SUCCEEDED", "reason": "RETURNED_TO_P_AND_HOLDING",
                  "side": "right", "right": {"outcome": "SUCTION_CONFIRMED"},
                  "handoff_ready": True, "returned_to_p": True, "p_id": "p", "scene_id": "scene",
                  "carry_plan_id": "plan", "path_id": "path", "stamp_ns": 99}
        self.addCleanup(handoff.close)
        return handoff, result

    def test_terminal_failure_fences_late_success(self):
        for status in ("FAILED", "ENDED", "PARTIAL"):
            with self.subTest(status=status):
                h, ok = self.make_handoff()
                check = Mock(return_value=True)
                failed = dict(ok, status=status, reason="RETURN_ABORTED", handoff_ready=False)
                self.assertIsNone(h.claim(failed, check))
                self.assertIsNone(h.claim(ok, check))
                check.assert_not_called()

    def test_failed_recheck_consumes_terminal_result(self):
        h, ok = self.make_handoff()
        self.assertIsNone(h.claim(ok, lambda *_: False))
        self.assertIsNone(h.claim(ok, lambda *_: True))

    def test_pending_and_foreign_results_do_not_consume_claim(self):
        h, ok = self.make_handoff()
        check = Mock(return_value=True)
        for msg in (dict(ok, task_id="other", status="FAILED"), dict(ok, status="STOP_PENDING"),
                    dict(ok, status="REJECTED")):
            self.assertIsNone(h.claim(msg, check))
        self.assertEqual(h.claim(ok, check), ["trajectory"])
        self.assertIsNone(h.claim(ok, check))
        check.assert_called_once()

    def test_concurrent_invalidation_during_recheck(self):
        h, ok = self.make_handoff()
        def check(*_):
            worker = threading.Thread(target=h.invalidate)
            worker.start()
            worker.join(2)
            self.assertFalse(worker.is_alive())
            return True
        self.assertIsNone(h.claim(ok, check))
        self.assertIsNone(h.claim(ok, lambda *_: True))

    def test_invalidation_or_expiry_during_recheck(self):
        for mode in ("invalidate", "deadline", "stale"):
            with self.subTest(mode=mode):
                h, ok = self.make_handoff()
                if mode == "stale":
                    h.until = h.clear_until = 10**10
                def check(*_):
                    if mode == "invalidate":
                        h.invalidate()
                    else:
                        h.now = lambda: 200 if mode == "deadline" else 10**9 + 99
                    return True
                self.assertIsNone(h.claim(ok, check))
                self.assertIsNone(h.claim(ok, lambda *_: True))

    @unittest.skipUnless(DualExecution, "requires ROS")
    def test_pairing_only_requires_participating_sessions(self):
        for sides in [('left',), ('right',), ('left','right')]:
            n = owner(sides)
            for s in sides:
                n.targets[s].latest.session_id = s+'-1'
            n.cores = {}
            n.runner = NS(check_pair=lambda pair, cores, sessions, now: sessions)
            self.assertEqual(DualExecution.paired(n), {s:s+'-1' for s in sides})

    def test_two_segments_and_frozen_axes(self):
        for sides in [('left',), ('right',), ('left','right')]:
            n = owner(sides)
            model = model_for(('right','left'))
            q = np.zeros(15)
            q[-1] = .12
            endpoint = Knot(0, q, q*0, q*0)
            p = dict(zip(model.names, q))
            for side in sides:
                p[side+'0'] = .0006
            path = LoadedPath(NS(validate=curve), endpoint, p, model, sides,
                              n.return_session.context, LIMITS, DT, lambda: None)
            curve(path.points)
            for k in (path.anchor, path.points[path.split], path.points[-1]):
                np.testing.assert_equal(k.v, 0)
                np.testing.assert_equal(k.a, 0)
            for k in path.points:
                self.assertEqual(k.q[-1], .12)
            for side in sides:
                self.assertAlmostEqual(path.points[path.split].q[model.names.index(side+'2')], .0005)
            np.testing.assert_equal(path.points[-1].q, list(p.values()))
            with self.assertRaisesRegex(ValueError, 'DRIFT'):
                check_frozen(model, sides, dict(p, updown=.2), p, LIMITS)

    def test_bad_context_and_moving_endpoint(self):
        n = owner(('left',))
        ctx = n.return_session.context
        for wrong in [dict(protocol='v1'),dict(scene_id=''),dict(extraction={}),
                      dict(extraction={'left':dict(frame='base', delta_m=[0.,0.,1.])})]:
            with self.assertRaises(ValueError):
                request_context(dict(ctx, **wrong), n.sides, LIMITS)
        with self.assertRaisesRegex(ValueError, 'MOVING'):
            LoadedPath(None,Knot(0,np.zeros(7),np.ones(7),np.zeros(7)),{},None,n.sides,
                       ctx,LIMITS,DT,None)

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
        s.request = dict(s.context, task_id=n.task, p_id="p", model_id="m", stamp_ns=99)
        msg = dict(s.request, path_id="hash", stamp_ns=100, accepted=True, clear_until_ns=10**10)
        for wrong in [dict(task_id='old'), dict(path_id='old'), dict(stamp_ns=98),dict(p_id='old'),dict(scene_id='old')]:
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

    def test_wait_expiry_and_invalidation(self):
        node = owner(('right',))
        session = node.return_session
        session.request = dict(session.context, task_id=node.task, p_id="p", model_id="m", stamp_ns=99)
        msg = dict(session.request, state="READY", plan_id="plan", valid_until_ns=200, start_checked=True)
        session.expires = 300
        session.accept_carry(dict(msg, p_id='bad'))
        with self.assertRaisesRegex(ValueError, "CARRY_PLAN_TIMEOUT"):
            session.wait_for_plan(NS(sample=Mock(), stopped=lambda: True))
        session.accept_carry(msg)
        self.assertTrue(session.still_valid())
        node.now = lambda: 201
        self.assertFalse(session.still_valid())
        session.accept_carry(dict(msg,state="INVALIDATED"))
        self.assertTrue(session.abort.is_set())

    def test_policy_template_rejects_unset_parameters(self):
        template = Path(__file__).resolve().parents[2] / "return-to-p.template.json"
        with self.assertRaises(ValueError):
            ReturnLimits(**json.loads(template.read_text(encoding="utf8")))
        self.assertEqual(set(vars(LIMITS)), set(json.loads(template.read_text(encoding="utf8"))))
        with self.assertRaises(ValueError):
            ReturnLimits(**dict(vars(LIMITS), max_points=6))

    def test_exact_p_required_after_extraction(self):
        n = owner(('left',))
        model = model_for(('right','left'))
        q = np.zeros(15)
        p = dict(zip(model.names,q))
        model.chains['left'].fk_jacobian = lambda q:(np.eye(4), np.zeros((6,7)))
        with self.assertRaisesRegex(ValueError, "EXTRACTION_IK"):
            LoadedPath(NS(validate=curve),Knot(0,q,q,q),p,model,n.sides,
                       n.return_session.context,LIMITS,DT,lambda: None)

    def test_parallel_order_and_claim(self):
        for plans_first in (True, False):
            n = owner(('left','right'))
            model = model_for(n.sides)
            q = np.zeros(15)
            p = dict(zip(model.names,q))
            end = Knot(0,q,q,q)
            s = n.return_session
            messages = []
            n.send_carry = lambda raw: messages.append(json.loads(raw))
            s.start_carry(model,"model",p,p)
            path = LoadedPath(NS(validate=curve),end,p,model,n.sides,s.context,LIMITS,DT,lambda: None)
            proposal = dict(path.proposal(s.request), stamp_ns=100)
            s.path_id, s.requested_ns = proposal["path_id"], 100
            s.result["path_id"] = s.path_id
            def send(channel,data):
                if channel == "return_clearance":
                    s.accept_clearance(data)
                else:
                    s.accept_carry(data)
            gate = threading.Event()
            def plan(req):
                if not gate.wait(2):
                    raise TimeoutError()
                return "traj", 10**10
            bridge = MotionHandoff(n.task,n.now,send,plan,lambda req:10**10,lambda req,traj: True)
            self.addCleanup(bridge.close)
            future = bridge.submit(messages[0])
            self.assertIsNone(bridge.submit(dict(proposal,r_index=0),clearance=True))
            bridge.submit(proposal,clearance=True).result(2)
            self.assertTrue(s.clearance)
            if plans_first:
                gate.set()
                future.result(2)
                self.assertFalse(s.result["returned_to_p"])
            s.arrived({}, 100)
            if not plans_first:
                self.assertFalse(s.still_valid())
                gate.set()
                future.result(2)
            self.assertTrue(s.still_valid())
            result = dict(s.result, task_id=n.task, stamp_ns=100, side="both", status="SUCCEEDED",
                          left=dict(outcome="SUCTION_CONFIRMED"), right=dict(outcome="SUCTION_CONFIRMED"),
                          reason="RETURNED_TO_P_AND_HOLDING", handoff_ready=True)
            self.assertEqual(bridge.claim(result,lambda req,traj: True), "traj")
            self.assertIsNone(bridge.claim(result,lambda req,traj: True))

    @unittest.skipUnless(DualStreamRunner, "requires control stack")
    def test_rolling_return_single_and_dual(self):
        for sides in [('right',), ('left',), ('left','right')]:
            node = owner(sides)
            model = model_for(('right','left'))
            q = np.zeros(15)
            endpoint = Knot(0,q,q,q)
            current = dict(zip(model.names,q))
            p = dict(current)
            p[sides[0]+'0'] = .0005
            snap = dict(ros_time_ns=10**9, phase=0, state_age_s=0.,
                        controller=dict(epoch=7,last_sequence=0,last_result=0))
            def publish(window):
                self.assertTrue(window['final'])
                current.update(zip(model.names, window['points'][-1]['positions']))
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
            runner._return_loaded(NS(validate=curve), endpoint, model, 'model', p, node.return_session, lambda _: None)
            self.assertEqual(current, p)
            self.assertTrue(node.return_session.result['returned_to_p'])
            self.assertFalse(node.return_session.result['handoff_ready'])
            self.assertEqual(node.stage,'P_HOLDING')

    @unittest.skipUnless(DualExecution, 'requires ROS')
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
            n.return_session.still_valid = lambda: True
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
