"""Single left/right and independent-load paired RPZ checks with real Mink."""
from unittest import TestCase, main
from unittest.mock import patch

import mink
import numpy as np

from admittance_pipeline.paired_rpz import PairedRPZ
from fixture import arm_fixture, make_model
from test_servo import sample


class TestPaired(TestCase):
    def setUp(self):
        model = make_model()
        self.arms = {s:arm_fixture(model,s) for s in ('left','right')}
        self.pair = self.build('independent_boxes')
        self.now = self.arms['left'].now

    def build(self,kind):
        return PairedRPZ(*(a.session for a in self.arms.values()),
                         task_kind=kind,max_skew_ns=5_000_000)

    def inputs(self, step=1):
        frames = {s:sample(a,step,session=a.session.identity['source_session_id'],
                           phase='ALIGNING',contact_reported='true',
                           forward_velocity_mps='-.01' if s=='left' else '.01')
                  for s,a in self.arms.items()}
        permits = {s:dict(a.permit,permit_id=s+str(step),sequence=step) for s,a in self.arms.items()}
        return frames, permits

    def test_left_only(self):
        frames,permits=self.inputs()
        result=self.arms['left'].session.from_rpz(frames['left'],permits['left'],self.now)
        self.assertEqual(result['event'],'TARGET')
        self.assertEqual(len(result['joint_names']),7)
        self.assertTrue(all(j.startswith('left_') for j in result['joint_names']))
        self.assertAlmostEqual(result['achieved_cup'][1],-.01,places=5)

    def test_one_joint_solve_and_tightest_deadline(self):
        frames,permits=self.inputs()
        permits['left']['until_ns']-=5_000_000
        with patch.object(mink,'solve_ik',wraps=mink.solve_ik) as solve:
            result=self.pair.frame(frames,permits,self.now)
        self.assertEqual(result['event'],'TARGET',result)
        self.assertEqual(solve.call_count,1)
        self.assertEqual(len(solve.call_args.args[1]),2)
        self.assertEqual(len(self.pair.group.frozen),1)
        self.assertEqual(result['valid_until_ns'],1_075_000_000)
        names = [n for n in self.pair.group.model.names if n!='lift']
        self.assertEqual(result['joint_names'],names)
        self.assertEqual(len(result['velocity_rad_s']),14)
        for s in self.arms:
            self.assertAlmostEqual(result['arms'][s]['achieved_cup'][1],
                                   -.01 if s=='left' else .01,places=5)
        self.assertEqual(self.pair.frame(frames,permits,self.now)['event'],'REJECTED')
        self.assertEqual(self.pair.seq,1)

    def test_shared_load_not_two_independent_targets(self):
        with self.assertRaisesRegex(ValueError,'COUPLED_LOAD_POLICY_REQUIRED'):
            self.build('shared_box')

    def test_wrong_session_does_not_advance_either_side(self):
        frames,permits=self.inputs()
        frames['right']['status']['session']='wrong'
        self.assertEqual(self.pair.frame(frames,permits,self.now)['event'],'REJECTED')
        self.assertTrue(all(a.session.seq==0 for a in self.arms.values()))
        result=self.pair.frame(*self.inputs(),self.now)
        self.assertEqual(result['event'],'TARGET')

    def test_skew_stops_entire_group(self):
        frames,permits=self.inputs()
        for key in ('source_stamp_ns','pose_stamp_ns','last_output_stamp_ns','expires_at_ns'):
            frames['left']['status'][key] = int(frames['left']['status'][key])+6_000_000
        frames['left']['joint_stamp_ns']+=6_000_000
        result=self.pair.frame(frames, permits, self.now+2_000_000)
        self.assertEqual(result['reason'],'PAIR_TIME_SKEW')
        self.assertEqual(self.pair.frame(*self.inputs(), self.now+4_000_000)['event'],'STOP_LATCHED')

    def test_left_holds(self):
        self.hold('left')

    def test_right_holds(self):
        self.hold('right')

    def hold(self, side):
        self.assertEqual(self.pair.frame(*self.inputs(),self.now)['event'],'TARGET')
        req=self.pair.side_event(side,'SEATED')
        self.assertEqual(req['event'],'SIDE_HOLD')
        a=self.arms[side]
        ack=dict(a.session.identity,arm=side,request_id=req['request_id'],command_held=True,
                 measured_stopped=True,q=a.frame['anchor'],measured_q=a.frame['anchor'])
        self.assertEqual(self.pair.confirm_hold(dict(ack,epoch=4))['event'],'REJECTED')
        frames,permits=self.inputs(2)
        frames[side]['status']['in_hold_window']='true'
        self.assertEqual(self.pair.frame(frames,permits,self.now+20_000_000)['event'],'SIDE_HOLD')
        self.assertEqual(self.pair.confirm_hold(ack)['event'],'SIDE_HELD')
        result=self.pair.frame(frames,permits,self.now+20_000_000)
        self.assertEqual(result['event'],'TARGET',result)
        self.assertEqual(result['held_sides'],[side])
        rates=dict(zip(result['joint_names'],result['velocity_rad_s']))
        self.assertTrue(all(rates[n]==0. for n in a.solver.chain.names))
        self.assertGreater(np.linalg.norm(result['velocity_rad_s']),.001)
        before=self.pair.until
        later,new_permits=self.inputs(3)
        later[side]=frames[side]
        new_permits[side]=permits[side]
        duplicate=self.pair.frame(later,new_permits,self.now+40_000_000)
        self.assertEqual(duplicate['reason'],'HELD_SOURCE_REPLAY')
        self.assertEqual(self.pair.until,before)
        self.assertEqual(self.pair.tick(self.now+41_000_000,feedback_ok=True,
                         permit_ok=True,suction_lost=True)['event'],'STOP')
        self.assertEqual(self.pair.frame(frames,permits,self.now+42_000_000)['event'],'STOP_LATCHED')

    def test_bad_permit_returns_no_partial_target(self):
        frames,permits=self.inputs()
        permits['right']['valid']=False
        result=self.pair.frame(frames,permits,self.now)
        self.assertEqual(result['event'],'STOP')
        self.assertNotIn('velocity_rad_s',result)
        self.assertEqual(self.arms['left'].session.seq,0)

    def test_expire_even_on_foreign_frames(self):
        target=self.pair.frame(*self.inputs(),self.now)
        frames,permits=self.inputs(2)
        frames['right']['epoch']=4
        event=self.pair.frame(frames,permits,target['valid_until_ns'])
        self.assertEqual((event['event'],event['reason']),('STOP','PAIR_EXPIRED'))


if __name__=='__main__':
    main()
