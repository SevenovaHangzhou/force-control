"""No ROS context. Real Mink/DAQP, synthetic geometry and virtual clocks."""
import math
from unittest import TestCase, main
from unittest.mock import patch

import numpy as np

from fixture import rig
from admittance_pipeline.pump_notch import PumpNotch


def sample(r, step=1, **overrides):
    stamp = r.frame['source_ns'] + (step-1)*20_000_000
    status = dict(source_stamp_ns=str(stamp),pose_stamp_ns=str(stamp),session='1',sequence='1',
                  phase='SEARCHING', reason='ALIGNING', output_valid='true', pose_synchronized='true',
                  last_output_stamp_ns=str(stamp), expires_at_ns=str(stamp+100_000_000),
                  angular_velocity_roll='0.',angular_velocity_pitch='0.',angular_velocity_yaw='0.',
                  forward_velocity_mps='.01',bias_owner='r6',contact_reported='false')
    status.update(overrides)
    return dict(r.frame, status=status, sample_counter=step, joint_stamp_ns=stamp)


def trace(r):
    pos = [r.session.p[n] for n in r.solver.names]
    rows = [dict(written=True,write_sequence=i,relative_ns=(i-1)*1_000_000,q=pos.copy(),v=[0.]*15)
            for i in (1,2,3)]
    ack = dict(r.session.identity,request_id=r.session.stop_event['request_id'],
               measured_stopped=True,command_held=True,trace_id='t',last_write_sequence=3,
               measured_q=pos.copy())
    return ack,dict(r.session.identity,trace_id='t',samples=rows,complete=True,
                    final=True,joint_names=r.solver.names)


class TestMink(TestCase):
    def test_motion_bound_fast_path_and_curve_fallback(self):
        for separation in (.4, .1101):
            r=rig(separation)
            source=r.solver.model.collision
            with patch.object(source,'check_curve',wraps=source.check_curve) as check:
                first=r.session.from_rpz(sample(r,forward_velocity_mps='-.01'),r.permit,r.now)
                self.assertEqual(first['event'],'TARGET')
                self.assertEqual(check.called,separation==.1101)
            reference=rig(separation)
            reference.solver.single.pair_motion=None
            full=reference.session.from_rpz(sample(reference,forward_velocity_mps='-.01'),
                                            reference.permit,reference.now)
            self.assertEqual(first['velocity_rad_s'],full['velocity_rad_s'])

    def test_foreign_stale_and_expired_frames_never_extend_validity(self):
        r=rig()
        self.assertEqual(r.session.from_rpz(sample(r),r.permit,r.now)['event'],'TARGET')
        before=(r.session.seq,r.session.until)
        for candidate in (sample(r,2,session='old'),sample(r),sample(r,2),
                          dict(sample(r,2),scene_id='stale')):
            self.assertEqual(r.session.from_rpz(candidate,r.permit,r.now+1)['event'],'REJECTED')
            self.assertEqual((r.session.seq,r.session.until),before)
        self.assertEqual(r.session.from_rpz(sample(r,2),r.permit,r.session.until)['reason'],'TARGET_EXPIRED')

    def test_reject_mismatched_feedback_bad_axes_and_invalid_current_source(self):
        for diff in (dict(joint_stamp_ns=123),dict(valid=False),dict(joint_names=['other']*15)):
            r=rig()
            event=r.session.from_rpz(dict(sample(r),**diff),r.permit,r.now)
            self.assertEqual(event['event'],'STOP')
            self.assertEqual(r.session.state,'FAULT')

    def test_no_target_before_fresh_measurement_or_after_hold(self):
        r=rig()
        self.assertEqual(r.session.from_rpz(sample(r,reason='WAIT_NEW_SAMPLE'),r.permit,r.now)['event'],
                         'NO_NEW_SAMPLE')
        event = r.session.from_rpz(sample(r,seated_reported='true',contact_reported='true'),
                                   r.permit,r.now)
        self.assertEqual((event['event'],event['reason']),('STOP','SEATED'))
        self.assertEqual(r.session.from_rpz(sample(r,2),r.permit,r.now)['event'],'STOP_LATCHED')

    def test_single_solve_offset_and_projection(self):
        r=rig()
        import mink
        with patch.object(mink,'solve_ik',wraps=mink.solve_ik) as solve:
            out=r.session.from_rpz(sample(r,phase='ALIGNING',angular_velocity_roll='.01'),r.permit,r.now)
        self.assertEqual(out['event'],'TARGET',out)
        self.assertEqual(solve.call_count,1)
        self.assertEqual(len(out['velocity_rad_s']),7)
        self.assertEqual(len(r.solver.frozen),8)
        np.testing.assert_allclose(out['achieved_cup'][:3],[0.,.01,0.],atol=2e-5)
        self.assertGreater(abs(out['requested_tcp'][1]-.01),.0005)
        np.testing.assert_allclose(out['q1'], np.array(out['q0'])+.02*np.array(out['velocity_rad_s']))

    def test_real_collision_bound(self):
        for gap in (.4,.1101,.105):
            r=rig(gap)
            out=r.session.from_rpz(sample(r),r.permit,r.now)
            if gap==.105:
                self.assertEqual(out['event'],'STOP')
                self.assertEqual(r.session.state,'FAULT')
            elif gap==.4:
                self.assertAlmostEqual(out['achieved_cup'][1],.01,places=5)
            else:
                self.assertLess(out['achieved_cup'][1],.001)
                self.assertGreater(out['achieved_cup'][1],0.)

    def test_wrong_layout_or_held_axis(self):
        with self.assertRaisesRegex(ValueError,'LAYOUT'):
            rig(lift=False)
        r=rig()
        row=sample(r)
        row['positions']=dict(row['positions'],lift=.03)
        self.assertEqual(r.session.from_rpz(row,r.permit,r.now)['reason'],'SERVO_HELD_AXIS_DRIFT')

    def test_deadband_is_not_stop(self):
        r=rig()
        out=r.session.from_rpz(sample(r),r.permit,r.now)
        self.assertEqual(out['valid_until_ns'],r.permit['until_ns']-r.permit['brake_ns'])
        deadline=r.session.until
        self.assertEqual(r.session.from_rpz(sample(r),r.permit,r.now+1)['event'],'REJECTED')
        self.assertEqual(deadline,r.session.until)
        row=sample(r,2,output_valid='false',forward_velocity_mps='0.',expires_at_ns='0')
        second=r.session.from_rpz(row,dict(r.permit,permit_id='p2',sequence=2),r.now+20_000_000)
        self.assertEqual(second['event'],'TARGET',second)
        np.testing.assert_allclose(second['velocity_rad_s'],0.,atol=1e-9)
        self.assertEqual(second['permit_id'],'p2')
        self.assertEqual(r.session.state,'TRACKING')

    def test_permit_and_clock(self):
        for changes in [dict(sequence=99),dict(epoch=8),dict(scene_id='other'),dict(valid=False),
                        dict(until_ns=1_035_000_000),dict(upper_rad_s=[0.]*7)]:
            r=rig()
            result=r.session.from_rpz(sample(r),dict(r.permit,**changes),r.now)
            self.assertEqual(result['event'],'STOP',changes)
            self.assertEqual(r.session.state,'FAULT')
        r=rig()
        self.assertEqual(r.session.project(r.frame,r.permit,r.now,elapsed_ns=75_000_000)['reason'],
                         'EXPIRED_AFTER_SOLVE')

    def test_independent_watchdog(self):
        for kind in ('expired','clock','feedback','loss','revoked'):
            r=rig()
            r.session.from_rpz(sample(r),r.permit,r.now)
            now={'expired':r.session.until,'clock':r.now-1}.get(kind,r.now+1)
            event=r.session.tick(now,feedback_ok=kind!='feedback',permit_ok=kind!='revoked',
                                 suction_lost=kind=='loss')
            self.assertEqual(event['event'],'STOP')
            self.assertEqual(r.session.from_rpz(sample(r,2),r.permit,r.now+2)['event'],'STOP_LATCHED')

    def test_early_suction_and_seat_both_orders(self):
        for first in ('SEATED','SUCTION_CONFIRMED'):
            r=rig()
            self.assertEqual(r.session.process_event('SUCTION_CONFIRMED')['event'],'REJECTED')
            r.session.process_event('CONTACT')
            self.assertEqual(r.session.process_event(first)['event'],'STOP')
            self.assertEqual(r.session.from_rpz(sample(r),r.permit,r.now)['event'],'STOP_LATCHED')
            ack,record=trace(r)
            r.session.finish(ack,record,r.session.p,20)
            if first=='SEATED':
                with self.assertRaisesRegex(ValueError,'SUCTION_AND_HOLD'):
                    r.session.fixed_p_candidate()
                self.assertEqual(r.session.process_event('SUCTION_CONFIRMED')['event'],'STOP_LATCHED')
            out=r.session.fixed_p_candidate()
            self.assertEqual(out['protocol'],'fixed-p/2')
            self.assertFalse(out['handoff_ready'])

    def test_bad_trace_or_stop_ack(self):
        for kind in ('missing','moving','stale','wrong_anchor','overflow','unwritten','feedback'):
            r=rig()
            r.session.process_event('CONTACT')
            r.session.process_event('SUCTION_CONFIRMED')
            ack,record=trace(r)
            if kind=='missing': record['samples'].pop(1)
            if kind=='moving': record['samples'][-1]['v'][0]=.01
            if kind=='stale': ack['epoch']=2
            if kind=='wrong_anchor': record['samples'][-1]['q'][0]=.02
            if kind=='unwritten': record['samples'][1]['written']=False
            if kind=='feedback': ack['measured_q'][0]+=.02
            with self.assertRaises(ValueError):
                r.session.finish(ack,record,r.session.p,2 if kind=='overflow' else 20)
            with self.assertRaises(ValueError):
                r.session.fixed_p_candidate()


class TestPump(TestCase):
    def test_drift_contact_and_gap(self):
        f=PumpNotch(rate_hz=500,band_hz=[20,100],quality=8,window=250,hop=50,
                    min_peak_fraction=.35,max_jitter_s=.0001)
        samples=[]
        for i in range(2000):
            x=6*math.sin(2*math.pi*(50 if i<750 else 72)*i/500)+(15.3 if i>=1500 else 0.)
            y=f.sample((i+1)*2_000_000,[0,0,x,0,0,0],pump_on=True,contact=i>=1500)
            self.assertEqual(y.raw[2],x)
            samples.append(y)
        self.assertEqual(samples[600].frequency_hz,50.)
        self.assertEqual(samples[-1].frequency_hz,72.)
        self.assertLess(np.std([s.control[2] for s in samples[1250:1500]]),.01)
        self.assertAlmostEqual(np.mean([s.control[2] for s in samples[1500:]]),15.3,delta=.05)
        gap=f.sample(4_100_000_000,[0,0,25,0,0,0],pump_on=True,contact=True)
        self.assertEqual(gap.control,gap.raw)
        self.assertIsNone(gap.frequency_hz)


if __name__=='__main__':
    main()
