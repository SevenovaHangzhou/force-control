"""Command-free RPZ/Mink replay. Reads one session and writes only JSON lines on stdout."""
from argparse import ArgumentParser
import json
from pathlib import Path
import time

import numpy as np
from admittance_pipeline.pump_notch import PumpNotch


def load_session(folder):
    import yaml
    from integ_operator_web.cartesian.real_model import ArtifactMink
    from integ_operator_web.cartesian.real_collision import CollisionPolicy
    from integ_operator_web.cartesian.model import Chain
    from integ_operator_web.cartesian.runtime import load_settings
    from admittance_pipeline.servo_shadow import ServoShadow
    from admittance_pipeline.mink_servo import ArmMink
    from admittance_pipeline.paired_rpz import PairedRPZ
    from admittance_pipeline.net_input import check_profile
    from check_rpz_arm_policy import pressure_axis

    def read(name):
        return json.loads((folder/name).read_text(encoding='utf-8'))
    xml = (folder/'model.urdf').read_text(encoding='utf-8')
    settings = load_settings(folder/'jog.yaml')
    meshes = (folder/'meshes').resolve()

    def mesh_lookup(name):
        path = (meshes/name).resolve()
        if path.is_relative_to(meshes) and path.is_file():
            return path
        raise ValueError('INVALID_MESH_PATH')

    if not settings['collision']:
        raise ValueError('MISSING_COLLISION_POLICY')
    model = ArtifactMink(xml, read('parameters.json'), settings=settings, mesh_lookup=mesh_lookup,
                         collision_policy=CollisionPolicy(**settings['collision']))
    profile = read('session.json')
    def build(side, config):
        params = yaml.safe_load((folder/(side+'.yaml')).read_text(encoding='utf-8'))['/**']['ros__parameters']
        check_profile(side, params)
        pressure_axis(params)
        sensor = Chain(xml, params['reference_frame'], params['input_frame'], margin=0.)
        solver = ArmMink(model,params,sensor,config['settings'],side=side)
        return ServoShadow(solver,config['binding'],profile['p'],profile['start_ns'])
    side=profile.get('side','right')
    if side in ('left','right'):
        return build(side,profile)
    if side!='both':
        raise ValueError('BAD_GROUP')
    return PairedRPZ(build('left',profile['left']), build('right',profile['right']),
                     task_kind=profile['task_kind'],max_skew_ns=profile['max_skew_ns'])


def replay(session, event):
    from admittance_pipeline.paired_rpz import PairedRPZ
    kind, now = event['event'], event['now_ns']
    if isinstance(session,PairedRPZ):
        if kind == 'FRAME':
            return session.frame(event['snapshots'],event['permits'],now)
        if kind == 'HOLD_ACK':
            return session.confirm_hold(event['ack'], now)
        result=session.tick(now,feedback_ok=event['feedback_ok'],permit_ok=event['permit_ok'],
                            cancel=kind=='CANCEL',suction_lost=kind=='SUCTION_LOST')
        if result or kind=='TICK':
            return result or session.record('WATCH')
        if kind == 'STOP_ACK':
            return session.finish(event['ack'],event['trace'],event['held'],event['capacity'])
        if kind == 'CHECK_Q':
            return session.fixed_p_candidate()
        side=event['side']
        if side not in session.arms or any(event.get(k)!=v for k,v in session.arms[side].identity.items()):
            return session.record('REJECTED',reason='WRONG_SESSION')
        return session.side_event(side,kind)
    if kind == 'FRAME':
        return session.from_rpz(event['snapshot'],event['permit'],now)
    if kind not in ('TICK','CANCEL','SUCTION_LOST') and not all(
            event.get(k)==v for k,v in session.identity.items()):
        return session.record('REJECTED',reason='WRONG_SESSION')
    result = session.tick(now,feedback_ok=event['feedback_ok'],permit_ok=event['permit_ok'],
                          cancel=kind=='CANCEL',suction_lost=kind=='SUCTION_LOST')
    if result is not None:
        return result
    if kind == 'TICK':
        return session.record('WATCH',state=session.state)
    if kind == 'STOP_ACK':
        session.finish(event['ack'],event['trace'],event['held'],event['capacity'])
        return session.record('HOLD')
    if kind == 'CHECK_Q':
        return session.fixed_p_candidate()
    if kind in ('CONTACT','SEATED','SUCTION_CONFIRMED','BOX_NOT_FOUND'):
        return session.process_event(kind)
    raise ValueError('UNKNOWN_EVENT')


def synthetic(count,side='right'):
    from admittance_pipeline.paired_rpz import PairedRPZ
    from fixture import arm_fixture, make_model
    model=make_model()
    arms={s:arm_fixture(model,s) for s in (('left','right') if side=='both' else (side,))}
    r=next(iter(arms.values()))
    session=(PairedRPZ(arms['left'].session,arms['right'].session,task_kind='independent_boxes',
                       max_skew_ns=25_000_000) if side=='both' else r.session)
    costs = []
    for i in range(count+20):
        shift = i*20_000_000
        stamp = r.frame['source_ns']+shift
        status = dict(session='1',source_stamp_ns=stamp,pose_stamp_ns=stamp,phase='ALIGNING',
            reason='ALIGNING',output_valid='true',pose_synchronized='true',contact_reported='true',
            last_output_stamp_ns=stamp,expires_at_ns=stamp+100_000_000,bias_owner='r6',
            forward_velocity_mps=.01*np.cos(i*.1),angular_velocity_roll=.01*np.sin(i*.1),
            angular_velocity_pitch=0.,angular_velocity_yaw=0.)
        snapshots={s:dict(arm.frame,status=dict(status,session=arm.session.identity['source_session_id']),
                          joint_stamp_ns=stamp,sample_counter=i+1) for s,arm in arms.items()}
        permits={s:dict(arm.permit,permit_id=f'offline-{s}-{i+1}',sequence=i+1,from_ns=stamp,
                        until_ns=stamp+110_000_000) for s,arm in arms.items()}
        frame=dict(event='FRAME',now_ns=r.now+shift)
        if side=='both':
            frame.update(snapshots=snapshots,permits=permits)
        else:
            frame.update(snapshot=snapshots[side],permit=permits[side])
        start=time.perf_counter_ns()
        out = replay(session,frame)
        elapsed=(time.perf_counter_ns()-start)/1000
        if out['event'] != 'TARGET':
            raise RuntimeError(out)
        if i>=20:
            row=out['arms']['right'] if side=='both' else out
            costs.append((row['solve_us'],row['check_us'],elapsed))
    end = r.now+shift+1
    for s,arm in arms.items():
        status = dict(arm.session.identity,feedback_ok=True,permit_ok=True,side=s)
        stop = replay(session,dict(event='SEATED',now_ns=end,**status))
    late = replay(session,dict(frame,now_ns=end+1))
    if stop['event']!='STOP' or late['event']!='STOP_LATCHED':
        raise RuntimeError('STOP_NOT_LATCHED')
    return dict(shadow_only=True,samples=count,side=side,axes=15,active=7*len(arms),stop=stop['reason'],
                over_20ms=int(np.sum(np.asarray(costs)[:,2]>20000)),
                columns=['mink_qp_us','postcheck_us','adapter_total_us'],
                percentiles=['p50','p95','p99','max'],
                values=np.percentile(costs,[50,95,99,100],axis=0).round(2).tolist())


def main():
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('--side',choices=['left','right','both'],default='right',help='Synthetic arm group')
    group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--synthetic',type=int,metavar='COUNT')
    group.add_argument('--session',type=Path,metavar='DIRECTORY')
    group.add_argument('--pump',type=Path,metavar='DIRECTORY')
    args=parser.parse_args()
    if args.synthetic is not None:
        if not 1<=args.synthetic<=100000:
            parser.error('COUNT must be in 1..100000')
        print(json.dumps(synthetic(args.synthetic,args.side),allow_nan=False))
        return
    if args.pump:
        notch=PumpNotch(**json.loads((args.pump/'filter.json').read_text()))
        with (args.pump/'wrench.jsonl').open() as stream:
            for line in stream:
                row=json.loads(line)
                signal=notch.sample(**row)
                print(json.dumps(dict(stamp_ns=row['stamp_ns'],sample_counter=row.get('sample_counter'),
                                      reset_reason=signal.reset_reason,raw=signal.raw,control=signal.control,
                                      frequency_hz=signal.frequency_hz,shadow_only=True),allow_nan=False))
        return
    session=load_session(args.session)
    with (args.session/'events.jsonl').open() as stream:
        for line in stream:
            print(json.dumps(replay(session,json.loads(line)),allow_nan=False))


if __name__=='__main__':
    main()
