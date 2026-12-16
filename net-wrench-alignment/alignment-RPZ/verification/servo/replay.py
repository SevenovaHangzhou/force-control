"""Command-free RPZ/Mink replay. Reads one session and writes only JSON lines on stdout."""
from argparse import ArgumentParser
import json
from pathlib import Path
import time

import numpy as np
import yaml
from integ_operator_web.cartesian.real_model import ArtifactMink
from integ_operator_web.cartesian.real_collision import CollisionPolicy
from integ_operator_web.cartesian.model import Chain
from integ_operator_web.cartesian.runtime import load_settings
from admittance_pipeline.servo_shadow import ServoShadow
from admittance_pipeline.mink_servo import RightMink
from admittance_pipeline.pump_notch import PumpNotch
from admittance_pipeline.net_input import check_profile
from check_rpz_arm_policy import pressure_axis


def load_session(folder):
    def read(name):
        return json.loads((folder/name).read_text(encoding='utf-8'))
    xml = (folder/'model.urdf').read_text(encoding='utf-8')
    params = yaml.safe_load((folder/'right.yaml').read_text(encoding='utf-8'))['/**']['ros__parameters']
    check_profile('right', params)
    pressure_axis(params)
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
    sensor = Chain(xml, params['reference_frame'], params['input_frame'], margin=0.)
    profile = read('session.json')
    solver = RightMink(model,params,sensor,profile['settings'])
    return ServoShadow(solver,profile['binding'],profile['p'],profile['start_ns'])


def replay(session, event):
    kind, now = event['event'], event['now_ns']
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


def synthetic(count):
    from fixture import rig
    r = rig()
    costs = []
    for i in range(count+20):
        shift = i*20_000_000
        stamp = r.frame['source_ns']+shift
        status = dict(session='1',source_stamp_ns=stamp,pose_stamp_ns=stamp,phase='ALIGNING',
            reason='ALIGNING',output_valid='true',pose_synchronized='true',contact_reported='true',
            last_output_stamp_ns=stamp,expires_at_ns=stamp+100_000_000,bias_owner='r6',
            forward_velocity_mps=.01*np.cos(i*.1),angular_velocity_roll=.01*np.sin(i*.1),
            angular_velocity_pitch=0.,angular_velocity_yaw=0.)
        snapshot = dict(r.frame,status=status,joint_stamp_ns=stamp,sample_counter=i+1)
        permit = dict(r.permit,permit_id=f'offline-{i+1}',sequence=i+1,from_ns=stamp,
                      until_ns=stamp+110_000_000)
        start=time.perf_counter_ns()
        out = replay(r.session,dict(event='FRAME',now_ns=r.now+shift,snapshot=snapshot,permit=permit))
        elapsed=(time.perf_counter_ns()-start)/1000
        if out['event'] != 'TARGET':
            raise RuntimeError(out)
        if i>=20:
            costs.append((out['solve_us'],out['check_us'],elapsed))
    end = r.now+shift+1
    status = dict(r.session.identity,feedback_ok=True,permit_ok=True)
    stop = replay(r.session,dict(event='SEATED',now_ns=end,**status))
    late = replay(r.session,dict(event='FRAME',now_ns=end+1,snapshot=snapshot,permit=permit))
    if stop['event']!='STOP' or late['event']!='STOP_LATCHED':
        raise RuntimeError('STOP_NOT_LATCHED')
    return dict(shadow_only=True,samples=count,axes=15,active=7,stop=stop['reason'],
                over_20ms=int(np.sum(np.asarray(costs)[:,2]>20000)),
                columns=['mink_qp_us','postcheck_us','adapter_total_us'],
                percentiles=['p50','p95','p99','max'],
                values=np.percentile(costs,[50,95,99,100],axis=0).round(2).tolist())


def main():
    parser=ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--synthetic',type=int,metavar='COUNT')
    group.add_argument('--session',type=Path,metavar='DIRECTORY')
    group.add_argument('--pump',type=Path,metavar='DIRECTORY')
    args=parser.parse_args()
    if args.synthetic is not None:
        if not 1<=args.synthetic<=100000:
            parser.error('COUNT must be in 1..100000')
        print(json.dumps(synthetic(args.synthetic),allow_nan=False))
        return
    if args.pump:
        notch=PumpNotch(**json.loads((args.pump/'filter.json').read_text()))
        with (args.pump/'wrench.jsonl').open() as stream:
            for line in stream:
                row=json.loads(line)
                signal=notch.sample(**row)
                print(json.dumps(dict(stamp_ns=row['stamp_ns'],raw=signal.raw,control=signal.control,
                                      frequency_hz=signal.frequency_hz,shadow_only=True),allow_nan=False))
        return
    session=load_session(args.session)
    with (args.session/'events.jsonl').open() as stream:
        for line in stream:
            print(json.dumps(replay(session,json.loads(line)),allow_nan=False))


if __name__=='__main__':
    main()
