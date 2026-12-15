"""Reproducible offline comparison. All geometry and loads below are synthetic."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from prepare import RT, RPZ, ROOT, SERIAL, make_arm, prepare
from render_a10 import render
from admittance_pipeline.configuration import load
from admittance_pipeline.contracts import validate, from_message
from rpz_stream_math import project


def fixture(folder):
    parts = ['<robot name="fixture"><link name="base_footprint"/>']
    def joint(name, parent, child, xyz, rpy, axis=None):
        kind = 'revolute' if axis else 'fixed'
        parts.append(f'<link name="{child}"/><joint name="{name}" type="{kind}">'
                     f'<parent link="{parent}"/><child link="{child}"/>'
                     f'<origin xyz="{xyz}" rpy="{rpy}"/>')
        if axis:
            parts.append(f'<axis xyz="{axis}"/><limit lower="-3" upper="3" velocity="3" effort="1"/>')
        parts.append('</joint>')
    joint('base','base_footprint','arm_carriage','0 0 0',f'{np.pi} 0 0')
    sides, support = {}, {}
    for side, ring, sign in [('left',18,1), ('right',26,-1)]:
        parent = 'arm_carriage'
        names = []
        for i, axis in enumerate(('0 0 1','0 1 0','1 0 0','0 1 0','0 0 1','1 0 0','0 1 0'),1):
            name, child = f'{side}_joint{i}', f'{side}_link{i}'
            joint(name,parent,child, '.08 .01 .025','0 .01 0',axis)
            parent=child
            names.append(name)
        half = sign*np.pi/2
        joint(side+'_tool',parent,side+'_tool_link','0 0 .0987',f'{half} 0 0')
        joint(side+'_ft',side+'_tool_link',side+'_ft_sensor_link',f'0 {-sign*.0072} 0',f'{-half} 0 0')
        joint(side+'_tcp',parent,side+'_tool0','0 0 .2087',f'0 0 {-np.pi/2}')
        anchors = np.array([[0.]*17, [2.]*17])
        sides[side]=dict(joint_names=names,sensor_name=side+'_wrist',ring_position=ring,
            sensor_frame=side+'_ft_sensor_link',sensor_serial=SERIAL[side],tool_version='A10',
            suction_cups=10,raw_units_per_N_Nm=[10000.]*6,
            model=dict(kind='physical',training_anchors=anchors.tolist(),
                       physical=dict(first_moment=[.02,-.01,.12],mass=3.,bias=[.2,-.1,.5,.01,.03,-.05])))
        support[side]=dict(anchors_17d=anchors.tolist(),joint_anchors_rad=[[0.]*7,[2.]*7],
                           feature_distance_limit=float(np.linalg.norm(anchors[1])),joint_max_distance_limit_rad=2.)
    xml=folder/'model.urdf'
    xml.write_text(''.join(parts)+'</robot>')
    sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    bundle=folder/'compensation.json'
    bundle.write_text(json.dumps(dict(schema='la77-static-six-axis-compensation-v1',
        assembly_id='offline-test', model_sha256=sha(xml),base_frame='base_footprint',sides=sides,
        session_zero=dict(boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                          window_last_ns=time.time_ns(),source='runtime-log.offline'))))
    (folder/'coverage.json').write_text(json.dumps(dict(schema='la77-empirical-coverage-v1',
        force_error_guaranteed=False,bundle_sha256=sha(bundle),model_sha256=sha(xml),sides=support)))
    render(bundle,xml,folder/'active',str(folder))
    return prepare(folder,xml,folder/'active',RT)


def compare(root, exe, count):
    comp, _, arms = fixture(root)
    rng=np.random.default_rng(1234)
    for cfg in arms:
        side=cfg['side']
        tag='-left' if side=='left' else ''
        core=load(root/'active'/f'pipeline-r2{tag}-20.json')[1][side]
        params=yaml.safe_load(Path(cfg['params_file']).read_text())['/**']['ros__parameters']
        q=rng.uniform(-.7,.7,(count,7))
        positions={name:q[:,i] for i,name in enumerate(cfg['names'])}
        gravity=comp.gravity[side].gravity(positions)
        force=rng.uniform(-1,1,(count,6))*[5,5,15,1,1,1]
        raw=np.rint(10000*(comp.predict(side,gravity,q)+force))
        net=comp.compensate(side,raw,positions)[0]
        velocity=rng.uniform(-.009,.009,(count,3))
        inputs=np.column_stack([velocity,np.zeros(count),q,raw])
        config=root/'arm.json'
        config.write_text(json.dumps(cfg,allow_nan=False))
        stream=''.join(' '.join(map(str,x))+'\n' for x in inputs)
        run=subprocess.run([exe,config],input=stream,text=True,capture_output=True)
        if run.returncode:
            raise RuntimeError(run.stderr)
        outputs=run.stdout.splitlines()
        assert len(outputs)==count
        rejected=0
        original, cached, times, errors = [], [], [], []
        for i,line in enumerate(outputs):
            stamp=10**9+i*20_000_000
            values=dict(source_stamp_ns=stamp,pose_stamp_ns=stamp,session=1,phase='ALIGNING',
                reason='ALIGNING',output_valid='true',pose_synchronized='true',
                last_output_stamp_ns=stamp,expires_at_ns=stamp+round(params['command_ttl_ms']*1e6),
                angular_velocity_roll=velocity[i,1],angular_velocity_pitch=velocity[i,2],
                angular_velocity_yaw=0.,forward_velocity_mps=velocity[i,0])
            a=time.perf_counter_ns()
            try:
                r=project(core,params,values,q[i],net[i],i,stamp+1_000_000)
            except ValueError as exc:
                if str(exc) != 'SINGULARITY' or line != 'SINGULARITY':
                    raise
                rejected+=1
                continue
            b=time.perf_counter_ns()
            snap=from_message(r)
            validate(snap,core,stamp+2_000_000)
            c=time.perf_counter_ns()
            validate(snap,core,stamp+3_000_000)
            validate(snap,core,stamp+4_000_000)
            d=time.perf_counter_ns()
            validate(r,core,stamp+3_000_000)
            validate(r,core,stamp+4_000_000)
            e=time.perf_counter_ns()
            original.append(e-d); cached.append(d-c); times.append(b-a)
            assert line != 'SINGULARITY'
            row=np.fromstring(line,sep=' ')
            expected=np.r_[net[i],r.q1,r.qdot1,r.anchor_xyz,r.target_xyz,r.delta_xyz,r.delta_rpy,
                           r.linear_velocity,r.angular_velocity,r.net_wrench,r.requested_twist]
            errors.append(float(np.max(abs(expected-row[:-8]))))
            for quat, chunk in [(r.anchor_quaternion,row[-8:-4]),(r.target_quaternion,row[-4:])]:
                errors.append(float((Rotation.from_quat(quat).inv()*Rotation.from_quat(chunk)).magnitude()))
        assert max(errors)<1e-9, max(errors)
        for target, now in [(snap,stamp+10**9), (snap._replace(q1=(1.,)*7),stamp+1)]:
            try:
                validate(target,core,now)
            except ValueError:
                continue
            raise AssertionError('stale or altered target was accepted')
        stats=lambda data:(np.percentile(data,[50,99])/1000).round(3).tolist()
        print(side,count,'matched rejections',rejected,'max error',max(errors),'us p50/p99: python project',stats(times),
              'native evaluate+project',run.stderr.strip(),'2 full checks',stats(original),
              '2 cached checks',stats(cached))


if __name__=='__main__':
    with tempfile.TemporaryDirectory() as directory:
        compare(Path(directory),sys.argv[1],int(sys.argv[2]) if len(sys.argv)>2 else 500)
