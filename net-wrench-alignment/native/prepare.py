"""Validate the existing field artifacts once, then exec the C++ process."""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent.parent
RPZ = ROOT/'alignment-RPZ'
RT = RPZ/'runtime/la77-rpz-direct.GPHEwAB5'
sys.path[:0] = [str(ROOT/'net-wrench/dual-a10/src/la77_net_wrench'),
                str(RPZ/'python-overlay'), str(RPZ), str(RT)]
from la77_net_wrench.compensation import Compensator
from la77_net_wrench.coverage import TrainingSupport
from la77_net_wrench.source import WristSource
from la77_net_wrench.kinematics import rpy
from admittance_pipeline.configuration import load
from admittance_pipeline.net_input import check_profile, TTL_NS, SERIAL
from check_rpz_arm_policy import pressure_axis
from render_a10 import geometry


def check(ok, message):
    if not ok:
        raise ValueError(message)


def make_arm(side, core, params, physical, support):
    check_profile(side, params)
    mode, direction = pressure_axis(params)
    f, p = params['forward'], params['policy']
    check(core.arm == side and core.cfg['base_frame'] == params['reference_frame']
          and core.cfg['sensor_frame'] == params['input_frame']
          and core.cfg['tcp_frame'] == side+'_tool0'
          and core.age * 1000 <= params['command_ttl_ms']
          and params['pose_topic'] == '/rpz/'+side+'/actual_cup_pose'
          and f['enabled'] and f['continuous_search'], 'RPZ_BINDING')
    origins, axes = [], []
    fixed = np.eye(4)
    for joint in core.chain.path:
        fixed = fixed @ joint.origin
        if joint.kind == 'fixed':
            continue
        check(joint.kind == 'revolute', 'UNSUPPORTED_AXIS')
        origins.append(fixed.flatten().tolist())
        axes.append(joint.axis.tolist())
        fixed = np.eye(4)
    check(len(axes) == 7 and core.sensor.rotation_frame == core.chain.rotation_frame,
          'SENSOR_FLANGE')
    check(list(core.chain.names) == physical.bundle['sides'][side]['joint_names'], 'JOINT_ORDER')
    # Prismatic lift changes translation but not the gravity direction.
    xml = ET.fromstring(core.chain.source_xml)
    parents = {j.find('child').get('link'):j for j in xml.findall('joint')}
    child = core.cfg['base_frame']
    rotation = np.eye(3)
    for _ in range(len(parents)+1):
        if child == 'base_footprint':
            break
        joint = parents[child]
        check(joint.get('type') in ('fixed','prismatic'), 'MOVING_BASE_ROTATION')
        origin = joint.find('origin')
        if origin is not None:
            rotation = rpy(origin.get('rpy','0 0 0')) @ rotation
        child = joint.find('parent').get('link')
    check(child == 'base_footprint', 'BASE_FRAME')
    gravity_base = rotation.T @ np.array([0., 0., -9.80665])
    check(np.allclose(-gravity_base/9.80665, f['up_reference'], rtol=0., atol=1e-6), 'UP_MISMATCH')
    cup = np.eye(4)
    cup[:3,:3] = Rotation.from_quat(params['q_c_s_xyzw']).as_matrix().T
    cup[:3,3] = params['r_sc_m']
    model = physical.models[side]
    anchors, joint_anchors, radius, joint_radius = support.sides[side]
    return dict(side=side, origins=origins, axes=axes, gravity_base=gravity_base.tolist(),
                tcp=core.chain.end_to_tcp.flatten().tolist(), sensor=core.sensor.end_to_tcp.flatten().tolist(),
                cup=cup.flatten().tolist(), mass=model['mass'], bias=model['bias'].tolist(),
                first=model['first'].tolist(), units=physical.bundle['sides'][side]['raw_units_per_N_Nm'],
                anchors=anchors.tolist(), joint_anchors=joint_anchors.tolist(), radius=radius,
                joint_radius=joint_radius, lower=core.chain.lower.tolist(), upper=core.chain.upper.tolist(),
                speed=core.speed.tolist(), sigma=core.minimum_sigma, damping=core.dls,
                direction=direction, mode=mode, horizon=core.horizon, age=core.age,
                force_limit=f['force_limit_n'], torque_limit=p['moment_norm_max'],
                axial_sign=p['axial_force_sign'], max_speed=f['max_speed_mps'],
                max_omega=p['max_angular_speed'], tension=params['valve']['tension_limit_n'],
                pose_sync_ms=params['pose_sync_tolerance_ms'], ttl_ms=params['command_ttl_ms'],
                names=list(core.chain.names), model_id=core.model_id, config_id=core.config_id,
                calibration_id=core.cfg['calibration_id'], payload_id=core.cfg['payload_id'],
                serial=SERIAL[side], frame=core.cfg['base_frame'], sensor_frame=core.cfg['sensor_frame'],
                tcp_frame=core.cfg['tcp_frame'])


def ring_config(source, fd):
    reader = source.reader
    stat = os.fstat(fd)
    check((stat.st_dev,stat.st_ino) == (reader.path.stat().st_dev,reader.path.stat().st_ino), 'RING_CHANGED')
    arms = []
    for side in ('left','right'):
        counter, status, al = source.wrist_columns[side]
        arms.append(dict(counter=counter, status=status, al=al, q=source.joint_columns[side].tolist(),
                         raw=source.raw_columns[side].tolist()))
    return dict(fd=fd, writer_pid=reader.writer_pid, created_ns=reader.created_realtime_ns,
                created_mono=reader.created_monotonic_ns, expected_slaves=source.expected_slaves,
                age_ns=round(source.age_s*1e9), arms=arms,
                fields=list(zip(source.columns.tolist(),source.required)))


def prepare(a10, runtime, active, profiles):
    bundle = a10/'compensation.json'
    physical = Compensator(bundle,a10/'model.urdf',runtime,backend='numpy')
    support = TrainingSupport(a10/'coverage.json',physical,bundle)
    geometry(runtime.read_text())
    check(runtime.read_bytes()==(active/'current-model.urdf').read_bytes(), 'RUNTIME_MODEL_MISMATCH')
    cfg = physical.bundle
    zero = cfg['session_zero']
    check(zero['boot_id']==Path('/proc/sys/kernel/random/boot_id').read_text().strip(), 'BOOT_CHANGED')
    check(0 <= time.time_ns()-int(zero['window_last_ns']) < TTL_NS, 'EXPIRED_ZERO')
    arms = []
    for side in ('left','right'):
        binding = cfg['sides'][side]
        check(binding['model']['kind']=='physical' and binding['sensor_serial']==SERIAL[side],
              'DUAL_A10_PHYSICAL_ONLY')
        tag = '-left' if side=='left' else ''
        path = active/f'pipeline-r2{tag}-20.json'
        data, cores = load(path)
        core = cores[side]
        check(core.cfg['calibration_id']==cfg['assembly_id'] and
              core.chain.source_xml==runtime.read_text(), 'ACTIVE_MODEL_IDENTITY')
        params_path = profiles/f'{side}-r2-20.yaml'
        params = yaml.safe_load(params_path.read_text())['/**']['ros__parameters']
        arm = make_arm(side,core,params,physical,support)
        arm['quality_timeout_s'] = data['quality_timeout_s']
        check(data['model_topic']=='/robot_description', 'MODEL_TOPIC_MISMATCH')
        arm['params_file'] = str(params_path.resolve())
        arms.append(arm)
    return physical, zero, arms


def main():
    parser = argparse.ArgumentParser()
    for key in ('a10','runtime','active','executable'):
        parser.add_argument(key,type=Path)
    parser.add_argument('--profiles',type=Path,default=RT)
    parser.add_argument('--arm',choices=['left','right','both','net'],default='net')
    args = parser.parse_args()
    physical, zero, arms = prepare(args.a10,args.runtime,args.active,args.profiles)
    params = yaml.safe_load((args.a10/'node.yaml').read_text())['/**']['ros__parameters']
    domain = int(os.environ['ROS_DOMAIN_ID'])
    period = float(params.get('poll_period_s',.002))
    age = float(params.get('source_max_age_s',.2))
    check(math.isfinite(period) and math.isfinite(age) and 0 < period <= age, 'BAD_TIMING')
    check(not params.get('publish_auxiliary',False), 'AUXILIARY_REQUIRES_REFERENCE_NODE')
    check(int(params.get('source_domain',domain)) == domain, 'SOURCE_DOMAIN_MISMATCH')
    directory = Path(params.get('shm_directory','/dev/shm'))
    target = (directory / zero['source']).resolve(strict=True)
    check(target == Path(params['shm_segment']).resolve(strict=True), 'ZERO_SEGMENT_MISMATCH')
    source = WristSource(physical,domain=domain,directory=directory,age_s=age,
                         expected_slaves=int(params.get('expected_slaves',27)))
    try:
        check(source.reader.path.resolve()==target, 'WRITER_CHANGED')
        fd = os.open(source.reader.path, os.O_RDONLY | os.O_NOFOLLOW)
        config = dict(ring=ring_config(source,fd), arms=arms, arm=args.arm,
                      zero_ns=int(zero['window_last_ns']), poll_ns=round(period*1e9))
        handle = os.memfd_create('la77-validated-config')
        with os.fdopen(handle, 'w', closefd=False) as stream:
            json.dump(config, stream, allow_nan=False)
        os.lseek(handle,0,0)
        os.set_inheritable(fd,True)
        os.set_inheritable(handle,True)
        os.execv(str(args.executable), [str(args.executable),str(handle)])
    finally:
        source.close()


if __name__ == '__main__':
    main()
