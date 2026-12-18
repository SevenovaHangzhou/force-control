"""Reproduce every frozen window with the deployed estimators and original window boundaries."""
import csv
import hashlib
from io import TextIOWrapper
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from zipfile import ZipFile

import numpy as np

from la77_net_wrench.abcd import ABCD, METHODS, VERSION, load_archive
from la77_net_wrench.kinematics import SensorGravity


def read(path):
    return json.loads(path.read_text())


def replay(run):
    cfg_path = Path(__file__).resolve().parents[1]/'stream.json'
    cfg = read(cfg_path)['abcd']
    archive = cfg_path.parent/cfg['archive']
    runtime = (run/'inputs/runtime-model.urdf').read_bytes()
    source = read(run/'raw/source.json')
    columns = {k:i for i,k in enumerate(source['fields'])}
    sides, gravity = {}, {}
    for side in ('left','right'):
        ident = read(run/'inputs/baseline/extracted'/side/'identity-profile-source.json')
        gravity[side] = SensorGravity(runtime.decode(), ident['sensor_frame'])
        sides[side] = dict(ident, joint_names=read(run/'plan'/(side+'-plan.json'))['arm_joints'],
                           raw_units_per_N_Nm=source['raw_units_per_N_Nm'], tool_version='A10',
                           suction_cups=10, model=dict(kind='physical'))
    model = SimpleNamespace(bundle=dict(base_frame='base_footprint',sides=sides), gravity=gravity,
                            runtime_model_sha256=hashlib.sha256(runtime).hexdigest())
    data = load_archive(archive,model)
    report = run/'raw/live-report.json'
    if hashlib.sha256(report.read_bytes()).hexdigest() != data['protocol']['scan_report_sha256']:
        raise ValueError('Expected original ABCD scan')
    with ZipFile(archive) as z, z.open(VERSION+'/baseline/windows.csv') as file:
        expected = {(r['side'],r['method'],int(r['window'])):r
                    for r in csv.DictReader(TextIOWrapper(file,encoding='utf8'))}
    keys = ['force_rms_N','force_max_N','torque_rms_Nm','torque_max_Nm',
            'Fx_N','Fy_N','Fz_N','Tx_Nm','Ty_Nm','Tz_Nm']
    worst = 0.
    checked = 0
    for side, spec in sides.items():
        models = [ABCD(model,side,m,data,cfg['reference']) for m in METHODS]
        sensor = spec['sensor_name']+'/'
        records = [r for r in read(report)['windows'] if r['side']==side]
        for i, rec in enumerate(records,1):
            with np.load(run/'raw'/rec['data_file'],allow_pickle=False) as f:
                v = f['values']
                keep = np.r_[True,np.diff(v[:,columns[sensor+'sample_counter_raw']])>0]
                t, v = f['stamp_ns'][keep], v[keep]
            counts = v[:,[columns[sensor+f'channel_{k}_raw'] for k in range(1,7)]]
            rows = dict(stamp_ns=t, raw_counts=counts,original_counts=counts,
                        counters=v[:,columns[sensor+'sample_counter_raw']],
                        positions={n:v[:,columns[n+'/position']] for n in gravity[side].names},
                        joints=v[:,[columns[n+'/position'] for n in spec['joint_names']]],
                        velocities=v[:,[columns[n+'/velocity'] for n in spec['joint_names']]])
            for m in models:
                if rec['role']=='reference' and m.name!='A':
                    # Compare the exact marker-bounded window, including the reader's tail batch.
                    m.duration=int(t[-1]-t[0])
                    if not m.begin(int(t[0])-1,None):
                        raise AssertionError(m.status)
                net, _, first = m.compute(rows,None)
                if not m.ready or (i==1 and m.name!='A' and first!=len(t)):
                    raise AssertionError((side,i,m.name,m.status))
                if i==1:
                    continue
                if first:
                    raise AssertionError('Unexpected blank frames')
                row=expected.pop((side,m.name,i))
                f = np.linalg.norm(net[:,:3],axis=1)
                tau = np.linalg.norm(net[:,3:],axis=1)
                scores = np.r_[np.sqrt(np.mean(f*f)),f.max(),np.sqrt(np.mean(tau*tau)),tau.max(),net.mean(axis=0)]
                diff = np.max(np.abs(scores-np.array([float(row[k]) for k in keys])))
                if not diff < 1e-8 or len(t)!=int(row['samples']):
                    raise AssertionError((side,i,m.name,diff))
                worst=max(worst,diff)
                checked+=1
    if expected or checked!=2040:
        raise AssertionError('Missing baseline windows')
    print('Matched',checked,'rows, maximum absolute difference',worst)


if __name__=='__main__':
    replay(Path(sys.argv[1]))
