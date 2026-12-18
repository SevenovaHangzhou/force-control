"""Offline numerical parity and single-frame CPU timing. No ROS graph or motion."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from time import perf_counter_ns

import numpy as np

from bench_pipeline import fixture_model
from test_ros_stream import fixture_files
from test_stream import BANK, SHORT
from la77_net_wrench.compensation import Compensator
from la77_net_wrench.processing import configure
from la77_net_wrench.prepare_cpp import prepare
from la77_net_wrench.abcd import load_archive

ROOT = Path(__file__).resolve().parents[1]
SIDES = ('left', 'right')


def fixture(folder, scan):
    fixture_model(folder)
    xml = folder/'synthetic.urdf'
    xml.write_bytes((scan/'inputs/runtime-model.urdf').read_bytes())
    path = folder/'synthetic.json'
    doc = json.loads(path.read_text())
    doc['model_sha256'] = hashlib.sha256(xml.read_bytes()).hexdigest()
    for side in SIDES:
        doc['sides'][side]['sensor_name'] = side+'_wrist_force_sensor'
    path.write_text(json.dumps(doc))
    fixture_files(folder)
    return path, xml, xml, folder/'coverage.json', folder/'stream.json'


def config(method, notch=False):
    cfg = json.loads((ROOT/'stream.json').read_text())
    cfg['abcd']['archive'] = str(ROOT/cfg['abcd']['archive'])
    cfg['strategy'] = method
    if method == 'short_window':
        cfg = dict(SHORT)
    if notch:
        cfg['notch'] = dict(BANK, counter_step=1 if method=='short_window' else 2,
                            frequencies_hz={s:[45, 90] for s in SIDES},
                            pump_topic='/synthetic_pump', pump_timeout_s=.5)
    return cfg


def dataset(scan, model, archive):
    frozen = load_archive(archive, model)
    report = scan/'raw/live-report.json'
    assert hashlib.sha256(report.read_bytes()).hexdigest() == frozen['protocol']['scan_report_sha256']
    fields = json.loads((scan/'raw/source.json').read_text())['fields']
    records = json.loads(report.read_text())['windows']
    data = []
    for side in SIDES:
        spec = model.bundle['sides'][side]
        sensor = spec['sensor_name']+'/'
        col = [fields.index(sensor+'sample_counter_raw')]
        for suffix in ('/position','/velocity'):
            col += [fields.index(j+suffix) for j in spec['joint_names']]
        col += [fields.index('updown/position')]
        col += [fields.index(sensor+'channel_%d_raw'%i) for i in range(1,7)]
        windows = []
        for rec in records:
            if rec['side'] != side:
                continue
            with np.load(scan/'raw'/rec['data_file'], allow_pickle=False) as src:
                v = src['values'][:,col]
                keep = np.r_[True,np.diff(v[:,0])>0]
                v, t = v[keep], src['stamp_ns'][keep]
            a = np.zeros((len(t),24))
            a.view('i8')[:,0] = t
            a.view('i8')[:,1] = v[:,0]
            a[:,2:23] = v[:,1:]
            if rec['role']=='reference':
                a.view('i8')[0,23] = int(t[-1]-t[0])
            windows.append(a)
        data.append(np.concatenate(windows))
    # Keep different left/right counts and reference boundaries independent.
    rows = np.zeros((max(map(len,data)),49))
    for i, a in enumerate(data):
        rows[:len(a),23*i:23*i+23] = a[:,:23]
        rows[:len(a),46+i] = a[:,23]
    rows.view('i8')[:,48] = -2
    print('Independent samples', list(map(len,data)))
    return rows


def execute(exe, params, rows):
    head = json.dumps(prepare(*params), default=lambda x:x.tolist(), allow_nan=False)
    raw = subprocess.check_output([exe],input=(head+'\n').encode()+rows.tobytes())
    return np.frombuffer(raw,dtype=float).reshape(len(rows),17)


def batches(model, side, a):
    q = a[:,2:9]
    pos = {k:q[:,i] for i,k in enumerate(model.bundle['sides'][side]['joint_names'])}
    return dict(stamp_ns=a.view('i8')[:,0], counters=a.view('i8')[:,1], joints=q, velocities=a[:,9:16],
                positions=dict(pos, updown=a[:,16]), raw_counts=a[:,17:23], original_counts=a[:,17:23])


def compare_scan(exe, params, rows, model):
    for method in 'ABCD':
        params[-1].write_text(json.dumps(config(method)))
        pipes, _, _ = configure(model, params[-1], 0.)
        result = execute(exe,params,rows)
        worst = 0.
        for i, side in enumerate(SIDES):
            m = pipes[side].strategy
            part = rows[:,i*23:i*23+23]
            duration = rows.view('i8')[:,46+i]
            n = np.count_nonzero(part.view('i8')[:,0])
            marks = np.r_[np.flatnonzero(duration),n]
            assert marks[0]==0
            for start,end in zip(marks,marks[1:]):
                if method!='A':
                    m.duration = int(duration[start])
                    assert m.begin(int(part.view('i8')[start,0])-1,None)
                net, _, first = m.compute(batches(model,side,part[start:end]),None)
                assert m.ready
                actual = result[start:end,6*i:6*i+6]
                assert np.isnan(actual[:first]).all()
                diff = np.abs(net[first:]-actual[first:])
                assert diff.max()<1e-8, (method,side,start,diff.max())
                worst = max(worst,diff.max())
        print(method,'full scan max |delta|',worst, flush=True)


def micro(exe, params, rows, model, method, notch):
    params[-1].write_text(json.dumps(config(method,notch)))
    pipes, pump, _ = configure(model,params[-1],0.)
    local = method=='short_window'
    a = rows[:5000].copy()
    idx = np.arange(len(a),dtype=np.int64)
    info = a.view('i8')
    info[:,46:48] = 0
    if method not in ('A','profile'):
        info[0,46:48] = 2_000_000_000
    info[:,48] = 1 if notch else -2
    for j in (0,23):
        info[:,j] = 1000000000+idx*2000000
        info[:,j+1] = idx*(1 if local else 2)
        # Static reference then real scan inputs, with a continuous test clock.
        a[:len(a) if local else 1001,j+2:j+17] = a[0,j+2:j+17]
        a[:,j+9:j+16] = 0
        if local:
            a[:4,j+17:j+23] = a[0,j+17:j+23]
        if notch:
            info[4500:,j+1] += 2  # force one gap, reset, re-prime
    if notch:
        info[4000:4050,48] = 0
        info[4100:4150,48] = -1
    result = execute(exe,params,a)
    ref = np.full((len(a),12),np.nan)
    costs = np.zeros(len(a))
    for k, row in enumerate(a):
        stamp = int(info[k,0])
        if pump:
            pump.update(stamp-1,{1:True,0:False,-1:None}[int(info[k,48])])
        if k==0 and info[0,46]:
            for pipe in pipes.values():
                assert pipe.strategy.begin(stamp-1,pump)
        inputs = [batches(model,s,a[k:k+1,i*23:i*23+23]) for i,s in enumerate(SIDES)]
        start = perf_counter_ns()
        left = list(pipes['left'].process(inputs[0],pump))
        right = list(pipes['right'].process(inputs[1],pump))
        costs[k] = perf_counter_ns()-start
        for j, values in enumerate((left,right)):
            if values:
                ref[k,6*j:6*j+6] = values[0][1]
    np.testing.assert_allclose(ref,result[:,:12],rtol=0,atol=1e-8,equal_nan=True)
    assert np.isfinite(result[1200:4000,:12]).all()
    if notch:
        assert all(p.bank.gaps==1 for p in pipes.values()) and (result[-1,14:16]==1).all()
    py,cpp = [np.percentile(v[1200:4000],[50,99])/1000 for v in (costs,result[:,16])]
    print(method, '+notch' if notch else '', 'Python/C++ dual us p50 p99',
          py.round(3),cpp.round(3),'speedup %.1fx'%(py[0]/cpp[0]),flush=True)


def run(scan):
    with tempfile.TemporaryDirectory() as folder:
        d = Path(folder)
        exe = d/'replay'
        src = ROOT/'src/la77_net_wrench/native'
        subprocess.run(['g++','-std=c++17','-O3','-ffp-contract=off','-I',src,
                        ROOT/'tests/replay_cpp.cpp',src/'pipeline.cpp','-lyaml-cpp','-o',exe],check=True)
        params = fixture(d,scan)
        model = Compensator(*params[:3])
        rows = dataset(scan,model,config('A')['abcd']['archive'])
        compare_scan(exe,params,rows,model)
        for notch in (False,True):
            for method in ['profile','A','B','C','D','short_window']:
                micro(exe,params,rows,model,method,notch)


if __name__=='__main__':
    run(Path(sys.argv[1]))
