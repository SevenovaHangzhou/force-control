"""Export the current dual A10 fit and a fixed, independently recorded session zero."""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

from la77_net_wrench.kinematics import SensorGravity


def read(directory, name):
    return json.loads((directory / name).read_text())


def dump(directory, name, value):
    (directory / name).write_text(json.dumps(value, indent=2) + '\n')


def extract_windows(directory, events):
    ordered = sorted(events, key=lambda event: event['window_first_ns'])
    groups = {event['index']: [] for event in ordered}
    with (directory / 'rt-raw.jsonl').open() as stream:
        index = 0
        for line in stream:
            row = json.loads(line)
            while index < len(ordered) and row[1] > ordered[index]['window_last_ns']:
                index += 1
            if index == len(ordered):
                break
            event = ordered[index]
            if row[1] >= event['window_first_ns']:
                groups[event['index']].append(row)
    vectors = {index: np.asarray(rows) for index, rows in groups.items()}
    for data in vectors.values():
        assert len(data) > 3900 and np.all(np.diff(data[:, 0]) == 1)
    return vectors


def main(fit_dir, zero_dir, output):
    report = read(fit_dir, 'static-fit-review-first-five-replaced.json')
    zero_summary = read(zero_dir, 'capture-summary.json')
    assert zero_summary['station_windows'] == 1 and zero_summary['runtime_log_gaps'] == 0
    boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    assert boot_id == (zero_dir / 'boot-id').read_text().strip()
    event, = [json.loads(line) for line in (zero_dir / 'markers.jsonl').open()]
    zero_rows = extract_windows(zero_dir, [event])[0]
    assert zero_rows[-1, 1] - zero_rows[0, 1] >= 5.98e9
    assert len(zero_rows) == 6001 or 5999 <= len(zero_rows) <= 6003
    model = (fit_dir / 'runtime.urdf').read_bytes()
    assert model == (zero_dir / 'runtime.urdf').read_bytes()
    model_hash = hashlib.sha256(model).hexdigest()
    cols = read(zero_dir, 'columns.json')
    plan = read(zero_dir, 'pose-plan-current-anchor.json')
    joint_cols = [cols.index(name + '/position') for name in plan['axes']]
    assert np.rad2deg(np.ptp(zero_rows[:, joint_cols], axis=0)).max() < .2
    assert np.rad2deg(np.max(np.abs(zero_rows[:, joint_cols]-plan['poses'][0][1]))) < .2

    coverage = {'schema':'la77-empirical-coverage-v1', 'force_error_guaranteed':False,
                'model_sha256':model_hash, 'sides':{}}
    session = {**event, 'boot_id':boot_id, 'raw_capture':str(zero_dir),
               'source':read(zero_dir,'capture-source.json')['source'], 'sides':{}}
    bundle = {'schema':'la77-static-six-axis-compensation-v1',
              'assembly_id':'LA77-A10-A10-20261213-session',
              'session_zero':session, 'model_sha256':model_hash, 'static_only':True,
              'online_tare':False, 'base_frame':'base_footprint', 'sides':{}}
    original = fit_dir.parent/'a10-continuous-hose-check.OcWU4qmg'
    for side, serial, ring in (('left','2640142',18), ('right','2640145',26)):
        fit = report[side]
        assert fit['acceptance']['passed'] and fit['all_station_acceptance']['passed_stations'] == 16
        joints = [f'{side}_joint{i}' for i in range(1,8)]
        frame = f'{side}_ft_sensor_link'
        kinematics = SensorGravity(model.decode(), frame)
        prefix = f'{side}_wrist_force_sensor/'
        assert np.all(zero_rows[:, cols.index(f'ethercat_slave_{ring}/al_state')] == 8)
        assert np.all(zero_rows[:, cols.index(prefix+'status_code_raw')] == 0)
        counter = zero_rows[:, cols.index(prefix+'sample_counter_raw')]
        indices = np.r_[True, np.diff(counter) != 0]
        assert np.isin(np.diff(counter[indices]), [1,2,3]).all() and indices.sum() >= 2990
        samples = zero_rows[indices]
        pos = {name:samples[:,cols.index(name+'/position')] for name in kinematics.names}
        g = kinematics.gravity(pos)
        raw = samples[:,[cols.index(prefix+f'channel_{i}_raw') for i in range(1,7)]]/10000
        mass = fit['mass_kg']
        first = mass * np.asarray(fit['com_sensor_m'])
        unloaded = raw - np.c_[mass*g, np.cross(first,g)]
        bias = unloaded.mean(axis=0)
        std = raw.std(axis=0, ddof=1)
        assert std[:3].max() <= 2 and std[3:].max() <= .2
        session['sides'][side] = {'serial':serial,'bias_N_Nm':bias.tolist(),
                                 'fit_bias_N_Nm':fit['bias_N_Nm'],'independent_samples':int(indices.sum()),
                                 'std_N_Nm':std.tolist()}

        # Coverage is derived from actual mean joint positions of the ten fitted windows.
        grouped = {}
        for w in fit['window_results']:
            if w['role'] == 'fit':
                where = fit_dir.parent/w['source_directory'] if 'source_directory' in w else original
                grouped.setdefault(where,[]).append(w)
        joint_positions = []
        for where, windows in grouped.items():
            source_cols = read(where,'columns.json')
            arrays = extract_windows(where,windows)
            for w in windows:
                rows = arrays[w['index']]
                c = rows[:,source_cols.index(prefix+'sample_counter_raw')]
                rows = rows[np.r_[True,np.diff(c)!=0]]
                joint_positions.append([rows[:,source_cols.index(joint+'/position')].mean()
                                        for joint in joints])
        q = np.array(joint_positions)
        assert q.shape == (10,7)
        g_fit = kinematics.gravity({name:q[:,i] for i,name in enumerate(joints)})
        anchors = np.c_[g_fit/9.80665,np.sin(q),np.cos(q)]
        distances = np.linalg.norm(anchors[:,None]-anchors[None,:],axis=2)
        joint_distances = np.abs(q[:,None]-q[None,:]).max(axis=2)
        np.fill_diagonal(distances,np.inf)
        np.fill_diagonal(joint_distances,np.inf)
        coverage['sides'][side] = {'anchors_17d':anchors.tolist(),'joint_anchors_rad':q.tolist(),
                                  'feature_distance_limit':float(distances.min(axis=1).max()),
                                  'joint_max_distance_limit_rad':float(joint_distances.min(axis=1).max())}
        bundle['sides'][side] = {'sensor_frame':frame,'sensor_name':prefix.rstrip('/'),
                                 'sensor_serial':serial,'ring_position':ring,'joint_names':joints,
                                 'raw_units_per_N_Nm':[10000.]*6,'tool_version':'A10','suction_cups':10,
                                 'model':{'kind':'physical','training_anchors':anchors.tolist(),
                                          'physical':{'mass':mass,'first_moment':first.tolist(),'bias':bias.tolist()}}}
        dump(output, side+'-calibration.json',
             {'tool_version':'A10','suction_cups':10,'sensor_serial':serial,'sensor_frame':frame,
              'mass_kg':mass,'center_of_mass_sensor_m':fit['com_sensor_m'],'runtime_urdf_sha256':model_hash,
              'fit_report':str(fit_dir/'static-fit-review-first-five-replaced.json'),
              'holdout_validation':fit['validation'],'limits':fit['acceptance']['limits']})
        print(side,'mass',mass,'session bias',bias.tolist(),'sample std',std.tolist())
    (output/'model.urdf').write_bytes(model)
    dump(output,'compensation.json',bundle)
    coverage['bundle_sha256'] = hashlib.sha256((output/'compensation.json').read_bytes()).hexdigest()
    dump(output,'coverage.json',coverage)


if __name__ == '__main__':
    main(*map(Path,sys.argv[1:]))
