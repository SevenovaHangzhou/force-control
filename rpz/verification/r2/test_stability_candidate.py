
"""Offline regression and time-aligned replay of pre-existing SQLite recordings."""
import argparse
from pathlib import Path
from contextlib import closing
import json
import math
import sqlite3
import sys

import numpy as np

from replay_hold_force import force_sample, status_value


def verify(module):
    cfg = module.load_config()
    pose = np.array([0., 0., 0., 0., 0., 0., 1.])
    field_cfg = cfg['tare']
    if field_cfg.get('stddev_sliding'):
        assert field_cfg['duration_s'] == .2 and field_cfg['max_wait_s'] == 2.
        assert field_cfg['force_std_n'] == 2. and field_cfg['moment_std_nm'] == .2
        def field_trial(sample):
            tare = module.Tare(field_cfg, True)
            for i in range(201):
                tare.add(i / 100., np.array(sample(i)), .1, pose)
                tare.assess(deadline=i == 200)
                if tare.ready or tare.error:
                    return tare, i / 100.
            raise AssertionError('Field tare did not reach a terminal state')
        tare, when = field_trial(lambda i: ((.64 if i % 2 else -.64), 0., 0., 0., 0., 0.))
        assert tare.ready and abs(when - .2) < 1e-8
        tare, when = field_trial(lambda i: ((3. if i % 2 else -3.) if i < 28 else .25, 0., 0., 0., 0., 0.))
        assert tare.ready and .28 < when < .49
        print(f'field tare retried after first window: ready at {when:.2f} s')
        tare, when = field_trial(lambda i: (0., 0., 0., (.35 if i % 2 else -.35), 0., 0.))
        assert tare.error == 'TARE_UNSTABLE' and when == 2. and 'STD_LIMIT' in tare.failed_checks
        tare, _ = field_trial(lambda i: (5.5, 0., 0., 0., 0., 0.))
        assert tare.error == 'TARE_CONTACT'
        print('field tare 0.20 s and 2.00 s paths, torque limit and 5 N empty-load check passed')
        cfg['tare'] = dict(field_cfg, duration_s=.4, stddev_sliding=False)

    for amp in (.9, 1.7):
        tare = module.Tare(cfg['tare'], True)
        for i in range(61):
            t = i / 100.
            tare.add(t, np.array([0., .1 + amp * math.sin(2*math.pi*5*t), 0., 0., 0., 0.]), .1, pose)
            tare.assess()
            if tare.ready:
                break
        assert tare.quality == 'normal' and .4 <= t <= .6 and abs(tare.mean[1] - .1) <= .15
        print(f'tare ripple {amp:.1f} N: {t:.3f} s, bias error {abs(tare.mean[1] - .1):.5f} N')
    for allow_degraded in (False, True):
        tare = module.Tare(dict(cfg['tare'], allow_degraded=allow_degraded), True)
        for i in range(201):
            t = i / 100.
            tare.add(t, np.array([0., 2*t, 0., 0., 0., 0.]), .1, pose)
            tare.assess()
        assert not tare.ready and 'FORCE_MEAN_DELTA' in tare.failed_checks
        tare.assess(deadline=True)
        assert tare.quality == ('degraded' if allow_degraded else 'failed')
        print(f'tare persistent drift: standard gate rejected, after deadline {tare.quality}')
    for force, dx, expected in ((6., 0., 'TARE_CONTACT'), (0., .003, 'TARE_UNSTABLE')):
        tare = module.Tare(cfg['tare'], True)
        for i in range(41):
            t = i / 100.
            tare.add(t, np.array([0., force, 0., 0., 0., 0.]), .1,
                     pose + np.array([dx*i/40., 0., 0., 0., 0., 0., 0.]))
        tare.assess(deadline=True)
        assert tare.error == expected
        print(f'tare hard gate: {expected}')

    def trial(top, wave, displacement=None):
        params = dict(cfg['forward'], estimate_top_stiffness=top)
        core = module.ContactCore(cfg['policy'], params, cfg['valve'])
        core.start(0., 0.)
        seated = None
        for i, force in enumerate(wave, 1):
            offset = displacement(i, force) if displacement else 0.
            input_wrench = np.array([0., 0., force / cfg['policy']['axial_force_sign'], 0., 0., 0.])
            result = core.step(i*.02, .02, input_wrench, offset, offset)
            if 'SEATED' in result.events:
                seated = i*.02
                break
        return result, seated

    result, seated = trial(False, [11., 19.]*25)
    assert seated is None and abs(result.seat_peak_to_peak_n - 8.) < 1e-7
    _, seated = trial(False, [10.]+[11.]*6+[19.]*5+[11.]*15)
    assert seated is None
    result, seated = trial(False, [15.]*32)
    assert .43 <= seated <= .46 and result.seat_valid_windows == 2
    print(f'11↔19 N and short rebound rejected, flat 15 N accepted at {seated:.3f} s')
    result, _ = trial(True, list(range(0, 13)), lambda i, f: f/3000.)
    assert math.isclose(result.contact_stiffness_n_per_m, 3000., rel_tol=1e-9)
    assert math.isclose(result.forward_gain_m_per_n_s, .0004, rel_tol=1e-9)
    print(f'top gain {result.forward_gain_m_per_n_s:.7f} at {result.contact_stiffness_n_per_m:.1f} N/m')
    result, _ = trial(False, list(range(0, 13)), lambda i, f: f/750.)
    assert result.forward_gain_m_per_n_s == .002
    print('side gain remains 0.002 in synthetic 0.75 N/mm contact')

    # A synthetic top-contact spring with an explicit delayed force observation.
    core = module.ContactCore(cfg['policy'], dict(cfg['forward'], estimate_top_stiffness=True), cfg['valve'])
    core.start(0., 0.)
    position = 0.
    history = [0.] * 13
    measured_force = []
    seated_at = None
    for i in range(1, 501):
        delayed_position = history[-13]
        force = 3000. * max(0., delayed_position - .005)
        measured_force.append(force)
        w = np.array([0., 0., force / cfg['policy']['axial_force_sign'], 0., 0., 0.])
        result = core.step(i*.02, .02, w, position, position)
        assert result.phase != 'FAULT', result.reason
        if 'SEATED' in result.events:
            seated_at = i*.02
        position += result.forward_velocity_mps * .02
        history.append(position)
        if seated_at and i*.02 - seated_at >= .6:
            break
    assert seated_at is not None and max(measured_force) < 35.0
    assert np.ptp(measured_force[-10:]) < .15
    print(f'top delayed spring: settled at {seated_at:.3f} s, peak {max(measured_force):.3f} N')



def verify_tare_csv(module):
    import csv
    import tempfile
    from types import SimpleNamespace
    # The standalone patch fixture has no ROS Rolling transport.
    import importlib.util
    if importlib.util.find_spec('deployment.rolling_arm') is None:
        import types
        rolling = types.ModuleType('deployment.rolling_arm')
        rolling.LEAD, rolling.WINDOW = 30_000_000, 160_000_000
        sys.modules[rolling.__name__] = rolling
    from deployment.admittance_exec import AdmittanceSession

    cfg = module.load_config()
    with tempfile.TemporaryDirectory(prefix='rpz-tare-log-') as directory:
        cfg['tare']['trace_dir'] = directory
        messages = []
        host = SimpleNamespace(event=messages.append)
        line = {'per_side': {side: {'distances': [0., .05]} for side in ('left', 'right')}}
        session = AdmittanceSession(host, line, ('left', 'right'), config=cfg)
        pose = [0., 0., 0., 0., 0., 0., 1.]
        readings = {'left': lambda i: [.25, 0., 0., 0., 0., 0.],
                    'right': lambda i: [.25, 0., 0., (-1)**i * .35, 0., 0.]}
        for side, samples in readings.items():
            tare = session.tares[side]
            tare.bias_applied = True
            for i in range(21):
                tare.add(i*.01, samples(i), .1, pose)
            tare.assess(deadline=True)
            reason = tare.error or 'TARE_READY'
            session.record_tare_result(side, reason)
            session.record_tare_result(side, reason)
            filename = session.outcome[side]['tare_stats_file']
            with (Path(directory) / filename).open(encoding='utf-8', newline='') as file:
                rows = list(csv.DictReader(file))
            assert [row['axis'] for row in rows] == ['Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz']
            assert len([row for row in rows if row['std_over_limit'] == 'True']) == (side == 'right')
            assert all(row['reason'] == reason for row in rows)
            if side == 'right':
                assert rows[3]['std_over_limit'] == 'True' and float(rows[3]['std_limit']) == .2
        assert len(messages) == 2
        print('Motion CSV: both outcomes have six rows, Mx failure is explicit, no duplicate records')



def replay(module, bag):
    with closing(sqlite3.connect(bag.resolve().as_uri() + "?mode=ro", uri=True)) as db:
        def rows(name):
            return [blob for blob, in db.execute(
                "SELECT data FROM messages JOIN topics ON topics.id=topic_id WHERE name=? ORDER BY timestamp", (name,))]
        states = rows("/rpz_direct/right/alignment/status")
        engaged = next(x for x in states if b"ALIGNING\x00" in x)
        old_stop = next(x for x in states if b"STABLE_FORCE_OUTPUT_STOPPED" in x)
        began = int(status_value(engaged, "source_stamp_ns"))
        tare = float(status_value(old_stop, "tare_mean_2"))
        stopped = int(status_value(old_stop, "source_stamp_ns"))
        raw = rows("/la77_rpz_direct/right/channels/right/external_wrench")
        samples = sorted(dict(force_sample(blob, tare) for blob in raw).items())
    window = module.window
    from collections import deque
    retained = deque()
    prior, candidate = None, None
    for stamp, force in samples:
        if stamp < began:
            continue
        now = (stamp-began)/1e9
        retained.append((now, np.array([force])))
        while len(retained) > 2 and retained[1][0] <= now - .4:
            retained.popleft()
        recent = window(retained, now - .2, now)
        if recent is None or not 13 <= recent[0][0] <= 17:
            continue
        prior = prior or stamp
        previous = window(retained, now - .4, now - .2)
        if previous is not None and 13 <= previous[0][0] <= 17 and max(previous[2][0], recent[2][0]) <= 5:
            candidate = stamp
            break
    print(json.dumps(dict(bag=bag.parent.parent.name, candidate_delta_s=None if candidate is None or prior is None
                          else (candidate-prior)/1e9, candidate_after_recorded_stop_s=None if candidate is None
                          else (candidate-stopped)/1e9), ensure_ascii=False))


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('motion_candidate', type=Path)
    p.add_argument('bags', type=Path, nargs='*')
    a = p.parse_args()
    sys.path.insert(0, str(a.motion_candidate))
    from deployment import force_contact
    verify(force_contact)
    verify_tare_csv(force_contact)
    for bag in a.bags:
        replay(force_contact, bag)
