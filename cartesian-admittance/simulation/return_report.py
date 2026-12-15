"""Summarize the simulated TCP response, not the unconstrained prediction."""
import csv
import json
from pathlib import Path

import numpy as np


def main():
    folder = Path(__file__).resolve().parent / 'return_trials'
    results = json.loads((folder / 'results.json').read_text())
    rows = []
    for item in results:
        side, axis, sign, mode, servo = item['name'].split('_')
        if mode not in ('normal', 'extended') or servo != '75':
            continue
        data = np.load(folder / (item['name'] + '.npy'))
        assert np.isfinite(data).all() and item['final'] == 'ACTIVE'
        xyz = 1000 * np.linalg.norm(data[:, 8:11], axis=1)
        angle = np.rad2deg(np.linalg.norm(data[:, 11:14], axis=1))
        release = np.flatnonzero(data[:, 1])[-1] + 1
        bad = np.flatnonzero((xyz[release:] > 1) | (angle[release:] > .1))
        entry = release + (int(bad[-1])+1 if len(bad) else 0)
        assert entry + 200 <= len(data), item['name']
        assert item['peak'] > (30 if int(axis) < 3 else 3) if mode == 'extended' else item['peak'] > 0
        rows.append(dict(side=side, axis=('X','Y','Z','Roll','Pitch','Yaw')[int(axis)],
                         sign=sign, mode=mode, peak=item['peak'],
                         unit='mm' if int(axis)<3 else 'deg',
                         settle_ms=entry-release, final_mm=xyz[-1], final_deg=angle[-1]))
    assert len(rows) == 48
    with (folder/'return.csv').open('w', newline='', encoding='utf8') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    for mode in ('normal','extended'):
        for unit in ('mm','deg'):
            group=[r for r in rows if r['mode']==mode and r['unit']==unit]
            peaks=[r['peak'] for r in group]
            print(mode,unit,min(peaks),max(peaks),max(r['settle_ms'] for r in group))
    print('worst final mm, deg', max(r['final_mm'] for r in rows),max(r['final_deg'] for r in rows))


if __name__ == '__main__':
    main()
