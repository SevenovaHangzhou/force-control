"""Synthetic regression or offline CSV signal replay. Health flags are simulated."""
import csv
import sys
import math
import json
from pathlib import Path
from test_shadow import Rig, sensor
from la77_cartesian_shadow.core import ARMS, ZERO


def replay(path,side):
    r = Rig(side)
    with (path/(side+'.csv')).open(encoding='utf-8-sig') as f:
        data = list(csv.reader(f))[1:]
    start = int(data[0][1])
    peak_f = peak_m = peak_dx = peak_r = 0.
    emitted = 0
    for row in data:
        stamp = int(row[1])
        wall = int(row[0])
        now = (stamp-start)*1e-9
        values = tuple(map(float,row[3:9]))
        r.fields['session_zero']=str(start)
        r.c.diagnostics(r.serial,r.fields,now,wall)
        for flag in ['source_valid','coverage_supported']:
            r.c.mark(flag,True,now)
        out = r.c.sample(stamp,wall,now,row[2],values)
        if r.c.state=='STANDBY':
            r.c.command('activate',now)
        peak_f=max(peak_f,math.hypot(*values[:3]))
        peak_m=max(peak_m,math.hypot(*values[3:]))
        if out is not None:
            emitted += 1
            peak_dx=max(peak_dx,math.hypot(*out[:3])*1000)
            peak_r=max(peak_r,math.degrees(math.hypot(*out[3:])))
    return dict(rows=len(data),emitted=emitted,state=r.c.state,reason=r.c.reason,
                peak_N=peak_f,peak_Nm=peak_m,peak_mm=peak_dx,peak_deg=peak_r)


def demo():
    for axis in (0,4):
        r = Rig().start()
        peak = 0.
        for i in range(2000):
            sample = sensor(axis,12 if axis==0 else 2) if i<500 else ZERO
            out = r.tick(sample)
            magnitude = out[axis]*1000 if axis==0 else math.degrees(out[axis])
            peak = max(peak,magnitude)
        yield dict(tool_axis='X' if axis==0 else 'pitch',input='12 N' if axis==0 else '2 Nm',
                   unit='mm' if axis==0 else 'deg',peak=peak,after_release_3s=magnitude)


if __name__=='__main__':
    if len(sys.argv)==1:
        result = dict(type='synthetic_500Hz_1s_push_3s_release',results=list(demo()))
    else:
        result = dict(type='CSV_signal_only_simulated_health', arms={
            s:replay(Path(sys.argv[1]),s) for s in ARMS})
    print(json.dumps(result,indent=2))
