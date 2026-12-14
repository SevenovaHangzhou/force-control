"""Isolated feedback benchmark: no ROS publisher or motor access."""
import os,sys,time,math,tempfile,json,hashlib
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root.parent))
from la77_cartesian_shadow.core import Channel, ARMS
from la77_net_wrench.compensation import Compensator
from la77_net_wrench.source import WristSource
from la77_cartesian_shadow.model import check_model
from threading import get_native_id

def require(ok,reason):
    if not ok: raise RuntimeError(reason)

def affinity():
    require('/la77admittance.slice/' in Path('/proc/self/cgroup').read_text(),'wrong slice')
    for p in Path('/proc/self/task').iterdir():
        require(os.sched_getaffinity(int(p.name))=={27},'wrong cpu')
affinity()
cfg=Path(os.environ['LA77_A10_DIR'])
model=Path.home()/'Robot_sev/runtime/generated/advantech_full-real/robot_description.xml'
check_model(model)
m=Compensator(cfg/'compensation.json',cfg/'model.urdf',model,backend='native')
src=WristSource(m,domain=77,directory='/dev/shm',age_s=.2)
duration=int(sys.argv[1])
require(5<=duration<=180,'duration')
out=Path(tempfile.mkdtemp(dir=root,prefix='independent-'))
print('START',out,src.reader.path,flush=True)
ch={s:Channel(s) for s in ARMS}
data={s:np.zeros((duration*600+1000,10),dtype=np.int64) for s in ch}
n=dict.fromkeys(ch,0)
plant=dict.fromkeys(ch,0.)
prev=dict.fromkeys(ch,None)
t0=time.time_ns()
ts=time.monotonic()
cpu=time.process_time()
# Virtual channels have a separate test clock and qualification. No production flags are modified.
fields=dict(writer_pid='1',session_zero=str(t0),calibration_id='simulated_fixture',model_kind='physical',
            tool_version='A10',source_valid='True')
next_health=0.
while time.monotonic()-ts<duration:
    _,batch=src.read()
    rx=time.time_ns()
    now=time.monotonic()
    if now>=next_health:
        for side,c in ch.items():
            serial,kg=ARMS[side]
            c.diagnostics(serial,dict(fields,mass_kg=kg),now,rx)
            c.mark('source_valid',batch[side]['valid'],now)
            c.mark('coverage_supported',True,now)
        next_health=now+.08
    for s,rows in batch.items():
        if len(rows['stamp_ns'])==0:continue
        actual,_,base=m.compensate(s,rows['raw_counts'],rows['positions'])
        c=ch[s]
        for j,stamp in enumerate(rows['stamp_ns']):
            stamp=int(stamp)
            dt=(stamp-prev[s])*1e-9 if prev[s] is not None else 0.
            prev[s]=stamp
            elapsed=(stamp-t0)*1.e-9
            phase=elapsed%4.
            demand=(.024 if s=='left' else -.024) if 1.5<=phase<2.5 else 0.
            # Tested 15 ms plant lag is an assumption. Command k-1 affects measurement k.
            plant[s]+=(c.x[2]-plant[s])*(-math.expm1(-dt/.015))
            f=800.*(demand-plant[s]) if demand else 0.
            synthetic=base[j:j+1].copy()
            synthetic[0,2]+=f
            counts=np.rint(synthetic*10000.)
            pos={name:v[j:j+1] for name,v in rows['positions'].items()}
            feedback=time.time_ns()
            net=m.compensate(s,counts,pos)[0][0]
            compensated=time.time_ns()
            delta=c.sample(stamp,compensated,time.monotonic(),c.frame,tuple(net))
            if c.state=='STANDBY':c.command('activate',time.monotonic())
            done=time.time_ns()
            data[s][n[s]]=(stamp,rx,compensated,feedback,done,round(f*1e6),round(c.x[2]*1e9),
                             round(plant[s]*1e9),int(delta is not None),round(math.hypot(*actual[j,:3])*1e6))
            n[s]+=1
    time.sleep(.00075)
affinity()
summary={'source':str(src.reader.path),'cpu_pct':100*(time.process_time()-cpu)/(time.monotonic()-ts),
         'gaps':int(src.gaps),'duration':duration,'mode':'real sampling and r6 native processing; virtual force, qualification and plant; no actuator','sides':{}}
for s in ch:
    a=data[s][:n[s]]
    np.save(out/(s+'.npy'),a)
    mask=a[:,8]==1
    def stats(d):
        if not len(d):return None
        return [round(float(i)/1e6,4) for i in (np.median(d),np.percentile(d,99),max(d))]+[int(sum(d>30e6))]
    pairs=mask[:-1]&mask[1:]
    summary['sides'][s]=dict(samples=len(a),active=int(sum(mask)),final=ch[s].state,reason=ch[s].reason,
        hz=(len(a)-1)*1e9/float(np.ptp(a[:,0])),rx=stats(a[:,1]-a[:,0]),net=stats(a[:,2]-a[:,0]),
        target=stats((a[:,4]-a[:,0])[mask]),feedback=stats((a[1:,3]-a[:-1,0])[pairs]),
        target_gap=stats(np.diff(a[mask,4])),peak_mm=float(max(abs(a[:,6])))/1e6,
        virtual_plant_peak_mm=float(max(abs(a[:,7])))/1e6)
(out/'summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary),flush=True)
