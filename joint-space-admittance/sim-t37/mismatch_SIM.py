from pathlib import Path
import json
exec((Path(__file__).parent/'run_SIM.py').read_text().split('checks={};rows=[]')[0])
from sims.joint_chain_sim import calibration,GAIN,SENSOR,BIAS,FRAME,SESSION,ChainInput,Permit,load_config,derive_thresholds,force_budget_thresholds
results=json.loads((out/'M0/checks.json').read_text())
def save(): (out/'M0/checks.json').write_text(json.dumps(results,indent=2,allow_nan=False))
def static(q,f_tool=None,n=500):
    tau,w=read(q,load=None if f_tool is None else ('tool',(np.linalg.inv(arm.sensor_in_link7)@arm.tool0_in_link7)[:3,3],f_tool))
    noise=W.rng.normal(0,np.r_[[.15]*3,[.01]*3]/np.sqrt(n/2))
    return W.raw_torque(tau,n).mean(axis=0),w+noise
W.measure_static=static
def blocks(chain,seconds,payload,baseline):
    global model,d
    import copy
    rt=copy.deepcopy(root)
    if payload:
        body=SubElement(rt.find(".//body[@name='tool']"),'body',name='box',pos='0 0 .3')
        SubElement(body,'inertial',mass='20',pos='0 0 0',diaginertia='.3 .3 .3')
    model=m.MjModel.from_xml_string(tostring(rt,encoding='unicode'));d=m.MjData(model)
    by={'STATIC':[],'LOW_SPEED':[]}; counts={};first=None; reasons={}; modes={};cache={}; amp=np.deg2rad([3,2,4,3,2,2,3]);wfreq=.4
    for k in range(round(seconds*50)):
        times=(k*20+np.arange(20))*.001
        # Smooth periodic trajectory with stationary dwells.
        t=times%30;u=np.maximum(0,t-10);angle=wfreq*u
        f=(1-np.cos(angle))**2;df=2*(1-np.cos(angle))*np.sin(angle)*wfreq
        ddf=2*(np.sin(angle)**2+(1-np.cos(angle))*np.cos(angle))*wfreq**2
        # One full cosine period then dwell, continuous q, qd and qdd.
        mask=u>=2*np.pi/wfreq
        for x in (f,df,ddf):x[mask]=0
        tor=[];wr=[]
        for i in range(20):
            q=W.q_home+amp*f[i]
            key=(k*20+i)%30000
            if key not in cache:cache[key]=read(q,amp*df[i],amp*ddf[i])
            tv,wv=cache[key];tor.append(tv)
            if i%2==0:wr.append(wv)
        tor=np.asarray(tor);raw=np.full(7,np.nan)
        from sims.joint_chain_sim import QUANTUM,JITTER,ZERO
        for j in SENSOR:
            raw[j]=(np.round((tor[:,j]*GAIN[j]+ZERO[j])/QUANTUM[j]+W.rng.normal(0,JITTER[j],20))*QUANTUM[j]*1000).mean()
        wrench=np.mean(wr,axis=0)+BIAS+W.rng.normal(0,np.r_[[.15]*3,[.01]*3]/np.sqrt(10))
        stamp=(k+1)*.02
        ext=np.linalg.norm((wrench-BIAS-W.tool_wrench(q,W.truth.frames(q),payload=payload))[:3])
        inp=ChainInput(stamp,SESSION,q,raw,np.where(np.isfinite(raw),20,0),wrench,stamp-.0005,FRAME,BIAS,True,ext,chain.lock.urdf_sha256,averaging_lag_s=.0095)
        reaction,s=chain.update(inp,stamp+.002,Permit.NULL_YIELD)
        modes[reaction.mode]=modes.get(reaction.mode,0)+1
        reasons[s['reason']]=reasons.get(s['reason'],0)+1
        counts[s['state']]=counts.get(s['state'],0)+1
        if s['regime'] in by and s['residual'] is not None and k>50:by[s['regime']].append(s['residual'].copy())
        if s['state'] in ('LINK','BOTH') and first is None:first=stamp
    return by,dict(states=counts,modes=modes,reasons=reasons,first_false_contact_s=first)
vals=results['6']['threshold_nm']
from sims.model_mismatch_study import models
_,unified=models(W)
for j in (2,3):
    b=unified.bodies[j];W.truth.bodies[j]=b;node=root.find(".//body[@name='"+arm.bodies[j].name+"']/inertial");I=b.inertia
    node.attrib.update(mass=str(b.mass),pos=v(b.com),fullinertia=v(I[(0,1,2,0,0,1),(0,1,2,1,2,2)]))
model=m.MjModel.from_xml_string(tostring(root,encoding='unicode'));d=m.MjData(model)
W.report={};W.rng=np.random.default_rng(7)
cal,contract,params=calibration(W);rms=next(x for key,x in W.report.items() if key.startswith('B2 标定后'))
cfg=W._write_config('mismatch',W.evidence('RESIDUAL'),contract,params)
base,_=blocks(load_config(cfg).build_chain(),30,0,True)
ratios={k:(derive_thresholds(vv)[SENSOR]/np.array(vals[k])).tolist() for k,vv in base.items()}
results['10']=dict(status='PASS' if all(2/3<=x<=1.5 for r in ratios.values() for x in r) and np.all(np.array(rms)<[.5,.5,.2,.2]) else 'FAIL',holdout_rms_nm=rms,threshold_ratios=ratios);save()
