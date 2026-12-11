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
cal,contract,params=calibration(W)
records=W.report
get=lambda label: next(value for key,value in records.items() if key.startswith(label))
rms=get('B2 标定后')
err=np.abs(np.array(get('B1 标定出的比例'))*np.array([GAIN[j] for j in SENSOR])-1)
results['5']=dict(status='PASS' if max(err)<.03 and np.all(np.array(rms)<[.5,.5,.2,.2]) else 'FAIL',scale_relative_error_rounded=err.tolist(),holdout_rms_nm=rms,notes=records)
save()
if results['5']['status']!='PASS':quit()
def blocks(chain,seconds,payload,baseline):
    global model,d
    import copy
    rt=copy.deepcopy(root)
    if payload:
        body=SubElement(rt.find(".//body[@name='tool']"),'body',name='box',pos='0 0 .3')
        SubElement(body,'inertial',mass='20',pos='0 0 0',diaginertia='.3 .3 .3')
    model=m.MjModel.from_xml_string(tostring(rt,encoding='unicode'));d=m.MjData(model)
    by={'STATIC':[],'LOW_SPEED':[]}; counts={};first=None; reasons={}; amp=np.deg2rad([3,2,4,3,2,2,3]);wfreq=.4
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
            tv,wv=read(q,amp*df[i],amp*ddf[i]);tor.append(tv)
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
        reasons[s['reason']]=reasons.get(s['reason'],0)+1
        counts[s['state']]=counts.get(s['state'],0)+1
        if s['regime'] in by and s['residual'] is not None and k>50:by[s['regime']].append(s['residual'].copy())
        if s['state'] in ('LINK','BOTH') and first is None:first=stamp
    return by,dict(states=counts,reasons=reasons,first_false_contact_s=first)
cfg=W._write_config('baseline',W.evidence('RESIDUAL'),contract,params)
base,info=blocks(load_config(cfg).build_chain(),30,0,True)
thr={};vals={};t2=force_budget_thresholds(cal,W.q_home,50)
for regime,rows in base.items():
    t1=derive_thresholds(rows);thr[regime]=(t1,np.fmax(t2,3*t1));vals[regime]=[float(t1[j]) for j in SENSOR]
reference=np.array([.60,.90,.36,.16]);ratio=np.array(vals['STATIC'])/reference
results['6']=dict(status='REVIEW' if np.any((ratio>2)|(ratio<.5)) else 'PASS',threshold_nm=vals,baseline_info=info,rows={k:len(v) for k,v in base.items()})
save()
if results['6']['status']!='PASS':quit()
cfg=W._write_config('full',W.evidence('YIELD',thr),contract,params,'NULL_YIELD',True)
for kg in (0,20):
    _,info=blocks(load_config(cfg).build_chain(),300,kg,False)
    results['7'].setdefault('runs',{})[str(kg)]=info
    save()
