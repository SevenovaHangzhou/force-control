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
results['7']['status']='PASS' if all(set(x['modes'])=={'NONE'} and x['first_false_contact_s'] is None and x['states'].get('UNKNOWN',0)<10 for x in results['7']['runs'].values()) else 'FAIL'
save()
if results['7']['status']!='PASS':quit()
# Retain the candidate timing, lease and publication gates. Substitute the
# first-order position plant with a seven-axis MuJoCo physics step.
import inspect
import sims.joint_chain_sim as sim
import copy
model=m.MjModel.from_xml_string(tostring(root,encoding='unicode'));model.opt.timestep=.0001
def plant_setup():
    global dat,kp,kd,prior,history
    dat=m.MjData(model);dat.qpos[:]=W.q_home;m.mj_forward(model,dat)
    mass=np.zeros((7,7));m.mj_fullM(model,dat,mass)
    kp=np.diag(mass)*(2.146/.015)**2;kd=2*np.sqrt(kp*np.diag(mass))
    prior=W.q_home.copy();history=[]
def advance(cmd,t,link_force):
    global prior
    speed=(cmd-prior)/.001;prior=cmd.copy()
    for step in range(10):
        m.mj_forward(model,dat)
        dat.qfrc_applied[:]=dat.qfrc_bias+kp*(cmd-dat.qpos)+kd*(speed-dat.qvel)
        if link_force:
            j,p=link_force['point'];i=model.body(arm.bodies[j].name).id
            point=dat.xpos[i]+dat.xmat[i].reshape(3,3)@p
            f=np.asarray(link_force['force'](t,point))
            dat.xfrc_applied[i]=np.r_[f,np.cross(point-dat.xipos[i],f)]
        m.mj_step(model,dat)
    m.mj_forward(model,dat)
    return dat.qpos.copy()
def track(batch):history.append(bool(batch['final']))
source=inspect.getsource(sim.run)
source=source.replace('q = q + (cmd - q) * (dt / tau_servo)','q[li] = advance(cmd[li],t,link_force)')
source=source[:source.index('        if k % 4 == 0:')]+'''        tau_true=(dat.sensordata[:21].reshape(7,3)*truth.axes_local).sum(axis=1)
        w_true=-dat.sensordata[21:].copy();truth_t=t
'''+source[source.index('        sample = W.raw_torque'):];source=source.replace('ctl.receive(batch, t + 0.002);','track(batch);ctl.receive(batch, t + 0.002);')
ns=dict(vars(sim),advance=advance,track=track);g=sim.geometry(W,cal)
plant_setup();ns['dat']=dat;exec(source,ns)
direction=np.cos(np.deg2rad(25))*g['swivel']+np.sin(np.deg2rad(25))*g['bend']
push=dict(point=(3,g['mid']),force=lambda t,pc:direction*(30 if t>=1 else 0))
eng,ctl,log,_,sup=ns['run'](W,5,cfg,link_force=push,lease_until=2)
fb=next((r['t'] for r in log if r['sup']=='FALLBACK'),None)
seq=sim.sequence(log);final=bool(history and history[-1] and history.count(True)==1)
plant_setup();ns['dat']=dat
eng2,_,bad,_,sup2=ns['run'](W,2,cfg,link_force=push,runtime_hash='0'*64)
results['8']=dict(status='PASS' if 'NULL_YIELD' in seq and fb and final and eng.phase=='DONE' and eng2.published==0 else 'FAIL',sequence=seq,fallback_s=fb,final_last=final,phase=eng.phase,fault=eng.fault,invalid_hash_batches=eng2.published)
save()
if results['8']['status']!='PASS':quit()
q=W.q_home
_,w0=read(q);_,w1=read(q,load=('tool',(np.linalg.inv(arm.sensor_in_link7)@arm.tool0_in_link7)[:3,3],np.array([0,8,0])))
t1=thr['STATIC'][0];ok,_,z=sim.bias_update_consistent(cal,q,np.zeros(7),np.isfinite(t1),t1,BIAS,BIAS+w1-w0)
results['9']=dict(status='FAIL' if ok else 'PASS',ratio=z[SENSOR].tolist());save()
if ok:quit()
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
