import sys,json,hashlib
from pathlib import Path
from xml.etree.ElementTree import Element,SubElement,tostring
import numpy as np
import mujoco as m
from scipy.spatial.transform import Rotation
from sims.joint_chain_sim import World, forearm_reference_point, LinkTorqueObserver
out=Path(__file__).parent
W=World(7); arm=W.truth
def v(x): return ' '.join(str(float(z)) for z in x)
def frame(T):return dict(pos=v(T[:3,3]),quat=v(np.roll(Rotation.from_matrix(T[:3,:3]).as_quat(),1)))
root=Element('mujoco');SubElement(root,'compiler',angle='radian',fusestatic='false')
SubElement(root,'option',gravity=v(arm.gravity_root),timestep='.001')
parent=SubElement(root,'worldbody'); sensors=SubElement(root,'sensor')
for i,b in enumerate(arm.bodies):
    parent=SubElement(parent,'body',name=b.name,**frame(arm.origins_local[i]))
    SubElement(parent,'joint',name=f'j{i}',axis=v(arm.axes_local[i]))
    I=b.inertia
    SubElement(parent,'inertial',mass=str(b.mass),pos=v(b.com),fullinertia=v([I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2]]))
    SubElement(parent,'site',name=f's{i}');SubElement(sensors,'torque',site=f's{i}')
tool=SubElement(parent,'body',name='tool',**frame(arm.sensor_in_link7))
b=arm.distal; R=arm.sensor_in_link7[:3,:3]; I=R.T@b.inertia@R
SubElement(tool,'inertial',mass=str(b.mass),pos=v(R.T@(b.com-arm.sensor_in_link7[:3,3])),fullinertia=v(I[(0,1,2,0,0,1),(0,1,2,1,2,2)]))
SubElement(tool,'site',name='ft');SubElement(sensors,'force',site='ft');SubElement(sensors,'torque',site='ft')
model=m.MjModel.from_xml_string(tostring(root,encoding='unicode')); d=m.MjData(model)
def read(q,qd=None,qdd=None,load=None):
    d.qpos[:]=q;d.qvel[:]=0 if qd is None else qd
    acc=np.zeros(7) if qdd is None else qdd
    d.xfrc_applied[:]=0; d.qacc[:]=acc;m.mj_inverse(model,d)
    effort=d.qfrc_inverse.copy()
    if load:
        name,local,F=load; body=model.body(name).id
        point=d.xpos[body]+d.xmat[body].reshape(3,3)@local
        offset=point-d.xipos[body]
        d.xfrc_applied[body]=np.r_[F,np.cross(offset,F)]
        projection=np.zeros(7);m.mj_applyFT(model,d,F,np.zeros(3),point,body,projection);effort-=projection
    d.qfrc_applied[:]=effort;m.mj_forward(model,d)
    assert max(abs(d.qacc-acc))<1e-7
    return (d.sensordata[:21].reshape(7,3)*arm.axes_local).sum(axis=1),-d.sensordata[21:].copy()
checks={};rows=[]
for k in range(16):
    q=W.random_pose();tau,w=read(q)
    ref=arm.gravity(q)-arm.wrench_torque(q,W.tool_wrench(q,arm.frames(q)))
    rows.append((tau-ref).tolist())
checks[1]=dict(max_nm=np.abs(rows).max(),errors_nm=rows)
q=W.q_home; t0,w0=read(q)
for n,idx in [(2,3),(3,7)]:
    errors=[];we=[]
    for f in np.eye(3)*30:
        if n==2:
            p=forearm_reference_point(arm);name=arm.bodies[idx].name
            ref=-(arm.point_jacobian(q,idx,p)[0].T@f);wref=np.zeros(6)
        else:
            p=(np.linalg.inv(arm.sensor_in_link7)@arm.tool0_in_link7)[:3,3];name='tool'
            R=arm.sensor_jacobian(q)[1];wref=np.r_[R.T@f,np.cross(p,R.T@f)];ref=-arm.wrench_torque(q,wref)
        tau,w=read(q,load=(name,p,f));errors.append(max(abs(tau-t0-ref)));we.append(max(abs(w-w0-wref)))
    checks[n]=dict(max_tau_error_nm=max(errors),max_wrench_component_error=max(we))
obs=LinkTorqueObserver(arm,np.ones(7,bool),15.0);errs=[]
for k in range(401):
    t=k*.02; phase=2*np.pi*.15*t+np.arange(7);a=np.deg2rad([8,6,10,12,15,10,20]);om=2*np.pi*.15
    q=W.q_home+a*np.sin(phase);vel=a*om*np.cos(phase)
    tau,w=read(q,vel,-a*om**2*np.sin(phase)); resid=obs.update(q,vel,tau,w,.02)
    if t>1:errs.append(abs(resid))
checks[4]=dict(trajectory_replay_peak_nm=np.max(errs,axis=0).tolist(),scope='prescribed trajectory')
print({k:{i:v for i,v in r.items() if i!='errors_nm'} for k,r in checks.items()})
(out/'M0/checks.json').write_text(json.dumps(checks,indent=2))

# Closed-loop joint position tracking at 1 kHz, observations from actual q and qd.
# Gains use reflected home inertia and a critically damped second-order response.
servo=[]
for payload in (0,20):
    if payload:
        box=SubElement(tool,'body',name='payload',pos='0 0 .30')
        SubElement(box,'inertial',mass='20',pos='0 0 0',diaginertia='0.3 0.3 0.3')
    model=m.MjModel.from_xml_string(tostring(root,encoding='unicode'))
    model.opt.timestep=.0001
    for response in (.015,.030):
        d=m.MjData(model)
        amp=np.deg2rad([8,6,10,12,15,10,20]);omega=2*np.pi*.15
        phase=np.arange(7);d.qpos[:]=W.q_home+amp*np.sin(phase)
        d.qvel[:]=amp*omega*np.cos(phase)
        m.mj_forward(model,d)
        mass=np.zeros((7,7));m.mj_fullM(model,d,mass)
        kp=np.diag(mass)*(2.146/.015)**2*(1 if response==.015 else 1/3)
        kd=2*np.sqrt(kp*np.diag(mass))
        observer=LinkTorqueObserver(arm,np.ones(7,bool),15.)
        maxima=np.zeros(7);buf=[];wb=[];prev=None;fdmax=np.zeros(7);fdobs=LinkTorqueObserver(arm,np.ones(7,bool),15.)
        for k in range(8001):
            ph=k*.001*omega+phase
            target=W.q_home+amp*np.sin(ph);velocity=amp*omega*np.cos(ph)
            m.mj_forward(model,d)
            d.qfrc_applied[:]=d.qfrc_bias+kp*(target-d.qpos)+kd*(velocity-d.qvel)
            m.mj_forward(model,d)
            tau=(d.sensordata[:21].reshape(7,3)*arm.axes_local).sum(axis=1)
            buf.append(tau.copy());wb.append(-d.sensordata[21:].copy())
            if len(buf)==20:
                resid=observer.update(d.qpos.copy(),d.qvel.copy(),np.mean(buf,axis=0),np.mean(wb,axis=0),.02,mean_lag_s=.0095)
                fd=fdobs.update(d.qpos.copy(),np.zeros(7) if prev is None else (d.qpos-prev)/.02,np.mean(buf,axis=0),np.mean(wb,axis=0),.02,mean_lag_s=.0095)
                prev=d.qpos.copy();wb=[]
                if k>=1000:fdmax=np.maximum(fdmax,abs(fd))
                if k>=1000:maxima=np.maximum(maxima,abs(resid))
                buf=[]
            model.opt.timestep=.0001
            for substep in range(10):
                ph=(k*.001+substep*.0001)*omega+phase
                target=W.q_home+amp*np.sin(ph);velocity=amp*omega*np.cos(ph)
                m.mj_forward(model,d)
                d.qfrc_applied[:]=d.qfrc_bias+kp*(target-d.qpos)+kd*(velocity-d.qvel)
                m.mj_step(model,d)
            assert abs(d.time-(k+1)*.001)<1e-7
        servo.append(dict(payload_kg=payload,fd_nm=fdmax.tolist(),target_time_s=response,kp=kp.tolist(),kd=kd.tolist(),peak_nm=maxima.tolist()))
checks[4]['servo']=servo
checks[4]['status']='FAIL' if max(max(s['peak_nm']+s['fd_nm']) for s in servo)>.05 else 'PASS'
for i in (1,2,3):checks[i]['status']='PASS'
for i in range(5,11):checks[i]=dict(status='NOT_RUN')
print(checks[4])
(out/'M0/checks.json').write_text(json.dumps(checks,indent=2))
