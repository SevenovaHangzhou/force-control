"""Offline only. Keep the deployed controller, model and default gains untouched."""
import csv
import hashlib
import json
from itertools import product
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from plant import *
from run import check
import la77_cartesian_shadow.core as core

OUT=P/'sweep_results'
OUT.mkdir(exist_ok=True)
AXES=('X','Y','Z','Rx','Ry','Rz')
BASE=(350,140,18,4)


def trial(args):
    tag,gains,side,axis,sign,level,wn,cycles=args
    k,b,kr,br=gains
    core.LINEAR=replace(core.LINEAR,stiffness=k,damping=b)
    core.ANGULAR=replace(core.ANGULAR,stiffness=kr,damping=br)
    ch=Channel(side,linear=core.LINEAR)
    d=new()
    s=slice(1,8) if side=='left' else slice(8,15)
    body=m.body(side+'_tool0').id
    p0,r0=pose(d,body)
    jac=np.zeros((6,15))
    zero=1797220309994523539
    serial,mass=ARMS[side]
    flags=dict(writer_pid='1',session_zero=zero,calibration_id='virtual',
               model_kind='physical',tool_version='A10',source_valid='True',mass_kg=mass)
    q=Q.copy()
    rng=np.random.default_rng(1527)
    a=np.zeros((1200+cycles*5000,14))
    closest=(1.,0)
    failure=''
    joint_peak=0.
    assert abs(m.opt.timestep-.001)<1e-9
    for i in range(len(a)):
        t=i/1000
        p,r=pose(d,body)
        delta=r0.T@(p-p0)
        rot=R.from_matrix(r0.T@r).as_rotvec()
        force=np.zeros(6)
        if i>=1200:
            n,j=divmod(i-1200,5000)
            if j<1000:
                force[axis]=sign*level*(-1)**n
        measured=force.copy()
        if cycles>1:
            measured[:3]+=rng.normal(0,.18,3)+[.7,-.3,.4]
            measured[3:]+=rng.normal(0,.015,3)
        fx,fy,fz,tx,ty,tz=measured
        raw=(fy,-fx,fz,ty+.1172*fx,-tx+.1172*fy,tz)
        if i%2==0:
            for key in ('source_valid','coverage_supported'):
                ch.mark(key,True,t)
            stamp=zero+i*1000000
            ch.diagnostics(serial,flags,t,stamp)
            ch.sample(stamp,stamp,t,ch.frame,raw)
            if i==1100:
                assert ch.command('activate',t)
            if ch.state=='FAULT':
                failure=ch.reason
                break
            if ch.state=='ACTIVE':
                mj.mj_jac(m,d,jac[:3],jac[3:],p,body)
                y=np.concatenate((r0@ch.x[:3]-(p-p0),
                    R.from_matrix(r0@R.from_euler('xyz',ch.x[3:]).as_matrix()@r.T).as_rotvec()))
                mat=jac[:,s]
                step=mat.T@np.linalg.solve(mat@mat.T+1e-6*np.eye(6),y)
                if tag.startswith('posture'):
                    # Project posture recovery onto the current Jacobian null space.
                    rest=Q[s]-d.qpos[s]
                    step+=rest-mat.T@np.linalg.solve(mat@mat.T+1e-6*np.eye(6),mat@rest)
                q[s]=d.qpos[s]+np.clip(step,-.006,.006)
        joint_peak=max(joint_peak,float(np.max(abs(d.qpos[s]-Q[s]))))
        if i%20==0:
            closest=min(closest,check(d))
        if closest[0]<=0 or not (np.all(q>m.jnt_range[:,0]) and np.all(q<m.jnt_range[:,1])
            and np.all(d.qpos>m.jnt_range[:,0]) and np.all(d.qpos<m.jnt_range[:,1])):
            failure='geometry_or_limit'
            break
        mj.mj_mulM(m,d,d.qfrc_applied,(q-d.qpos)*wn**2-2*wn*d.qvel)
        d.qfrc_applied[:]+=d.qfrc_bias-d.qfrc_passive
        mj.mj_applyFT(m,d,r@force[:3],r@force[3:],p,body,d.qfrc_applied)
        a[i]=[t,force[axis],*ch.x,*delta,*rot]
        mj.mj_step(m,d)
    name='_'.join(map(str,[tag,*gains,side,AXES[axis],sign,level,wn]))
    np.save(OUT/(name+'.npy'),a[:i if failure else i+1])
    rows=[]
    for cycle in range(cycles):
        row=dict(tag=tag,K=k,B=b,Kr=kr,Br=br,side=side,axis=AXES[axis],
                 sign=sign*(-1)**cycle,load=level,servo=wn,cycle=cycle+1,
                 clearance_mm=round(closest[0]*1000,3),failure=failure,nearest=pair(closest[1]),
                 max_joint_deg=round(np.rad2deg(joint_peak),3),
                 end_joint_deg=round(np.rad2deg(np.max(abs(d.qpos[s]-Q[s]))),4))
        rows.append(row)
        if failure:
            break
        z=a[1200+5000*cycle:6200+5000*cycle]
        axis_data=z[:,8+axis]*row['sign']*(1000 if axis<3 else 180/np.pi)
        xyz=np.linalg.norm(z[:,8:11],axis=1)*1000
        angle=np.rad2deg(np.linalg.norm(z[:,11:],axis=1))
        err=np.maximum(xyz,angle/.1)
        outside=np.flatnonzero(err[1000:]>1)
        settle=int(outside[-1]+1) if len(outside) else 0
        threshold=1 if axis<3 else .1
        peak=axis_data.max()
        onset=np.flatnonzero(axis_data[:1000]>threshold)
        beyond=max(0.,-axis_data[1000:].min())
        signs=np.sign(axis_data[1000:][abs(axis_data[1000:])>threshold])
        reversals=int(np.count_nonzero(np.diff(signs)))
        row.update(peak=round(peak,4),onset_ms=int(onset[0]) if len(onset) else -1,
                   peak_rate=round(abs(np.diff(axis_data)).max()*1000,3),
                   return_ms=settle if settle<=3800 else -1,reverse=round(beyond,5),
                   crossings=reversals,final_mm=round(xyz[-1],6),final_deg=round(angle[-1],6),
                   passed=bool(len(onset) and settle<=3800 and beyond<=threshold and not reversals))
    return rows


def run(tasks,file):
    with ProcessPoolExecutor(max_workers=4) as pool:
        data=[row for block in pool.map(trial,tasks) for row in block]
    with (OUT/file).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in data for k in row)))
        w.writeheader()
        w.writerows(data)
    print(file,len(data),'pass',sum(bool(x.get('passed')) for x in data))


if __name__=='__main__':
    if 'scan' in sys.argv:
        tasks=[('grid',(k,b,18,4),'left',0,1,20,75,1)
               for k,b in product([50,80,120,200,350],[35,50,70,100,140])]
        tasks += [('grid',(350,140,k,b),'left',4,1,3,75,1)
                  for k,b in product([12,18,24],[2,3,4,6])]
        run(tasks,'grid.csv')
    if 'cross' in sys.argv:
        tasks=[('cross',g,side,ax,sgn,20 if ax<3 else 3,75,1)
               for g,side,ax,sgn in product([BASE,(200,70,12,3),(280,90,18,3),(350,100,18,4)],
                                             ARMS,range(6),[-1,1])]
        run(tasks,'cross.csv')
    if 'endurance' in sys.argv:
        gains=(350,100,18,4)
        tasks=[('repeat',gains,side,ax,1,20 if ax<3 else 3,75,24)
               for side,ax in product(ARMS,[0,4])]
        tasks += [('servo',gains,side,ax,sgn,20 if ax<3 else 3,wn,1)
                  for side,ax,sgn,wn in product(ARMS,range(6),[-1,1],[45,120])]
        run(tasks,'endurance.csv')
    if 'margin' in sys.argv:
        tasks=[('margin',g,'right',ax,-1 if ax!=1 else sg,20 if ax<3 else 3,45,1)
               for g in [(350,100,18,4),(350,140,18,4),(420,110,24,4),(500,120,30,5)]
               for ax,sg in [(1,-1),(1,1),(0,-1),(5,-1),(3,-1)]]
        run(tasks,'margin.csv')
    if 'posture' in sys.argv:
        tasks=[(tag,(350,100,18,4),'right',ax,-1,20 if ax<3 else 3,45,1)
               for tag,ax in product(['control','posture'],[1,5])]
        run(tasks,'posture.csv')
    if 'final' in sys.argv:
        gains=(350,100,18,4)
        tasks=[('posture_verify',gains,side,ax,sgn,20 if ax<3 else 3,wn,1)
               for side,ax,sgn,wn in product(ARMS,range(6),[-1,1],[45,75,120])]
        tasks += [('posture_repeat',gains,side,ax,1,20 if ax<3 else 3,75,24)
                  for side,ax in product(ARMS,[0,4])]
        run(tasks,'final.csv')
