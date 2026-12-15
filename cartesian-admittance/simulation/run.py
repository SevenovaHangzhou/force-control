from plant import *
import json,sys
OUT=P/'return_trials'
OUT.mkdir(exist_ok=True)
D=new()
d0=distances(D)
assert d0.min()>0
# Lower bound via body-frame convex mesh bounding spheres each inspection.
I,J=np.array(pairs).T
radii=m.geom_rbound[I]+m.geom_rbound[J]
def check(d):
    a=d.geom_xpos[I]-d.geom_xpos[J]
    idxs=np.flatnonzero(np.einsum('ij,ij->i',a,a)<(radii+.04)**2)
    return min((mj.mj_geomDistance(m,d,int(I[k]),int(J[k]),.04,None),int(k)) for k in idxs)

def trial(side,axis,sign,mode='normal',wn=75):
    d=new()
    b=m.body(side+'_tool0').id
    p0,r0=pose(d,b)
    s=slice(1,8) if side=='left' else slice(8,15)
    other=slice(8,15) if side=='left' else slice(1,8)
    target=Q.copy()
    zero=1797220309994523539
    ch=Channel(side)
    serial,mass=ARMS[side]
    flags=dict(writer_pid='1',session_zero=zero,calibration_id='virtual',model_kind='physical',
               tool_version='A10',source_valid='True',mass_kg=mass)
    jac=np.zeros((6,15))
    a=np.zeros((4000,17))
    closest=(1.,0)
    start_fault=None
    first=slice(0,3) if axis<3 else slice(3,6)
    for i in range(len(a)):
        t=i/1000
        p,r=pose(d,b)
        x=np.r_[r0.T@(p-p0),R.from_matrix(r0.T@r).as_rotvec()]
        cmd=np.zeros(6)
        if 1200<=i<2200:
            cmd[axis]=sign*(12 if axis<3 else 2)
            if mode=='extended':
                cmd[axis]=sign*(20 if axis<3 else 3)
            if mode=='overload' and i>=1650:cmd[axis]=sign*32
        f=cmd[:3]
        mom=cmd[3:]
        # Measured ideal external wrench referenced to sensor, not tool.
        fx,fy,fz=f
        tx,ty,tz=mom
        raw=(fy,-fx,fz,ty+.1172*fx,-tx+.1172*fy,tz)
        if i%2==0:
            for key in ('source_valid','coverage_supported'):ch.mark(key,True,t)
            ch.diagnostics(serial,flags,t,zero+i*1000000)
            if mode=='loss' and 1650<=i<1790:ch.healthy(t)
            else:ch.sample(zero+i*1000000,zero+i*1000000,t,ch.frame,raw)
            if i==1100:assert ch.command('activate',t)
            if mode=='freeze' and i==1650:assert ch.command('freeze',t)
            if mode=='freeze' and i==3100:assert ch.command('exit',t)
            if ch.state=='FAULT' and start_fault is None:start_fault=i
            if ch.state in ('ACTIVE','FROZEN'):
                mj.mj_jac(m,d,jac[:3],jac[3:],p,b)
                y=np.r_[p0+r0@ch.x[:3]-p,R.from_matrix(r0@R.from_euler('xyz',ch.x[3:]).as_matrix()@r.T).as_rotvec()]
                M=jac[:,s]
                step=M.T@np.linalg.solve(M@M.T+.001**2*np.eye(6),y)
                target[s]=d.qpos[s]+np.clip(step,-.006,.006)
        if i%40==0:
            closest=min(closest,check(d))
        assert np.all(target>m.jnt_range[:,0]) and np.all(target<m.jnt_range[:,1])
        packet=target[wire]
        sent=np.empty_like(target)
        sent[wire]=packet
        assert np.allclose(sent,target) and packet[-1]==Q[0]
        qdd=(sent-d.qpos)*wn**2-2*wn*d.qvel
        mj.mj_mulM(m,d,d.qfrc_applied,qdd)
        d.qfrc_applied[:]+=d.qfrc_bias-d.qfrc_passive
        mj.mj_applyFT(m,d,r@f,r@mom,p,b,d.qfrc_applied)
        a[i]=[t,cmd[axis],*ch.x,*x,abs(d.qpos[0]-Q[0]),max(abs(d.qpos[other]-Q[other])),max(abs(d.qvel))]
        mj.mj_step(m,d)
    scale=1000 if axis<3 else 180/np.pi
    z=a[:,8+axis]*scale*sign
    start=np.flatnonzero(z[1200:2200]>(1 if axis<3 else .1))
    name=side+'_'+str(axis)+'_'+str(sign)+'_'+mode+'_'+str(wn)
    np.save(OUT/(name+'.npy'),a)
    result=dict(name=name,peak=float(z.max()),onset_ms=int(start[0]) if len(start) else None,
        return_error=float(abs(z[-1])),clearance_mm=closest[0]*1e3,pair=pair(closest[1]),
        updown_mm=float(max(a[:,14])*1e3),other_deg=float(np.rad2deg(max(a[:,15]))),
        final=ch.state,reason=ch.reason,fault_ms=start_fault,
        extra_mm=float(max(abs(z[start_fault:]-z[start_fault]))) if start_fault else None)
    print(name,round(z.max(),3),round(z[-1],4),round(closest[0]*1000,2),ch.state,flush=True)
    return result
if __name__=='__main__':
    if 'quick' in sys.argv:
        trial('left',2,1)
    else:
        results=[]
        for side in ARMS:
            for axis in range(6):
                for sign in [-1,1]:results.append(trial(side,axis,sign))
            for mode in ['freeze','loss','overload']:
                results.append(trial(side,2,1,mode))
            for wn in [45,120]:results.append(trial(side,2,1,wn=wn))
        for side in ARMS:
            for axis in range(6):
                for sign in [-1,1]:
                    results.append(trial(side,axis,sign,'extended'))
        (OUT/'results.json').write_text(json.dumps(results,indent=2))
