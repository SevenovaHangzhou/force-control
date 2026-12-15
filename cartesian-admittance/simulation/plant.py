import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as R
from pathlib import Path
import sys
P=Path(__file__).resolve().parent
sys.path.insert(0, str(P.parent))
from la77_cartesian_shadow.core import Channel, ARMS
m=mj.MjModel.from_xml_path(str(P/'plant.xml'))
Q=np.array([-.00054795,.74344139,-1.21291142,.36995302,-2.36626124,-.06871755,1.54840979,1.23725138,-.82908066,1.50985654,-.21725003,2.36505083,-.03393932,-1.55492921,-1.57071244])
names=[m.joint(i).name for i in range(15)]
wire=[names.index(s+'_joint'+str(k)) for s in ('right','left') for k in range(1,8)]+[names.index('updown')]
assert len(set(wire))==15
def new():
    d=mj.MjData(m)
    d.qpos[:]=Q
    mj.mj_forward(m,d)
    return d
def pose(d,b):
    return d.xpos[b].copy(),d.xmat[b].reshape(3,3).copy()
def idx(g):
    n=m.geom(g).name.split('@')[0]
    return (n.split('_')[0],8 if 'tool_link' in n else int(n[-1])) if n.startswith(('left_','right_')) else ('fixed',0)
pairs=[]
for i in range(m.ngeom):
    for j in range(i):
        a,b=idx(i),idx(j)
        if a[0]==b[0] and abs(a[1]-b[1])<=1:continue
        if a[0]=='fixed' and b[1]==1 and m.geom(i).name=='arm_carriage':continue
        if b[0]=='fixed' and a[1]==1 and m.geom(j).name=='arm_carriage':continue
        pairs.append((i,j))
def distances(d):
    return np.array([mj.mj_geomDistance(m,d,i,j,.15,None) for i,j in pairs])
def pair(k):return '/'.join(m.geom(i).name for i in pairs[k])
if __name__=='__main__':
    d=new()
    for s in ARMS:
        p,r=pose(d,m.body(s+'_tool0').id)
        u,v=pose(d,m.body(s+'_ft_sensor_link').id)
        print(s,p,v.T@(p-u),np.round(r.T@v,3))
        assert np.allclose(v.T@(p-u),[0,0,.1172])
    a=distances(d)
    for k in a.argsort()[:10]:print(pair(k),a[k])
