from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation as Rot
import mujoco as mj
from hashlib import sha256
import json,shutil

p=Path(__file__).resolve().parent
import argparse
parser=argparse.ArgumentParser()
parser.add_argument('--meshes',type=Path,required=True)
parser.add_argument('--model',type=Path,required=True)
args=parser.parse_args()
src=args.meshes
shutil.copy2(args.model,p/'model.urdf')
shutil.copy2(p.parent/'la77_cartesian_shadow/core.py',p/'core.py')
root=ET.parse(p/'model.urdf').getroot()
mjcf=ET.Element('mujoco',model='A10 dual sim')
E=ET.SubElement
E(mjcf,'compiler',angle='radian',balanceinertia='true')
E(mjcf,'option',timestep='0.001',integrator='implicitfast',gravity='0 0 -9.80665')
asset=E(mjcf,'asset')
world=E(mjcf,'worldbody')
links={l.get('name'):l for l in root.findall('link')}
joints=[j for j in root.findall('joint') if j.find('child') is not None]
hashes={}
def fmt(x):return ' '.join(f'{v:.10g}' for v in x)
def xf(obj):
    o=obj.find('origin')
    if o is None:return {}
    r=Rot.from_euler('xyz',np.fromstring(o.get('rpy','0 0 0'),sep=' '))
    return dict(pos=o.get('xyz','0 0 0'),quat=fmt(np.roll(r.as_quat(),1)))
def body(parent,joint):
    name=joint.find('child').get('link')
    arm=name.startswith(('left_','right_'))
    if not arm and name not in ['base_link','arm_carriage','H1_Link','H2_Link','head_mid360','head_camera_left']:return
    b=E(parent,'body',name=name,**xf(joint))
    tag=joint.get('name')
    link=links[name]
    if tag=='updown' or (arm and joint.get('type')=='revolute'):
        lim=joint.find('limit')
        E(b,'joint',name=tag,axis=joint.find('axis').get('xyz'),type='slide' if tag=='updown' else 'hinge',limited='true',
          range=lim.get('lower')+' '+lim.get('upper'),armature='0.08',damping='1')
    if tag in ['H1_joint','H2_joint']:
        rot=Rot.from_rotvec(np.fromstring(joint.find('axis').get('xyz'),sep=' ')*(-.668917 if tag=='H1_joint' else -.01583))
        b.set('quat',fmt(np.roll((Rot.from_quat(np.roll(np.fromstring(b.get('quat'),sep=' '),-1))*rot).as_quat(),1)))
    inert=link.find('inertial')
    if inert is not None:
        I=inert.find('inertia')
        R=Rot.from_quat(np.roll(np.fromstring(xf(inert)['quat'],sep=' '),-1)).as_matrix()
        tensor=np.array([[float(I.get('i'+''.join(sorted(a+c)))) for a in 'xyz'] for c in 'xyz'])
        t=R@tensor@R.T
        E(b,'inertial',pos=xf(inert)['pos'],mass=inert.find('mass').get('value'),fullinertia=fmt(t[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
    for col in link.findall('collision'):
        mesh=col.find('geometry/mesh')
        if mesh is None:continue
        file=src/Path(mesh.get('filename')).name
        if name=='arm_carriage':file=src/'updown_link.stl'
        if not file.exists():raise FileNotFoundError(file)
        raw=file.read_bytes()
        hashes[name]=[file.name,sha256(raw).hexdigest()]
        points=np.frombuffer(raw,dtype=[('n','<f4',3),('v','<f4',(3,3)),('attr','<u2')],offset=84)['v'].reshape(-1,3).astype(float)
        parts=[points]
        if name.endswith(('link5','link7')):
            tri=points.reshape(-1,3,3)
            labels=np.floor((tri.mean(1)-points.min(0))/.035).astype(int)
            _,ids=np.unique(labels,axis=0,return_inverse=True)
            parts=[tri[ids==i].reshape(-1,3) for i in range(ids.max()+1)]
        for k,part in enumerate(parts):
            tagname=name if len(parts)==1 else name+'@'+str(k)
            if len(part)<6 or np.linalg.matrix_rank(part-part[0])<3:
                part=np.vstack((part,part+.00002*np.eye(3)[np.arange(len(part))%3],part-.00002*np.eye(3)[np.arange(len(part))%3]))
            hull=ConvexHull(part)
            E(asset,'mesh',name=tagname,vertex=fmt(part[hull.vertices].ravel()))
            E(b,'geom',name=tagname,type='mesh',mesh=tagname,contype='0',conaffinity='0',**xf(col))
    for j in joints:
        if j.find('parent').get('link')==name:body(b,j)
body(world,next(j for j in joints if j.find('child').get('link')=='base_link'))
ET.ElementTree(mjcf).write(p/'plant.xml')
(p/'mesh_hashes.json').write_text(json.dumps(hashes,indent=2))
m=mj.MjModel.from_xml_path(str(p/'plant.xml'))
print(m.nq,m.ngeom,[m.joint(i).name for i in range(m.nq)])
