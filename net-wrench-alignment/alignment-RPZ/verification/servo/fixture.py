"""Synthetic 15-axis fixture. No field parameters, ROS or command endpoints."""
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from integ_operator_web.cartesian.real_collision import CollisionPolicy
from integ_operator_web.cartesian.real_model import ArtifactMink
from admittance_pipeline.mink_servo import ArmMink, RightMink
from admittance_pipeline.servo_shadow import ServoShadow


def rig(separation=.4, *, lift=True, side='right'):
    return arm_fixture(make_model(separation,lift),side)


def make_model(separation=.4,lift=True):
    root = ET.Element('robot', name='servo_fixture')
    ET.SubElement(root,'link',name='world')
    def joint(name,parent,child,kind,axis,offset):
        link = ET.SubElement(root,'link',name=child)
        inertial = ET.SubElement(link,'inertial')
        ET.SubElement(inertial,'mass',value='1')
        ET.SubElement(inertial,'inertia',ixx='1',iyy='1',izz='1',ixy='0',ixz='0',iyz='0')
        ET.SubElement(ET.SubElement(ET.SubElement(link,'collision'),'geometry'),'sphere',radius='.04')
        j = ET.SubElement(root,'joint',name=name,type=kind)
        ET.SubElement(j,'parent',link=parent)
        ET.SubElement(j,'child',link=child)
        ET.SubElement(j,'axis',xyz=axis)
        ET.SubElement(j,'origin',xyz=offset)
        ET.SubElement(j,'limit',lower='-2',upper='2',velocity='1',effort='1')
    joint('lift','world','mount','prismatic' if lift else 'fixed','0 0 1','0 0 0')
    # Both arms use seven revolute joints, with distinct axes and moment arms.
    for side, y in [('left',separation/2), ('right',-separation/2)]:
        parent = 'mount'
        for i, axis in enumerate(('0 0 1','0 1 0','1 0 0','0 1 0','0 0 1','1 0 0','0 1 0'),1):
            child=f'{side}_link{i}'
            joint(f'{side}_joint{i}',parent,child,'revolute',axis,
                  f'.12 {y if i==1 else 0} {.04 if i==4 else 0}')
            parent=child
    names=[f'{s}_joint{i}' for s in ('right','left') for i in range(1,8)]
    if lift:
        names.insert(3,'lift')
    n=len(names)
    params=dict(joints=names,joint_position_lower=[-2.]*n,joint_position_upper=[2.]*n,
                joint_velocity_limits=[1.]*n,joint_acceleration_limits=[2.]*n,position_margins=[.05]*n)
    settings=dict(base_frame='mount',direction_frame='world',
                  arms=dict(left='left_link7',right='right_link7'))
    return ArtifactMink(ET.tostring(root,encoding='unicode'),params,settings=settings,
        mesh_lookup=lambda _:None,collision_policy=CollisionPolicy(.03,.12,.05))


def arm_fixture(model,side):
    names=model.names
    n=len(names)
    rpz=dict(reference_frame='mount',input_frame=side+'_link7',command_ttl_ms=100,pose_sync_tolerance_ms=100,
             r_sc_m=[0.,0.,.10],q_c_s_xyzw=[0.,0.,0.,1.],policy=dict(max_angular_speed=.1),
             forward=dict(max_speed_mps=.03,axis_reference=[0.,1.,0.],up_reference=[0.,0.,1.],continuous_search=True))
    limits=dict(prediction_horizon_s=.02,minimum_sigma=1e-6,qp_damping=1e-7,
                tcp_twist_limit=[.05]*6,joint_velocity_limits=[.8]*7,
                held_tolerance=[.002]*n,anchor_joint_tolerance=[.01]*7)
    solver=(RightMink(model,rpz,model.chains[side],limits) if side=='right'
            else ArmMink(model,rpz,model.chains[side],limits,side=side))
    positions=dict.fromkeys(names,0.)
    for arm in ('left','right'):
        positions[arm+'_joint4']=.35
        positions[arm+'_joint7']=-.35
    identity=dict(epoch=1,task_id='pick-1',source_session_id='1' if side=='right' else '2',session_id='exec-1',
                  scene_id='scene-1',model_id=solver.model_id,calibration_id='fixture',
                  payload_id='empty',origin_id='P')
    base=1_000_000_000
    session=ServoShadow(solver,dict(identity,joint_names=names),positions,base)
    frame=dict(identity,arm=side,joint_names=names,sequence=1,source_ns=base,
               valid_until_ns=base+100_000_000,feedback_ok=True,valid=True,
               positions=positions,anchor=[positions[j] for j in solver.chain.names],
               linear_mps=.01,omega_cup_rad_s=[0.,0.,0.])
    permit=dict(identity,permit_id='offline-1',valid=True,sequence=1,brake_ns=30_000_000,
                from_ns=base,until_ns=base+110_000_000,lower_rad_s=[-.8]*7,upper_rad_s=[.8]*7)
    return SimpleNamespace(solver=solver,session=session,frame=frame,permit=permit,now=base+5_000_000)
