"""Mink kinematics from the actual artifact, without physics or command output.

Optional arm collision constraints use the same artifact's collision geometry.
An offline solution is not permission to execute it on hardware.
"""
from numbers import Real
import xml.etree.ElementTree as ET

import mink
import numpy as np

from .errors import JogError
from .collision_model import artifact_model
from .model import robot_direction_map
from .arm_layout import ArmLayout
from .real_collision import ArmCollision


class ArtifactMink:
    def __init__(self, xml, parameters, *, settings, mesh_lookup, collision_policy, held_joint_names=()):
        self.xml, self.parameters = xml, parameters
        try:
            self.names = tuple(parameters['joints'])
            bounds = [parameters[k] for k in
                      ('joint_position_lower', 'joint_position_upper',
                       'joint_velocity_limits', 'joint_acceleration_limits')]
            margin = np.asarray(parameters['position_margins'], dtype=float)
            deceleration = np.asarray(parameters['stop_deceleration'], dtype=float)
            jerk = np.asarray(parameters['stop_jerk'], dtype=float)
            if parameters.get('position_margin', -1.) != -1.:
                raise ValueError('scalar margin is not supported')
        except (TypeError, ValueError, KeyError) as exc:
            raise JogError('real_limits', 'Rolling 位置余量或制动限值无效') from exc
        self.held_joint_names = tuple(held_joint_names)
        self.layout = ArmLayout(xml, self.names, settings)
        self.chains = self.layout.chains
        self.axis_count = len(self.names)
        self.bounds = np.array(bounds, dtype=float)
        if (self.bounds.shape != (4, self.axis_count)
                or not np.isfinite(self.bounds).all()
                or any(a.shape != (self.axis_count,) or not np.isfinite(a).all()
                       for a in (margin, deceleration, jerk))
                or np.any(margin < 0) or np.any(deceleration <= 0) or np.any(jerk <= 0)):
            raise JogError('real_limits', 'Rolling 模型限值缺失或无效')
        if np.any(self.bounds[2:] <= 0) or np.any(self.bounds[0] + 2 * margin >= self.bounds[1]):
            raise JogError('real_limits', 'Rolling 模型限值范围无效')
        for chain in self.chains.values():
            indices = [self.names.index(n) for n in chain.names]
            for actual, required in ((self.bounds[0, indices], chain.lower),
                                     (self.bounds[1, indices], chain.upper),
                                     (self.bounds[2, indices], chain.velocity)):
                if not np.allclose(actual, required, atol=1e-10, rtol=0):
                    raise JogError('real_limits', 'Rolling 限值与运行 URDF 不一致')
        joints = {j.get('name'): j for j in ET.fromstring(xml).findall('joint')}
        for name in self.layout.auxiliary_names:
            index = self.names.index(name)
            limit = joints[name].find('limit')
            if limit is None or not np.allclose(
                    self.bounds[[0, 1, 2], index],
                    [float(limit.get(k)) for k in ('lower', 'upper', 'velocity')], atol=1e-10, rtol=0):
                raise JogError('real_limits', 'Rolling 辅助轴限值与运行 URDF 不一致')
        self.bounds[0] += margin
        self.bounds[1] -= margin
        self.model, groups, sources = artifact_model(xml, self.names, settings=settings, mesh_lookup=mesh_lookup,
                                                    collisions=collision_policy is not None)
        self.joint_ids = {self.model.joint(i).name: i for i in range(self.model.njnt)}
        self.qpos = {n: int(self.model.jnt_qposadr[j]) for n, j in self.joint_ids.items()}
        self.dofs = {n: int(self.model.jnt_dofadr[j]) for n, j in self.joint_ids.items()}
        if self.model.nq != self.model.nv or self.model.nq != self.model.njnt:
            raise JogError('real_model', '仅支持标量 URDF 关节')
        for i, name in enumerate(self.names):
            self.model.jnt_range[self.joint_ids[name]] = self.bounds[:2, i]
        self.direction_maps = {s: robot_direction_map(xml, settings['direction_frame'], c.base)
                               for s, c in self.chains.items()}
        self.collision = (ArmCollision(self.model, self.names, groups, collision_policy, sources)
                          if collision_policy is not None else None)

    @property
    def required_feedback_names(self):
        return tuple(dict.fromkeys((*self.names, *self.held_joint_names,
                                   *(self.collision.feedback_names if self.collision else ()))))

    def configuration(self, positions):
        required = self.required_feedback_names
        missing = [n for n in required if n not in positions]
        if missing:
            raise JogError('feedback_incomplete', '求解与碰撞检查需要完整实测关节值，缺少：' + ', '.join(missing))
        q = np.zeros(self.model.nq)
        for name, value in positions.items():
            if name not in self.qpos:
                continue
            if isinstance(value, bool) or not isinstance(value, Real) or not np.isfinite(value):
                raise JogError('feedback_invalid', '关节反馈包含非有限数值')
            q[self.qpos[name]] = value
        arm_q = np.array([q[self.qpos[n]] for n in self.names])
        if np.any(arm_q < self.bounds[0]) or np.any(arm_q > self.bounds[1]):
            raise JogError('joint_limit', '起始状态超出 Rolling 的位置余量范围')
        return mink.Configuration(self.model, q=q)
