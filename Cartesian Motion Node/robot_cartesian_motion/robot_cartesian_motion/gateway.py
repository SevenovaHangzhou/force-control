"""Direct ROS/RT-Control adapter using existing admission, hold and sender contracts."""
from copy import deepcopy
import math
import time
import uuid

from scipy.spatial.transform import Rotation

from robot_cartesian_motion.arm.rolling_axes import held_scope_axes
from robot_cartesian_motion.cartesian.errors import JogError
from robot_cartesian_motion.cartesian.real_collision import CollisionPolicy
from robot_cartesian_motion.cartesian.real_model import ArtifactMink
from robot_cartesian_motion.cartesian.runtime import identity


class Gateway:
    def __init__(self, console, bridge, settings, mesh_lookup, publisher_count):
        self.console, self.bridge, self.settings = console, bridge, settings
        self.mesh_lookup, self.publisher_count = mesh_lookup, publisher_count
        self.connection = 'cartesian-' + uuid.uuid4().hex
        self.acquired = False
        self.runtime_identity = None
        self.model = self.command = None

    def exclusive(self):
        count = self.publisher_count()
        if count != 1:
            raise JogError('publisher_conflict', f'Rolling 目标发布者数量为 {count}，要求仅本节点一个；请关闭其他运动发布入口')

    def _open_model(self, commands, cancelled, required_arms=()):
        c, b = self.console, self.bridge
        self.exclusive()
        with c._lock:
            if c.model is None or b.rolling_parameters is None:
                raise JogError('runtime_unavailable', '未发现运行 URDF、受控轴或 Rolling 参数')
            if time.monotonic() - b.rolling_parameters_at > 2.5:
                raise JogError('rolling_unavailable', 'Rolling 参数反馈已过期')
            key = identity(c)
            xml, names, parameters = c.model.source_xml, c.joint_names, deepcopy(b.rolling_parameters)
        if self.settings['collision'] is None:
            raise JogError('collision_policy', '独立节点必须明确配置碰撞策略')
        held = held_scope_axes(xml, names, parameters['joints'])
        model = ArtifactMink(xml, parameters, settings=self.settings, mesh_lookup=self.mesh_lookup,
                             held_joint_names=held, collision_policy=CollisionPolicy(**self.settings['collision']))
        if set(held) & {n for chain in model.layout.model_chains.values() for n in chain.names}:
            raise JogError('real_axes', 'Rolling 不得遗漏机械臂关节')
        if required_arms and not required_arms <= set(model.chains):
            raise JogError('bad_arm', '双臂目标要求当前 Rolling 同时包含左右臂')
        for command in commands.values() if isinstance(commands, dict) else (commands,):
            if command.arm not in model.chains:
                raise JogError('bad_arm', '目标机械臂未包含在当前 Rolling 轴集合中')
            if command.frame_id != model.chains[command.arm].base:
                raise JogError('bad_frame', f'frame_id 必须为规划基座 {model.chains[command.arm].base}，不自动执行 TF 转换')
        if cancelled.is_set():
            raise JogError('cancelled', '模型准备期间已取消，未切换模式或发布轨迹')
        self.exclusive()
        with c._lock:
            if identity(c) != key:
                raise JogError('runtime_changed', '建模期间运行配置已改变')
            c._sync_authority()
            c.authority.acquire('jog', self.connection)
            self.acquired = True
            self.model, self.command, self.runtime_identity = model, commands, key
        return model, names, c.jog_output.begin(self.connection, {
            'model_sha256': c.model.source_sha256, 'joint_names': list(names)})

    def open(self, command, cancelled):
        model, _, begin = self._open_model(command, cancelled)
        return model, begin

    def open_dual(self, commands, cancelled):
        if set(commands) != {'left', 'right'}:
            raise JogError('bad_target', '双臂目标必须同时包含 left 和 right')
        model, _, begin = self._open_model(commands, cancelled, {'left', 'right'})
        return model, begin

    def reach(self, arm):
        """Compute a read-only local TCP XYZ envelope without acquiring motion authority."""
        c, b = self.console, self.bridge
        self.exclusive()
        with c._lock:
            if c.model is None or b.rolling_parameters is None:
                raise JogError('runtime_unavailable', '运行模型或 Rolling 参数未就绪')
            if time.monotonic() - b.rolling_parameters_at > 2.5:
                raise JogError('rolling_unavailable', 'Rolling 参数反馈已过期')
            positions = dict(c.robot.positions)
            xml, names, parameters = c.model.source_xml, c.joint_names, deepcopy(b.rolling_parameters)
        if arm not in ('left', 'right'):
            raise JogError('bad_arm', '目标机械臂无效')
        held = held_scope_axes(xml, names, parameters['joints'])
        model = ArtifactMink(xml, parameters, settings=self.settings, mesh_lookup=self.mesh_lookup,
            held_joint_names=held, collision_policy=CollisionPolicy(**self.settings['collision']))
        missing = [name for name in model.required_feedback_names if name not in positions]
        if missing:
            raise JogError('feedback_incomplete', '范围估计缺少关节反馈：' + ', '.join(missing))
        from robot_cartesian_motion.cartesian.reach_estimate import estimate
        return {'model_hash': c.model.source_sha256, 'arm': arm, **estimate(model, positions, arm)}

    def sample(self, *, check=True, arm=None):
        c = self.console
        if check:
            self.exclusive()
        with c._lock:
            c._sync_authority()
            owner = c._permit_for(self.connection)
            if owner is not None and c.authority.poll(owner)['phase'] != 'stopping':
                c.authority.renew(owner)
            positions = dict(c.robot.positions)
            if check:
                if identity(c) != self.runtime_identity:
                    raise JogError('runtime_changed', '运行模型、轴序或 Rolling 参数已变化')
                if time.monotonic() - self.bridge.rolling_parameters_at > 2.5:
                    raise JogError('rolling_unavailable', 'Rolling 参数反馈已过期')
                if c.robot.enable_state != 'ENABLED' or time.monotonic() - c.robot.enable_at > 2.5:
                    raise JogError('not_enabled', '机械臂使能状态未确认')
                if time.monotonic() - c.robot.feedback_at > c.config.max_feedback_age:
                    raise JogError('feedback_stale', '实测关节反馈已过期')
                c.authority.require(owner)
                missing = set(self.model.required_feedback_names) - positions.keys()
                if missing or any(not math.isfinite(positions[n]) for n in self.model.required_feedback_names):
                    raise JogError('feedback_incomplete', '运动期间必需关节反馈缺失或无效')
            poses = {}
            for side, chain in self.model.chains.items():
                pose, _ = chain.fk_jacobian([positions[n] for n in chain.names])
                poses[side] = {'xyz': pose[:3, 3].tolist(),
                               'rpy': Rotation.from_matrix(pose[:3, :3]).as_euler('xyz', degrees=True).tolist()}
            selected = arm or (self.command.arm if not isinstance(self.command, dict) else 'left')
            if selected not in poses:
                raise JogError('bad_arm', f'未找到 {selected} 的当前 TCP')
            return {'rolling': c.jog_output.snapshot(),
                    'actual_xyz': poses[selected]['xyz'], 'actual_rpy': poses[selected]['rpy'],
                    'actual_by_arm': poses}

    def publish(self, window):
        self.exclusive()
        return self.console.jog_output.publish(self.connection, {'window': window})

    def stop(self):
        if self.acquired:
            self.console.jog_output.stop(self.connection)

    def stopped(self):
        if not self.acquired:
            return True  # No resource was acquired and no goal/window was submitted.
        c = self.console
        with c._lock:
            c._sync_authority()
            return (c.authority.poll(c._permit_for(self.connection))['phase'] == 'leased'
                    and time.monotonic() - c.robot.feedback_at <= c.config.max_feedback_age)

    def release(self):
        if self.acquired:
            with self.console._lock:
                self.console.authority.release(self.console._permit_for(self.connection))
            self.acquired = False
