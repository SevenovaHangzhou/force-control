"""Feedback projection from the same ArmConsole; no additional ROS subscriptions."""
from copy import deepcopy
import math
import threading
import time
from types import SimpleNamespace
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from .errors import JogError
from .model import robot_direction_map
from .arm_layout import ArmLayout

class ReadOnlyJog:
    """Exact-name feedback binding; no conversion, offsets or simulated joints."""
    mode = 'real-observe'
    active = None

    def __init__(self, xml, domain_id, *, joint_names, settings, clock=time.monotonic):
        self.clock, self.domain_id = clock, domain_id
        self.direction_frame = settings["direction_frame"]
        self.lock = threading.RLock()
        self.layout = ArmLayout(xml, joint_names, settings, observation_only=True)
        self.chains = self.layout.chains
        self.controlled_joint_names = self.layout.names
        root = ET.fromstring(xml)
        self.model_joints = tuple(j.get('name') for j in root.findall('joint') if j.get('type') != 'fixed')
        self.selected_arm = next(iter(self.chains))
        self.planner = SimpleNamespace(chain=self.chains[self.selected_arm])
        self.direction_maps = {side: robot_direction_map(xml, settings['direction_frame'], c.base) for side, c in self.chains.items()}
        self.latest, self.received_at = None, -math.inf
        self.positions, self.velocities = {}, {}
        self.fault = '等待真机关节反馈'
        self.transport = None

    def ingest(self, sample):
        with self.lock:
            try:
                if not isinstance(sample, dict):
                    raise ValueError('反馈格式无效')
                if sample.get('readonly') is not True or sample.get('domain_id') != self.domain_id:
                    raise ValueError('ROS Domain 或只读来源不一致')
                if sample.get('source_valid') is not True or sample.get('model_sha256') != self.planner.chain.model_hash:
                    raise ValueError('真机运行栈或模型已改变，请重新准备并启动观测')
                positions = sample['observed']['positions']
                for chain in self.chains.values():
                    chain.validate([positions[name] for name in chain.names])
                if any(type(v) not in (int, float) or not math.isfinite(v) for v in positions.values()):
                    raise ValueError('关节反馈包含无效值')
                age = sample['receive_age_s']['positions']
                if not isinstance(age, (int, float)) or not math.isfinite(age) or age < 0:
                    raise ValueError('反馈时间无效')
                self.positions = {name: v for name, v in positions.items() if name in self.model_joints}
                self.velocities = sample['observed'].get('velocities', {})
                self.latest, self.received_at, self.fault = deepcopy(sample), self.clock() - age, ''
                return True
            except (JogError, ValueError, TypeError, KeyError) as exc:
                self.fault = str(exc)
                return False

    def disconnected(self):
        with self.lock:
            self.fault = '真机只读连接已结束；显示最后有效姿态'

    def tick(self):
        pass

    def state(self, _session, _client):
        with self.lock:
            chain = self.planner.chain
            age = self.clock() - self.received_at
            fresh = not self.fault and age <= .75  # Display freshness, not a motor safety threshold.
            sample = self.latest or {}
            missing = [n for n in self.model_joints if n not in self.positions]
            controllers = sample.get('controllers', [])
            rolling = [c for c in controllers if 'RollingTrajectoryController' in c.get('type', '')]
            blockers = ['只读观测：运动接口未开放', '运动节点与末端点动的节点控制权尚未现场验证',
                        '当前 Rolling 发布协议与运动接入尚未现场验证',
                        'Mink 运动模型、TCP 标定、现场方向与硬件动态包络待核验']
            if missing:
                blockers.append('无反馈关节按模型零位显示：' + ', '.join(missing))
            if not fresh:
                blockers.insert(0, self.fault or '真机反馈已超时，显示最后有效姿态')
            state = {'mode': self.mode, 'readonly': True, 'hardware_connected': bool(fresh),
                     'direction_frame': self.direction_frame, 'direction_mapping': self.direction_maps[self.selected_arm],
                     'selected_arm': self.selected_arm, 'arms': list(self.chains),
                     'arm_layout': self.layout.kind, 'controlled_joint_names': list(self.controlled_joint_names),
                     'model_joint_names': list(self.positions), 'model_q_rad': list(self.positions.values()),
                     'unobserved_model_joints': missing, 'lease': 'none', 'armed': False,
                     'epoch': '', 'busy': False, 'stopping': False, 'feedback_fresh': bool(fresh),
                     'feedback_age_s': age if math.isfinite(age) else None,
                     'model_only': not bool(self.positions),
                     'frame': chain.base, 'tip': chain.tip, 'model_hash': chain.model_hash,
                     'model_identity': chain.identity, 'tcp_xyz_m': chain.tcp[:3, 3].tolist(),
                     'joint_names': list(chain.names), 'tcp_mm': None, 'rpy_deg': None,
                     'can_arm': False, 'last_plan': None, 'blockers': blockers,
                     'result': '真机只读观测；末端运动未开放' if fresh else blockers[0],
                     'rolling_state': sample.get('observed', {}).get('rolling'),
                     'controllers': controllers, 'captured_at': sample.get('captured_at'),
                     'controllers_age_s': sample.get('controllers_age_s'),
                     'control_authority': {'required': True, 'verified': False,
                                           'primary_console': '/arm',
                                           'resource': 'dual_arms', 'status': 'integration_pending'},
                     'publication': {'mode': 'observe', 'backend': 'real_readonly',
                                     'feedback_source': 'hardware_joint_states',
                                     'rolling_detected': bool(rolling), 'motion_enabled': False}}
            if self.positions:
                q = [self.positions[n] for n in chain.names]
                pose, jac = chain.fk_jacobian(q)
                state.update(q_rad=q, tcp_mm=(pose[:3, 3] * 1000).tolist(),
                             tcp_orientation_xyzw=Rotation.from_matrix(pose[:3, :3]).as_quat().tolist(),
                             rotation_frame=chain.rotation_frame,
                             rotation_orientation_xyzw=Rotation.from_matrix(
                                 pose[:3, :3] @ chain.end_to_tcp[:3, :3].T).as_quat().tolist(),
                             rpy_deg=Rotation.from_matrix(pose[:3, :3]).as_euler('xyz', degrees=True).tolist())
                dq = [self.velocities.get(n) for n in chain.names]
                if fresh and all(isinstance(v, (int, float)) and math.isfinite(v) for v in dq):
                    state['tcp_actual_speed_mm_s'] = float(np.linalg.norm(jac[:3] @ dq) * 1000)
                    state['tcp_actual_angular_speed_deg_s'] = float(np.rad2deg(np.linalg.norm(jac[3:] @ dq)))
            return state

    def dispatch(self, action, _session, body):
        with self.lock:
            if action == 'select_arm':
                side = body.get('arm')
                if side not in self.chains:
                    raise JogError('bad_arm', '所选机械臂未配置')
                self.selected_arm, self.planner = side, SimpleNamespace(chain=self.chains[side])
                return {'selected_arm': side}
            if action == 'stop':
                # Never stop or finalize a session owned by the other chat.
                return {'readonly': True, 'stopping': False}
            raise JogError('real_readonly', '当前为真机只读观测，不能获取控制权或发送运动')

    def close(self):
        if self.transport:
            self.transport.close()
