"""Standalone Yomk Web Gateway.

Only this process speaks to the browser. ROS 2 Action traffic stays behind the gateway.
The gateway has one lease for the Cartesian resource and never changes controller mode.
"""
from __future__ import annotations
import argparse, asyncio, hashlib, json, math, re, secrets, threading, time
import xml.etree.ElementTree as ET
from pathlib import Path

from aiohttp import WSMsgType, web
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.srv import GetParameters
from robot_cartesian_interfaces.action import MoveCartesian
from robot_cartesian_interfaces.srv import ComputeCartesianReach
from std_msgs.msg import String
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
from scipy.spatial.transform import Rotation

from robot_cartesian_motion.arm.model import load_arm_model, resolve_mesh
from robot_cartesian_motion.arm.ros_bridge import AXES
from robot_cartesian_motion.cartesian.arm_layout import ArmLayout
from robot_cartesian_motion.cartesian.runtime import load_settings
from services import bind

ROOT = Path(__file__).resolve().parent
PUBLIC = ROOT / 'public'


class RosProxy:
    def __init__(self, loop, settings=None):
        self.settings = settings
        self.frame = settings['base_frame'] if settings else 'base_link'
        self.loop = loop
        self.node = rclpy.create_node('cartesian_web_gateway')
        self.action = ActionClient(self.node, MoveCartesian, '/cartesian_motion/move')
        self.stop_client = self.node.create_client(Trigger, '/cartesian_motion/stop')
        self.reach_client = self.node.create_client(ComputeCartesianReach, '/cartesian_motion/reach')
        self.parameters = self.node.create_client(GetParameters, '/controller_manager/get_parameters')
        self.last = {}
        self.model = None
        self.model_tips = {}
        self.chains = {}
        self.joint_sample = None
        self.busy = False
        self.goal_handle = None
        self.cancel_pending = False
        self.acceleration = None
        self.node.create_subscription(String, '/cartesian_motion/status', self._status, 10)
        self.node.create_subscription(String, '/cartesian_motion/acceleration', self._acceleration,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.node.create_subscription(JointState, '/joint_states', self._joints,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.node.create_timer(1.0, self._request_model)

    def _joints(self, msg):
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            self.joint_sample = None
            return
        values = dict(zip(msg.name, msg.position))
        if any(not math.isfinite(values.get(name, math.nan)) for name in AXES):
            self.joint_sample = None
            return
        stamp = msg.header.stamp
        self.joint_sample = (time.monotonic(), stamp.sec * 10**9 + stamp.nanosec, values)

    def _pose(self, side, sample):
        if not sample or side not in self.chains:
            return None
        received, stamp, values = sample
        age = (self.node.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= 0 or not 0 <= age <= .2 or time.monotonic() - received > .2:
            return None
        chain = self.chains[side]
        try:
            transform = chain.fk([values[name] for name in chain.names])
        except (KeyError, ValueError):
            return None
        xyz = transform[:3, 3].tolist()
        rpy = Rotation.from_matrix(transform[:3, :3]).as_euler('xyz', degrees=True).tolist()
        return xyz, rpy

    def relative_target(self, side, axis, sign):
        if axis not in ('x', 'y', 'z') or type(sign) is not int or sign not in (-1, 1):
            raise ValueError('相对移动方向无效')
        pose = self._pose(side, self.joint_sample)
        if pose is None:
            raise RuntimeError('所选臂缺少新鲜的实测 TCP，无法相对移动')
        xyz, rpy = pose
        xyz['xyz'.index(axis)] += sign * .005
        return xyz, rpy

    def _status(self, msg):
        try:
            self.last.update(json.loads(msg.data))
        except (TypeError, ValueError):
            self.last['message'] = msg.data

    def _acceleration(self, msg):
        try:
            value = json.loads(msg.data)
            if not isinstance(value, dict) or value.get('shadow') is not True:
                raise ValueError
            json.dumps(value, allow_nan=False)
            self.acceleration = (time.monotonic(), value)
        except (ValueError, TypeError):
            self.acceleration = None

    def _acceleration_snapshot(self, model_hash):
        sample = self.acceleration
        if sample is None:
            return {'reason': '等待节点提供加速度诊断'}
        if time.monotonic() - sample[0] > .6:
            return {'reason': '加速度诊断已过期'}
        data = sample[1]
        if data.get('model_hash') and (data['model_hash'] != model_hash or data.get('frame') != self.frame):
            return {'reason': '加速度诊断模型或基座不一致'}
        return data

    def _request_model(self):
        if self.model is not None or not self.parameters.service_is_ready():
            return
        future = self.parameters.call_async(GetParameters.Request(names=['robot_description']))
        future.add_done_callback(self._model_response)

    def _model_response(self, future):
        try:
            values = future.result().values
            xml = values[0].string_value if values else ''
            if xml:
                model = load_arm_model(xml, AXES, mesh_prefix='/mesh/')
                if self.settings:
                    layout = ArmLayout(xml, AXES, self.settings)
                    self.chains = layout.chains
                    self.model_tips = {side: chain.tip for side, chain in layout.chains.items()}
                else:
                    self.frame = model.root_link
                    self.model_tips = self._tip_names(xml)
                self.model = model
        except Exception as exc:
            self.node.get_logger().warning(f'robot_description unavailable: {exc}')

    @staticmethod
    def _tip_names(xml):
        """Choose explicit TCP/tool links for the two visual trails.

        The running Robot Model is the source of truth. The name heuristic only
        bridges older descriptions that do not expose a separate TCP parameter.
        """
        try:
            names = [link.get('name', '') for link in ET.fromstring(xml).findall('link')]
        except ET.ParseError:
            return {}

        def side_match(name, side):
            lower = name.lower()
            words = set(re.split(r'[^a-z0-9]+', lower))
            if side in lower:
                return True
            return side == 'left' and bool(words & {'l', 'left'}) or side == 'right' and bool(words & {'r', 'right'})

        def choose(side):
            candidates = [name for name in names if side_match(name, side)]
            ranked = []
            for index, name in enumerate(candidates):
                lower = name.lower()
                score = sum(weight for token, weight in (
                    ('tcp', 100), ('tool', 90), ('end_effector', 85), ('ee', 80),
                    ('tip', 70), ('wrist', 40), ('link7', 30), ('link_7', 30))
                    if token in lower)
                ranked.append((score, index, name))
            return max(ranked)[2] if ranked and max(ranked)[0] > 0 else None

        return {side: tip for side in ('left', 'right') if (tip := choose(side))}

    async def _ros_future(self, future):
        result = self.loop.create_future()

        def complete(done):
            # rclpy passes its Future, not the service response or Action handle.
            if result.done():
                return
            if done.cancelled():
                result.cancel()
                return
            try:
                value = done.result()
            except Exception as exc:
                result.set_exception(exc)
            else:
                result.set_result(value)

        def dispatch(done):
            if not self.loop.is_closed():
                self.loop.call_soon_threadsafe(complete, done)

        future.add_done_callback(dispatch)
        return await result

    async def move(self, body):
        if self.settings and (not self.model or body['arm'] not in self.model_tips
                              or body['frame_id'] != self.frame):
            raise RuntimeError('机器人模型未就绪或目标与配置的机械臂、规划基座不匹配')
        if self.busy:
            raise RuntimeError('节点已有运动目标，请先停止并等待停稳')
        if not self.action.server_is_ready():
            raise RuntimeError('末端 ROS Action 不可用')
        goal = MoveCartesian.Goal()
        goal.arm = body['arm']
        goal.frame_id = body['frame_id']
        goal.xyz = [float(v) for v in body['xyz']]
        goal.rpy = [float(v) for v in body['rpy']]
        goal.v = float(body.get('v', .01))
        goal.angular_velocity = float(body.get('angular_velocity', 3.))
        self.busy = True
        self.cancel_pending = False
        self.feedback_arm = goal.arm
        try:
            future = self.action.send_goal_async(goal, feedback_callback=self._feedback)
            handle = await self._ros_future(future)
            if not handle.accepted:
                raise RuntimeError('运动节点拒绝目标')
            self.goal_handle = handle
            if self.cancel_pending:
                await self._ros_future(handle.cancel_goal_async())
            result = await self._ros_future(handle.get_result_async())
            value = result.result
            # Undefined endpoint errors must not break JSON.parse on abort.
            return {'success': value.success, 'message': value.message,
                    'error_code': value.error_code, 'stopped': value.stopped,
                    **{name: v if math.isfinite(v) else None for name, v in (
                        ('position_error_m', value.position_error_m),
                        ('orientation_error_deg', value.orientation_error_deg))}}
        finally:
            self.busy = self.cancel_pending = False
            self.goal_handle = None

    def _feedback(self, message):
        value = message.feedback
        self.last.update({'stage': value.stage, 'message': value.message, 'feedback_arm': self.feedback_arm,
            'actual_xyz': list(value.actual_xyz), 'actual_rpy': list(value.actual_rpy),
            'progress': value.progress, 'sequence': value.sequence})

    async def reach(self, arm):
        if not self.reach_client.service_is_ready():
            raise RuntimeError('TCP XYZ 限幅接口不可用')
        request = ComputeCartesianReach.Request()
        request.arm = arm
        response = await self._ros_future(self.reach_client.call_async(request))
        if not response.success:
            raise RuntimeError(response.message)
        try:
            return json.loads(response.payload_json)
        except (TypeError, ValueError) as exc:
            raise RuntimeError('TCP XYZ 限幅响应格式无效') from exc

    async def stop(self):
        if self.busy:
            self.cancel_pending = True
            if self.goal_handle is not None:
                await self._ros_future(self.goal_handle.cancel_goal_async())
        elif self.stop_client.service_is_ready():
            await self._ros_future(self.stop_client.call_async(Trigger.Request()))

    def snapshot(self, selected):
        model_hash = self.model.source_sha256 if self.model else None
        sample = self.joint_sample
        q = [sample[2][name] for name in AXES] if sample else self.last.get('q_rad', [])
        value = dict(self.last)
        pose = self._pose(selected, sample)
        # Action feedback has no arm identity and may refer to a previous goal.
        if pose:
            value['actual_xyz'], value['actual_rpy'] = pose
        elif self.chains or value.get('feedback_arm') != selected:
            value.pop('actual_xyz', None)
            value.pop('actual_rpy', None)
        value.update({
            'mode': 'ros-action-cartesian', 'readonly': False, 'model_hash': model_hash,
            'acceleration': self._acceleration_snapshot(model_hash),
            'model_identity': model_hash, 'model_joint_names': [item.name for item in self.model.joints] if self.model else [],
            'joint_names': [item.name for item in self.model.joints] if self.model else [],
            'model_q_rad': q, 'q_rad': q, 'selected_arm': selected,
            'frame': self.frame,
            'tip': value.get('tip', self.model_tips.get(selected, selected + '_tcp')),
            'tip_names': dict(self.model_tips),
            'tcp_mm': [v * 1000 for v in value.get('actual_xyz', [0, 0, 0])],
            'tcp_xyz_m': [0, 0, 0],  # The tip link itself defines the TCP.
            'feedback_fresh': bool(pose), 'busy': self.busy,
            'motion_ready': not self.busy,
            'blockers': [] if self.model else ['等待 ROS 节点提供完整机器人模型'],
        })
        return value

    def model_info(self):
        if self.model is None:
            raise web.HTTPServiceUnavailable(text='等待 ROS 控制节点提供 robot_description')
        tip = self.model_tips.get('left') or self.model_tips.get('right')
        return {'urdf': self.model.browser_urdf, 'model_hash': self.model.source_sha256,
                'frame': self.frame,
                'tip': tip or (self.model.arm_links[-1] if self.model.arm_links else self.model.root_link),
                'tips': dict(self.model_tips),
                'tcp_xyz_m': [0, 0, 0]}


class Authority:
    def __init__(self):
        self.owner = ''
        self.epoch = ''
        self.expires = 0.

    def expire(self):
        if self.owner and time.monotonic() > self.expires:
            self.owner = self.epoch = ''

    def acquire(self, client):
        self.expire()
        if self.owner and self.owner != client:
            raise RuntimeError('另一浏览器会话正在持有末端控制权')
        self.owner = client
        self.epoch = self.epoch or secrets.token_urlsafe(18)
        self.expires = time.monotonic() + 3.
        return self.epoch

    def require(self, client, epoch):
        self.expire()
        if self.owner != client or epoch != self.epoch:
            raise RuntimeError('末端控制权已失效，请重新获取')
        self.expires = time.monotonic() + 3.


class Gateway:
    def __init__(self, proxy, app):
        self.proxy = proxy
        self.auth = Authority()
        self.selected = 'left'
        self.motion = None
        self.sockets = set()
        self.reaches = {}
        self.yomk = bind(app, '/Cartesian', command=self._observe_command,
                         snapshot=lambda connection: self.snapshot(connection))

    def _observe_command(self, kind, connection, body):
        return {'accepted': True, 'kind': kind, 'at_ns': time.time_ns()}

    @property
    def busy(self):
        return self.motion is not None or self.proxy.busy

    async def _stop_owned(self):
        if self.motion is not None:
            self.motion.set()
            if self.proxy.busy:
                await self.proxy.stop()

    def snapshot(self, client=''):
        self.auth.expire()
        value = self.proxy.snapshot(self.selected)
        lease = 'you' if client and client == self.auth.owner else ('other' if self.auth.owner else 'none')
        value.update({'busy': self.busy, 'motion_ready': not self.busy,
            'lease': lease, 'epoch': self.auth.epoch if lease == 'you' else '',
            'armed': lease == 'you', 'can_arm': bool(value['model_hash']) and lease == 'you' and not self.busy,
            'tcp_limits': self.reaches.get(self.selected),
            'control_authority': {'resource': 'cartesian_motion', 'phase': 'moving' if self.busy else 'idle',
                                  'lease': lease, 'owner_entry': 'cartesian' if self.auth.owner else None}})
        return value

    async def ws(self, request):
        ws = web.WebSocketResponse(heartbeat=10)
        await ws.prepare(request)
        client = request.query.get('client', '') or secrets.token_hex(8)
        self.sockets.add(ws)
        await ws.send_json({'type': 'auth_ok', 'protocol': 'shared_arm_authority_v1', 'entry': 'jog'})
        async def push():
            while not ws.closed:
                await ws.send_json({'type': 'status', 'cartesian': self.snapshot(client)})
                await asyncio.sleep(.1)
        ticker = asyncio.create_task(push())
        try:
            async for message in ws:
                if message.type == WSMsgType.ERROR:
                    break
                if message.type != WSMsgType.TEXT:
                    continue
                data = {}
                try:
                    data = json.loads(message.data)
                    result = await self.command(client, data)
                    await ws.send_json({'type': 'result', 'id': data.get('id'), 'ok': True, **result})
                except Exception as exc:
                    await ws.send_json({'type': 'result', 'id': data.get('id'), 'ok': False,
                                        'error': 'command_failed', 'message': str(exc)})
        finally:
            ticker.cancel()
            if self.auth.owner == client:
                self.auth.owner = self.auth.epoch = ''
                await self._stop_owned()
            self.sockets.discard(ws)
        return ws

    async def command(self, client, data):
        kind = data.get('type')
        # Every browser command crosses the typed Yomk gateway before the ROS Action path.
        self.yomk.command(kind, client, data)
        if kind == 'acquire':
            return {'epoch': self.auth.acquire(client), 'lease': 'you'}
        if kind == 'release':
            self.auth.require(client, data.get('epoch', ''))
            self.auth.owner = self.auth.epoch = ''
            await self._stop_owned()
            return {'lease': 'none'}
        if kind == 'heartbeat':
            self.auth.require(client, data.get('epoch', ''))
            return {}
        if kind in ('halt', 'stop'):
            self.auth.require(client, data.get('epoch', ''))
            if self.motion is not None:
                await self._stop_owned()
            else:
                await self.proxy.stop()
            return {'stopping': True}
        if kind == 'select_arm':
            self.auth.require(client, data.get('epoch', ''))
            if self.busy:
                raise RuntimeError('运动或停车确认中，暂不能切换机械臂')
            if data.get('arm') not in ('left', 'right'):
                raise ValueError('机械臂选择无效')
            self.selected = data['arm']
            return {'selected_arm': self.selected}
        if kind == 'arm':
            self.auth.require(client, data.get('epoch', ''))
            return {'epoch': self.auth.epoch}
        if kind == 'move_pose':
            self.auth.require(client, data.get('epoch', ''))
            if self.busy:
                raise RuntimeError('已有目标正在处理，请等待停稳')
            if data.get('arm') != self.selected:
                raise RuntimeError('目标臂与网关所选机械臂不一致，请重新选臂')
            if 'relative_axis' in data:
                if 'xyz' in data or 'rpy' in data:
                    raise ValueError('相对方向与绝对位姿不能混用')
                xyz, rpy = self.proxy.relative_target(self.selected, data['relative_axis'], data.get('sign'))
            else:
                xyz, rpy = data['xyz'], data.get('rpy', [0, 0, 0])
            body = {'arm': self.selected, 'frame_id': data.get('frame', data.get('frame_id', self.proxy.frame)),
                    'xyz': xyz, 'rpy': rpy,
                    'v': data.get('v', data.get('speed_m_s', .01)),
                    'angular_velocity': data.get('angular_velocity', data.get('speed_deg_s', 3.))}
            # Reserve before yielding to the next WebSocket command.
            self.motion = asyncio.Event()
            asyncio.create_task(self._run(body, self.motion, client, self.auth.epoch))
            return {'accepted': True}
        raise ValueError('独立网页只接收绝对 TCP 目标，请使用 XYZ / RPY 绝对坐标')

    async def reach(self, request):
        body = await request.json()
        arm = body.get('arm')
        if arm not in ('left', 'right'):
            raise web.HTTPBadRequest(text='机械臂选择无效')
        if self.busy:
            return web.json_response({'success': False, 'message': '运动中保持上一次 TCP 限幅'}, status=409)
        try:
            value = await self.proxy.reach(arm)
        except Exception as exc:
            return web.json_response({'success': False, 'message': str(exc)}, status=409)
        self.reaches[arm] = value
        return web.json_response(value)

    async def _run(self, body, cancelled, client, epoch):
        try:
            if cancelled.is_set():
                result = {'success': False, 'message': '目标已取消，未发送', 'error_code': 'cancelled'}
            else:
                self.auth.require(client, epoch)
                result = await self.proxy.move(body)
        except Exception as exc:
            result = {'success': False, 'message': str(exc), 'error_code': 'action_failed'}
        finally:
            self.motion = None
        for ws in tuple(self.sockets):
            if not ws.closed:
                try:
                    await ws.send_json({'type': 'motion_result', 'arm': body['arm'], 'result': result})
                except ConnectionError:
                    continue


async def create_app(proxy):
    app = web.Application()
    gateway = Gateway(proxy, app)
    app['gateway'] = gateway
    app.router.add_get('/', lambda _: web.FileResponse(PUBLIC / 'index.html'))
    app.router.add_get('/jog', lambda _: web.FileResponse(PUBLIC / 'index.html'))
    app.router.add_static('/static', PUBLIC, show_index=False)
    app.router.add_get('/ws/jog', gateway.ws)
    app.router.add_get('/api/jog/config', lambda _: web.json_response({'authority_gateway': True, 'keyboard_configured': True}))
    async def model(request):
        try:
            return web.json_response(proxy.model_info())
        except web.HTTPException as exc:
            return web.json_response({'ready': False, 'message': exc.text}, status=200)
    app.router.add_get('/api/jog/model', model)
    app.router.add_get('/api/state', lambda request: web.json_response(gateway.snapshot(request.query.get('client', ''))))
    app.router.add_post('/api/jog/reach', gateway.reach)
    app.router.add_get('/api/graph/snapshot', lambda _: web.json_response({
        'schema': 'yomk-graph/v1', 'project': '18130 Cartesian Motion',
        'services': [{'id': '/Cartesian', 'name': '/Cartesian', 'module': 'Web Gateway',
                      'functions': [{'name': '/command', 'message': 'CartesianCommand'},
                                    {'name': '/snapshot', 'message': 'CartesianSnapshot'}]}],
        'edges': [], 'warnings': ['此快照只包含网关已注册的受控入口，调用观测由 YomkGraph 采集器提供。']}))
    app.router.add_get('/favicon.ico', lambda _: web.Response(status=204))
    async def mesh(request):
        package_path = request.match_info['path']
        path = resolve_mesh(package_path, lambda package: __import__(
            'ament_index_python.packages', fromlist=['get_package_share_directory']
        ).get_package_share_directory(package))
        if path is None:
            raise web.HTTPNotFound()
        return web.FileResponse(path)
    app.router.add_get('/mesh/{path:.+}', mesh)
    return app


def main():
    parser = argparse.ArgumentParser(description='Standalone Cartesian Yomk Web Gateway')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=18130)
    parser.add_argument('--jog-config', type=Path, help='Use the motion node jog_config for the planning frame and TCP links')
    args = parser.parse_args()
    settings = load_settings(args.jog_config) if args.jog_config else None
    rclpy.init()
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    proxy = RosProxy(loop, settings)
    executor = MultiThreadedExecutor()
    executor.add_node(proxy.node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    app = loop.run_until_complete(create_app(proxy))
    try:
        web.run_app(app, host=args.host, port=args.port, loop=loop)
    finally:
        executor.shutdown()
        proxy.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
