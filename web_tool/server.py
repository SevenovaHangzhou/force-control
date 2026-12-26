"""Standalone Yomk Web Gateway.

Only this process speaks to the browser. ROS 2 Action traffic stays behind the gateway.
The gateway has one lease for the Cartesian resource and never changes controller mode.
"""
from __future__ import annotations
import argparse, asyncio, hashlib, json, re, secrets, threading, time
import xml.etree.ElementTree as ET
from pathlib import Path

from aiohttp import WSMsgType, web
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rcl_interfaces.srv import GetParameters
from robot_cartesian_interfaces.action import MoveCartesian
from robot_cartesian_interfaces.srv import ComputeCartesianReach
from std_msgs.msg import String
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState

from robot_cartesian_motion.arm.model import load_arm_model, resolve_mesh
from robot_cartesian_motion.arm.ros_bridge import AXES
from services import bind

ROOT = Path(__file__).resolve().parent
PUBLIC = ROOT / 'public'


class RosProxy:
    def __init__(self, loop):
        self.loop = loop
        self.node = rclpy.create_node('cartesian_web_gateway')
        self.action = ActionClient(self.node, MoveCartesian, '/cartesian_motion/move')
        self.stop_client = self.node.create_client(Trigger, '/cartesian_motion/stop')
        self.reach_client = self.node.create_client(ComputeCartesianReach, '/cartesian_motion/reach')
        self.parameters = self.node.create_client(GetParameters, '/controller_manager/get_parameters')
        self.last = {}
        self.model = None
        self.model_tips = {}
        self.busy = False
        self.goal_handle = None
        self.node.create_subscription(String, '/cartesian_motion/status', self._status, 10)
        self.node.create_subscription(JointState, '/joint_states', self._joints, 10)
        self.node.create_timer(1.0, self._request_model)

    def _joints(self, msg):
        values = dict(zip(msg.name, msg.position))
        if values:
            self.last['q_rad'] = [float(values.get(name, 0.0)) for name in AXES]

    def _status(self, msg):
        try:
            self.last.update(json.loads(msg.data))
        except (TypeError, ValueError):
            self.last['message'] = msg.data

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
                self.model = load_arm_model(xml, AXES, mesh_prefix='/mesh/')
                self.model_tips = self._tip_names(xml)
        except Exception as exc:
            self.node.get_logger().warning('robot_description unavailable: %s', exc)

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
        def done(value):
            self.loop.call_soon_threadsafe(result.set_result, value)
        future.add_done_callback(done)
        return await result

    async def move(self, body):
        if self.busy:
            raise RuntimeError('节点已有运动目标，请先停止并等待停稳')
        if not self.action.wait_for_server(timeout_sec=2.0):
            raise RuntimeError('末端 ROS Action 不可用')
        goal = MoveCartesian.Goal()
        goal.arm = body['arm']
        goal.frame_id = body['frame_id']
        goal.xyz = [float(v) for v in body['xyz']]
        goal.rpy = [float(v) for v in body['rpy']]
        goal.v = float(body.get('v', .01))
        goal.angular_velocity = float(body.get('angular_velocity', 3.))
        self.busy = True
        future = self.action.send_goal_async(goal, feedback_callback=self._feedback)
        self.goal_handle = await self._ros_future(future)
        if not self.goal_handle.accepted:
            self.busy = False
            raise RuntimeError('运动节点拒绝目标')
        result = await self._ros_future(self.goal_handle.get_result_async())
        self.busy = False
        self.goal_handle = None
        value = result.result
        return {'success': value.success, 'message': value.message,
                'error_code': value.error_code, 'stopped': value.stopped,
                'position_error_m': value.position_error_m,
                'orientation_error_deg': value.orientation_error_deg}

    def _feedback(self, message):
        value = message.feedback
        self.last.update({'stage': value.stage, 'message': value.message,
            'actual_xyz': list(value.actual_xyz), 'actual_rpy': list(value.actual_rpy),
            'progress': value.progress, 'sequence': value.sequence})

    async def reach(self, arm):
        if not self.reach_client.wait_for_service(timeout_sec=2.0):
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
        if self.goal_handle is not None:
            await self._ros_future(self.goal_handle.cancel_goal_async())
        elif self.stop_client.service_is_ready():
            await self._ros_future(self.stop_client.call_async(Trigger.Request()))

    def snapshot(self, selected):
        model_hash = self.model.source_sha256 if self.model else None
        q = self.last.get('q_rad', [])
        value = dict(self.last)
        value.update({
            'mode': 'ros-action-cartesian', 'readonly': False, 'model_hash': model_hash,
            'model_identity': model_hash, 'model_joint_names': [item.name for item in self.model.joints] if self.model else [],
            'joint_names': [item.name for item in self.model.joints] if self.model else [],
            'model_q_rad': q, 'q_rad': q, 'selected_arm': selected,
            'frame': value.get('frame', self.model.root_link if self.model else 'base_link'),
            'tip': value.get('tip', self.model_tips.get(selected, selected + '_tcp')),
            'tip_names': dict(self.model_tips),
            'tcp_mm': [v * 1000 for v in value.get('actual_xyz', [0, 0, 0])],
            'tcp_xyz_m': value.get('actual_xyz', [0, 0, 0]),
            'feedback_fresh': bool(value.get('actual_xyz')), 'busy': self.busy,
            'motion_ready': not self.busy,
            'blockers': [] if self.model else ['等待 ROS 节点提供完整机器人模型'],
        })
        return value

    def model_info(self):
        if self.model is None:
            raise web.HTTPServiceUnavailable(text='等待 ROS 控制节点提供 robot_description')
        tip = self.model_tips.get('left') or self.model_tips.get('right')
        return {'urdf': self.model.browser_urdf, 'model_hash': self.model.source_sha256,
                'frame': self.model.root_link,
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
        self.sockets = set()
        self.reaches = {}
        self.yomk = bind(app, '/Cartesian', command=self._observe_command,
                         snapshot=lambda connection: self.snapshot(connection))

    def _observe_command(self, kind, connection, body):
        return {'accepted': True, 'kind': kind, 'at_ns': time.time_ns()}

    def snapshot(self, client=''):
        self.auth.expire()
        value = self.proxy.snapshot(self.selected)
        lease = 'you' if client and client == self.auth.owner else ('other' if self.auth.owner else 'none')
        value.update({'lease': lease, 'epoch': self.auth.epoch if lease == 'you' else '',
            'armed': lease == 'you', 'can_arm': bool(value['model_hash']) and lease == 'you' and not self.proxy.busy,
            'tcp_limits': self.reaches.get(self.selected),
            'control_authority': {'resource': 'cartesian_motion', 'phase': 'moving' if self.proxy.busy else 'idle',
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
                await self.proxy.stop()
                self.auth.owner = self.auth.epoch = ''
            self.sockets.discard(ws)
        return ws

    async def command(self, client, data):
        kind = data.get('type')
        # Every browser command crosses the typed Yomk gateway before the ROS Action path.
        self.yomk.command(kind, client, data)
        if kind == 'acquire':
            return {'epoch': self.auth.acquire(client), 'lease': 'you'}
        if kind == 'release':
            self.auth.require(client, data.get('epoch', self.auth.epoch))
            await self.proxy.stop()
            self.auth.owner = self.auth.epoch = ''
            return {'lease': 'none'}
        if kind == 'heartbeat':
            self.auth.require(client, data.get('epoch', ''))
            return {}
        if kind in ('halt', 'stop'):
            self.auth.require(client, data.get('epoch', ''))
            await self.proxy.stop()
            return {'stopping': True}
        if kind == 'select_arm':
            self.auth.require(client, data.get('epoch', ''))
            if data.get('arm') not in ('left', 'right'):
                raise ValueError('机械臂选择无效')
            self.selected = data['arm']
            return {'selected_arm': self.selected}
        if kind == 'arm':
            self.auth.require(client, data.get('epoch', ''))
            return {'epoch': self.auth.epoch}
        if kind == 'move_pose':
            self.auth.require(client, data.get('epoch', ''))
            body = {'arm': self.selected, 'frame_id': data.get('frame', data.get('frame_id', 'base_link')),
                    'xyz': data['xyz'], 'rpy': data.get('rpy', [0, 0, 0]),
                    'v': data.get('v', data.get('speed_m_s', .01)),
                    'angular_velocity': data.get('angular_velocity', data.get('speed_deg_s', 3.))}
            asyncio.create_task(self._run(body))
            return {'accepted': True}
        raise ValueError('独立网页只接收绝对 TCP 目标，请使用 XYZ / RPY 绝对坐标')

    async def reach(self, request):
        body = await request.json()
        arm = body.get('arm')
        if arm not in ('left', 'right'):
            raise web.HTTPBadRequest(text='机械臂选择无效')
        if self.proxy.busy:
            return web.json_response({'success': False, 'message': '运动中保持上一次 TCP 限幅'}, status=409)
        try:
            value = await self.proxy.reach(arm)
        except Exception as exc:
            return web.json_response({'success': False, 'message': str(exc)}, status=409)
        self.reaches[arm] = value
        return web.json_response(value)

    async def _run(self, body):
        try:
            result = await self.proxy.move(body)
        except Exception as exc:
            result = {'success': False, 'message': str(exc), 'error_code': 'action_failed'}
        for ws in list(self.sockets):
            if not ws.closed:
                await ws.send_json({'type': 'motion_result', 'result': result})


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
    args = parser.parse_args()
    rclpy.init()
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    proxy = RosProxy(loop)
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
