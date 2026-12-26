"""Run one foreground pair of processes in the installed Cartesian tool."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from urllib.request import build_opener, ProxyHandler

import rclpy
from controller_manager_msgs.srv import ListControllers
from control_msgs.srv import QueryTrajectoryState
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from robot_cartesian_interfaces.action import MoveCartesian, MoveDualCartesian
from robot_cartesian_motion.arm.ros_bridge import AXES

TARGET = '/rt/arms/rolling/target_batch'
SCRIPTS = Path('Cartesian Motion Node/scripts').resolve()


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def query(node, service, name, **kwargs):
    client = node.create_client(service, name)
    require(client.wait_for_service(timeout_sec=3), f'未发现 {name}')
    future = client.call_async(service.Request(**kwargs))
    rclpy.spin_until_future_complete(node, future, timeout_sec=3)
    require(future.done(), f'读取 {name} 超时')
    return future.result()


def check_live(node, xml):
    # Only use read-only requests. Never switch, enable or start the controller.
    controllers = query(node, ListControllers, '/controller_manager/list_controllers').controller
    rolling = [c for c in controllers if c.type.endswith('/RollingTrajectoryController')]
    require(len(rolling) == 1 and rolling[0].state == 'active', 'Rolling 未独占激活，请核对当前控制栈')
    require(not any(c.state == 'active' and c.type.endswith('/JointTrajectoryController')
                    and (c.name == 'arms_jtc' or any(i.split('/')[0] in AXES for i in c.claimed_interfaces))
                    for c in controllers), '机械臂 JTC 仍在使用')
    description = query(node, GetParameters, '/controller_manager/get_parameters', names=['robot_description'])
    require(description.values[0].string_value == xml, '现场模型与部署快照不一致')
    name = '/' + rolling[0].name
    joints = query(node, GetParameters, name + '/get_parameters', names=['joints'])
    require(list(joints.values[0].string_array_value) == AXES, 'Rolling 的 15 轴顺序不匹配')
    hold = query(node, QueryTrajectoryState, name + '/query_state')
    require(hold.success and list(hold.name) == AXES and len(hold.position) == len(AXES)
            and all(math.isfinite(x) for x in hold.position)
            and list(hold.velocity) == list(hold.acceleration) == [0.] * len(AXES),
            '无法确认 Rolling 静止保持')


def stop_group(proc):
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            proc.poll()
            return
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            continue
        try:
            os.killpg(proc.pid, 0)
        except ProcessLookupError:
            return
        time.sleep(.25)


def run(mode, out):
    preview = mode == '--preview'
    require(preview or mode == '--live', '模式无效')
    require(os.sched_getaffinity(0) == {27} and os.getuid() != 0, 'CPU 分区或用户错误')
    _, _, _, _, live_domain, preview_host = Path('script/site.conf').read_text().split()
    domain = '221' if preview else live_domain
    # Only the isolated preview is reachable through the LAN adapter.
    host = preview_host if preview else '127.0.0.1'
    url = f'http://{host}:18130'
    require(os.environ['ROS_DOMAIN_ID'] == domain and os.environ['ROS_LOCALHOST_ONLY'] == ('1' if preview else '0'),
            'ROS 域或发现范围不匹配')
    xml = Path('config/robot_description.xml').read_text()
    children = []
    exiting = False

    def interrupt(*_):
        nonlocal exiting
        exiting = True

    def check():
        if exiting:
            raise KeyboardInterrupt
        for name, child in children:
            require(child.poll() is None, f'{name} 已退出，请查看 {out}/{name}.log')

    def start(name, *cmd):
        check()
        with (out / (name + '.log')).open('w') as stream:
            child = subprocess.Popen(cmd, stdout=stream, stderr=subprocess.STDOUT,
                                     start_new_session=True)
            children.append((name, child))

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    probe = rclpy.create_node('cartesian_launch_probe', enable_rosout=False, start_parameter_services=False)
    fixture = None
    try:
        time.sleep(1.)
        names = probe.get_node_names()
        if preview:
            require(names == [probe.get_name()], '隔离域已存在其他节点')
            fixture = rclpy.create_node('controller_manager', enable_rosout=False)
            fixture.declare_parameter('robot_description', xml)
        else:
            require(names.count('controller_manager') == 1, '未发现唯一的 controller_manager')
            require(not set(names).intersection({'cartesian_motion', 'cartesian_web_gateway',
                                                  'cartesian_rolling_sender'}), '已有末端节点或网关')
            check_live(probe, xml)
        require(probe.count_publishers(TARGET) == 0, '已有 Rolling 发布者，停止启动')
        actions = [ActionClient(probe, cls, '/cartesian_motion/' + name)
                   for cls, name in ((MoveCartesian, 'move'), (MoveDualCartesian, 'move_dual'))]
        start('node', SCRIPTS / 'start_cartesian_node.sh', Path('config/node.yaml').resolve())
        deadline = time.monotonic() + 20
        # Endpoint counts can arrive before DDS associates an endpoint with its node.
        previous = None
        while True:
            check()
            count = probe.count_publishers(TARGET)
            names = [p.node_name for p in probe.get_publishers_info_by_topic(TARGET)]
            require(count <= 1 and len(names) <= 1, f'Rolling 发布者冲突，数量 {count}，节点 {names}')
            if (count, names) != previous:
                print(f'Rolling 发现  数量 {count}  节点 {names}')
                previous = (count, names)
            if count == 1 and names == ['cartesian_rolling_sender'] and all(c.server_is_ready() for c in actions):
                break
            require(time.monotonic() < deadline, f'末端 Action 或唯一发布者未就绪，节点 {names}')
            time.sleep(.1)
        start('web', SCRIPTS / 'start_yomk_web.sh', '--host', host, '--port', '18130',
              '--jog-config', Path('config/jog.yaml').resolve())
        http = build_opener(ProxyHandler({}))
        deadline = time.monotonic() + 20
        while True:
            check()
            require(time.monotonic() < deadline, '网页模型未就绪')
            if fixture:
                rclpy.spin_once(fixture, timeout_sec=.15)
            else:
                time.sleep(.15)
            try:
                with http.open(url + '/api/jog/model', timeout=1) as response:
                    info = json.load(response)
            except OSError:
                continue
            if info.get('model_hash'):
                import hashlib
                require(info['model_hash'] == hashlib.sha256(xml.encode()).hexdigest(), '网页模型校验失败')
                break
        print(f'就绪  {url}/jog  {mode}  CPU 27  ROS Domain {domain}  Ctrl+C 退出')
        while True:
            check()
            if fixture:
                rclpy.spin_once(fixture, timeout_sec=.25)
            else:
                time.sleep(.25)
    except KeyboardInterrupt:
        print('收到退出请求，正在关闭本次启动的网页和节点')
    finally:
        for _, proc in reversed(children):
            stop_group(proc)
        if fixture:
            fixture.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        run(sys.argv[1], Path(sys.argv[2]))
    except RuntimeError as exc:
        sys.exit(str(exc))
