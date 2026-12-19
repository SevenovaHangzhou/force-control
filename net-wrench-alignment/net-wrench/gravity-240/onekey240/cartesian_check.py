"""Discover, validate or launch the field Cartesian server, without sending an Action."""
import os
from pathlib import Path
import subprocess
import sys
import time

from sequence import service_decision, require
LAUNCH = Path(__file__).resolve().with_name('cartesian_direct.py')


def processes(config):
    matches = []
    for item in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            argv = item.read_bytes().split(b'\0')
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if b'from robot_cartesian_motion.node import main; main()' in argv:
            raise RuntimeError('旧笛卡尔进程 PID '+item.parent.name+' 仍在运行。请现场确认空闲并在原终端退出旧实例，再启动本版。')
        if any(v.endswith(b'/cartesian_direct.py') for v in argv[1:3]):
            require(argv[1:]==[b'-B', os.fsencode(LAUNCH),
                              b'--ros-args', b'--params-file', os.fsencode(config), b''],
                    '存在其他配置的笛卡尔进程，未启动第二个实例')
            matches.append(int(item.parent.name))
    return matches


def ensure(reader, root, site, folder, timeout, check, expected=None):
    import yaml
    from rclpy.action import ActionClient
    from rclpy.parameter import parameter_value_to_python
    from rcl_interfaces.srv import GetParameters
    from robot_cartesian_interfaces.action import MoveDualCartesian
    from gravity_toolkit.common import write
    cfg = root.parent/'current-runtime-preparation/cartesian-node.yaml'
    params = yaml.safe_load(cfg.read_text())['cartesian_motion']['ros__parameters']
    action = site['action_name']
    node = reader.node
    client = ActionClient(node, MoveDualCartesian, action)
    process = None
    try:
        end = time.monotonic()+timeout
        seen = False
        while True:
            check()
            reader.spin(end)
            if process is not None:
                require(process.poll() is None, '笛卡尔启动失败，查看 cartesian.log')
            nodes = node.get_node_names_and_namespaces().count(('cartesian_motion','/'))
            pubs = node.get_publishers_info_by_topic(action+'/_action/status')
            ids = processes(cfg)
            decision = service_decision(len(ids), nodes, len(pubs), client.server_is_ready())
            seen |= decision!='absent'
            if decision=='reuse':
                require((pubs[0].node_name,pubs[0].node_namespace)==('cartesian_motion','/'),
                        '双臂 Action 来源与配置不一致')
                identity = (ids[0], bytes(pubs[0].endpoint_gid).hex())
                require(expected is None or identity==expected, '笛卡尔服务已重启或被替换')
                require(process is None or ids[0]==process.pid, '启动期间服务归属变化')
                result = reader.query('/cartesian_motion/get_parameters', GetParameters,
                    GetParameters.Request(names=list(params)), timeout)
                actual = [parameter_value_to_python(p) for p in result.values]
                require(actual==list(params.values()), '笛卡尔参数与刚才的双十吸嘴配置不匹配')
                if expected is None:
                    write(folder/'cartesian.json', dict(pid=ids[0],gid=identity[1],
                          started_here=process is not None, configuration=str(cfg)))
                    print('本轮启动' if process else '复用已有服务', 'Cartesian PID', ids[0])
                return identity
            if time.monotonic() < end:
                continue
            require(not seen and expected is None and process is None, '笛卡尔服务不完整或失联，请核查现场')
            check()
            require(not processes(cfg), '服务刚启动，请核查现场')
            with (folder/'cartesian.log').open('xb') as log:
                process = subprocess.Popen([sys.executable,'-B',str(LAUNCH),
                    '--ros-args','--params-file',str(cfg)], cwd=root.parent,
                    stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,
                    start_new_session=True)
            write(folder/'cartesian-start.json', dict(pid=process.pid, configuration=str(cfg)))
            end = time.monotonic()+timeout
    finally:
        client.destroy()
