"""Discover the existing right-arm net wrench source before starting RPZ."""
from pathlib import Path
import sys
import time

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState

NAMESPACE = '/la77_rpz_direct'
SIDE = 'right'
WRENCH = f'{NAMESPACE}/{SIDE}/channels/{SIDE}/external_wrench'


def local_net_processes():
    count = 0
    for proc in Path('/proc').iterdir():
        if not proc.name.isdecimal():
            continue
        try:
            parts = (proc / 'cmdline').read_bytes().split(b'\x00')
        except OSError:
            continue
        if (parts[0].endswith(b'/wrench_compensation_node')
                and b'__node:=right' in parts and b'__ns:=/la77_rpz_direct' in parts):
            count += 1
    return count


def main():
    rpz_name = sys.argv[1]
    rclpy.init(args=[])
    node = rclpy.create_node('right_net_discovery')
    lifecycle = node.create_client(GetState, f'{NAMESPACE}/{SIDE}/get_state')
    try:
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        graph = node.get_node_names_and_namespaces()
        if any(f'{namespace.rstrip("/")}/{name}' == rpz_name for name, namespace in graph):
            raise SystemExit(f'{rpz_name} already exists')
        process_count = local_net_processes()
        publishers = node.get_publishers_info_by_topic(WRENCH)
        instances = graph.count((SIDE, NAMESPACE))
        if max(process_count, instances, len(publishers)) > 1:
            raise SystemExit('Multiple right-arm net wrench instances detected')
        if len(publishers) == 1 and instances == 1:
            publisher = publishers[0]
            if (publisher.node_name, publisher.node_namespace) != (SIDE, NAMESPACE):
                raise SystemExit('Unexpected right-arm net wrench publisher')
            if not lifecycle.wait_for_service(timeout_sec=1.0):
                raise SystemExit('Existing right-arm net wrench lifecycle service unavailable')
            future = lifecycle.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
            if (not future.done() or
                    future.result().current_state.id != State.PRIMARY_STATE_ACTIVE):
                raise SystemExit('Existing right-arm net wrench instance is not active')
            print('reuse')
        elif process_count or instances or publishers:
            raise SystemExit('Existing right-arm net wrench instance has incomplete ROS discovery')
        else:
            print('absent')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
