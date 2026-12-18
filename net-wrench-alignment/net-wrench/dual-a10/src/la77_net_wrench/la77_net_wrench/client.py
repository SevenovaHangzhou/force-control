"""Explicit lease example for an observer. No robot output interfaces."""
import argparse
import time
import uuid

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import WrenchStamped
from la77_wrench_interfaces.srv import AcquireStream, ConfirmUnloaded, StreamLease

ROOT = '/la77_net_wrench/'


def call(node, client, request, timeout=2.):
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError('No service: ' + client.srv_name)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise RuntimeError('Timed out: ' + client.srv_name)
    response = future.result()
    if not response.accepted:
        raise RuntimeError(response.reason)
    return response


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--side', choices=('left', 'right', 'both'), required=True)
    parser.add_argument('--confirm-unloaded', action='store_true',
                        help='Explicitly confirm selected wrist(s) unloaded, still and contact-free')
    parser.add_argument('--seconds', type=float, default=0.)
    opts, rest = parser.parse_known_args(args)
    rclpy.init(args=rest, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('la77_wrench_client_' + uuid.uuid4().hex[:8])
    lease = None
    try:
        acquire = node.create_client(AcquireStream, ROOT+'acquire')
        renew = node.create_client(StreamLease, ROOT+'renew')
        release = node.create_client(StreamLease, ROOT+'release')
        confirm = node.create_client(ConfirmUnloaded, ROOT+'confirm_unloaded')
        sides = ('left', 'right') if opts.side == 'both' else (opts.side,)
        latest = {}
        for side in sides:
            node.create_subscription(WrenchStamped, ROOT+side+'/external_wrench',
                                     lambda msg, s=side: latest.update({s: msg}), qos_profile_sensor_data)
        result = call(node, acquire, AcquireStream.Request(client_id=uuid.uuid4().hex, side=opts.side))
        lease = StreamLease.Request(lease_id=result.lease_id)
        print('ACQUIRED', opts.side, result.strategy, result.ttl_ms, 'ms', flush=True)
        if opts.confirm_unloaded:
            for side in sides:
                call(node, confirm, ConfirmUnloaded.Request(
                    lease_id=result.lease_id, side=side, unloaded_and_static=True))
        start = shown = time.monotonic()
        interval = result.ttl_ms / 3000.
        deadline = start + interval
        while rclpy.ok():
            now = time.monotonic()
            if opts.seconds > 0 and now - start >= opts.seconds:
                break
            if now >= deadline:
                call(node, renew, lease, min(interval, 2.))
                deadline = time.monotonic() + interval
            if now-shown >= .5:
                for side in sides:
                    msg = latest.pop(side, None)
                    if msg is None:
                        print(side, 'NO_NEW_DATA (check /la77_net_wrench/diagnostics)', flush=True)
                        continue
                    print(side, msg.header.stamp, msg.wrench, flush=True)
                shown = now
            rclpy.spin_once(node, timeout_sec=min(interval, .05))
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if lease is not None and rclpy.ok():
                call(node, release, lease)
                print('RELEASED', flush=True)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
