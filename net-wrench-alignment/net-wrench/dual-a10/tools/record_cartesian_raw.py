"""ROS parameter observer for the independent raw wrist recorder."""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterType

from la77_net_wrench.contact import RUNNING
from la77_net_wrench.motion_watch import MotionWatch
from cartesian_raw import Recording, open_source


class Gate(MotionWatch):
    """Use the sender timestamp on live edges. Polling also catches late joins."""
    def _event(self, event):
        if self.closed or event.node != self.name:
            return
        stamp = event.stamp.sec*10**9 + event.stamp.nanosec
        for p in event.new_parameters + event.changed_parameters:
            if p.name == RUNNING and p.value.type == ParameterType.PARAMETER_BOOL:
                now = time.time_ns()
                if 0 <= now-stamp <= self.cfg['motion_timeout_s']*1e9:
                    self.until = time.monotonic()+self.cfg['motion_timeout_s']
                    self.node.transition(p.value.bool_value, stamp, 'parameter_event')
                break
        super()._event(event)


class Recorder(Node):
    def __init__(self, args):
        super().__init__('la77_cartesian_raw_recorder')
        self.args = args
        self.domain = self.context.get_domain_id()
        self.capture = None
        self.active = None
        self.timeout = .35
        self.timer = self.create_timer(.01, self.drain)
        self.timer.cancel()
        self.watch = None
        self.connected = False
        cfg = dict(motion_node=args.motion_node, motion_poll_s=.1, motion_timeout_s=self.timeout,
                   arm_parameter='', mode_parameter='', arm='both', mode='auto')
        self.watch = Gate(self, cfg, self.polled)
        self.get_logger().info(f'Watching {args.motion_node} {RUNNING} domain={self.domain} out={args.output}')

    def polled(self, motion):
        if self.watch is None:
            return
        connected = time.monotonic() < self.watch.until
        if connected != self.connected:
            self.connected = connected
            self.get_logger().info('Motion parameter connected' if connected else 'Motion disconnected')
        self.transition(bool(motion), time.time_ns(), 'poll_or_lost' if not motion else 'poll')

    def transition(self, active, stamp, why):
        if self.active == active:
            return
        self.active = active
        if not active:
            self.stop_segment(stamp, why)
            if why != 'poll_or_lost' or time.monotonic() < self.watch.until:
                self.get_logger().info('IDLE motion=false')
            else:
                self.get_logger().warning('Waiting for motion parameter')
            return
        reader = open_source(self.args.shm_dir, self.domain)
        try:
            self.capture = Recording(self.args.output, reader, stamp, why,
                                     self.watch.name, self.domain, self.timeout)
        except BaseException:
            reader.close()
            raise
        self.get_logger().info(f'RECORD {self.capture.path} trigger={why}')
        self.timer.reset()
        self.drain()

    def drain(self):
        if self.capture is None:
            return
        if time.monotonic() >= self.watch.until:
            self.transition(False, time.time_ns(), 'motion_timeout')
            return
        self.capture.read()

    def stop_segment(self, stamp, why):
        self.timer.cancel()
        current, self.capture = self.capture, None
        if current is None:
            return
        try:
            current.read()
        except RuntimeError as exc:
            why = str(exc)
            self.get_logger().error(why)
        meta = current.finish(stamp, why)
        left, right = [s['samples'] for s in current.stats.values()]
        self.get_logger().info(f"END {current.path.name} left={left} right={right} "
                               f"ring_gaps={meta['ring_gaps']} reason={why}")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--motion-node', default='/alfa_curobo_motion')
    p.add_argument('--shm-dir', default='/dev/shm', type=Path)
    args = p.parse_args()
    os.umask(0o077)
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    lock = (args.output/'.recorder.lock').open('a+')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    lock.truncate(0)
    print(os.getpid(), file=lock, flush=True)
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Recorder(args)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not stopping:
            executor.spin_once(timeout_sec=.1)
    finally:
        node.watch.close()
        node.stop_segment(time.time_ns(), 'shutdown' if stopping else 'interrupted')
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        lock.close()


if __name__ == '__main__':
    main()
