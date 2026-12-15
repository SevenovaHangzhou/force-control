"""Finite Cartesian Action and continuous admittance share one gateway and sender."""
import signal
import threading
import rclpy
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from robot_cartesian_motion.node import CartesianMotionNode
from .stream_node import StreamNode


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    shutdown = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: shutdown.set())
    executor = MultiThreadedExecutor(num_threads=4)
    motion = stream = None
    try:
        motion = CartesianMotionNode()
        stream = StreamNode(shared_motion=motion)
        motion.rpz_stream = stream
        for node in (motion, motion.bridge, stream):
            if node is not None:
                executor.add_node(node)
        while not shutdown.is_set():
            executor.spin_once(timeout_sec=.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if stream:
            stream.request_shutdown()
        if motion:
            motion._cancel.set()
        while ((stream and stream.worker and stream.worker.is_alive()) or
               (motion and motion._busy)):
            executor.spin_once(timeout_sec=.02)
        executor.shutdown()
        if stream:
            stream.close()
            stream.destroy_node()
        if motion:
            motion.close()
            motion.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
