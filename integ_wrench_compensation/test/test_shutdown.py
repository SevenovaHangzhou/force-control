"""Exercise active lifecycle shutdown using the actual executable and ROS services."""

import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState


def check_shutdown(executable, parameters, stop_signal):
    with tempfile.TemporaryDirectory(prefix="wrench-shutdown-") as temporary:
        env = dict(os.environ, ROS_LOG_DIR=temporary)
        log = Path(temporary) / "process.log"
        with log.open("w") as output:
            process = subprocess.Popen(
                [executable, "--ros-args", "--params-file", parameters],
                env=env,
                stdout=output,
                stderr=subprocess.STDOUT,
            )
            client_node = rclpy.create_node("wrench_shutdown_test")
            client = client_node.create_client(ChangeState, "/wrench_compensation/change_state")
            try:
                deadline = time.monotonic() + 8
                while not client.wait_for_service(timeout_sec=0.1):
                    if process.poll() is not None or time.monotonic() >= deadline:
                        raise AssertionError(f"Lifecycle service did not start:\n{log.read_text()}")
                for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                    request = ChangeState.Request()
                    request.transition.id = transition
                    future = client.call_async(request)
                    rclpy.spin_until_future_complete(client_node, future, timeout_sec=3)
                    if not future.done() or not future.result().success:
                        raise AssertionError(f"Transition {transition} failed:\n{log.read_text()}")
                process.send_signal(stop_signal)
                if process.wait(timeout=5) != 0:
                    raise AssertionError(f"Unclean exit:\n{log.read_text()}")
            finally:
                client_node.destroy_node()
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=5)
        print(f"PASS active {stop_signal.name}: exit 0")


if __name__ == "__main__":
    rclpy.init()
    try:
        for requested_signal in (signal.SIGINT, signal.SIGTERM):
            check_shutdown(sys.argv[1], sys.argv[2], requested_signal)
    finally:
        rclpy.shutdown()
