"""Check real configured/active probe processes exit cleanly on both signals."""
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


def check(executable, parameters, stop_signal):
    with tempfile.TemporaryDirectory(prefix="alignment-shutdown-") as directory:
        log = Path(directory) / "node.log"
        with log.open("w") as output:
            process = subprocess.Popen(
                [executable, "--ros-args", "--params-file", parameters],
                env=dict(os.environ, ROS_LOG_DIR=directory),
                stdout=output, stderr=subprocess.STDOUT,
            )
            node = rclpy.create_node("alignment_shutdown_check")
            client = node.create_client(ChangeState, "/surface_alignment/change_state")
            try:
                deadline = time.monotonic() + 8
                while not client.wait_for_service(timeout_sec=0.1):
                    if process.poll() is not None or time.monotonic() > deadline:
                        raise AssertionError(log.read_text())
                for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                    request = ChangeState.Request()
                    request.transition.id = transition
                    future = client.call_async(request)
                    rclpy.spin_until_future_complete(node, future, timeout_sec=3)
                    assert future.done() and future.result().success, log.read_text()
                process.send_signal(stop_signal)
                assert process.wait(timeout=5) == 0, log.read_text()
            finally:
                node.destroy_node()
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=5)
        print(f"PASS active process {stop_signal.name}")


if __name__ == "__main__":
    rclpy.init()
    try:
        for sig in (signal.SIGINT, signal.SIGTERM):
            check(sys.argv[1], sys.argv[2], sig)
    finally:
        rclpy.shutdown()
