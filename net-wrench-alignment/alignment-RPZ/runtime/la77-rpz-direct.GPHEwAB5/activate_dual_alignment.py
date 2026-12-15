"""Configure and activate both alignment nodes without starting a motion session."""
import time
import sys

from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
import rclpy


def call(node, client, request):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=4.0)
    if not future.done():
        client.remove_pending_request(future)
        return None
    return future.result()


def activate(node, side):
    name = f"/rpz_direct/{side}/alignment"
    query = node.create_client(GetState, name + "/get_state")
    change = node.create_client(ChangeState, name + "/change_state")
    if not query.wait_for_service(timeout_sec=10.) or not change.wait_for_service(timeout_sec=10.):
        raise RuntimeError(f"{side}: alignment lifecycle services unavailable")
    for initial, transition, final in (
        (State.PRIMARY_STATE_UNCONFIGURED, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE),
        (State.PRIMARY_STATE_INACTIVE, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE),
    ):
        deadline = time.monotonic() + 10.
        while time.monotonic() < deadline:
            reply = call(node, query, GetState.Request())
            if reply is not None:
                if reply.current_state.id == final or reply.current_state.id == State.PRIMARY_STATE_ACTIVE:
                    break
                if reply.current_state.id == initial:
                    request = ChangeState.Request()
                    request.transition.id = transition
                    reply = call(node, change, request)
                    if reply is not None and not reply.success:
                        raise RuntimeError(f"{side}: alignment transition {transition} rejected")
            time.sleep(.05)
        else:
            raise RuntimeError(f"{side}: alignment failed to reach state {final}")
    print(f"{side}: alignment lifecycle active", flush=True)


def main():
    rclpy.init()
    node = rclpy.create_node("dual_rpz_lifecycle_startup")
    try:
        for side in sys.argv[1:] or ("left", "right"):
            if side not in ("left", "right"):
                raise ValueError("Invalid arm")
            activate(node, side)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
