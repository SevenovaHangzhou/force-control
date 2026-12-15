#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "$0")" && pwd)"
source "$HOME/Robot_sev/runtime/la77-admittance-chain-20261205/env.sh"
source "$root/../../install/integ_surface_alignment/share/integ_surface_alignment/local_setup.bash"
exec 9>"$root/right-rpz-15p3.lock"
flock -n 9 || { echo "Right RPZ session already running" >&2; exit 1; }
side=${RPZ_SIDE:-right}
node=/rpz_direct/$side/alignment
processes=()
cleanup() {
  for pid in "${processes[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
net_state=$(python3 "$root/check-$side-net.py" "$node")
[[ "$net_state" == reuse ]] || { echo 'A10 r6 required'; exit 1; }
setsid bash "${RPZ_RECORD_SCRIPT:-$root/record-rpz-r2.sh}" 9>&- &
processes+=("$!")
config="${RPZ_ALIGNMENT_CONFIG:-$root/$side-r2-20.yaml}"
setsid ros2 launch "$root/dual_cup_alignment.launch.py" side:="$side" params_file:="$config" dual:=false 9>&- &
rpz_pid=$!
processes+=("$rpz_pid")
python3 - "$node" "${1:-}" <<'PY'
import sys, time, rclpy
from lifecycle_msgs.srv import ChangeState, GetState
from lifecycle_msgs.msg import State, Transition
from std_srvs.srv import Trigger
from diagnostic_msgs.msg import DiagnosticArray

name=sys.argv[1]
rclpy.init()
node=rclpy.create_node("right_rpz_startup")
def call(client, req, timeout=3.0):
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        future.cancel()
        return None
    return future.result()

try:
    lifecycle = node.create_client(ChangeState, name + "/change_state")
    state = node.create_client(GetState, name + "/get_state")
    if not (lifecycle.wait_for_service(timeout_sec=8.0) and state.wait_for_service(timeout_sec=5.0)):
        raise SystemExit("RPZ lifecycle services unavailable")

    for transition, initial, expected in (
        (Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_UNCONFIGURED, State.PRIMARY_STATE_INACTIVE),
        (Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_ACTIVE),
    ):
        deadline = time.monotonic() + 6.0
        requested = False
        while time.monotonic() < deadline:
            reply = call(state, GetState.Request(), 1.0)
            if reply is not None:
                current = reply.current_state.id
                if current == expected:
                    break
                if current == initial and not requested:
                    req = ChangeState.Request()
                    req.transition.id = transition
                    outcome = call(lifecycle, req, 1.5)
                    requested = True
                    if outcome is not None and not outcome.success:
                        raise SystemExit(f"RPZ lifecycle transition {transition} rejected")
            time.sleep(0.1)
        else:
            raise SystemExit(f"RPZ lifecycle transition {transition} did not reach state {expected}")

    status = {}

    def read_status(message):
        if message.status:
            status.update({item.key: item.value for item in message.status[0].values})
            status["received_at"] = time.monotonic()

    sub = node.create_subscription(DiagnosticArray, name + "/status", read_status, 10)
    start = node.create_client(Trigger, name + "/start")
    if not start.wait_for_service(timeout_sec=5.0):
        raise SystemExit("RPZ start service unavailable")
    deadline = time.monotonic() + 12.0
    next_request = 0.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        phase = status.get("phase")
        reason = status.get("reason")
        if phase in ("TARE", "WAIT_CONTACT"):
            print(f"RPZ start: {phase}", flush=True)
            break
        if phase == "FAULT":
            raise SystemExit(f"RPZ startup fault: {reason}")
        now = time.monotonic()
        if (phase == "IDLE" and reason == "" and status.get("pose_synchronized") == "true"
                and now - status.get("received_at", 0.0) < 0.2 and now >= next_request):
            if sys.argv[2] == "--defer-tare":
                print("RPZ ready for parallel tare", flush=True)
                break
            outcome = call(start, Trigger.Request(), 1.0)
            if outcome is not None and outcome.success:
                print(f"RPZ start: {outcome.message}", flush=True)
                break
            next_request = time.monotonic() + 0.3
    else:
        raise SystemExit(f"RPZ did not start: {status.get('phase')}, {status.get('reason')}")
finally:
    node.destroy_node()
    rclpy.try_shutdown()
PY
wait "$rpz_pid"
