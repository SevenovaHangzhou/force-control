#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
root=$PWD

wait_right_bridge() {
  # 等待 DDS 发现真实服务端，不调用执行桥，也不切换输入状态。
  python3 -B - <<'PY'
import rclpy
from std_srvs.srv import SetBool

rclpy.init(args=[])
node = rclpy.create_node("right_rpz_bridge_check")
try:
    client = node.create_client(SetBool, "/rpz_stream_adapter/set_input_enabled")
    if not client.wait_for_service(timeout_sec=5.0):
        raise SystemExit("Right RPZ bridge service unavailable after 5 s")
    print("Right RPZ bridge service ready", flush=True)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
PY
}

case "${1:-}" in
  --check)
    python3 -B test_dual_rpz_state.py
    ;;
  --check-bridge)
    source "$HOME/Robot_sev/runtime/la77-admittance-chain-20261205/env.sh"
    wait_right_bridge
    ;;
  --right)
    shift
    exec bash "$root/run-right-rpz-r2.sh" "$@"
    ;;
  *)
    printf '%s\n' 'Usage: run-rpz-2-test.sh --check | --check-bridge | --right 20|30 [--topic-control]' >&2
    exit 2
    ;;
esac
