#!/usr/bin/env bash
set -eo pipefail
ROOT=$(cd -- "$(dirname -- "$0")/.." && pwd)
source /opt/ros/humble/setup.bash
if [ -n "$COLCON_WS" ] && [ -f "$COLCON_WS/install/setup.bash" ]; then source "$COLCON_WS/install/setup.bash"; fi
if [ -n "$COLCON_INSTALL" ] && [ -f "$COLCON_INSTALL/setup.bash" ]; then source "$COLCON_INSTALL/setup.bash"; fi
if [ -z "$YOMK_PYTHONPATH" ]; then
  echo "请先设置 YOMK_PYTHONPATH，指向匹配版本的 YomkServerPy 安装目录" >&2
  exit 2
fi
export PYTHONPATH="$ROOT/robot_cartesian_motion:$ROOT/../web_tool:$YOMK_PYTHONPATH:$PYTHONPATH"
exec "$ROOT/scripts/run_on_cpu.sh" python3 "$ROOT/../web_tool/server.py" "$@"
