#!/usr/bin/env bash
set -eo pipefail
ROOT=$(cd -- "$(dirname -- "$0")/.." && pwd)
if [ "$#" -ne 1 ]; then
  echo "用法: $0 /绝对路径/cartesian-motion.yaml" >&2
  exit 2
fi
CONFIG=$1
test -f "$CONFIG" || { echo "配置文件不存在: $CONFIG" >&2; exit 2; }
source /opt/ros/humble/setup.bash
if [ -n "$COLCON_WS" ] && [ -f "$COLCON_WS/install/setup.bash" ]; then source "$COLCON_WS/install/setup.bash"; fi
if [ -n "$COLCON_INSTALL" ] && [ -f "$COLCON_INSTALL/setup.bash" ]; then source "$COLCON_INSTALL/setup.bash"; fi
exec "$ROOT/scripts/run_on_cpu.sh" ros2 run robot_cartesian_motion cartesian_motion_node --ros-args --params-file "$CONFIG"
