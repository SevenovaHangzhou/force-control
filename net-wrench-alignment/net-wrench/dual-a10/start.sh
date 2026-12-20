#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ $# -lt 1 ]]; then
  echo '用法: bash start.sh /绝对路径/当前robot_description.xml [launch参数...]' >&2
  exit 2
fi
runtime_urdf=$1
shift
build_root=${LA77_BUILD_ROOT:-/tmp/la77-net-wrench-r5-build}
set +u
# systemd does not load the interactive ROS environment. Source the ROS
# distribution before the release overlay so the launcher also works after a
# real reboot and service restart.
source /opt/ros/humble/setup.bash
source "${build_root}/install/setup.bash"
set -u
exec ros2 launch la77_net_wrench dual.launch.py runtime_urdf:="${runtime_urdf}" "$@"
