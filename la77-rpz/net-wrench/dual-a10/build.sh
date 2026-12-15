#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if ! command -v colcon >/dev/null 2>&1; then
  echo '请先 source /opt/ros/<distro>/setup.bash，并安装colcon。' >&2
  exit 2
fi
build_root=${LA77_BUILD_ROOT:-/tmp/la77-net-wrench-r5-build}
colcon --log-base "${build_root}/log" build --base-paths "${root}/src" \
  --build-base "${build_root}/build" --install-base "${build_root}/install" --packages-select la77_net_wrench
echo "source ${build_root}/install/setup.bash"
