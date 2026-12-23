#!/usr/bin/env bash
set -eo pipefail
source /usr/local/libexec/la77-cpu27-entry.sh || exit $?
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
if [[ -f "$HOME/.config/rt-control/ros-udp.xml" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.config/rt-control/ros-udp.xml"
fi
export LD_LIBRARY_PATH="$HOME/Robot_sev/install/lib:${LD_LIBRARY_PATH:-}"
export AMENT_PREFIX_PATH="$HOME/Robot_sev/install:${AMENT_PREFIX_PATH:-}"
exec /bin/bash "$root/start.sh" "$@"
