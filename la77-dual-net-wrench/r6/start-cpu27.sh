#!/usr/bin/env bash
set -eo pipefail
source /usr/local/libexec/la77-cpu27-entry.sh || exit $?
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
if [[ -f "$HOME/.config/rt-control/ros-udp.xml" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.config/rt-control/ros-udp.xml"
fi
exec /bin/bash "$root/start.sh" "$@"
