#!/usr/bin/env bash
set -eo pipefail
umask 077
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
source "$root/.work/install/setup.bash"
export ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
if [[ -f "$HOME/.config/rt-control/ros-udp.xml" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.config/rt-control/ros-udp.xml"
fi
# Disk I/O stays in the normal user partition, outside the realtime CPU27 slice.
exec /usr/bin/python3 -Bu "$root/tools/record_cartesian_raw.py" --output "$root/recordings" "$@"
