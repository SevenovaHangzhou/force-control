#!/usr/bin/env bash
set -eo pipefail
source /usr/local/libexec/la77-cpu27-entry.sh || exit $?
source "$HOME/Robot_sev/scripts/electrical_control_env.sh"
export ROS_DOMAIN_ID=77
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
cd "$(dirname "$(realpath "$0")")"
exec /usr/bin/python3 -B -m la77_cartesian_shadow.node
