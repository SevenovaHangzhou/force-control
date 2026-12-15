#!/usr/bin/env bash
set -eo pipefail
source /usr/local/libexec/la77-cpu27-entry.sh || exit $?
source "$HOME/Robot_sev/scripts/electrical_control_env.sh"
export ROS_DOMAIN_ID=77
cd "$(dirname "$(realpath "$0")")"
exec /usr/bin/python3 -B -m la77_cartesian_shadow.preflight
