#!/usr/bin/env bash
set -eo pipefail
source /usr/local/libexec/la77-cpu27-entry.sh || exit $?
if [[ $# != 4 ]]; then
    echo 'Usage: bash start-net.sh INSTALL A10_DIR RUNTIME_URDF ACTIVE_MODEL' >&2
    exit 2
fi
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
source "$HOME/Robot_sev/runtime/la77-admittance-chain-20261205/env.sh"
source "$1/local_setup.bash"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
known=$(timeout 6 ros2 node list --no-daemon)
if rg -qx '/la77_net_wrench' <<< "$known"; then
    echo 'Net-wrench publisher already running' >&2
    exit 1
fi
exec python3 -B "$root/prepare.py" "$2" "$3" "$4" \
    "$1/la77_force_native/lib/la77_force_native/force_native" --arm net
