#!/bin/bash
set -eo pipefail
source /usr/local/libexec/la77-cpu27-entry.sh
slot=$(realpath -e "$1")
source "$HOME/Robot_sev/runtime/la77-admittance-chain-20261205/env.sh"
here=$(dirname "$(realpath "$0")")
cd "$here"
stage="$slot/runtime/la77-rpz-direct.GPHEwAB5"
cfg="$stage/config/dual-execution.json"
bridge="$stage/rpz_feedback.py"
state=$(python3 -B "$bridge" inspect "$cfg")
echo "initial $state"
if [[ $state == start ]]; then
    setsid python3 -B "$bridge" start "$cfg" >&2 &
    pid=$!
    trap 'kill -TERM -- "-$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
fi
python3 -B "$bridge" ready "$cfg"
timeout 16s python3 -B net_input_probe.py "$slot"
