#!/bin/bash
set -eo pipefail
source /usr/local/libexec/la77-cpu27-entry.sh
release=$(cd "$(dirname "$0")" && pwd)
export LA77_BUILD_ROOT="$release/.work"
# Keep the lock across exec, including manual launches alongside systemd.
exec 9>"$LA77_BUILD_ROOT/a10.lock"
if ! /usr/bin/flock -n 9; then
    echo "Dual A10 launcher already active for this release" >&2
    exit 73
fi
runtime_model="$HOME/Robot_sev/runtime/generated/advantech_full-real/robot_description.xml"
profile=${LA77_A10_PROFILE:-"$release/a10"}
stream_config=${LA77_STREAM_CONFIG:-"$release/stream.json"}
# The repository config defaults to profile. D is available only through an explicit config path.
if [[ -z "${LA77_STREAM_CONFIG:-}" ]]; then
  /usr/bin/python3 - "$stream_config" <<'PY'
import json, sys
from pathlib import Path
strategy = json.loads(Path(sys.argv[1]).read_text()).get("strategy", "profile")
if strategy != "profile":
    raise SystemExit("default stream.json must use strategy=profile; set LA77_STREAM_CONFIG explicitly for D")
PY
fi
startup_zero=$(/usr/bin/python3 - "$profile/compensation.json" "$stream_config" <<'PY'
import json, sys
from pathlib import Path
if json.loads(Path(sys.argv[2]).read_text()).get("strategy", "profile") in ("profile", "D"):
    print("true")
    sys.exit(0)
record=json.loads(Path(sys.argv[1]).read_text())['session_zero']
if record['boot_id'] != Path('/proc/sys/kernel/random/boot_id').read_text().strip():
    raise SystemExit('A10 zero record belongs to a previous boot')
source=Path('/dev/shm')/record['source']
if not source.is_file() or not source.stat().st_size:
    raise SystemExit('A10 zero record belongs to a different Runtime-LOG source')
print("false")
PY
)
exec /bin/bash "$release/start-cpu27.sh" "$runtime_model" \
    bundle:="$profile/compensation.json" model:="$profile/model.urdf" \
    coverage:="$profile/coverage.json" params_file:="$profile/node.yaml" stream_config:="$stream_config" \
    startup_zero:="$startup_zero" q8_precompensate:="${LA77_Q8_PRECOMPENSATE:-false}"
