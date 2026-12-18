#!/bin/bash
set -eo pipefail
source /usr/local/libexec/la77-cpu27-entry.sh
release=$(cd "$(dirname "$0")" && pwd)
export LA77_BUILD_ROOT="$release/.work"
runtime_model="$HOME/Robot_sev/runtime/generated/advantech_full-real/robot_description.xml"
source_path=$(/usr/bin/python3 - "$release/a10/compensation.json" <<'PY'
import json, sys
from pathlib import Path
record=json.loads(Path(sys.argv[1]).read_text())['session_zero']
if record['boot_id'] != Path('/proc/sys/kernel/random/boot_id').read_text().strip():
    raise SystemExit('A10 zero record belongs to a previous boot')
source=Path('/dev/shm')/record['source']
if not source.is_file():
    raise SystemExit('A10 zero record belongs to a different Runtime-LOG source')
print(source)
PY
)
test -s "$source_path"
stream_config=${LA77_STREAM_CONFIG:-"$release/stream.json"}
exec /bin/bash "$release/start-cpu27.sh" "$runtime_model" \
    bundle:="$release/a10/compensation.json" model:="$release/a10/model.urdf" \
    coverage:="$release/a10/coverage.json" params_file:="$release/a10/node.yaml" stream_config:="$stream_config"
