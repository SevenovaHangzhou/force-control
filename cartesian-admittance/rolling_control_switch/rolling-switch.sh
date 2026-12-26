#!/usr/bin/env bash
set -eo pipefail
umask 077
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
if [[ $# == 0 || ${1:-} == --help || ${1:-} == -h ]]; then
    echo '用法 bash rolling-switch.sh status | motion [--dry-run] | cartesian [--dry-run]'
    exit 0
fi
source_env=$(/usr/bin/python3 -B - "$here/site.json" <<'PY'
import hashlib, json, sys
from pathlib import Path
cfg = json.loads(Path(sys.argv[1]).read_text())
p = Path(cfg['source_env'])
if hashlib.sha256(p.read_bytes()).hexdigest() != cfg['files'][str(p)]:
    raise SystemExit('ROS environment changed. Recheck site configuration.')
print(p)
PY
)
source "$source_env"
exec /usr/bin/python3 -B "$here/rolling_switch.py" "$@"
