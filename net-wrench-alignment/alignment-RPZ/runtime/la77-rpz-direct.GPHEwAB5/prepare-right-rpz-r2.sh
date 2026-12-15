#!/usr/bin/env bash
set -eo pipefail
source /usr/local/libexec/la77-cpu27-entry.sh || exit $?
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
root=$PWD
base=$(realpath ../..)
speed=${1:-20}
side=${RPZ_SIDE:-right}
case "$side" in right|left) ;; *) exit 2;; esac
tuning=${RPZ_R2_TUNING:-}
case "$tuning" in ''|compensated|tilt|fast-lead) ;; *) echo 'Invalid RPZ_R2_TUNING' >&2; exit 2;; esac
suffix=${tuning:+-$tuning}
if [[ -n "$suffix" && ${RPZ_SIDE_SUCTION_INITIAL:-0} == 1 ]]; then
  echo 'Select either a timing/tuning trial or a suction-limit trial.' >&2
  exit 2
fi
tag=""
if [[ "$side" == left ]]; then tag="-left"; fi
case "$speed" in 20|30) ;; *) echo 'Use 20 or 30 mm/s' >&2; exit 2;; esac
source "$HOME/Robot_sev/runtime/la77-admittance-chain-20261205/env.sh"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
exec 8>right-rpz-test.lock
flock -n 8
publishers=$(timeout 5 ros2 topic info /rt/arms/rolling/target_batch)
if ! rg -qx 'Publisher count: 0' <<< "$publishers"; then
  state=$(timeout 5 ros2 topic echo --once --full-length /cartesian_admittance_stream/status)
  rg -q '"active_arm": null, "input_enabled": false' <<< "$state"
  rg -q '"blocked": false' <<< "$state"
fi
hold=$(timeout 5 ros2 topic echo --once /rt/arms/rolling/state)
rg -qx 'state: 0' <<< "$hold"
python3 - "$base" "$root" <<'PY'
import os, signal, sys, time
from pathlib import Path
base, root = sys.argv[1:]
names = [
 ('motion', lambda argv: argv[:3] == ['python3','-B','-c'] and
   'admittance_pipeline.combined_motion import main; main()' in argv[3]
   and any(x.startswith(base+'/active-model/stream-') for x in argv)),
 ('bridge', lambda argv: len(argv)>1 and argv[0]=='python3' and argv[1]==root+'/rpz_stream_bridge.py'),
]
pids={}
for p in Path('/proc').iterdir():
 if not p.name.isdigit():continue
 try: argv=(p/'cmdline').read_bytes().decode().rstrip('\0').split('\0')
 except (OSError,UnicodeError):continue
 for label,match in names:
  if len(argv)>3 and match(argv):
   if label in pids:raise SystemExit('Multiple '+label+' processes')
   pids[label]=int(p.name)
if pids and set(pids)!=set(label for label,_ in names):
 raise SystemExit('Cannot identify both deployed 2.0 processes')
for pid in pids.values():os.kill(pid,signal.SIGTERM)
deadline = time.monotonic()+5
while time.monotonic()<deadline:
 if all(not Path(f'/proc/{p}/cmdline').exists() or
        not Path(f'/proc/{p}/cmdline').read_bytes() for p in pids.values()):break
 time.sleep(.1)
else:raise SystemExit('Previous processes are still active')
PY
pubs=$(timeout 5 ros2 topic info /rt/arms/rolling/target_batch)
rg -qx 'Publisher count: 0' <<< "$pubs"
export PYTHONPATH="$base/python-overlay:$base/../la77-rpz-20261205/stream:${PYTHONPATH:-}"
settings="$base/active-model/stream-r2$tag-$speed$suffix.yaml"
overrides=()
if [[ ${RPZ_SIDE_SUCTION_INITIAL:-0} == 1 ]]; then
  overrides=(-p "rpz_config:=$root/$side-r2-$speed-side-suction-initial.yaml")
fi
nohup python3 -B -c 'from admittance_pipeline.combined_motion import main; main()' --ros-args --params-file "$settings" > "$base/r2-motion-$speed.log" 2>&1 8>&- < /dev/null &
nohup python3 "$root/rpz_stream_bridge.py" --ros-args --params-file "$settings" -r __node:=rpz_stream_adapter -p "rpz_node:=/rpz_direct/$side/alignment" "${overrides[@]}" > "$base/r2-bridge-$speed.log" 2>&1 8>&- < /dev/null &
bash "$root/run-rpz-2-test.sh" --check-bridge
