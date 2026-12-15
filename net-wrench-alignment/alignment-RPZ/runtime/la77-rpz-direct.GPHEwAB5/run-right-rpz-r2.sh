#!/usr/bin/env bash
set -eo pipefail
source /usr/local/libexec/la77-cpu27-entry.sh || exit $?
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
root=$PWD
speed=${1:-20}
case "$speed" in 20|30) shift;; *) echo 'Usage: run-right-rpz-r2.sh 20|30 [--expect-no-box]' >&2; exit 2;; esac
source "$HOME/Robot_sev/runtime/la77-admittance-chain-20261205/env.sh"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
side=${RPZ_SIDE:-right}
case "$side" in right|left) ;; *) exit 2;; esac
tuning=${RPZ_R2_TUNING:-}
case "$tuning" in ''|compensated|tilt|fast-lead) ;; *) echo 'Invalid RPZ_R2_TUNING' >&2; exit 2;; esac
suffix=${tuning:+-$tuning}
if [[ -n "$suffix" && ${RPZ_SIDE_SUCTION_INITIAL:-0} == 1 ]]; then
  echo 'Select either a timing/tuning trial or a suction-limit trial.' >&2
  exit 2
fi
exec 8>right-rpz-test.lock
flock -n 8
config="$root/$side-r2-$speed$suffix.yaml"
if [[ ${RPZ_SIDE_SUCTION_INITIAL:-0} == 1 ]]; then config="$root/$side-r2-$speed-side-suction-initial.yaml"; fi
profile=$(basename -- "$config" .yaml)
python3 "$root/check_rpz_arm_policy.py" "$root" "${profile#"$side-r2-"}"
tag=""
if [[ "$side" == left ]]; then tag="-left"; fi
pipeline="$root/../../active-model/pipeline-r2$tag-$speed$suffix.json"
timeout 5 ros2 param get /rpz_stream_adapter rpz_config | grep -Fxq "String value is: $config"
timeout 5 ros2 param get /cartesian_admittance_stream config | grep -Fxq "String value is: $(realpath "$pipeline")"
setsid env RPZ_ALIGNMENT_CONFIG="$config" RPZ_RECORD_SCRIPT="$root/record-rpz-r2.sh" bash "$root/start-right-rpz-15p3.sh" --defer-tare 8>&- &
pid=$!
trap 'kill -TERM -- "-$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
python3 -B "$root/right-rpz-r2.py" --side "$side" "$@"
