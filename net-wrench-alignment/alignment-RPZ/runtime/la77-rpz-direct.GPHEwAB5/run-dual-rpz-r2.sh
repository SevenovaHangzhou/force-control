#!/usr/bin/env bash
# Start one Rolling owner. Motion requires a fresh dual precontact request.
set -eo pipefail
source /usr/local/libexec/la77-cpu27-entry.sh || exit $?
stage=$(cd -- "$(dirname -- "$0")" && pwd)
expect_no_box=false
sides=(left right)
profile_args=()
native=()
arm=both
if [[ ${1:-} == --native ]]; then
    [[ $# -ge 5 ]] || { echo 'Expected --native NATIVE_DIR INSTALL A10_DIR RUNTIME_URDF'; exit 2; }
    native=("$(realpath -e "$2")" "$(realpath -e "$3")" "$(realpath -e "$4")" "$(realpath -e "$5")")
    shift 5
    [[ $# == 0 || ${1:-} == --return-to-p ]] || { echo 'Unsupported native mode'; exit 2; }
fi
case "${1:-}" in
    '') ;;
    --check-ready) ;;
    --expect-no-box) expect_no_box=true ;;
    --return-to-p)
        [[ $# == 3 && -f "$3" ]] || { echo 'Expected --return-to-p left|right|both POLICY.json'; exit 2; }
        case "$2" in
            left|right) sides=("$2") ;;
            both) ;;
            *) exit 2 ;;
        esac
        profile_args=("$(realpath "$3")" "$2")
        arm=$2
        ;;
    *) echo 'Usage: run-dual-rpz-r2.sh [--expect-no-box | --check-ready | --return-to-p left|right|both POLICY.json]' >&2; exit 2 ;;
esac
deployment="$HOME/Robot_sev/runtime/la77-rpz-v2-test"
runtime="$deployment/runtime/la77-rpz-direct.GPHEwAB5"
[[ "$stage" -ef "$runtime" ]] || { echo "Use the installed runtime directory for a shared session lock"; exit 1; }
python3 "$stage/check_rpz_arm_policy.py" "$runtime" 20
source "$HOME/Robot_sev/runtime/la77-admittance-chain-20261205/env.sh"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
if ((${#native[@]})); then
    source "${native[1]}/local_setup.bash"
else
    source "$deployment/install/integ_surface_alignment/share/integ_surface_alignment/local_setup.bash"
fi
overlay="$stage/python-overlay"
if [[ ! -d "$overlay" ]]; then overlay="$(realpath "$stage/../..")/python-overlay"; fi
test -f "$overlay/admittance_pipeline/dual_execution.py"
export PYTHONPATH="$overlay:$deployment/python-overlay:$HOME/Robot_sev/runtime/la77-rpz-20261205/stream:${PYTHONPATH:-}"
readiness=$(timeout 6 ros2 topic echo --no-daemon --once /rt/readiness)
rg -qx 'ready: true' <<< "$readiness" && rg -qx 'operational_state: enabled' <<< "$readiness" || {
    printf '%s\n' "$readiness"
    exit 1
}
if [[ "${1:-}" == --check-ready ]]; then
    for side in left right; do
        python3 "$runtime/check-$side-net.py" "/rpz_direct/$side/alignment"
    done
    printf '%s\n' "$readiness"
    exit 0
fi
exec 8>"$runtime/right-rpz-test.lock"
flock -n 8 || { echo 'An RPZ session owns the Rolling lock'; exit 1; }
topics=$(timeout 6 ros2 topic list --no-daemon)
if rg -qx '/rt/arms/rolling/target_batch' <<< "$topics"; then
    publishers=$(timeout 5 ros2 topic info /rt/arms/rolling/target_batch)
    rg -qx 'Publisher count: 0' <<< "$publishers" || { echo 'Release existing Rolling publisher'; exit 1; }
fi
known=$(timeout 6 ros2 node list --no-daemon)
if rg -q '^/(cartesian_admittance_stream|rpz_stream_adapter|rpz_dual_(left|right)_adapter|rpz_direct/(left|right)/alignment)$' <<< "$known"; then
    echo 'Existing RPZ or Cartesian stream nodes must have exited'
    exit 1
fi
pids=()
execution=
cleanup() {
    if [[ -n "$execution" ]]; then
        kill -TERM "$execution" 2>/dev/null || true
        wait "$execution" 2>/dev/null || true
    fi
    for pid in "$@"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    for pid in "$@"; do wait "$pid" 2>/dev/null || true; done
}
trap 'cleanup "${pids[@]}"' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
states=()
discovery_args=()
if ((${#native[@]})); then
    if rg -qx '/la77_net_wrench' <<< "$known"; then
        echo 'Existing net-wrench node detected; cannot start native chain' >&2
        exit 1
    fi
    setsid python3 -B "${native[0]}/prepare.py" "${native[2]}" "${native[3]}" \
        "$deployment/active-model" "${native[1]}/la77_force_native/lib/la77_force_native/force_native" \
        --arm "$arm" --profiles "$runtime" 8>&- &
    pids+=("$!")
    discovery_args=(--composed)
fi
for side in "${sides[@]}"; do
    states+=("$(python3 "$runtime/check-$side-net.py" "/rpz_direct/$side/alignment" "${discovery_args[@]}")")
done
for state in "${states[@]}"; do
    [[ "$state" == reuse ]] || { echo 'Qualified A10 net input required'; exit 1; }
done
python3 "$stage/prepare_dual_profiles.py" "$deployment" "$stage/config" "${profile_args[@]}"
feedback_pid=
if [[ ${#native[@]} == 0 ]]; then
    feedback_cfg="$stage/config/dual-execution.json"
    feedback_mode=$(python3 -B "$stage/rpz_feedback.py" inspect "$feedback_cfg")
    if [[ "$feedback_mode" == start ]]; then
        setsid python3 -B "$stage/rpz_feedback.py" start "$feedback_cfg" 8>&- &
        feedback_pid=$!
        pids+=("$feedback_pid")
        python3 -B "$stage/rpz_feedback.py" ready "$feedback_cfg"
        kill -0 "$feedback_pid"
    elif [[ "$feedback_mode" != reuse ]]; then
        exit 1
    fi
fi
setsid bash "$stage/record-rpz-r2.sh" --dual 8>&- &
pids+=("$!")
for side in "${sides[@]}"; do
    if ((${#native[@]})); then break; fi
    params="$runtime/$side-r2-20.yaml"
    setsid ros2 launch "$stage/dual_cup_alignment.launch.py" side:="$side" params_file:="$params" expect_no_box:="$expect_no_box" 8>&- &
    pids+=("$!")
    setsid python3 "$stage/rpz_stream_bridge.py" --ros-args --remap "__node:=rpz_dual_${side}_adapter" \
        -p "config:=$stage/config/$side-bridge.json" -p "rpz_config:=$params" \
        -p "rpz_node:=/rpz_direct/$side/alignment" -p dual_hold:=true 8>&- &
    pids+=("$!")
done
python3 "$stage/activate_dual_alignment.py" "${sides[@]}"
setsid python3 -m admittance_pipeline.dual_execution --ros-args \
    -p "config:=$stage/config/dual-execution.json" -p "expect_no_box:=$expect_no_box" 8>&- &
execution=$!
if [[ -n "$feedback_pid" ]]; then
    wait -n -p ended "$feedback_pid" "$execution" || exit 1
    [[ "$ended" == "$execution" ]] || exit 1
else
    wait "$execution"
fi
