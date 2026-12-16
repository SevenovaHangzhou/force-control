#!/usr/bin/env bash
set -eo pipefail
runtime="$HOME/Robot_sev/runtime"
root="$runtime/la77-rpz-direct.GPHEwAB5"
source "$runtime/la77-admittance-chain-20261205/env.sh"
if [[ ${1:-} == --isolated-check ]]; then
  export ROS_DOMAIN_ID=232 ROS_LOCALHOST_ONLY=1
  shift
fi
extra_topics=()
if [[ ${1:-} == --dual ]]; then
  extra_topics=(/motion/rpz/precontact_reached /motion/rpz/end /motion/rpz/status
                /motion/rpz/carry_plan_request /motion/rpz/carry_plan_status
                /motion/rpz/return_plan /motion/rpz/return_clearance /motion/rpz/suction_lost
                /motion/rpz/left/notify_valve_open /motion/rpz/right/notify_valve_open
                /rpz_dual_left_adapter/input_state /rpz_dual_right_adapter/input_state
                /rpz_dual_left_adapter/left/suggestion /rpz_dual_right_adapter/right/suggestion)
fi
run=$(mktemp -d "$root/rpz-$(date -u +%Y%m%dT%H%M%SZ).XXXXXX")
date -u +%FT%T.%NZ > "$run/started-utc.txt"
topics=(/motion/force/state /motion/debug/events /motion/force/sensor_status /rpz_direct/left/vacuum_request /rpz_direct/left/vacuum_response /motion/rpz/suction_confirmed /motion/rpz/result /motion/rpz/left/precontact_reached /motion/rpz/left/end /motion/rpz/left/status /motion/rpz/left/result /rpz_direct/left/alignment/event /rpz_stream_adapter/left/suggestion /motion/rpz/right/precontact_reached /motion/rpz/right/end /motion/rpz/right/status /motion/rpz/right/result /rt/vacuum/right/pressure /rt/vacuum/left/pressure /rpz_direct/right/vacuum_request /rpz_direct/right/vacuum_response /rpz_direct/right/alignment/event /joint_states /tf /tf_static /rt/readiness /rt/arms/rolling/state /rt/arms/rolling/target_batch /cartesian_motion/status /cartesian_admittance_stream/status /rpz_stream_adapter/status /rpz_stream_adapter/input_state /rpz_stream_adapter/right/suggestion)
topics+=(/la77_net_wrench/diagnostics)
for side in left right; do
  topics+=("/motion/force/$side/cup_pose" "/la77_net_wrench/$side/external_wrench" "/la77_net_wrench/$side/source_valid" "/la77_net_wrench/$side/coverage_supported")
  for ns in rpz rpz_direct; do
    prefix="/$ns/$side/alignment"
    topics+=("$prefix/status" "$prefix/delta_rpy" "$prefix/delta_translation_preview" "$prefix/target_pose_preview" "/$ns/$side/actual_cup_pose")
  done
done
topics+=("${extra_topics[@]}")
printf '%s\n' "${topics[@]}" > "$run/topics.txt"
printf 'RPZ recording: %s\n' "$run"
for topic in "${topics[@]}"; do
  if [[ "$topic" == /tf_static ]]; then
    printf '%s:\n  reliability: reliable\n  durability: transient_local\n  history: keep_last\n  depth: 10\n' "$topic"
  else
    printf '%s:\n  reliability: best_effort\n  durability: volatile\n  history: keep_last\n  depth: 100\n' "$topic"
  fi
done > "$run/record-qos.yaml"
exec ros2 bag record --qos-profile-overrides-path "$run/record-qos.yaml" -s sqlite3 --include-unpublished-topics -o "$run/bag" "${topics[@]}"
