#!/usr/bin/env bash
set -eo pipefail
root="$HOME/Robot_sev/runtime/<deployment>"
bias="$root/left-a10-startup-bias.json"
exec bash "$root/start-net.sh" arms:=left startup_no_contact_confirmed:=false \
  require_independent_validation:=false retain_bias_on_stream_reset:=true \
  left_bias_record:="$bias" \
  left_bias_sha256:=9a6cd1156148601d499c512aa6d940477c4cb4dec84822c49afaec55a05a8388
