#!/usr/bin/env bash
set -euo pipefail
root="$HOME/Robot_sev/runtime/<deployment>"

usage() {
  echo "usage: LA77_NO_CONTACT_CONFIRMED=YES $0 [--capture-live]" >&2
  echo "       $0 --use-recorded-bias" >&2
}

mode="${1:---capture-live}"
case "$mode" in
  --capture-live)
    [[ $# -eq 0 || $# -eq 1 ]] || { usage; exit 2; }
    if [[ "${LA77_NO_CONTACT_CONFIRMED:-}" != YES ]]; then
      echo "Refusing left LA77 bias capture: set LA77_NO_CONTACT_CONFIRMED=YES only after confirming no contact, no payload, unchanged assembly and warm-up." >&2
      exit 64
    fi
    # Default path: a fresh session bias. Do not retain or restore an old record.
    exec bash "$root/start-net.sh" arms:=left startup_no_contact_confirmed:=true \
      require_independent_validation:=false retain_bias_on_stream_reset:=false \
      left_bias_record:="" left_bias_sha256:=""
    ;;
  --use-recorded-bias)
    [[ $# -eq 1 ]] || { usage; exit 2; }
    # Explicit emergency/diagnostic fallback only. Diagnostics report the restored source.
    bias="$root/left-a10-startup-bias.json"
    exec bash "$root/start-net.sh" arms:=left startup_no_contact_confirmed:=false \
      require_independent_validation:=false retain_bias_on_stream_reset:=true \
      left_bias_record:="$bias" \
      left_bias_sha256:=9a6cd1156148601d499c512aa6d940477c4cb4dec84822c49afaec55a05a8388
    ;;
  *)
    usage
    exit 2
    ;;
esac
