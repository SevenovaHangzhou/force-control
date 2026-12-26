#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "$0")/.." && pwd)
ALFA_CSS="$ROOT/../../../三方库/ALFA/css"
SASS="$ROOT/../../../三方库/ALFA/node_modules/.bin/sass"
if [[ -v ALFA_CSS_OVERRIDE ]]; then ALFA_CSS="$ALFA_CSS_OVERRIDE"; fi
if [[ -v SASS_BIN ]]; then SASS="$SASS_BIN"; fi
test -x "$SASS" || { echo "缺少 ALFA Sass，可设置 SASS_BIN" >&2; exit 2; }
"$SASS" --no-source-map --load-path="$ALFA_CSS" "$ROOT/../web_tool/alfa.scss" "$ROOT/../web_tool/public/alfa-tokens.css"
