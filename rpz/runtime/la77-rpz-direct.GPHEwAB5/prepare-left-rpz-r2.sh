#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
RPZ_SIDE=left exec bash "$root/prepare-right-rpz-r2.sh" "$@"
