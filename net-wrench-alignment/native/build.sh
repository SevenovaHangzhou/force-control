#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
out=${LA77_NATIVE_BUILD_ROOT:-/tmp/la77-force-native-build}
export PYTHONDONTWRITEBYTECODE=1
colcon --log-base "$out/log" build --base-paths "$root" \
  "$root/../alignment-RPZ/runtime/la77-rpz-direct.GPHEwAB5/alignment-src" \
  --packages-up-to la77_force_native --build-base "$out/build" --install-base "$out/install" \
  --event-handlers desktop_notification- console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release
