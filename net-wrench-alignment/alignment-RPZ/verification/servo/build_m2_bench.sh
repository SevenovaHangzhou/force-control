#!/usr/bin/env bash
set -euo pipefail
: "${1:?Usage: bash build_m2_bench.sh M2_PACKAGE OUTPUT}"
: "${2:?Provide an out-of-tree executable path}"
runner=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
m2=$(realpath "$1")
rpz="$runner/../../runtime/la77-rpz-direct.GPHEwAB5/alignment-src/integ_surface_alignment"
flags=()
if [[ ${3:-} == dual ]]; then flags+=(-DDUAL); fi
g++ "${flags[@]}" -std=c++17 -O2 -Wall -Wextra -I"$m2/include" -I"$m2/src" -I"$rpz/include" -I/usr/include/eigen3 \
    "$m2"/src/{axis_set,cubic_hermite,limit_checker,rolling_buffer,rolling_snapshot,rolling_execution,stop_profile,session_core,servo_execution,motion_controller}.cpp \
    "$rpz"/src/{core,forward}.cpp "$runner/m2_bench.cpp" -lyaml-cpp -pthread -o "$2"
