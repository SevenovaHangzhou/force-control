#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
source /opt/ros/humble/setup.bash
set -u
work=$(mktemp -d /tmp/la77-r6-verify.XXXXXXXX)
trap 'rm -rf -- "$work"' EXIT
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1
cd "$root/src/la77_net_wrench"
/usr/bin/python3 setup.py -q build --build-base "$work/build" --build-lib "$work/lib"
cd "$root/../../../cartesian-admittance"
export PYTHONPATH="$work/lib:$PWD${PYTHONPATH:+:$PYTHONPATH}"
/usr/bin/python3 -m unittest -q test_shadow
/usr/bin/python3 verification/test_pipeline.py
/usr/bin/python3 verification/test_ros_messages.py
/usr/bin/python3 verification/bench_pipeline.py "$@"
