#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
test_dir=$(mktemp -d /tmp/imu-filter-tests.XXXXXX)
trap 'rm -rf "$test_dir"' EXIT HUP INT TERM
host_cc=${CC_HOST:-cc}
"$host_cc" -std=c99 -O2 -Wall -Wextra -Werror -pedantic -ICore/Inc \
    tests/test_adaptive_noise.c Core/Src/adaptive_noise.c -lm -o "$test_dir/noise"
"$test_dir/noise"
python3 -B ../../../../app/run_experiment/common/test_dof.py
