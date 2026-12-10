#!/usr/bin/env bash
# MTRX3700 Major Project, Group 13: every automated test (requirement R6).
# Requires Verilator 5.050 (or the Ed workspace's 5.052), make, a C++17 compiler
# and Python 3 on PATH. Run from a clean copy:  bash run_all_tests.sh
# tools/run_tests.py stops on any other Verilator version; pass
# --allow-version-mismatch only for a development run.
set -uo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
start=$(date +%s)
status=0

# A clean run in a build folder with room for the Verilator models (about 300 MB).
# The Ed workspace's home folder is small (20 MB), so when this folder has less
# than 512 MB free and /tmp has more, the build goes to /tmp. MTRX_BUILD_DIR overrides.
rm -rf build
free_kb() { df -Pk "$1" 2>/dev/null | awk 'NR==2 {print $4}'; }
here_kb=$(free_kb .); here_kb=${here_kb:-0}
if [ -z "${MTRX_BUILD_DIR:-}" ] && [ "$here_kb" -lt 524288 ]; then
    tmp_kb=$(free_kb /tmp); tmp_kb=${tmp_kb:-0}
    if [ "$tmp_kb" -gt "$here_kb" ]; then
        export MTRX_BUILD_DIR="/tmp/mtrx3700_group13_build"
    fi
fi
build_dir=${MTRX_BUILD_DIR:-build}
rm -rf "$build_dir"; mkdir -p "$build_dir"
echo "Build folder: $build_dir ($(( $(free_kb "$build_dir") / 1024 )) MB free)"

echo "== 1/2 Module tests, system-level simulation and deliberately broken module (tools/run_tests.py)"
python3 tools/run_tests.py "$@" || status=1

echo "== 2/2 Board adapters, robust line detection, SW0 bypass, golden model and frame-grab replay (board/tools/run_surface_checks.py)"
python3 board/tools/run_surface_checks.py || status=1

elapsed=$(( $(date +%s) - start ))
echo "== V31 Physical colours, actual fork image, settled turns and capture-loss regressions"
for check in run_v31_colour_checks.py run_v31_fork_checks.py run_v31_control_checks.py run_v31_corner_checks.py; do
    python3 "board/tools/$check" || status=1
done
elapsed=$(( $(date +%s) - start ))
if [ "$status" -eq 0 ]; then
    echo "PASS: all tests passed in ${elapsed} s"
else
    echo "FAIL: at least one test failed (see above), ${elapsed} s"
fi
exit "$status"
