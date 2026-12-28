#!/usr/bin/env bash
# CI-style build: configure, build, run every test. Fails on the first error.
#
#   scripts/build.sh                     # Release build + tests
#   scripts/build.sh --debug             # Debug build
#   scripts/build.sh --sanitizer thread  # ThreadSanitizer (also: address, undefined)
#   scripts/build.sh --clean             # wipe the build directory first
set -euo pipefail

cd "$(dirname "$0")/.."

build_type=Release
sanitizer=""
clean=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --debug) build_type=Debug ;;
    --release) build_type=Release ;;
    --sanitizer) sanitizer="${2:?--sanitizer needs address|thread|undefined}"; shift ;;
    --clean) clean=1 ;;
    -h|--help) sed -n '2,8p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done

# Sanitizers want debug info and less optimisation for readable reports.
[[ -n "$sanitizer" ]] && build_type=RelWithDebInfo

build_dir="build/$(echo "$build_type" | tr "[:upper:]" "[:lower:]")${sanitizer:+-$sanitizer}"
jobs="$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)"

[[ $clean -eq 1 ]] && rm -rf "$build_dir"

echo "==> configure ($build_type${sanitizer:+, $sanitizer sanitizer}) in $build_dir"
cmake -S . -B "$build_dir" -DCMAKE_BUILD_TYPE="$build_type" -DSENSOR_SANITIZER="$sanitizer"

echo "==> build"
cmake --build "$build_dir" --parallel "$jobs"

echo "==> test"
ctest --test-dir "$build_dir" --output-on-failure --parallel "$jobs"

echo "==> OK: $build_dir/sensor_app"
