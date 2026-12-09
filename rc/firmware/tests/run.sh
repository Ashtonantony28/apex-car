#!/usr/bin/env bash
# Apex RC firmware host tests (make rc-fw-test):
#   1. params.hpp up to date with spec/io_map/tuning (gen_params --check)
#   2. core + tests built with -Wall -Wextra -Werror -fsanitize=address,undefined, run (g++ and clang++ if present)
#   3. the core also compiles as gnu++11/-Werror (the esp32-bluepad32 4.1.0 board package default)
#   4. gcov line coverage of the core (separate non-sanitized build), reported and checked >= COV_MIN %
# The sketch (HAL) is compiled for the real chip by ../build.sh (make rc-fw-build).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$HERE/.."
ROOT="$(cd "$FW/../.." && pwd)"
PY="${PY:-/home/user/car-venv/bin/python}"
OUT="${APEX_FW_TEST_OUT:-$ROOT/out/fw_tests}"
COV_MIN="${COV_MIN:-95}"
mkdir -p "$OUT"
CORE_SRC=("$FW"/core/*.cpp)
TEST_SRC=("$HERE/test_modules.cpp" "$HERE/test_system.cpp" "$HERE/test_telemetry.cpp" "$FW/sil/apex_core_c.cpp")
WARN=(-Wall -Wextra -Werror -Wshadow -Wpedantic)
CORE_WARN=("${WARN[@]}" -Wdouble-promotion)   # the ESP32-S3 FPU is single precision: no silent double math in the core

echo "== params.hpp up to date"
(cd "$ROOT" && "$PY" -m rc.firmware.gen_params --check)

echo "== g++: build with ASan + UBSan, -Werror, run"
g++ -std=c++17 -O1 -g "${WARN[@]}" -fsanitize=address,undefined -fno-sanitize-recover=all \
  -fno-omit-frame-pointer -I"$FW/core" -I"$HERE" "${TEST_SRC[@]}" "${CORE_SRC[@]}" -o "$OUT/test_asan"
ASAN_OPTIONS=detect_leaks=1:abort_on_error=1 UBSAN_OPTIONS=print_stacktrace=1 "$OUT/test_asan" > "$OUT/test_asan.log"
tail -n 1 "$OUT/test_asan.log"
if command -v clang++ >/dev/null; then
  # second compiler for warnings (this container's clang has no sanitizer runtimes: plain -O2 build + run)
  echo "== clang++: build -Werror -O2, run"
  clang++ -std=c++17 -O2 "${WARN[@]}" -I"$FW/core" -I"$HERE" "${TEST_SRC[@]}" "${CORE_SRC[@]}" -o "$OUT/test_clang"
  "$OUT/test_clang" | tail -n 1
fi

echo "== core compiles as gnu++11 (esp32-bluepad32 default) and gnu++17 (what build.sh passes)"
for STD in gnu++11 gnu++17; do
  for f in "${CORE_SRC[@]}"; do g++ -std=$STD "${CORE_WARN[@]}" -Wno-pedantic -fsyntax-only -I"$FW/core" "$f"; done
done
echo "   OK"

echo "== coverage (gcov, core only)"
COV="$OUT/cov"; rm -rf "$COV"; mkdir -p "$COV"
g++ -std=c++17 -O0 -g --coverage "${WARN[@]}" -I"$FW/core" -I"$HERE" "${TEST_SRC[@]}" "${CORE_SRC[@]}" -o "$COV/test_cov"
(cd "$COV" && ./test_cov >/dev/null)
(cd "$COV" && for f in test_cov-*.gcda; do gcov -l "$f" >/dev/null 2>&1; done)
"$PY" "$HERE/coverage_report.py" "$COV" "$FW/core" "$COV_MIN"

echo "ALL FIRMWARE HOST TESTS PASSED"
