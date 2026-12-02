#!/usr/bin/env bash
# Build the firmware core + C API as a shared library for the SIL (rc/firmware/sil/run.py loads it via ctypes).
#   rc/firmware/sil/build_lib.sh [out_dir]      -> <out_dir>/libapex_core.so (default out/sil/lib)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"
OUT="${1:-$ROOT/out/sil/lib}"
mkdir -p "$OUT"
CXX="${CXX:-g++}"
"$CXX" -std=c++17 -O2 -fPIC -shared -Wall -Wextra -Werror -I"$HERE/../core" \
  "$HERE/apex_core_c.cpp" "$HERE"/../core/*.cpp -o "$OUT/libapex_core.so"
echo "$OUT/libapex_core.so"
