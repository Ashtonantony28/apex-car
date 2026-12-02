#!/usr/bin/env bash
# Real ESP32-S3 compile of the Apex RC sketch with arduino-cli (no hardware needed): make rc-fw-build
#   Board package: esp32-bluepad32 4.1.0 (Bluepad32 board package = arduino-esp32 2.0.17 + Bluepad32 + BTstack)
#   FQBN: esp32-bluepad32:esp32:esp32s3 (ESP32S3 Dev Module), 8 MB flash, QSPI PSRAM (WROOM-1-N8R2),
#         partition default_8MB, USB CDC on boot (telemetry over the native USB-Serial-JTAG).
#   The package compiles C++ as gnu++11 by default; the core is C++17, so -std=gnu++17 is appended.
# Installs arduino-cli and the board package on first run (~1 GB) under ARDUINO_DIRECTORIES_DATA.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
export ARDUINO_DIRECTORIES_DATA="${ARDUINO_DIRECTORIES_DATA:-/home/user/arduino/data}"
export ARDUINO_DIRECTORIES_USER="${ARDUINO_DIRECTORIES_USER:-/home/user/arduino/user}"
CLI="${ARDUINO_CLI:-$(command -v arduino-cli || echo /home/user/arduino/bin/arduino-cli)}"
CLI_VER=1.1.1
URL=https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json
CORE=esp32-bluepad32:esp32@4.1.0
FQBN="esp32-bluepad32:esp32:esp32s3:FlashSize=8M,PSRAM=enabled,PartitionScheme=default_8MB,CDCOnBoot=cdc"
if [ ! -x "$CLI" ]; then
  mkdir -p "$(dirname "$CLI")"
  curl -sSL "https://github.com/arduino/arduino-cli/releases/download/v$CLI_VER/arduino-cli_${CLI_VER}_Linux_64bit.tar.gz" \
    | tar xz -C "$(dirname "$CLI")" arduino-cli
fi
[ -n "${HTTPS_PROXY:-}" ] && "$CLI" config set network.proxy "$HTTPS_PROXY" >/dev/null 2>&1 || true
if ! "$CLI" core list 2>/dev/null | grep -q "esp32-bluepad32:esp32"; then
  "$CLI" core update-index --additional-urls "$URL"
  "$CLI" core install "$CORE" --additional-urls "$URL"
fi
(cd "$ROOT" && "${PY:-/home/user/car-venv/bin/python}" -m rc.firmware.gen_params --check)
export PATH="$(dirname "${PY:-/home/user/car-venv/bin/python}"):$PATH"   # esptool needs pyserial (requirements.txt)
OUT="$ROOT/out/fw_build"
mkdir -p "$OUT"
"$CLI" compile --fqbn "$FQBN" --warnings all \
  --build-property "compiler.cpp.extra_flags=-std=gnu++17" \
  --library "$HERE/core" --output-dir "$OUT" "$HERE/apex_rc" 2>&1 | tee "$OUT/compile.log"
# project code must compile without warnings (the board package's own sources are not ours to fix)
if grep -E "(apex_rc|rc/firmware/core)/[^:]+:[0-9]+:[0-9]+: warning" "$OUT/compile.log"; then
  echo "FAIL: warnings in project code"; exit 1
fi
grep -E "^Sketch uses|^Global variables use" "$OUT/compile.log" > "$OUT/size.txt"
echo "ESP32-S3 build OK: $OUT/apex_rc.ino.bin"
cat "$OUT/size.txt"
