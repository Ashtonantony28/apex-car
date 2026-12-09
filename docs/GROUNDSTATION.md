# Telemetry protocol and ground station

The Apex RC streams telemetry and takes parameter commands over one versioned binary protocol. The ground station
is a static, single-page web app with no build step. It talks the protocol two ways:
- over **Web Serial** to the ESP32-S3's USB-CDC port (the real car);
- over a **WebSocket** to the SIL bridge. The bridge runs the real firmware core against the modelled plant.

**Everything the SIL shows is MODELLED.** No car has been built.

![Ground station connected to the SIL bridge](../out/gs/screenshot.png)

Verify:

```
bash rc/firmware/tests/run.sh                          # host tests (ASan + UBSan) incl. test_telemetry.cpp, coverage gate 95 %
bash rc/firmware/build.sh                              # ESP32-S3 sketch build (arduino-cli)
pytest -q tests/test_gs_protocol.py                    # constants vs firmware, Python/JS codecs vs the C core, JS + C fuzz
pytest -q tests/test_gs_bridge.py                      # Python client against the SIL bridge (params, flash, failsafe)
pytest -q tests/test_gs_e2e.py                         # Playwright: page + bridge + static server; writes out/gs/screenshot.png
python -m groundstation.bridge                         # then open http://127.0.0.1:8765/
```

## Using it

- **SIL demo.**
  1. Run `python -m groundstation.bridge`.
  2. Open `http://127.0.0.1:8765/` and press **Connect SIL**.
  3. A pure-pursuit "driver" laps the 60 m parking-lot track (`sim/tracks/rc_lot.csv`). The SIL panel controls
     the driver's speed and the surface μ, and can drop the radio link for 2 s (failsafe, then re-arm) or reset
     the run.
  - The static files can also come from any server. Pass the bridge with `?ws=ws://host:port/ws`.
- **Real car.**
  1. Plug in the USB-C cable.
  2. Press **Connect USB** (Chrome or Edge; Web Serial is not available in Firefox or Safari).
  3. The sketch speaks the protocol on the USB-CDC port by default. `APEX_TELEMETRY_CSV 1` restores the old
     human-readable CSV lines instead.
- **Panels.**
  - Gauges: speed, battery, motor and battery current, FET and motor temperature.
  - Status tiles: state, ESC, bridge mode, throttle and duty, derate, current limit and i²t, mAh used, slip and
    TC scale.
  - Strip chart: 10, 20 or 60 s window, with selectable traces.
  - g-g plot of the last 10 s of IMU data.
  - Fault panel: active faults filled, latched faults outlined, a **Clear latched** button, and the firmware log.
- **Parameters.**
  - **Read all** fetches every tunable. Type a value, then press **Write** or Enter. The firmware clamps to the
    limits and answers `CLAMPED`; the row then shows the value actually in force. `*` marks a value different
    from the generated default.
  - **Save to flash** persists the values. **Defaults** restores the generated values; they are not saved until
    the next Save.
- **Record / replay.**
  - **Record** captures every decoded message to a CSV: one row per message, a `t_host_s` and `type` column,
    then a fixed column set. It is readable with pandas.
  - **Replay CSV** plays a recording back through the same panels, in real time.

## Wire protocol (version 1)

Source of truth: `rc/firmware/core/framing.hpp` and `telemetry.hpp`. Mirrors: `groundstation/js/protocol.js` and
`groundstation/protocol.py`. `tests/test_gs_protocol.py` fails if any id, code, fault bit, version or size drifts.

```
frame   = COBS( payload || CRC16 ) || 0x00
payload = version u8 (= 1) | id u8 | seq u8 | body           (<= 64 bytes)
CRC16   = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection; check "123456789" = 0x29B1), little-endian
all multi-byte fields little-endian; f32 = IEEE-754 single
```

- **COBS** follows the reference algorithm (Cheshire & Baker). A final 254-byte block gets no trailing `01`, and
  the encoder, decoders and tests use the published vectors.
- **Rejected frames.** A frame with a bad CRC, invalid COBS, an over-length payload or the wrong version is
  dropped and counted. The counts go back in HELLO as `rx_err`. A command with the wrong version is answered
  `ACK BAD_VERSION`.
- **seq** increments per frame sent. An ACK echoes the command's seq.

**Car to station.** Telemetry streams at `telemetry_hz` (tunable 1-100 Hz, default 50). THERMAL and FAULTS go
out every 10th period.

| id | message | body |
|---|---|---|
| 0x01 | HELLO | proto u8, param_count u8, control_hz u16, telemetry_hz u16, fw_version u32, uptime_us u32, rx_frames u32, rx_err u16 |
| 0x02 | STATUS | t_us u32, state u8, esc u8, bridge_mode u8, lights u8, faults u32, v_est, v_wheel, throttle_cmd, steer_cmd, road_wheel_rad, duty, derate (f32 ×7), flags u8 (1 TC, 2 yaw, 4 link, 8 IMU) |
| 0x03 | IMU | t_us u32, ax, ay, az (m/s²), gz (rad/s), yaw_ref, yaw_excess (f32) |
| 0x04 | POWER | t_us u32, vbatt, vbatt_filt, i_motor, i_batt (= \|i\|·duty in drive), i_limit, i2t_budget (0-1), charge_mah (f32) |
| 0x05 | THERMAL | t_us u32, t_mosfet, t_motor, t_mosfet_max, t_motor_max (°C, f32) |
| 0x06 | CONTROL | t_us u32, slip, accel_bias, tc_scale, yaw_scale, servo_rad, servo_us, tail_duty (f32) |
| 0x07 | FAULTS | t_us u32, faults u32, latched u32, state u8 |
| 0x10 | PARAM | id u8, flags u8 (1 integer, 2 modified), value, min, max, default (f32), name char[16], unit char[8] |
| 0x11 | ACK | cmd u8, cmd_seq u8, status u8, arg u8 (parameter id for PARAM_SET) |
| 0x20 | LOG | t_us u32, level u8 (0 debug … 3 error), text (≤ 48 bytes, not NUL-terminated) |

**Station to car.** Every command is answered by an ACK.

| id | command | body | reply |
|---|---|---|---|
| 0x80 | PING | - | HELLO + ACK |
| 0x81 | PARAM_GET | id u8 (0xFF = all) | PARAM(s) + ACK |
| 0x82 | PARAM_SET | id u8, value f32 | PARAM (value in force) + ACK OK / CLAMPED / BAD_ID / BAD_VALUE (non-finite) |
| 0x83 | PARAM_SAVE | - | ACK after the HAL wrote flash (OK / SAVE_FAILED / BUSY) |
| 0x84 | PARAM_DEFAULTS | - | ACK (not saved until PARAM_SAVE) |
| 0x85 | CLEAR_FAULTS | - | ACK; clears the FAULTS latched word |

ACK status codes:

| Code | Status |
|---|---|
| 0 | OK |
| 1 | CLAMPED |
| 2 | BAD_ID |
| 3 | BAD_VALUE |
| 4 | BAD_LENGTH |
| 5 | UNKNOWN |
| 6 | SAVE_FAILED |
| 7 | BUSY (reply queue full or a save pending) |
| 8 | BAD_VERSION |

**Fault bits** are `apex_fault_bits` in `core/apex_io.h`, bit 0 upward:

LINK_LOST, ARM_BLOCKED, IMU, ADC_VBATT, ADC_IMOTOR, ADC_NTC_MOSFET, ADC_NTC_MOTOR, MOSFET_DERATE, MOSFET_CUT,
MOTOR_DERATE, MOTOR_CUT, BATT_DERATE, BATT_CUTOFF, DRIVER, CURRENT_LIMIT, HW_CHOP, TC_ACTIVE, YAW_ACTIVE, I2T_SPENT.

State changes and the rising edges of the safety faults are also sent as LOG lines.

**Tunables** (`core/tunables.hpp`). Defaults are the generated `params.hpp` values. Limits are in
`tuning.yaml telemetry.tunable_ranges`.

| id | name | default | range | used by |
|---|---|---|---|---|
| 0 | steering_expo | 0.3 | 0-1 | input_shaping.cpp |
| 1 | tc_slip_target | 0.10 | 0.02-0.30 | traction.cpp |
| 2 | yaw_gain (s) | 0.5 | 0-2 | yaw_control.cpp |
| 3 | current_cap (A) | 60 | 2 to peak_current_a | current_limit.cpp (drive only; can only lower the limit) |
| 4 | throttle_limit | 1.0 | 0.1-1 | apex_core.cpp (drive-duty ceiling; braking never limited) |
| 5 | telemetry_hz (Hz, integer) | 50 | 1-100 | telemetry.cpp |

- **Flash blob** (34 bytes): `"APXT"`, version u16, count u16, f32 × count, then a CRC-16.
- **Loading.** A blob with a bad CRC or magic is ignored, and the board keeps its defaults. An older blob with
  fewer entries loads what it has; a newer one loads the known prefix.
- **Storage.** The sketch keeps it in NVS (`Preferences`, namespace `apex`, key `tun`). The SIL bridge keeps it in
  `out/gs/sil_nvs.bin` (`--nvs`).

## Firmware side

- **Core.** `core/telemetry.{hpp,cpp}` (`apex::tlm::Link`), `core/framing.*` and `core/tunables.*`. The core uses
  plain C++17 with no Arduino includes and no heap.
- **Link API.**
  - `rx(bytes)` takes raw input.
  - `observe(in, out)` takes each control step's snapshot.
  - `tx(now, buf, cap)` fills at most `cap` bytes, in priority order: replies, then streams, then one log line.
    The sketch caps `cap` at `Serial.availableForWrite()`, so a slow host never blocks the control task.
  - `save_requested()` / `save_done(ok)` hand flash writes to the HAL.
- **Host tests.** `tests/test_telemetry.cpp` covers:
  - framing vectors and round trips;
  - every command, ACK path and stream;
  - small output buffers;
  - a 200 kB random-byte fuzz and a bit-flip fuzz, under ASan + UBSan.

  Result: 88 cases and 247,370 checks pass, with core line coverage 100 % (1044/1044).
- **Sketch.** `apex_rc.ino` runs `telemetry_service()` in `loop()`. It reads Serial into `rx`, handles the save,
  and sends. The control task stays at 500 Hz. Pad, IMU and link-health notes go out as LOG lines.
- **ESP32-S3 build.** 602,537 bytes of flash (18 %) and 70,996 bytes of RAM (21 %).
- **BLE.** Telemetry over BLE is behind `APEX_TLM_BLE` and is **not available**: setting it to 1 stops the build
  with an `#error`. Bluepad32/BTstack owns the ESP32-S3 BLE controller for the gamepad, so a second GATT
  telemetry service needs a Bluepad32 custom-app integration. USB-CDC is the supported link.

## SIL bridge (`groundstation/bridge.py`)

- **Loop.** The real core (`rc/firmware/sil` shared library) runs at 500 Hz against `sim.rc_plant.RCPlant` at
  1 ms. It uses the board sensor model of `rc/firmware/sil/run.py`: ADC counts, 16-bit IMU, hall edges.
- **Pacing.** The loop is paced to the wall clock. On a slow machine it runs below real time, and the SIL panel
  shows the factor.
- **WebSocket `/ws`.**
  - Binary messages carry the raw protocol in both directions, exactly as on USB.
  - Text messages are a SIL-only JSON side channel. They carry the track outline, a 10 Hz pose/status and the
    controls: `autopilot`, `speed`, `mu`, `link_drop`, `reset`.
  - The same port serves the app.
- **Dependencies.** Standard library only: a minimal RFC 6455 implementation in `groundstation/ws.py`.

## Tests

| File | What | Result (2026-12-09) |
|---|---|---|
| `rc/firmware/tests/run.sh` | C++ host tests incl. protocol fuzz, ASan + UBSan, coverage | 88 cases, 100 % lines |
| `tests/test_gs_protocol.py` | Message ids, ACK codes, fault bits, version and sizes vs the C++ headers and `tuning.yaml`; Python codec vectors and fuzz; JS fuzz (`groundstation/tests/fuzz.mjs`: COBS vectors, 20k-frame chunked stream, 20k single-bit flips all rejected, 1 MiB garbage, overflow resync); the C core's real output decoded identically by Python and JS; C core receive-path fuzz through ctypes (random bytes, mutated frames, valid-CRC random commands incl. NaN/inf; tunables stay in range; still answers PING) | 9 passed |
| `tests/test_gs_bridge.py` | Python WebSocket client: HELLO, ≥ 10 Hz stream, PARAM_SET / CLAMPED / GET / SAVE, throttle limit in force, radio drop → FAILSAFE → re-arm, μ control, saved tunables reloaded after a bridge restart | 1 passed |
| `tests/test_gs_e2e.py` | Playwright (Node, headless Chromium): bridge + separate static server; gauges update (50 Hz), param write/read-back/clamp/save, failsafe in the fault panel, record CSV → replay, defaults, no console or framing errors; screenshot | 1 passed |

## Known gaps

- **BLE telemetry.** See above; USB-CDC only.
- **Web Serial** works in Chromium browsers only.
- **SIL position.** The pose and track map exist only in the SIL. The real car has no position sensor.
- **The SIL driver** is a simple pure-pursuit plus speed loop, a stand-in for a person with the pad. It is not
  part of the firmware.
