// Runtime tunables: parameters the ground station can read, set and save to flash over the telemetry protocol
// (PARAM_GET / PARAM_SET / PARAM_SAVE, docs/GROUNDSTATION.md). Defaults are the generated values from spec/rc.yaml
// and tuning.yaml (params.hpp), so a board with nothing saved behaves exactly like the generated configuration.
// Limits come from tuning.yaml telemetry.tunable_ranges; a SET outside them is clamped (and acknowledged as such).
// Concurrency on the ESP32-S3: each value is one aligned 32-bit float, written whole by the loop() task and read
// by the control task; a change takes effect from the next control step.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace apex {

enum TunableId : uint8_t {
  TUN_STEERING_EXPO = 0,   // control.steering_expo (input shaping)
  TUN_TC_SLIP_TARGET = 1,  // control.traction_slip_target (traction control and anti-lock)
  TUN_YAW_GAIN = 2,        // control.yaw_gain (counter-steer per rad/s of yaw-rate excess)
  TUN_CURRENT_CAP_A = 3,   // drive-current cap (A): can only lower the I^2t limit in force; braking is not capped
  TUN_THROTTLE_LIMIT = 4,  // drive-duty ceiling 0..1
  TUN_TELEMETRY_HZ = 5,    // fast telemetry stream rate
  TUN_COUNT = 6
};

struct TunableInfo {
  const char* name;  // <= 15 chars (fits the PARAM message)
  const char* unit;  // <= 7 chars
  float def, min, max;
  bool integer;      // rounded to a whole number on SET
};

struct Tunables {
  float v[TUN_COUNT];
};

Tunables& tunables();
inline float tun(TunableId id) { return tunables().v[id]; }
// nullptr for an unknown id
const TunableInfo* tunable_info(uint8_t id);
void tunables_reset();

enum TunSetResult { TUN_SET_OK = 0, TUN_SET_CLAMPED = 1, TUN_SET_BAD_ID = 2, TUN_SET_BAD_VALUE = 3 };
TunSetResult tunable_set(uint8_t id, float value);

// Flash blob: magic "APXT" (u32), blob version (u16), count (u16), count x f32, CRC-16 over everything before it.
// A blob from a firmware with fewer tunables loads what it has (the rest keep their defaults); values are
// clamped into the current limits; a bad magic / CRC / non-finite value rejects the whole blob.
constexpr uint32_t kTunBlobMagic = 0x54585041u;  // "APXT" little-endian
constexpr uint16_t kTunBlobVersion = 1;
constexpr size_t kTunBlobHeader = 8;
constexpr size_t kTunBlobSize = kTunBlobHeader + 4u * TUN_COUNT + 2u;
size_t tunables_serialize(uint8_t* buf, size_t cap);
bool tunables_deserialize(const uint8_t* buf, size_t n);

}  // namespace apex
