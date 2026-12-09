#include "tunables.hpp"

#include "apex_math.hpp"
#include "framing.hpp"
#include "params.hpp"

namespace apex {

namespace {
namespace P = params;
const TunableInfo kInfo[TUN_COUNT] = {
    {"steering_expo", "", P::kSteeringExpo, P::kTunSteeringExpoMin, P::kTunSteeringExpoMax, false},
    {"tc_slip_target", "", P::kTractionSlipTarget, P::kTunTcSlipTargetMin, P::kTunTcSlipTargetMax, false},
    {"yaw_gain", "s", P::kYawGain, P::kTunYawGainMin, P::kTunYawGainMax, false},
    {"current_cap", "A", P::kTunCurrentCapAMax, P::kTunCurrentCapAMin, P::kTunCurrentCapAMax, false},
    {"throttle_limit", "", P::kTunThrottleLimitMax, P::kTunThrottleLimitMin, P::kTunThrottleLimitMax, false},
    {"telemetry_hz", "Hz", static_cast<float>(P::kTelemetryRateHz), static_cast<float>(P::kTlmRateMinHz),
     static_cast<float>(P::kTlmRateMaxHz), true},
};

Tunables make_defaults() {
  Tunables t{};
  for (int i = 0; i < TUN_COUNT; ++i) t.v[i] = kInfo[i].def;
  return t;
}
Tunables g_tun = make_defaults();

bool finite(float x) { return x == x && x - x == 0.0f; }  // rejects NaN and +-inf without <cmath>
float round_half_up(float x) { return static_cast<float>(static_cast<int32_t>(x + 0.5f)); }
}  // namespace

Tunables& tunables() { return g_tun; }

const TunableInfo* tunable_info(uint8_t id) { return id < TUN_COUNT ? &kInfo[id] : nullptr; }

void tunables_reset() { g_tun = make_defaults(); }

TunSetResult tunable_set(uint8_t id, float value) {
  const TunableInfo* in = tunable_info(id);
  if (in == nullptr) return TUN_SET_BAD_ID;
  if (!finite(value)) return TUN_SET_BAD_VALUE;
  float v = clampf(value, in->min, in->max);
  if (in->integer) v = round_half_up(v);
  g_tun.v[id] = v;
  return v == value ? TUN_SET_OK : TUN_SET_CLAMPED;
}

size_t tunables_serialize(uint8_t* buf, size_t cap) {
  if (cap < kTunBlobSize) return 0;
  put_u32(buf, kTunBlobMagic);
  put_u16(buf + 4, kTunBlobVersion);
  put_u16(buf + 6, TUN_COUNT);
  for (int i = 0; i < TUN_COUNT; ++i) put_f32(buf + kTunBlobHeader + 4 * i, g_tun.v[i]);
  const size_t body = kTunBlobHeader + 4u * TUN_COUNT;
  put_u16(buf + body, crc16_ccitt(buf, body));
  return kTunBlobSize;
}

bool tunables_deserialize(const uint8_t* buf, size_t n) {
  if (n < kTunBlobHeader + 2u) return false;
  if (get_u32(buf) != kTunBlobMagic || get_u16(buf + 4) != kTunBlobVersion) return false;
  const size_t count = get_u16(buf + 6);
  const size_t body = kTunBlobHeader + 4u * count;
  if (n < body + 2u || get_u16(buf + body) != crc16_ccitt(buf, body)) return false;
  Tunables t = make_defaults();
  for (size_t i = 0; i < count && i < static_cast<size_t>(TUN_COUNT); ++i) {
    const float v = get_f32(buf + kTunBlobHeader + 4 * i);
    if (!finite(v)) return false;
    t.v[i] = clampf(v, kInfo[i].min, kInfo[i].max);
  }
  g_tun = t;
  return true;
}

}  // namespace apex
