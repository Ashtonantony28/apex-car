// Small math and time helpers for the Apex RC core (header-only, no heap, no libc++ containers).
#pragma once
#include <stdint.h>

namespace apex {

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float absf(float x) { return x < 0.0f ? -x : x; }
inline float minf(float a, float b) { return a < b ? a : b; }
inline float maxf(float a, float b) { return a > b ? a : b; }
inline float signf(float x) { return x > 0.0f ? 1.0f : (x < 0.0f ? -1.0f : 0.0f); }

// Wrap-safe microsecond arithmetic: valid while the true interval is < 2^31 us (35.8 min).
inline uint32_t elapsed_us(uint32_t now, uint32_t then) { return now - then; }
inline int32_t diff_us(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b); }
inline bool time_reached(uint32_t now, uint32_t deadline) { return diff_us(now, deadline) >= 0; }
constexpr float kUsToS = 1.0e-6f;
inline float us_to_s(uint32_t us) { return static_cast<float>(us) * kUsToS; }
inline uint32_t s_to_us(float s) { return static_cast<uint32_t>(s * 1.0e6f + 0.5f); }

// First-order low-pass coefficient for step dt and time constant tau (tau <= 0 -> pass-through).
inline float lpf_alpha(float dt, float tau) { return tau <= 0.0f ? 1.0f : dt / (tau + dt); }

// Move x toward target by at most rate*dt.
inline float slew(float x, float target, float rate, float dt) {
  const float step = rate * dt;
  if (target > x + step) return x + step;
  if (target < x - step) return x - step;
  return target;
}

// Linear map of x from [x0, x1] onto [1, floor] (x <= x0 -> 1, x >= x1 -> floor).
inline float derate_linear(float x, float x0, float x1, float floor) {
  if (x <= x0) return 1.0f;
  if (x >= x1) return floor;
  return 1.0f + (floor - 1.0f) * (x - x0) / (x1 - x0);
}

}  // namespace apex
