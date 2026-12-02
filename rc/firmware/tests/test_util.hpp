// Test helpers: seeded RNG, inverse sensor scaling (written from io_map formulas, not from sensors.cpp),
// nominal input frames and a tiny analytic longitudinal plant for controller-level tests.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>

#include "apex_io.h"
#include "params.hpp"

namespace test {
namespace IO = apex::params::io;
namespace P = apex::params;

struct Lcg {  // Numerical Recipes LCG, deterministic
  uint32_t s;
  explicit Lcg(uint32_t seed) : s(seed) {}
  uint32_t next() { return s = s * 1664525u + 1013904223u; }
  float uniform(float lo, float hi) { return lo + (hi - lo) * static_cast<float>(next() >> 8) / 16777216.0f; }
};

inline uint16_t counts_for_volts(float v) {
  float c = v / IO::kAdcFullScaleV * static_cast<float>(IO::kAdcMaxCounts);
  if (c < 0.0f) c = 0.0f;
  if (c > static_cast<float>(IO::kAdcMaxCounts)) c = static_cast<float>(IO::kAdcMaxCounts);
  return static_cast<uint16_t>(std::lround(c));
}
inline uint16_t counts_for_vbatt(float v) { return counts_for_volts(v / IO::kVbattDividerGain); }
inline uint16_t counts_for_imotor(float a) {
  return counts_for_volts((IO::kImotorSoOffsetV + a * IO::kShuntAmpGain * IO::kShuntOhm) / IO::kImotorPinToSoGain);
}
inline uint16_t counts_for_temp(float c) {
  const double t = c + 273.15;
  const double r = IO::kNtcR0Ohm * std::exp(IO::kNtcBetaK * (1.0 / t - 1.0 / IO::kNtcT0K));
  return counts_for_volts(static_cast<float>(IO::kNtcSupplyV * r / (r + IO::kNtcPullupOhm)));
}

// A healthy, connected, stationary car at time t.
inline apex_inputs nominal(uint32_t t) {
  apex_inputs in;
  std::memset(&in, 0, sizeof(in));
  in.now_us = t;
  in.link_connected = 1;
  in.link_last_rx_us = t;
  in.tc_enable = 1;
  in.yaw_enable = 1;
  in.imu_ok = 1;
  in.imu_stamp_us = t;
  in.az = static_cast<float>(P::kGravity);
  in.adc_vbatt = counts_for_vbatt(8.0f);
  in.adc_imotor = counts_for_imotor(0.0f);
  in.adc_ntc_mosfet = counts_for_temp(30.0f);
  in.adc_ntc_motor = counts_for_temp(30.0f);
  return in;
}

// Minimal longitudinal plant: brushed motor (Ke, R from the spec) through the gearing to a point mass,
// rear wheel rolling without slip (or with a commanded extra wheel speed). Generates hall edges and the
// shunt reading the DRV8701 SO would give (i x duty averaged in drive, V_OFF otherwise).
struct MiniPlant {
  double v = 0.0;      // m/s (+ forward)
  double t = 0.0;      // s
  double spur_angle = 0.0;
  uint32_t edges = 0;
  uint32_t last_edge_us = 0;
  uint32_t t0_us = 0;
  double i_motor = 0.0;
  double mass = 1.45;  // kg (spec mass.target_total)
  double vbatt = 8.0;
  double mu_g = 0.9 * 9.80665 * 0.52;  // traction-limited decel of the rear axle (mu 0.9, rear share)

  void step(uint8_t mode, float duty, double dt) {
    const double ratio = P::kDiffRatio * P::kMotorPerSpur;  // motor rad per wheel rad
    const double w_motor = v / P::kWheelRadiusM * ratio;
    const double e = P::kMotorKeVsPerRad * w_motor;
    double u = 0.0;  // terminal voltage factor
    if (mode == APEX_FWD) u = duty * vbatt;
    else if (mode == APEX_REV) u = -duty * vbatt;
    if (mode == APEX_COAST) i_motor = 0.0;
    else if (mode == APEX_BRAKE) i_motor = -duty * e / P::kDriveResistanceOhm;
    else i_motor = (u - e) / P::kDriveResistanceOhm;
    const double f = P::kMotorKeVsPerRad * i_motor * ratio / P::kWheelRadiusM * 0.85;
    double a = f / mass - 0.25 * (v > 0 ? 1 : (v < 0 ? -1 : 0));  // + rolling resistance
    if (a < -mu_g) a = -mu_g;
    if (a > mu_g) a = mu_g;
    const double v_new = v + a * dt;
    v = (v > 0 && v_new < 0 && mode != APEX_REV) || (v < 0 && v_new > 0 && mode != APEX_FWD) ? 0.0 : v_new;
    last_a = a;
    // hall edges with interpolated timestamps (the sketch timestamps each edge in the ISR, to the us)
    const double w_spur = std::fabs(v) / P::kWheelSpeedPerSpurRadS;
    const double per_edge = 2.0 * 3.14159265358979 / P::kHallEdgesPerSpurRev;
    double angle_before = spur_angle;
    spur_angle += w_spur * dt;
    while (spur_angle >= per_edge) {
      const double frac = (per_edge - angle_before) / (w_spur * dt);
      spur_angle -= per_edge;
      angle_before -= per_edge;
      ++edges;
      last_edge_us = t0_us + static_cast<uint32_t>((t + frac * dt) * 1e6);
    }
    t += dt;
  }
  double last_a = 0.0;
  void fill(apex_inputs& in, uint8_t mode, float duty) const {
    in.hall_count = edges;
    in.hall_last_edge_us = last_edge_us;
    in.ax = static_cast<float>(last_a);
    const bool drv = mode == APEX_FWD || mode == APEX_REV;
    in.adc_imotor = counts_for_imotor(drv ? static_cast<float>(std::fabs(i_motor)) * duty : 0.0f);
  }
};

}  // namespace test
