// Apex RC firmware core: one control step = sense -> supervise -> estimate -> ESC -> assists -> limits -> outputs.
// Portable C++17 (no Arduino / ESP-IDF includes), fixed size, no heap. Called at control.control_rate_hz.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "apex_io.h"
#include "current_limit.hpp"
#include "esc.hpp"
#include "input_shaping.hpp"
#include "lights.hpp"
#include "sensors.hpp"
#include "speed_estimator.hpp"
#include "supervisor.hpp"
#include "traction.hpp"
#include "yaw_control.hpp"

namespace apex {

class Controller {
 public:
  void init(uint32_t now_us, uint32_t hall_count);
  void step(const apex_inputs& in, apex_outputs& out);

 private:
  InputShaper shaper_;
  Supervisor sup_;
  HallSpeed hall_;
  WheelFusion fusion_;
  SpeedEstimator est_;
  Esc esc_;
  TractionControl tc_;
  YawControl yaw_;
  CurrentLimiter ilim_;
  uint32_t last_us_ = 0;
  bool first_ = true;
  uint8_t applied_mode_ = APEX_COAST;
  float applied_duty_ = 0.0f;
  bool applied_plug_ = false;
  float i_motor_ = 0.0f;
  bool bemf_valid_ = false;
  float e_bemf_ = 0.0f;
};

// servo pulse width for a servo arm angle (clamped to the servo's range)
float servo_pulse_us(float servo_rad);
// road-wheel angle -> servo arm angle (steering linkage ratio)
float servo_rad_from_road_wheel(float road_wheel_rad);

// One CSV telemetry line (no heap; returns chars written, 0 if it did not fit). Header via telemetry_csv_header().
const char* telemetry_csv_header();
int telemetry_csv(const apex_outputs& o, uint32_t now_us, char* buf, size_t n);

}  // namespace apex
