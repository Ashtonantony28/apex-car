// Yaw stability (docs/FIRMWARE.md "Yaw stability").
// Reference yaw rate from the linear bicycle model r_ref = v delta / (L + K v^2) (K = understeer gradient
// in rad/(m/s^2), derived from the spec tyres), saturated at mu g / v. Only an EXCESS of yaw rate (oversteer,
// or yaw opposite to the reference) is acted on: the yaw rate is allowed anywhere in [min(0, r_ref) - db,
// max(0, r_ref) + db]; outside it, counter-steer delta_c = -yaw_gain * excess (limited) and cut throttle.
#pragma once

namespace apex {

struct YawOut {
  float r_ref;          // rad/s
  float excess;         // rad/s beyond the allowed band (signed)
  float steer_corr;     // rad of road-wheel angle to add
  float throttle_scale; // 0..1
};

float yaw_rate_reference(float v, float delta, float mu);

class YawControl {
 public:
  void reset();
  YawOut step(float v, float delta_cmd, float gz, bool enabled, float dt);
  bool active() const { return active_; }

 private:
  float r_ref_filt_ = 0.0f;
  bool active_ = false;
};

}  // namespace apex
