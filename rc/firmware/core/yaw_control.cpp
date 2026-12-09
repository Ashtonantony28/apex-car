#include "yaw_control.hpp"

#include "apex_math.hpp"
#include "params.hpp"
#include "tunables.hpp"

namespace apex {

float yaw_rate_reference(float v, float delta, float mu) {
  const float r_lin = v * delta / (params::kWheelbaseM + params::kUndersteerGradient * v * v);
  const float av = absf(v);
  if (av <= 0.0f) return 0.0f;
  const float r_max = mu * params::kGravity / av;
  return clampf(r_lin, -r_max, r_max);
}

void YawControl::reset() {
  r_ref_filt_ = 0.0f;
  active_ = false;
}

YawOut YawControl::step(float v, float delta_cmd, float gz, bool enabled, float dt) {
  YawOut o{0.0f, 0.0f, 0.0f, 1.0f};
  const float r_ref = yaw_rate_reference(v, delta_cmd, params::kMuNominal);
  r_ref_filt_ += lpf_alpha(dt, params::kYawRefTauS) * (r_ref - r_ref_filt_);
  o.r_ref = r_ref_filt_;
  active_ = false;
  if (!enabled || absf(v) < params::kYawMinSpeedMps) return o;
  const float hi = maxf(0.0f, r_ref_filt_) + params::kYawDeadbandRadS;
  const float lo = minf(0.0f, r_ref_filt_) - params::kYawDeadbandRadS;
  const float excess = gz - clampf(gz, lo, hi);
  if (excess == 0.0f) return o;
  active_ = true;
  o.excess = excess;
  // counter-steer: positive excess (too much CCW yaw) -> steer right (negative); sign flips when reversing
  const float lim = params::kYawMaxCountersteerFrac * params::kMaxRoadWheelRad;
  o.steer_corr = clampf(-tun(TUN_YAW_GAIN) * excess * signf(v), -lim, lim);  // runtime tunable, default control.yaw_gain
  o.throttle_scale = clampf(1.0f - params::kYawThrottleCutPerRadS * absf(excess), 0.0f, 1.0f);
  return o;
}

}  // namespace apex
