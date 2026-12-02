#include "traction.hpp"

#include "apex_math.hpp"
#include "params.hpp"

namespace apex {

void TractionControl::reset() {
  integ_ = 0.0f;
  scale_ = 1.0f;
}

float TractionControl::step(float slip, bool driving, bool braking, bool enabled, float dt) {
  float err = 0.0f;  // + = too much slip in the direction the applied torque produces
  if (enabled && driving) err = slip - params::kTractionSlipTarget;
  else if (enabled && braking && params::kBrakeSlipEnable) err = -slip - params::kTractionSlipTarget;
  else {
    integ_ = 0.0f;
    scale_ = 1.0f;
    return scale_;
  }
  // anti-windup: the integral is the cut depth, kept in [0, 1]
  integ_ = clampf(integ_ + params::kTractionKiPerS * err * dt, 0.0f, 1.0f);
  const float target = clampf(1.0f - params::kTractionKp * maxf(err, 0.0f) - integ_, 0.0f, 1.0f);
  // cut immediately, release at a bounded rate (avoids re-provoking wheelspin)
  scale_ = target < scale_ ? target : slew(scale_, target, params::kTractionReleaseRatePerS, dt);
  return scale_;
}

}  // namespace apex
