#include "input_shaping.hpp"

#include "apex_math.hpp"
#include "params.hpp"
#include "tunables.hpp"

namespace apex {

float deadband(float x, float db) {
  const float a = absf(x);
  if (a <= db) return 0.0f;
  return signf(x) * clampf((a - db) / (1.0f - db), 0.0f, 1.0f);
}

float expo(float x, float e) { return (1.0f - e) * x + e * x * x * x; }

void InputShaper::reset() { throttle_ = steer_ = 0.0f; }

void InputShaper::force_neutral() { throttle_ = steer_ = 0.0f; }

ShapedInput InputShaper::step(float throttle_trigger, float brake_trigger, float steer_stick, float dt) {
  const float rt = deadband(clampf(throttle_trigger, 0.0f, 1.0f), params::kTriggerDeadband);
  const float lt = deadband(clampf(brake_trigger, 0.0f, 1.0f), params::kTriggerDeadband);
  // steering expo is a runtime tunable (tunables.hpp), default control.steering_expo
  const float st = expo(deadband(clampf(steer_stick, -1.0f, 1.0f), params::kStickDeadband), tun(TUN_STEERING_EXPO));
  const float t_target = rt - lt;
  // Release toward neutral is immediate (lifting off must never be delayed); application is rate limited.
  if (signf(t_target) != signf(throttle_)) throttle_ = 0.0f;  // reversal or release: drop to neutral now
  if (absf(t_target) < absf(throttle_)) throttle_ = t_target;   // easing off: follow immediately
  throttle_ = slew(throttle_, t_target, params::kThrottleRatePerS, dt);
  steer_ = slew(steer_, st, params::kSteerRatePerS, dt);
  ShapedInput s;
  s.throttle = throttle_;
  s.steer = steer_;
  s.neutral = (rt == 0.0f) && (lt == 0.0f);
  return s;
}

}  // namespace apex
