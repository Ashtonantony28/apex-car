// Driver input shaping: deadband, steering expo (spec control.steering_expo), rate limits.
#pragma once

namespace apex {

struct ShapedInput {
  float throttle;  // -1..1: + = right trigger (drive), - = left trigger (brake / reverse)
  float steer;     // -1..1, + = left (ADR 0001)
  bool neutral;    // both triggers inside the deadband (used for arming and the ESC neutral pass)
};

// Rescaled deadband: |x| <= db -> 0, then linear to +-1 (no jump at the edge).
float deadband(float x, float db);
// Expo curve y = (1 - e) x + e x^3 (e in [0, 1]): odd, y(1) = 1, slope at 0 = 1 - e.
float expo(float x, float e);

class InputShaper {
 public:
  void reset();
  // Raw gamepad values; dt in seconds. Outputs are rate-limited toward the shaped targets.
  ShapedInput step(float throttle_trigger, float brake_trigger, float steer_stick, float dt);
  // Link lost / disarmed: jump to neutral (no slew; the ESC and failsafe own the stop).
  void force_neutral();

 private:
  float throttle_ = 0.0f;
  float steer_ = 0.0f;
};

}  // namespace apex
