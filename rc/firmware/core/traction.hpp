// Traction control: PI on rear slip error against spec control.traction_slip_target.
// Drive: scale the drive duty when slip > target. Brake: scale the brake duty when slip < -target (anti-lock).
#pragma once

namespace apex {

class TractionControl {
 public:
  void reset();
  // slip: estimated rear slip; driving / braking: which torque is applied. Returns duty scale 0..1.
  float step(float slip, bool driving, bool braking, bool enabled, float dt);
  bool active() const { return scale_ < 1.0f; }
  float scale() const { return scale_; }

 private:
  float integ_ = 0.0f;
  float scale_ = 1.0f;
};

}  // namespace apex
