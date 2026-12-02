// Wheel speed from the spur-gear hall sensor, and vehicle speed estimation without front wheel sensors.
// See docs/FIRMWARE.md "Speed estimator" for the derivation and the tests that pin it down.
#pragma once
#include <stdint.h>

namespace apex {

// Spur hall -> rear wheel speed (period measurement over edge groups, 1/T decay between edges).
class HallSpeed {
 public:
  void reset(uint32_t count, uint32_t now_us);
  // Returns |rear wheel ground speed| m/s (mean of the two rear wheels through the diff).
  float update(uint32_t count, uint32_t last_edge_us, uint32_t now_us);
  float speed() const { return speed_; }
  float spur_rad_s() const;
  // false between the first edge after standstill and the first period measurement: the wheel is turning
  // but its speed is not known yet (the 0 it reports is not a measurement)
  bool valid() const { return valid_; }
  // age of the measurement: the period is the mean speed over [ref - span, ref], i.e. at its mid-point
  float age_s(uint32_t now_us) const;
  // true while no edge has come for longer than the last period: speed() is then only the 1/T upper bound
  bool decaying() const { return decaying_; }

 private:
  bool valid_ = true;
  bool decaying_ = false;
  uint32_t span_us_ = 0;
  uint32_t ref_count_ = 0;
  uint32_t ref_edge_us_ = 0;
  bool have_ref_edge_ = false;
  float speed_ = 0.0f;
};

// Rear wheel speed = back-EMF observer (fast, every drive step, biased by the resistance estimate) corrected
// by the hall (exact on average, slow and coarse at low speed): v = v_bemf + h, h -> (v_hall - v_bemf) with
// time constant fusion_tau_s while both are valid. Without a back-EMF measurement the hall alone is used.
struct WheelSpeed {
  float v;      // |rear wheel speed| m/s
  bool valid;   // a measurement (hall period or back-EMF), not a placeholder 0
  float age_s;  // measurement age to compensate (0 for back-EMF)
  bool bound;   // v is only an upper bound (hall 1/T decay between edges)
};

class WheelFusion {
 public:
  void reset();
  WheelSpeed update(float v_hall, bool hall_valid, float hall_age, float v_bemf, bool bemf_valid, float dt,
                    bool hall_bound = false);

 private:
  // back-EMF speed history, so the (old) hall reading is compared with the back-EMF speed of ITS time
  static constexpr int kHist = 64;
  float hist_[kHist] = {};
  int head_ = 0;
  float offset_ = 0.0f;
};

struct SpeedEstimate {
  float v;       // vehicle speed m/s, + forward
  float slip;    // rear slip (v_wheel - v) / max(|v|, floor), + = wheelspin
  float bias;    // accelerometer bias m/s^2
  bool rolling;  // non-slip phase detected
};

// Two-state complementary estimator: v integrates (ax - bias); the rear wheel speed corrects v (strongly
// when rolling, weakly while slipping) and teaches the bias only while rolling. Physical bounds as soft
// constraints: under drive torque the rear wheel cannot be slower than the car, under braking not faster, so
// such an innovation is corrected with the strong gain (hard clamps would follow the stale hall reading
// between edges). Zero-velocity update when the wheel has been still and the body quiet.
class SpeedEstimator {
 public:
  void reset();
  // ax: body longitudinal accel; v_wheel: |rear wheel speed|; dir: +1/-1 direction of travel (ESC);
  // driving: positive drive torque applied in dir; braking: brake torque applied.
  // wheel_valid: HallSpeed::valid(); while false the wheel neither corrects nor bounds the estimate.
  // wheel_age: HallSpeed::age_s(); the wheel reading is advanced by a_body x age (hall delay compensation).
  SpeedEstimate update(float ax, float v_wheel, bool wheel_valid, float wheel_age, int dir, bool driving,
                       bool braking, bool imu_ok, float dt, bool wheel_bound = false);
  const SpeedEstimate& last() const { return est_; }

 private:
  SpeedEstimate est_{0.0f, 0.0f, 0.0f, true};
  float v_wheel_prev_ = 0.0f;
  float a_wheel_ = 0.0f;
  float zupt_timer_ = 0.0f;
};

float slip_ratio(float v_wheel_signed, float v, float floor);

}  // namespace apex
