#include "speed_estimator.hpp"

#include "apex_math.hpp"
#include "params.hpp"

namespace apex {

// ------------------------------------------------------------------ hall
void HallSpeed::reset(uint32_t count, uint32_t now_us) {
  ref_count_ = count;
  ref_edge_us_ = now_us;
  have_ref_edge_ = false;
  speed_ = 0.0f;
  valid_ = true;  // at rest
  decaying_ = false;
}

float HallSpeed::age_s(uint32_t now_us) const {
  if (!have_ref_edge_ || speed_ <= 0.0f) return 0.0f;
  return us_to_s(elapsed_us(now_us, ref_edge_us_)) + 0.5f * us_to_s(span_us_);
}

float HallSpeed::spur_rad_s() const { return speed_ / params::kWheelSpeedPerSpurRadS; }

float HallSpeed::update(uint32_t count, uint32_t last_edge_us, uint32_t now_us) {
  const uint32_t n = count - ref_count_;  // wrap-safe edge count
  if (n > 0) {
    if (!have_ref_edge_) {
      // first edge(s) after standstill: no period yet; take this edge as the reference
      ref_count_ = count;
      ref_edge_us_ = last_edge_us;
      have_ref_edge_ = true;
      valid_ = false;
    } else {
      const uint32_t span = elapsed_us(last_edge_us, ref_edge_us_);
      if (span >= s_to_us(params::kHallWindowS) && span > 0u) {
        speed_ = static_cast<float>(n) * params::kHallMetresPerEdge / us_to_s(span);
        span_us_ = span;
        valid_ = true;
        decaying_ = false;
        ref_count_ = count;
        ref_edge_us_ = last_edge_us;
      }
    }
  }
  if (have_ref_edge_) {
    // between edges: the speed can be at most one edge per elapsed time (1/T decay), 0 after the timeout
    const uint32_t since = elapsed_us(now_us, ref_edge_us_);
    if (since >= s_to_us(params::kHallTimeoutS)) {
      speed_ = 0.0f;
      have_ref_edge_ = false;
      valid_ = true;  // genuinely stopped
      decaying_ = false;
      ref_count_ = count;
    } else if (since > 0u && count == ref_count_) {
      // the next edge is overdue (later than one edge at the measured speed): the wheel has slowed, so the
      // reading is only an upper bound, no higher than one edge per elapsed time
      const float bound = params::kHallMetresPerEdge / us_to_s(since);
      if (bound < speed_) {
        speed_ = bound;
        decaying_ = true;
      }
    }
  }
  return speed_;
}

// ------------------------------------------------------------------ hall + back-EMF fusion
void WheelFusion::reset() {
  offset_ = 0.0f;
  head_ = 0;
  for (int i = 0; i < kHist; ++i) hist_[i] = 0.0f;
}

WheelSpeed WheelFusion::update(float v_hall, bool hall_valid, float hall_age, float v_bemf, bool bemf_valid,
                               float dt, bool hall_bound) {
  WheelSpeed w;
  w.bound = false;
  head_ = (head_ + 1) % kHist;
  hist_[head_] = bemf_valid ? v_bemf : v_hall;
  if (!bemf_valid) {
    w.v = v_hall;
    w.valid = hall_valid;
    w.age_s = hall_age;
    w.bound = hall_bound;
    return w;
  }
  // the hall reading is old: compare it with the back-EMF speed it corresponds to only on average (slow LPF)
  if (hall_valid && v_hall > 0.0f && dt > 0.0f) {
    int lag = static_cast<int>(hall_age / dt + 0.5f);
    lag = lag < 0 ? 0 : (lag > kHist - 1 ? kHist - 1 : lag);
    const float v_then = hist_[(head_ - lag + kHist) % kHist];
    offset_ += lpf_alpha(dt, params::kFusionTauS) * ((v_hall - v_then) - offset_);
  }
  w.v = maxf(0.0f, v_bemf + offset_);
  w.valid = true;
  w.age_s = 0.0f;
  return w;
}

// ------------------------------------------------------------------ estimator
float slip_ratio(float v_wheel_signed, float v, float floor) {
  return (v_wheel_signed - v) / maxf(absf(v), floor);
}

void SpeedEstimator::reset() {
  est_ = SpeedEstimate{0.0f, 0.0f, 0.0f, true};
  v_wheel_prev_ = 0.0f;
  a_wheel_ = 0.0f;
  zupt_timer_ = 0.0f;
}

SpeedEstimate SpeedEstimator::update(float ax, float v_wheel, bool wheel_valid, float wheel_age, int dir,
                                     bool driving, bool braking, bool imu_ok, float dt, bool wheel_bound) {
  const float sgn = dir < 0 ? -1.0f : 1.0f;
  const float vw_raw = sgn * absf(v_wheel);
  if (dt > 0.0f) {
    const float a_raw = (vw_raw - v_wheel_prev_) / dt;
    a_wheel_ += lpf_alpha(dt, params::kWheelAccelTauS) * (a_raw - a_wheel_);
  }
  v_wheel_prev_ = vw_raw;
  // hall delay compensation: advance the (mid-interval) reading to now with the body acceleration
  const float age = clampf(wheel_age, 0.0f, params::kHallTimeoutS);
  const float vw = (imu_ok && absf(v_wheel) > 0.0f) ? vw_raw + (ax - est_.bias) * age : vw_raw;
  float v = est_.v;
  float b = est_.bias;

  if (!wheel_valid) {
    // wheel turning, speed not measured yet (first hall edge after standstill): IMU only
    if (imu_ok) v += (ax - b) * dt;
    zupt_timer_ = 0.0f;
    est_.v = v;
    est_.slip = 0.0f;
    est_.rolling = false;
    return est_;
  }
  if (!imu_ok) {
    // no accelerometer: the wheel is all there is (TC / yaw control are disabled by the supervisor)
    v = vw;
    est_.rolling = true;
  } else {
    const float a_body = ax - b;
    // predict. Braking torque cannot push the car along its direction of travel (level ground): under braking
    // the IMU prediction never grows the speed, so accelerometer bias cannot drift a stopped car's estimate up
    // (a real wheel measurement can still correct it upwards)
    float dv = a_body * dt;
    if (braking && dv * sgn > 0.0f) dv = 0.0f;
    v += dv;
    const float slip = slip_ratio(vw, v, params::kSlipSpeedFloorMps);
    // rolling: no torque, or slip and wheel/body acceleration agree; also "car faster than the driven wheel
    // under drive torque" (or slower than the braked wheel), which is physically impossible: estimate error
    // A bound-only reading (hall 1/T decay) says only |v| <= |vw|: it may pull the estimate down, never up.
    const bool no_info = wheel_bound && (vw - v) * sgn > 0.0f;
    const bool impossible = (driving && v_wheel > 0.0f && slip * sgn < 0.0f) ||
                            (braking && !wheel_bound && age <= params::kBrakedWheelMaxAgeS && slip * sgn > 0.0f);
    // (an old hall period under braking describes a faster past wheel: the braked wheel decelerates faster
    // than the body, so the a_body x age advance overstates it and it must not be trusted strongly)
    const bool rolling = (!driving && !braking) || impossible ||
                         (absf(slip) < params::kNonslipSlipMax && absf(a_wheel_ - a_body) < params::kNonslipAccelMaxMps2);
    const float innov = no_info ? 0.0f : vw - v;
    const float k = rolling ? params::kWheelNonslipPerS : params::kWheelSlipPerS;
    v += clampf(k * dt, 0.0f, 1.0f) * innov;
    // bias learns only from small innovations in genuine rolling (transients and quantisation are not bias)
    if (rolling && !impossible && !wheel_bound && absf(innov) < params::kBiasInnovMaxMps)
      b = clampf(b - params::kBiasPerS2 * innov * dt, -params::kBiasMaxMps2, params::kBiasMaxMps2);
    // zero-velocity update
    if (absf(v_wheel) < params::kStopSpeedMps && absf(a_body) < params::kZuptAccelMaxMps2)
      zupt_timer_ += dt;
    else
      zupt_timer_ = 0.0f;
    if (zupt_timer_ >= params::kZuptHoldS) v = 0.0f;
    est_.rolling = rolling;
  }
  est_.v = v;
  est_.bias = b;
  est_.slip = slip_ratio(vw, v, params::kSlipSpeedFloorMps);
  return est_;
}

}  // namespace apex
