#include "esc.hpp"

#include "apex_math.hpp"
#include "params.hpp"

namespace apex {

void Esc::reset() {
  state_ = APEX_ESC_NEUTRAL;
  dir_ = 1;
  stopped_ = true;
  rev_armed_ = true;
  stop_timer_ = params::kStopHoldS;
  last_mode_ = APEX_COAST;
  plug_done_ = false;
}

void Esc::update_stopped(float v_wheel, float v_est, float dt) {
  const bool slow = absf(v_wheel) < params::kStopSpeedMps && absf(v_est) < params::kStopSpeedMps;
  stop_timer_ = slow ? minf(stop_timer_ + dt, params::kStopHoldS) : 0.0f;
  stopped_ = slow && stop_timer_ >= params::kStopHoldS;
}

EscOutput Esc::step(float throttle, float v_wheel, float v_est, EscOverride ov, float dt) {
  update_stopped(v_wheel, v_est, dt);
  const float t = clampf(throttle, -1.0f, 1.0f);
  uint8_t mode = APEX_COAST;
  float duty = 0.0f;

  if (ov == EscOverride::CUT) {
    state_ = APEX_ESC_CUT;
  } else if (ov == EscOverride::FORCED_BRAKE) {
    if (stopped_) {
      state_ = APEX_ESC_CUT;  // stopped: coast (steering centred by the supervisor)
      plug_done_ = false;
    } else {
      // Moving in direction dir_ by the estimate? Plug-brake only while the estimate still agrees,
      // so an overshoot into the opposite direction can never be driven.
      const bool est_agrees = v_est * static_cast<float>(dir_) > params::kActiveBrakeEndMps;
      const bool slow = absf(v_est) < params::kActiveBrakeBelowMps && v_wheel < params::kActiveBrakeBelowMps;
      // once the plug has ended (estimate at the end speed) it stays ended for this episode: a lagging or
      // noisy estimate crossing back over the threshold must not plug a wheel that has already stopped
      if (state_ == APEX_ESC_ACTIVE_BRAKE && !est_agrees) plug_done_ = true;
      if (slow && est_agrees && !plug_done_) {
        state_ = APEX_ESC_ACTIVE_BRAKE;
        mode = dir_ > 0 ? APEX_REV : APEX_FWD;
        duty = params::kActiveBrakeMaxDuty;
      } else {
        state_ = APEX_ESC_FORCED_BRAKE;
        mode = APEX_BRAKE;
        duty = params::kFailsafeBrakeDuty;
      }
    }
  } else {
    plug_done_ = false;
    if (state_ == APEX_ESC_CUT || state_ == APEX_ESC_FORCED_BRAKE || state_ == APEX_ESC_ACTIVE_BRAKE)
      state_ = APEX_ESC_NEUTRAL;  // override released
    const float along = t * static_cast<float>(dir_);  // + = stick in the last driven direction
    switch (state_) {
      default:  // APEX_ESC_NEUTRAL (override states were mapped to NEUTRAL above)
        if (stopped_) rev_armed_ = true;
        if (t > 0.0f) {
          state_ = (dir_ < 0 && !stopped_) ? APEX_ESC_BRAKING : APEX_ESC_DRIVE_FWD;
        } else if (t < 0.0f) {
          if (dir_ > 0 && !stopped_) state_ = APEX_ESC_BRAKING;
          else state_ = APEX_ESC_DRIVE_REV;  // rolling backwards (resume), or stopped: rev_armed_ is set above
        }
        break;
      case APEX_ESC_DRIVE_FWD:
        if (t == 0.0f) state_ = APEX_ESC_NEUTRAL;
        else if (t < 0.0f) state_ = APEX_ESC_BRAKING;
        break;
      case APEX_ESC_DRIVE_REV:
        if (t == 0.0f) state_ = APEX_ESC_NEUTRAL;
        else if (t > 0.0f) state_ = APEX_ESC_BRAKING;
        break;
      case APEX_ESC_BRAKING:
        if (t == 0.0f) state_ = APEX_ESC_NEUTRAL;
        else if (along > 0.0f) state_ = dir_ > 0 ? APEX_ESC_DRIVE_FWD : APEX_ESC_DRIVE_REV;  // re-apply
        else if (dir_ < 0 && stopped_) state_ = APEX_ESC_DRIVE_FWD;  // braked out of reverse: forward is fine
        break;
    }
    switch (state_) {
      case APEX_ESC_DRIVE_FWD:
        dir_ = 1;
        rev_armed_ = false;
        mode = APEX_FWD;
        duty = t;
        break;
      case APEX_ESC_DRIVE_REV:
        dir_ = -1;
        rev_armed_ = false;
        mode = APEX_REV;
        duty = -t * params::kReverseScale;
        break;
      case APEX_ESC_BRAKING:
        rev_armed_ = false;
        mode = APEX_BRAKE;
        duty = absf(t);
        break;
      default:  // NEUTRAL
        if (!stopped_ && params::kDragBrake > 0.0f) {
          mode = APEX_BRAKE;
          duty = params::kDragBrake;
        }
        break;
    }
  }

  // Never FWD <-> REV in consecutive steps: insert one brake step (both low sides) in between.
  if ((last_mode_ == APEX_FWD && mode == APEX_REV) || (last_mode_ == APEX_REV && mode == APEX_FWD)) {
    mode = APEX_BRAKE;
    duty = 1.0f;
  }
  if (mode == APEX_COAST) duty = 0.0f;
  last_mode_ = mode;
  EscOutput o;
  o.mode = mode;
  o.duty = clampf(duty, 0.0f, 1.0f);
  o.state = state_;
  o.dir = dir_;
  o.stopped = stopped_;
  return o;
}

}  // namespace apex
