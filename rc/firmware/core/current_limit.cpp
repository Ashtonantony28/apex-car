#include "current_limit.hpp"

#include "apex_io.h"
#include "apex_math.hpp"
#include "params.hpp"
#include "tunables.hpp"

namespace apex {

namespace {
constexpr float kBudgetCap = (params::kPeakCurrentA * params::kPeakCurrentA -
                              params::kCurrentLimitA * params::kCurrentLimitA) * params::kPeakTimeS;
}

void CurrentLimiter::reset() {
  energy_ = 0.0f;
  spent_ = false;
  i_filt_ = 0.0f;
  last_duty_ = 0.0f;
  last_mode_ = APEX_COAST;
  last_plug_ = false;
  plug_lockout_ = false;
}

float CurrentLimiter::budget_fraction() const { return clampf(1.0f - energy_ / kBudgetCap, 0.0f, 1.0f); }

CurrentLimitOut CurrentLimiter::step(uint8_t mode, bool plug_brake, float duty_req, float i_sense, float w_motor,
                                     float vbatt, bool snsout, float i_target, float dt) {
  const float e_hall = params::kMotorKeVsPerRad * absf(w_motor);  // back-EMF from the hall speed, V
  const float r = params::kDriveResistanceOhm;
  const float v = maxf(vbatt, params::kVbattMinPlausibleV);

  // 1) motor current estimate from the previous step's bridge state (that is what the ADC averaged)
  float i_est;
  const bool drove = (last_mode_ == APEX_FWD || last_mode_ == APEX_REV);
  const bool measured = drove && last_duty_ >= params::kMinSenseDuty;
  if (measured) {
    i_est = absf(i_sense) / last_duty_;
  } else if (drove) {
    i_est = maxf(0.0f, (v * last_duty_ - e_hall) / r);  // tiny duty: model (reading too small to divide)
    i_est = maxf(i_est, absf(i_sense) / params::kMinSenseDuty);
  } else if (last_mode_ == APEX_BRAKE) {
    i_est = last_duty_ * e_hall / r;  // not measurable in slow decay: model
  } else {
    i_est = 0.0f;
  }
  // the loop acts on the per-step estimate (the ADC already averaged the step; a filter here would add
  // lag inside the loop and overshoot); the filtered value feeds the I^2t budget, chop flag and telemetry
  i_filt_ += lpf_alpha(dt, params::kSenseTauS) * (i_est - i_filt_);

  // back-EMF observer (drive with a real measurement, current flowing in the drive direction)
  CurrentLimitOut o;
  // drive: E = V d - R i; plug brake (driving against the motion): i = (V d + E) / R -> E = R i - V d
  o.bemf_valid = measured && i_est > params::kBemfMinCurrentA;
  o.e_bemf = !o.bemf_valid ? e_hall
                           : maxf(0.0f, last_plug_ ? r * i_est - v * last_duty_ : v * last_duty_ - r * i_est);

  // 2) I^2t budget
  energy_ = clampf(energy_ + (i_filt_ * i_filt_ - params::kCurrentLimitA * params::kCurrentLimitA) * dt, 0.0f,
                   kBudgetCap);
  if (energy_ >= kBudgetCap) spent_ = true;
  if (spent_ && budget_fraction() >= params::kBudgetRecoverFrac) spent_ = false;
  float i_lim = spent_ ? params::kCurrentLimitA : params::kPeakCurrentA;
  i_lim = minf(i_lim, params::io::kHwChopCurrentA);  // never ask for more than the hardware chops at
  const float i_brake = i_lim * params::kBrakeCurrentFrac;
  const bool driving = (mode == APEX_FWD || mode == APEX_REV) && !plug_brake;
  float i_drive = minf(i_lim, tun(TUN_CURRENT_CAP_A));  // runtime cap (tunables.hpp): lowers drive only
  if (driving && i_target > 0.0f) i_drive = minf(i_drive, i_target);
  // plug: the caller's target is the plug current itself (traction/anti-lock scaled), so 0 means none
  const float i_plug = maxf(0.0f, minf(i_brake, i_target));
  const bool hw_chop = snsout || i_filt_ >= params::kHwChopMargin * params::io::kHwChopCurrentA;

  // 3) duty cap
  float cap = 1.0f;
  if (mode == APEX_BRAKE) {
    cap = e_hall > 0.0f ? clampf(i_brake * r / e_hall, 0.0f, 1.0f) : 1.0f;
  } else if (plug_brake) {
    // a plug measurement whose back-EMF is ~0 means the wheel stopped or reversed: plugging further would
    // drive it backwards, so the plug ends (duty 0 = slow decay = short brake) until the mode is left
    if (last_plug_ && o.bemf_valid && o.e_bemf <= params::kMotorKeVsPerRad * params::kPlugEndMotorRadS)
      plug_lockout_ = true;
    if (plug_lockout_ || i_plug <= 0.0f) {
      cap = 0.0f;
    } else {
      // the plug current flows through the shunt (the bridge drives), so the same feedback loop applies
      if (measured && last_plug_ && last_mode_ == mode)
        cap = last_duty_ + params::kCurrentLoopGain * (r / v) * (i_plug - i_est);
      else
        cap = (i_plug * r - e_hall) / v;
      // never apply more than the back-EMF: the plug fades out as the wheel slows and cannot reverse it
      cap = clampf(minf(cap, params::kPlugBemfCapMult * o.e_bemf / v), 0.0f, 1.0f);
    }
  } else if (driving) {
    const bool same = last_mode_ == mode && !last_plug_;
    if (measured && same) {
      cap = last_duty_ + params::kCurrentLoopGain * (r / v) * (i_drive - i_est);
      // the hardware chopper owns the current: raising the duty would not act (and would wind up), lowering may
      if (hw_chop) cap = minf(cap, last_duty_);
      cap = clampf(cap, 0.0f, 1.0f);
    } else {
      cap = clampf((i_drive * r + e_hall) / v, 0.0f, 1.0f);
    }
  }
  float duty = mode == APEX_COAST ? 0.0f : minf(clampf(duty_req, 0.0f, 1.0f), cap);
  // regeneration floor: in slow-decay drive a duty below the back-EMF ratio brakes the motor
  // (i = (V d - E) / R < 0) and the SO amplifier cannot see that current, so bound it by the model
  bool regen_floor = false;
  if (driving) {
    const float floor_d = clampf((e_hall - i_brake * r) / v, 0.0f, 1.0f);
    if (duty < floor_d) {
      duty = floor_d;
      regen_floor = true;
    }
  }

  last_duty_ = duty;
  last_mode_ = mode;
  last_plug_ = plug_brake;
  if (!plug_brake) plug_lockout_ = false;
  o.duty = duty;
  o.i_motor = i_filt_;
  o.i_limit = driving ? i_drive : (plug_brake ? i_plug : (mode == APEX_COAST ? i_lim : i_brake));
  o.budget = budget_fraction();
  o.limiting = duty < duty_req - 1e-6f || regen_floor;
  o.hw_chop = hw_chop;
  o.budget_spent = spent_;
  return o;
}

}  // namespace apex
