#include "supervisor.hpp"

#include "apex_io.h"
#include "apex_math.hpp"
#include "params.hpp"

namespace apex {

void Supervisor::reset(uint32_t now_us) {
  (void)now_us;
  state_ = APEX_DISARMED;
  armed_once_link_ = false;
  neutral_timer_ = 0.0f;
  mosfet_cut_ = motor_cut_ = false;
  batt_init_ = false;
  vbatt_filt_ = 0.0f;
  batt_low_timer_ = 0.0f;
  batt_cutoff_ = false;
}

float Supervisor::thermal(float t, bool bad, float start, float cut, bool& latched, uint32_t& faults,
                          uint32_t f_bad, uint32_t f_derate, uint32_t f_cut) {
  if (bad) {  // sensor open/short: no thermal protection left -> limp
    faults |= f_bad;
    latched = false;
    return params::kNtcFaultDerate;
  }
  if (t >= cut) latched = true;
  if (latched && t < cut - params::kTempHysteresisC) latched = false;
  if (latched) {
    faults |= f_cut;
    return 0.0f;
  }
  const float d = derate_linear(t, start, cut, params::kDerateFloor);
  if (d < 1.0f) faults |= f_derate;
  return d;
}

static bool finite_abs_below(float x, float lim) { return x == x && absf(x) < lim; }  // NaN fails x == x

SupervisorOut Supervisor::step(const SupervisorIn& in, float dt) {
  SupervisorOut o;
  uint32_t faults = 0;
  float derate = 1.0f;
  bool cut = false;

  // ---- link
  const int32_t age = diff_us(in.now_us, in.link_last_rx_us);
  const bool fresh = age < 0 || static_cast<uint32_t>(age) < s_to_us(params::kFailsafeTimeoutS);
  const bool link_ok = in.link_connected && fresh;
  if (!link_ok) faults |= APEX_F_LINK_LOST;

  // ---- IMU
  const int32_t imu_age = diff_us(in.now_us, in.imu_stamp_us);
  const bool imu_fresh = imu_age < 0 || static_cast<uint32_t>(imu_age) <= s_to_us(params::kImuTimeoutS);
  const bool imu_plausible = finite_abs_below(in.ax, params::io::kImuAccelFullScaleMps2) &&
                             finite_abs_below(in.ay, params::io::kImuAccelFullScaleMps2) &&
                             finite_abs_below(in.gz, params::io::kImuGyroFullScaleRadS);
  const bool imu_usable = in.imu_ok && imu_fresh && imu_plausible;
  if (!imu_usable) {
    faults |= APEX_F_IMU;
    derate = minf(derate, params::kImuFaultDerate);
  }

  // ---- ADC ranges
  if (in.s.vbatt_bad) { faults |= APEX_F_ADC_VBATT; cut = true; }    // no LVC possible
  if (in.s.imotor_bad) { faults |= APEX_F_ADC_IMOTOR; cut = true; }  // sense saturated: over-current
  if (in.driver_fault) { faults |= APEX_F_DRIVER; cut = true; }

  // ---- thermal
  derate = minf(derate, thermal(in.s.t_mosfet_c, in.s.ntc_mosfet_bad, params::kMosfetDerateStartC, params::kMosfetCutC,
                                mosfet_cut_, faults, APEX_F_ADC_NTC_MOSFET, APEX_F_MOSFET_DERATE, APEX_F_MOSFET_CUT));
  derate = minf(derate, thermal(in.s.t_motor_c, in.s.ntc_motor_bad, params::kMotorDerateStartC, params::kMotorCutC,
                                motor_cut_, faults, APEX_F_ADC_NTC_MOTOR, APEX_F_MOTOR_DERATE, APEX_F_MOTOR_CUT));
  if (mosfet_cut_ || motor_cut_) cut = true;

  // ---- battery: IR-compensated, low-passed pack voltage (rides through acceleration sag)
  if (!in.s.vbatt_bad) {
    const float v_comp = in.s.vbatt + maxf(in.i_batt, 0.0f) * params::kPackResistanceOhm;
    if (!batt_init_) {
      vbatt_filt_ = v_comp;
      batt_init_ = true;
    }
    vbatt_filt_ += lpf_alpha(dt, params::kBattSagTauS) * (v_comp - vbatt_filt_);
    const float d = derate_linear(-vbatt_filt_, -params::kBattDerateStartV, -params::kBattCutoffV,
                                  params::kBattDerateFloor);
    if (d < 1.0f) faults |= APEX_F_BATT_DERATE;
    derate = minf(derate, d);
    batt_low_timer_ = vbatt_filt_ < params::kBattCutoffV ? batt_low_timer_ + dt : 0.0f;
    if (batt_low_timer_ >= params::kBattCutoffConfirmS) batt_cutoff_ = true;  // latched until reset
  }
  if (batt_cutoff_) faults |= APEX_F_BATT_CUTOFF;

  // ---- state machine
  switch (state_) {
    case APEX_DISARMED:
      if (batt_cutoff_) { state_ = APEX_CUTOFF; break; }
      if (link_ok && in.throttle_neutral) {
        neutral_timer_ += dt;
        if (neutral_timer_ >= params::kArmNeutralHoldS) {
          state_ = APEX_ARMED;
          armed_once_link_ = true;
        }
      } else {
        if (link_ok) faults |= APEX_F_ARM_BLOCKED;
        neutral_timer_ = 0.0f;
      }
      break;
    case APEX_ARMED:
      if (!link_ok) state_ = APEX_FAILSAFE;
      else if (batt_cutoff_) state_ = APEX_CUTOFF;
      break;
    case APEX_FAILSAFE:
      if (in.esc_stopped) {
        state_ = APEX_DISARMED;  // re-arm needs the link back and the throttle neutral
        neutral_timer_ = 0.0f;
      }
      break;
    default:  // APEX_CUTOFF: latched
      break;
  }

  o.state = state_;
  switch (state_) {
    case APEX_ARMED: o.ov = cut ? EscOverride::CUT : EscOverride::NONE; break;
    case APEX_FAILSAFE: o.ov = (in.driver_fault || in.s.imotor_bad) ? EscOverride::CUT : EscOverride::FORCED_BRAKE; break;
    default: o.ov = EscOverride::CUT; break;
  }
  o.derate = cut ? 0.0f : derate;
  o.link_ok = link_ok;
  o.imu_usable = imu_usable;
  o.centre_steering = !link_ok || state_ == APEX_FAILSAFE;
  o.faults = faults;
  o.vbatt_filt = vbatt_filt_;
  return o;
}

}  // namespace apex
