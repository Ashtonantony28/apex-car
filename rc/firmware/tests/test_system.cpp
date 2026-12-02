// Supervisor (every failsafe / derate / cutoff / arming path) and whole-controller tests.
#include <cmath>
#include <cstdint>
#include <cstring>

#include "../sil/apex_core_c.h"
#include "apex_core.hpp"
#include "apex_math.hpp"
#include "mtest.hpp"
#include "params.hpp"
#include "test_util.hpp"

using namespace apex;
namespace P = apex::params;
namespace IO = apex::params::io;

namespace {
const float kDt = P::kControlDtS;
const uint32_t kDtUs = 2000;

struct SupRig {
  Supervisor sup;
  uint32_t t = 1000000;
  SupervisorIn in{};
  SupervisorOut out{};
  SupRig() {
    sup.reset(t);
    in.now_us = t;
    in.link_connected = true;
    in.link_last_rx_us = t;
    in.throttle_neutral = true;
    in.imu_ok = true;
    in.imu_stamp_us = t;
    in.esc_stopped = true;
    set_temps(30.0f, 30.0f);
    set_vbatt(8.0f);
  }
  void set_vbatt(float v) { in.s.vbatt = v; in.s.vbatt_bad = false; }
  void set_temps(float fet, float mot) { in.s.t_mosfet_c = fet; in.s.t_motor_c = mot; }
  // advance n steps; the link stays fresh unless link_fresh is false
  SupervisorOut run(int n, bool link_fresh = true) {
    for (int i = 0; i < n; ++i) {
      t += kDtUs;
      in.now_us = t;
      in.imu_stamp_us = t;
      if (link_fresh) in.link_last_rx_us = t;
      out = sup.step(in, kDt);
    }
    return out;
  }
  int steps(float s) const { return static_cast<int>(s / kDt) + 1; }
  void arm() { run(steps(P::kArmNeutralHoldS) + 2); }
};
}  // namespace

// ===================================================================== arming
TEST(arming_requires_neutral_hold) {
  SupRig r;
  SupervisorOut o = r.run(r.steps(P::kArmNeutralHoldS) - 3);
  CHECK_EQ(o.state, APEX_DISARMED);
  CHECK(o.ov == EscOverride::CUT);
  o = r.run(5);
  CHECK_EQ(o.state, APEX_ARMED);
  CHECK(o.ov == EscOverride::NONE);
}

TEST(arming_blocked_by_throttle_at_link_up) {
  SupRig r;
  r.in.throttle_neutral = false;
  SupervisorOut o = r.run(r.steps(2.0f));
  CHECK_EQ(o.state, APEX_DISARMED);
  CHECK(o.faults & APEX_F_ARM_BLOCKED);
  // releasing the trigger restarts the neutral timer, then arms
  r.in.throttle_neutral = true;
  o = r.run(r.steps(P::kArmNeutralHoldS) - 3);
  CHECK_EQ(o.state, APEX_DISARMED);
  o = r.run(5);
  CHECK_EQ(o.state, APEX_ARMED);
}

TEST(arming_needs_link) {
  SupRig r;
  r.in.link_connected = false;
  SupervisorOut o = r.run(r.steps(1.0f));
  CHECK_EQ(o.state, APEX_DISARMED);
  CHECK(o.faults & APEX_F_LINK_LOST);
  CHECK(!(o.faults & APEX_F_ARM_BLOCKED));
  CHECK(o.centre_steering);
}

// ===================================================================== link failsafe
TEST(link_timeout_failsafe_brake_then_disarm) {
  SupRig r;
  r.arm();
  r.in.esc_stopped = false;
  // reports stop arriving: still armed until the timeout
  SupervisorOut o = r.run(r.steps(P::kFailsafeTimeoutS) - 3, false);
  CHECK_EQ(o.state, APEX_ARMED);
  CHECK(o.link_ok);
  o = r.run(4, false);
  CHECK_EQ(o.state, APEX_FAILSAFE);
  CHECK(o.ov == EscOverride::FORCED_BRAKE);
  CHECK(o.centre_steering);
  CHECK(o.faults & APEX_F_LINK_LOST);
  // link comes back mid-stop: keep braking until stopped
  o = r.run(5, true);
  CHECK_EQ(o.state, APEX_FAILSAFE);
  r.in.esc_stopped = true;
  o = r.run(1, true);
  CHECK_EQ(o.state, APEX_DISARMED);
  // re-arm needs the neutral hold again
  o = r.run(r.steps(P::kArmNeutralHoldS) + 2, true);
  CHECK_EQ(o.state, APEX_ARMED);
}

TEST(link_disconnect_is_immediate) {
  SupRig r;
  r.arm();
  r.in.link_connected = false;
  SupervisorOut o = r.run(1);
  CHECK_EQ(o.state, APEX_FAILSAFE);
}

TEST(link_timeout_across_clock_wrap) {
  SupRig r;
  r.t = 0xFFFFFFFFu - 100000u;  // 100 ms before the wrap
  r.sup.reset(r.t);
  r.arm();                      // arming (300 ms) crosses the wrap
  CHECK_EQ(r.out.state, APEX_ARMED);
  r.in.esc_stopped = false;
  SupervisorOut o = r.run(r.steps(P::kFailsafeTimeoutS) - 3, false);
  CHECK_EQ(o.state, APEX_ARMED);
  o = r.run(4, false);
  CHECK_EQ(o.state, APEX_FAILSAFE);
  // a report stamped slightly in the future (ISR race) counts as fresh, not as 71 minutes old
  SupRig q;
  q.arm();
  q.in.link_last_rx_us = q.t + 5000;
  q.out = q.sup.step(q.in, kDt);
  CHECK(q.out.link_ok);
}

TEST(failsafe_with_driver_fault_cuts) {
  SupRig r;
  r.arm();
  r.in.esc_stopped = false;
  r.in.link_connected = false;
  r.run(1);
  r.in.driver_fault = true;
  SupervisorOut o = r.run(1);
  CHECK_EQ(o.state, APEX_FAILSAFE);
  CHECK(o.ov == EscOverride::CUT);
}

// ===================================================================== IMU
TEST(imu_fault_paths) {
  SupRig r;
  r.arm();
  SupervisorOut o = r.run(1);
  CHECK(o.imu_usable);
  CHECK_NEAR(o.derate, 1.0, 0);
  r.in.imu_ok = false;  // driver says the IMU is gone
  o = r.run(1);
  CHECK(!o.imu_usable);
  CHECK(o.faults & APEX_F_IMU);
  CHECK_NEAR(o.derate, P::kImuFaultDerate, 1e-6);
  CHECK_EQ(o.state, APEX_ARMED);  // limp, not cut
  r.in.imu_ok = true;
  o = r.run(1);
  CHECK(o.imu_usable);
  // stale samples
  r.t += kDtUs;
  r.in.now_us = r.t;
  r.in.link_last_rx_us = r.t;
  r.in.imu_stamp_us = r.t - s_to_us(P::kImuTimeoutS) - 1000;
  o = r.sup.step(r.in, kDt);
  CHECK(!o.imu_usable);
  // implausible: NaN, over full scale
  r.in.ax = NAN;
  o = r.run(1);
  CHECK(!o.imu_usable);
  r.in.ax = 0.0f;
  r.in.gz = 2.0f * IO::kImuGyroFullScaleRadS;
  o = r.run(1);
  CHECK(!o.imu_usable);
  r.in.gz = 0.0f;
  r.in.ay = -2.0f * IO::kImuAccelFullScaleMps2;
  o = r.run(1);
  CHECK(!o.imu_usable);
  r.in.ay = 0.0f;
  o = r.run(1);
  CHECK(o.imu_usable);
}

// ===================================================================== ADC range / driver
TEST(adc_out_of_range_paths) {
  SupRig r;
  r.arm();
  r.in.s.vbatt_bad = true;
  SupervisorOut o = r.run(1);
  CHECK(o.faults & APEX_F_ADC_VBATT);
  CHECK(o.ov == EscOverride::CUT);
  CHECK_NEAR(o.derate, 0.0, 0);
  r.in.s.vbatt_bad = false;
  r.in.s.imotor_bad = true;
  o = r.run(1);
  CHECK(o.faults & APEX_F_ADC_IMOTOR);
  CHECK(o.ov == EscOverride::CUT);
  r.in.s.imotor_bad = false;
  o = r.run(1);
  CHECK(o.ov == EscOverride::NONE);
  // NTC open/short: limp (no thermal protection left), flagged per sensor
  r.in.s.ntc_mosfet_bad = true;
  o = r.run(1);
  CHECK(o.faults & APEX_F_ADC_NTC_MOSFET);
  CHECK_NEAR(o.derate, P::kNtcFaultDerate, 1e-6);
  CHECK(o.ov == EscOverride::NONE);
  r.in.s.ntc_mosfet_bad = false;
  r.in.s.ntc_motor_bad = true;
  o = r.run(1);
  CHECK(o.faults & APEX_F_ADC_NTC_MOTOR);
  CHECK_NEAR(o.derate, P::kNtcFaultDerate, 1e-6);
  r.in.s.ntc_motor_bad = false;
  r.in.driver_fault = true;
  o = r.run(1);
  CHECK(o.faults & APEX_F_DRIVER);
  CHECK(o.ov == EscOverride::CUT);
  r.in.driver_fault = false;
  o = r.run(1);
  CHECK(o.ov == EscOverride::NONE);
}

// ===================================================================== thermal
TEST(thermal_mosfet_derate_cut_hysteresis) {
  SupRig r;
  r.arm();
  const float a = P::kMosfetDerateStartC, b = P::kMosfetCutC;
  r.set_temps(a - 1.0f, 30.0f);
  SupervisorOut o = r.run(1);
  CHECK_NEAR(o.derate, 1.0, 0);
  CHECK(!(o.faults & APEX_F_MOSFET_DERATE));
  r.set_temps(0.5f * (a + b), 30.0f);
  o = r.run(1);
  CHECK(o.faults & APEX_F_MOSFET_DERATE);
  CHECK_NEAR(o.derate, 0.5 * (1.0 + P::kDerateFloor), 1e-5);
  r.set_temps(b, 30.0f);
  o = r.run(1);
  CHECK(o.faults & APEX_F_MOSFET_CUT);
  CHECK(o.ov == EscOverride::CUT);
  // cooling a little does not clear the cut (hysteresis) ...
  r.set_temps(b - 0.5f * P::kTempHysteresisC, 30.0f);
  o = r.run(1);
  CHECK(o.ov == EscOverride::CUT);
  // ... cooling past the hysteresis does, back into the derate band
  r.set_temps(b - P::kTempHysteresisC - 0.1f, 30.0f);
  o = r.run(1);
  CHECK(o.ov == EscOverride::NONE);
  CHECK(!(o.faults & APEX_F_MOSFET_CUT));
}

TEST(thermal_motor_derate_cut) {
  SupRig r;
  r.arm();
  r.set_temps(30.0f, 0.5f * (P::kMotorDerateStartC + P::kMotorCutC));
  SupervisorOut o = r.run(1);
  CHECK(o.faults & APEX_F_MOTOR_DERATE);
  CHECK(o.derate < 1.0f && o.derate > P::kDerateFloor);
  r.set_temps(30.0f, P::kMotorCutC + 5.0f);
  o = r.run(1);
  CHECK(o.faults & APEX_F_MOTOR_CUT);
  CHECK(o.ov == EscOverride::CUT);
  r.set_temps(30.0f, 30.0f);
  o = r.run(1);
  CHECK(o.ov == EscOverride::NONE);
}

// ===================================================================== battery
TEST(battery_derate_band) {
  SupRig r;
  r.arm();
  r.set_vbatt(0.5f * (P::kBattDerateStartV + P::kBattCutoffV));
  SupervisorOut o = r.run(r.steps(10.0f * P::kBattSagTauS));
  CHECK(o.faults & APEX_F_BATT_DERATE);
  CHECK_NEAR(o.derate, 0.5 * (1.0 + P::kBattDerateFloor), 0.01);
  CHECK_EQ(o.state, APEX_ARMED);
  CHECK_NEAR(o.vbatt_filt, r.in.s.vbatt, 0.01);
}

TEST(battery_sag_filtered_and_ir_compensated) {
  SupRig r;
  r.arm();
  r.run(r.steps(1.0f));
  // a 0.3 s acceleration sag well below the cutoff does not trip it
  r.set_vbatt(P::kBattCutoffV - 0.8f);
  SupervisorOut o = r.run(r.steps(0.3f));
  CHECK(!(o.faults & APEX_F_BATT_CUTOFF));
  r.set_vbatt(8.0f);
  o = r.run(r.steps(3.0f));
  CHECK(!(o.faults & APEX_F_BATT_DERATE));
  // under load the IR drop is added back: 6.5 V at 100 A battery current on 12 mohm reads as 7.7 V
  r.in.i_batt = 100.0f;
  r.set_vbatt(6.5f);
  o = r.run(r.steps(10.0f * P::kBattSagTauS));
  CHECK_NEAR(o.vbatt_filt, 6.5 + 100.0 * P::kPackResistanceOhm, 0.01);
  CHECK(!(o.faults & APEX_F_BATT_CUTOFF));
}

TEST(battery_cutoff_latched) {
  SupRig r;
  r.arm();
  r.set_vbatt(P::kBattCutoffV - 0.2f);
  SupervisorOut o = r.run(r.steps(P::kBattSagTauS));
  CHECK(!(o.faults & APEX_F_BATT_CUTOFF));  // still confirming
  o = r.run(r.steps(5.0f * P::kBattSagTauS + P::kBattCutoffConfirmS));
  CHECK(o.faults & APEX_F_BATT_CUTOFF);
  CHECK_EQ(o.state, APEX_CUTOFF);
  CHECK(o.ov == EscOverride::CUT);
  // the pack "recovers" at rest: the cutoff stays latched until a reset (power cycle)
  r.set_vbatt(8.0f);
  o = r.run(r.steps(5.0f));
  CHECK_EQ(o.state, APEX_CUTOFF);
  // a drained pack at power-up goes straight to cutoff without arming
  SupRig q;
  q.set_vbatt(P::kBattCutoffV - 0.3f);
  o = q.run(q.steps(P::kBattCutoffConfirmS + 0.5f));
  CHECK_EQ(o.state, APEX_CUTOFF);
}

// ===================================================================== whole controller
namespace {
struct CtlRig {
  Controller c;
  test::MiniPlant plant;
  apex_outputs out{};
  uint32_t t;
  float rt = 0.0f, lt = 0.0f, steer = 0.0f;
  bool link = true;
  uint32_t last_rx = 0;
  explicit CtlRig(uint32_t t0 = 5000000) : t(t0) {
    plant.t0_us = t0;
    plant.last_edge_us = t0;
    c.init(t0, 0);
  }
  apex_inputs frame() {
    apex_inputs in = test::nominal(t);
    in.throttle_trigger = rt;
    in.brake_trigger = lt;
    in.steer = steer;
    if (link) last_rx = t;
    in.link_last_rx_us = last_rx;
    plant.fill(in, out.bridge_mode, out.duty);
    return in;
  }
  void run(float seconds) {
    const int n = static_cast<int>(seconds / kDt + 0.5f);
    for (int i = 0; i < n; ++i) {
      t += kDtUs;
      apex_inputs in = frame();
      c.step(in, out);
      plant.step(out.bridge_mode, out.duty, kDt);
    }
  }
};
}  // namespace

TEST(controller_boot_arm_drive_failsafe_stop) {
  CtlRig r;
  r.run(0.1f);
  CHECK_EQ(r.out.state, APEX_DISARMED);
  CHECK_EQ(r.out.bridge_mode, APEX_COAST);
  r.run(0.4f);
  CHECK_EQ(r.out.state, APEX_ARMED);
  CHECK(r.out.lights & APEX_LIGHT_HEAD);
  r.rt = 0.6f;
  r.run(1.5f);
  CHECK_EQ(r.out.bridge_mode, APEX_FWD);
  CHECK(r.plant.v > 2.0);
  CHECK_NEAR(r.out.v_wheel, r.plant.v, 0.15 * r.plant.v);
  CHECK_NEAR(r.out.v_est, r.plant.v, 0.15 * r.plant.v);
  // link lost: after the timeout the car brakes to a stop, steering centred, then coasts and disarms
  r.steer = 0.8f;
  r.link = false;
  r.run(P::kFailsafeTimeoutS * 0.5f);
  CHECK_EQ(r.out.state, APEX_ARMED);
  r.run(P::kFailsafeTimeoutS * 0.6f);
  CHECK_EQ(r.out.state, APEX_FAILSAFE);
  CHECK(r.out.bridge_mode == APEX_BRAKE || r.out.bridge_mode == APEX_REV);
  CHECK_NEAR(r.out.road_wheel_rad, 0.0, 1e-6);
  CHECK(r.out.lights & APEX_LIGHT_BRAKE);
  r.run(2.0f);
  CHECK(std::fabs(r.plant.v) < P::kStopSpeedMps + 0.05);
  CHECK_EQ(r.out.state, APEX_DISARMED);
  CHECK_EQ(r.out.bridge_mode, APEX_COAST);
}

TEST(controller_reverse_sequence_and_lights) {
  CtlRig r;
  r.run(0.5f);
  r.rt = 0.5f;
  r.run(1.0f);
  r.rt = 0.0f;
  r.lt = 1.0f;  // brake
  r.run(0.05f);
  CHECK_EQ(r.out.bridge_mode, APEX_BRAKE);
  CHECK(r.out.lights & APEX_LIGHT_BRAKE);
  CHECK_NEAR(r.out.tail_duty, 1.0, 0);
  r.run(3.0f);  // held: stops, keeps braking, no reverse
  CHECK_EQ(r.out.bridge_mode, APEX_BRAKE);
  r.lt = 0.0f;
  r.run(0.1f);
  r.lt = 1.0f;
  r.run(0.5f);
  CHECK_EQ(r.out.bridge_mode, APEX_REV);
  CHECK(r.out.lights & APEX_LIGHT_REVERSE);
  CHECK(r.plant.v < 0.0);
  r.lt = 0.0f;
  r.steer = -1.0f;
  r.run(0.3f);
  CHECK(r.out.road_wheel_rad < 0.0f);
  CHECK(r.out.servo_pulse_us < IO::kServoCentreUs);
}

TEST(controller_derates_reach_duty) {
  CtlRig r;
  r.run(0.5f);
  r.rt = 1.0f;
  r.run(0.5f);
  const float full = r.out.duty;
  CHECK(full > 0.0f);
  // hot FETs halfway into the derate band: drive duty scaled by the derate
  apex_inputs in = r.frame();
  in.adc_ntc_mosfet = test::counts_for_temp(0.5f * (P::kMosfetDerateStartC + P::kMosfetCutC));
  r.t += kDtUs;
  in.now_us = r.t;
  in.link_last_rx_us = r.t;
  in.imu_stamp_us = r.t;
  r.c.step(in, r.out);
  CHECK(r.out.faults & APEX_F_MOSFET_DERATE);
  CHECK(r.out.derate < 0.7f);
  CHECK(r.out.duty <= full * r.out.derate + 1e-3f);
  // IMU gone: limp mode, TC and yaw control off (their scales read 1)
  in.imu_ok = 0;
  in.adc_ntc_mosfet = test::counts_for_temp(30.0f);
  r.t += kDtUs;
  in.now_us = in.link_last_rx_us = in.imu_stamp_us = r.t;
  r.c.step(in, r.out);
  CHECK(r.out.faults & APEX_F_IMU);
  CHECK_NEAR(r.out.tc_scale, 1.0, 0);
  CHECK_NEAR(r.out.derate, P::kImuFaultDerate, 1e-6);
}

TEST(controller_traction_control_limits_spin) {
  // rear wheel forced to spin 40 % faster than the car while the IMU reports the true acceleration:
  // TC must engage and cut the duty below the untouched request
  CtlRig r;
  r.run(0.5f);
  r.rt = 1.0f;
  apex_inputs in{};
  float v = 2.0f;
  uint32_t edges = 0, last_edge = r.t;
  double spur = 0.0;
  const double per_edge = 2.0 * 3.14159265358979 / P::kHallEdgesPerSpurRev;
  for (int k = 0; k < 500; ++k) {
    r.t += kDtUs;
    in = test::nominal(r.t);
    in.throttle_trigger = 1.0f;
    v += 1.0f * kDt;
    const float vw = (k < 100) ? v : 1.4f * v;
    const double dspur = vw / P::kWheelSpeedPerSpurRadS * kDt;
    double before = spur;
    spur += dspur;
    while (spur >= per_edge) {  // interpolated edge timestamps, as the ISR would capture them
      last_edge = r.t - kDtUs + static_cast<uint32_t>((per_edge - before) / dspur * kDtUs);
      spur -= per_edge;
      before -= per_edge;
      ++edges;
    }
    in.hall_count = edges;
    in.hall_last_edge_us = last_edge;
    in.ax = 1.0f;
    r.c.step(in, r.out);
  }
  CHECK(r.out.slip_est > P::kTractionSlipTarget);
  CHECK(r.out.tc_scale < 0.5f);
  CHECK(r.out.faults & APEX_F_TC_ACTIVE);
  // same with TC switched off: no cut
  CtlRig q;
  q.run(0.5f);
  in.tc_enable = 0;
  in.now_us = in.link_last_rx_us = in.imu_stamp_us = q.t + kDtUs;
  q.c.step(in, q.out);
  CHECK_NEAR(q.out.tc_scale, 1.0, 0);
}

TEST(controller_yaw_countersteer) {
  CtlRig r;
  r.run(0.5f);
  r.rt = 0.5f;
  r.run(2.0f);
  CHECK(r.out.v_est > P::kYawMinSpeedMps);
  apex_inputs in = r.frame();
  r.t += kDtUs;
  in.now_us = in.link_last_rx_us = in.imu_stamp_us = r.t;
  in.throttle_trigger = 0.5f;
  in.steer = 0.0f;
  in.gz = 2.0f;  // spinning left with the wheels straight: counter-steer right
  r.c.step(in, r.out);
  CHECK(r.out.faults & APEX_F_YAW_ACTIVE);
  CHECK(r.out.road_wheel_rad < 0.0f);
  CHECK(r.out.yaw_scale < 1.0f);
  in.yaw_enable = 0;
  r.t += kDtUs;
  in.now_us = in.link_last_rx_us = in.imu_stamp_us = r.t;
  r.c.step(in, r.out);
  CHECK(!(r.out.faults & APEX_F_YAW_ACTIVE));
}

TEST(controller_current_limit_in_loop) {
  // stall the car (huge mass) at full throttle: the measured current must settle at the limits
  CtlRig r;
  r.plant.mass = 1e6;
  r.run(0.5f);
  r.rt = 1.0f;
  r.run(0.5f);
  // 2S stall current V / R (~52 A) is below the 60 A peak: nothing to limit while the I^2t budget lasts
  CHECK(std::fabs(r.plant.i_motor) <= P::kPeakCurrentA * 1.05);
  r.run(3.5f);
  CHECK(r.out.faults & APEX_F_CURRENT_LIMIT);
  CHECK(r.out.faults & APEX_F_I2T_SPENT);
  CHECK(std::fabs(r.plant.i_motor) <= P::kCurrentLimitA * 1.05);
  CHECK(std::fabs(r.plant.i_motor) >= P::kCurrentLimitA * 0.8);
}

TEST(controller_clock_wrap_and_dt_clamp) {
  CtlRig r(0xFFFFFFFFu - 300000u);  // wraps 300 ms in: during arming
  r.run(0.6f);
  CHECK_EQ(r.out.state, APEX_ARMED);
  r.rt = 0.5f;
  r.run(1.0f);
  CHECK(r.plant.v > 1.0);
  CHECK(r.t < 2000000u);  // we really crossed the wrap
  // a 1 s loop stall integrates at most kMaxDtS (link stays fresh: the gamepad kept reporting)
  const float v_before = r.out.v_est;
  r.t += 1000000;
  apex_inputs in = r.frame();
  in.ax = 5.0f;
  r.c.step(in, r.out);
  CHECK(r.out.v_est - v_before <= 5.0f * P::kMaxDtS + 0.2f);
}

TEST(controller_telemetry_csv) {
  CtlRig r;
  r.run(0.5f);
  char buf[512];
  const int n = telemetry_csv(r.out, r.t, buf, sizeof(buf));
  CHECK(n > 40);
  CHECK(std::strlen(buf) == static_cast<size_t>(n));
  // field count matches the header
  int commas = 0, hcommas = 0;
  for (int i = 0; buf[i]; ++i) commas += buf[i] == ',';
  for (const char* h = telemetry_csv_header(); *h; ++h) hcommas += *h == ',';
  CHECK_EQ(commas, hcommas);
  char small[8];
  CHECK_EQ(telemetry_csv(r.out, r.t, small, sizeof(small)), 0);
}

TEST(c_api_layout_and_step) {
  CHECK_EQ(apex_core_abi_version(), APEX_CORE_ABI_VERSION);
  CHECK_EQ(apex_core_sizeof_inputs(), sizeof(apex_inputs));
  CHECK_EQ(apex_core_sizeof_outputs(), sizeof(apex_outputs));
  CHECK_NEAR(apex_core_control_dt(), P::kControlDtS, 0);
  apex_core_init(0, 0);
  apex_outputs o;
  for (uint32_t k = 1; k < 300; ++k) {
    apex_inputs in = test::nominal(k * kDtUs);
    apex_core_step(&in, &o);
  }
  CHECK_EQ(o.state, APEX_ARMED);
  CHECK_NEAR(apex_core_vbatt_from_adc(test::counts_for_vbatt(7.4f)), 7.4, 0.01);
  CHECK_NEAR(apex_core_imotor_from_adc(test::counts_for_imotor(20.0f)), 20.0, 0.05);
  CHECK_NEAR(apex_core_ntc_c_from_adc(test::counts_for_temp(60.0f)), 60.0, 0.2);
}

MTEST_MAIN()
