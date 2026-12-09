// Unit tests of the Apex RC core modules (one module at a time, analytic expectations).
#include <cmath>
#include <cstdint>

#include "apex_core.hpp"
#include "apex_math.hpp"
#include "mtest.hpp"
#include "params.hpp"
#include "test_util.hpp"

using namespace apex;
namespace P = apex::params;
namespace IO = apex::params::io;

// ===================================================================== math / time
TEST(time_wraparound) {
  const uint32_t before = 0xFFFFFF00u, after = 0x00000100u;  // 512 us across the wrap
  CHECK_EQ(elapsed_us(after, before), 512);
  CHECK_EQ(diff_us(after, before), 512);
  CHECK_EQ(diff_us(before, after), -512);
  CHECK(time_reached(after, before));
  CHECK(!time_reached(before, after));
  CHECK_EQ(s_to_us(0.25f), 250000);
  CHECK_NEAR(us_to_s(2000), 0.002, 1e-9);
}

TEST(math_helpers) {
  CHECK_NEAR(clampf(2.0f, -1.0f, 1.0f), 1.0, 0);
  CHECK_NEAR(clampf(-2.0f, -1.0f, 1.0f), -1.0, 0);
  CHECK_NEAR(signf(-3.0f), -1.0, 0);
  CHECK_NEAR(signf(0.0f), 0.0, 0);
  CHECK_NEAR(slew(0.0f, 1.0f, 10.0f, 0.01f), 0.1, 1e-7);
  CHECK_NEAR(slew(0.0f, -1.0f, 10.0f, 0.01f), -0.1, 1e-7);
  CHECK_NEAR(slew(0.0f, 0.05f, 10.0f, 0.01f), 0.05, 1e-7);
  CHECK_NEAR(lpf_alpha(0.002f, 0.0f), 1.0, 0);
  CHECK_NEAR(lpf_alpha(0.002f, 0.018f), 0.1, 1e-7);
  CHECK_NEAR(derate_linear(50.0f, 80.0f, 100.0f, 0.25f), 1.0, 0);
  CHECK_NEAR(derate_linear(90.0f, 80.0f, 100.0f, 0.25f), 0.625, 1e-6);
  CHECK_NEAR(derate_linear(120.0f, 80.0f, 100.0f, 0.25f), 0.25, 0);
  CHECK_NEAR(minf(1.0f, 2.0f), 1.0, 0);
  CHECK_NEAR(maxf(1.0f, 2.0f), 2.0, 0);
}

// ===================================================================== input shaping
TEST(input_deadband_and_expo) {
  CHECK_NEAR(deadband(0.03f, 0.06f), 0.0, 0);
  CHECK_NEAR(deadband(-0.06f, 0.06f), 0.0, 0);
  CHECK_NEAR(deadband(1.0f, 0.06f), 1.0, 1e-6);
  CHECK_NEAR(deadband(-1.0f, 0.06f), -1.0, 1e-6);
  CHECK_NEAR(deadband(0.53f, 0.06f), 0.5, 1e-6);  // continuous, rescaled
  const float e = P::kSteeringExpo;
  CHECK_NEAR(expo(1.0f, e), 1.0, 1e-6);
  CHECK_NEAR(expo(-1.0f, e), -1.0, 1e-6);
  CHECK_NEAR(expo(0.0f, e), 0.0, 0);
  CHECK_NEAR(expo(0.5f, e), (1 - e) * 0.5 + e * 0.125, 1e-6);
  CHECK_NEAR(expo(-0.5f, e), -expo(0.5f, e), 1e-7);  // odd
  // slope at the origin is 1 - e
  CHECK_NEAR(expo(1e-3f, e) / 1e-3f, 1.0 - e, 1e-4);
}

TEST(input_rate_limit_and_release) {
  InputShaper s;
  s.reset();
  const float dt = P::kControlDtS;
  ShapedInput o{};
  // full throttle is reached in 1 / rate seconds, not before
  const int n_full = static_cast<int>(std::ceil(1.0f / (P::kThrottleRatePerS * dt)));
  for (int i = 0; i < n_full - 2; ++i) o = s.step(1.0f, 0.0f, 0.0f, dt);
  CHECK(o.throttle < 1.0f);
  CHECK(!o.neutral);
  for (int i = 0; i < 4; ++i) o = s.step(1.0f, 0.0f, 0.0f, dt);
  CHECK_NEAR(o.throttle, 1.0, 1e-6);
  // easing off follows immediately
  o = s.step(0.3f, 0.0f, 0.0f, dt);
  CHECK_NEAR(o.throttle, deadband(0.3f, P::kTriggerDeadband), 1e-6);
  // release to neutral is immediate
  o = s.step(0.0f, 0.0f, 0.0f, dt);
  CHECK_NEAR(o.throttle, 0.0, 0);
  CHECK(o.neutral);
  // reversal goes through zero and then rate-limits
  for (int i = 0; i < 200; ++i) o = s.step(1.0f, 0.0f, 0.0f, dt);
  o = s.step(0.0f, 1.0f, 0.0f, dt);
  CHECK(o.throttle < 0.0f && o.throttle >= -P::kThrottleRatePerS * dt - 1e-6f);
  // both triggers: net command, not neutral
  o = s.step(1.0f, 1.0f, 0.0f, dt);
  CHECK(!o.neutral);
  // steering slew
  s.reset();
  o = s.step(0.0f, 0.0f, 1.0f, dt);
  CHECK_NEAR(o.steer, P::kSteerRatePerS * dt, 1e-6);
  s.force_neutral();
  o = s.step(0.0f, 0.0f, 0.0f, dt);
  CHECK_NEAR(o.steer, 0.0, 0);
  // out-of-range raw inputs are clamped
  s.reset();
  for (int i = 0; i < 500; ++i) o = s.step(5.0f, -3.0f, -9.0f, dt);
  CHECK_NEAR(o.throttle, 1.0, 1e-6);
  CHECK_NEAR(o.steer, -1.0, 1e-6);
}

// ===================================================================== ESC state machine
namespace {
struct EscRig {
  Esc esc;
  float dt = P::kControlDtS;
  EscRig() { esc.reset(); }
  EscOutput run(float t, float v, int steps = 1, EscOverride ov = EscOverride::NONE, float v_est = NAN) {
    EscOutput o{};
    const float ve = std::isnan(v_est) ? v : v_est;
    for (int i = 0; i < steps; ++i) o = esc.step(t, std::fabs(v), ve, ov, dt);
    return o;
  }
  int hold_steps() const { return static_cast<int>(P::kStopHoldS / dt) + 2; }
};
}  // namespace

TEST(esc_forward_and_neutral) {
  EscRig r;
  EscOutput o = r.run(0.0f, 0.0f);
  CHECK_EQ(o.mode, APEX_COAST);
  CHECK_EQ(o.state, APEX_ESC_NEUTRAL);
  o = r.run(0.5f, 0.0f);
  CHECK_EQ(o.mode, APEX_FWD);
  CHECK_NEAR(o.duty, 0.5, 1e-6);
  CHECK_EQ(o.dir, 1);
  o = r.run(0.0f, 3.0f);
  CHECK_EQ(o.mode, APEX_COAST);  // drag brake off by default (tuning esc.drag_brake = 0)
  CHECK_EQ(o.state, APEX_ESC_NEUTRAL);
  CHECK(!o.stopped);
}

TEST(esc_brake_not_reverse_while_rolling_forward) {
  EscRig r;
  r.run(1.0f, 3.0f, 10);
  EscOutput o = r.run(-0.7f, 3.0f);
  CHECK_EQ(o.mode, APEX_BRAKE);
  CHECK_NEAR(o.duty, 0.7, 1e-6);
  CHECK_EQ(o.state, APEX_ESC_BRAKING);
  // brake to a stop with the stick held: still brake (hold), never reverse
  o = r.run(-1.0f, 0.0f, 3 * r.hold_steps());
  CHECK(o.stopped);
  CHECK_EQ(o.mode, APEX_BRAKE);
  // stick back through neutral, then reverse is allowed
  o = r.run(0.0f, 0.0f, 2);
  CHECK_EQ(o.mode, APEX_COAST);
  o = r.run(-1.0f, 0.0f);
  CHECK_EQ(o.mode, APEX_REV);
  CHECK_NEAR(o.duty, P::kReverseScale, 1e-6);
  CHECK_EQ(o.dir, -1);
  CHECK_EQ(o.state, APEX_ESC_DRIVE_REV);
}

TEST(esc_reapply_throttle_while_braking) {
  EscRig r;
  r.run(1.0f, 3.0f, 5);
  r.run(-0.5f, 3.0f, 5);
  EscOutput o = r.run(0.6f, 3.0f);
  CHECK_EQ(o.mode, APEX_FWD);
  CHECK_EQ(o.state, APEX_ESC_DRIVE_FWD);
}

TEST(esc_reverse_to_forward_brakes_first) {
  EscRig r;
  r.run(-1.0f, 0.0f, r.hold_steps());  // from standstill: reverse straight away (stopped + neutral at boot)
  EscOutput o = r.run(-1.0f, 1.0f, 20);
  CHECK_EQ(o.mode, APEX_REV);
  o = r.run(0.8f, 1.0f);  // forward stick while rolling backwards: brake
  CHECK_EQ(o.mode, APEX_BRAKE);
  CHECK_EQ(o.state, APEX_ESC_BRAKING);
  o = r.run(-0.5f, 1.0f);  // stick back to reverse while braking out of reverse: drive reverse again
  CHECK_EQ(o.mode, APEX_REV);
  o = r.run(0.8f, 1.0f);
  o = r.run(0.8f, 0.0f, r.hold_steps());  // stopped -> forward, no neutral pass needed
  CHECK_EQ(o.mode, APEX_FWD);
  CHECK_EQ(o.dir, 1);
  // DRIVE_REV -> neutral -> NEUTRAL; rolling backwards + reverse stick resumes reverse
  r.esc.reset();
  r.run(-1.0f, 0.0f, r.hold_steps());
  r.run(-1.0f, 1.0f, 10);
  o = r.run(0.0f, 1.0f);
  CHECK_EQ(o.state, APEX_ESC_NEUTRAL);
  o = r.run(-0.5f, 1.0f);
  CHECK_EQ(o.state, APEX_ESC_DRIVE_REV);
  // NEUTRAL + forward stick while still rolling backwards -> brake
  o = r.run(0.0f, 1.0f);
  o = r.run(0.5f, 1.0f);
  CHECK_EQ(o.state, APEX_ESC_BRAKING);
}

TEST(esc_reverse_needs_neutral_pass_after_forward) {
  EscRig r;
  r.run(1.0f, 0.0f, 3);           // drove forward (still reads stopped: wheel not turning yet)
  EscOutput o = r.run(-1.0f, 0.0f, 3 * r.hold_steps());
  CHECK_EQ(o.mode, APEX_BRAKE);   // no reverse without passing neutral
  // a stopped car in NEUTRAL with the reverse latch cleared brakes (hold) on reverse stick
  r.esc.reset();
  r.run(1.0f, 2.0f, 5);           // rolling forward
  o = r.run(0.0f, 2.0f);          // neutral while rolling: not armed for reverse
  o = r.run(-1.0f, 2.0f);
  CHECK_EQ(o.state, APEX_ESC_BRAKING);
}

TEST(esc_stop_detection_needs_hold_and_estimate) {
  EscRig r;
  r.run(1.0f, 2.0f, 10);
  EscOutput o = r.run(0.0f, 0.0f, 1, EscOverride::NONE, 1.0f);  // wheel stopped (locked?) but car moving
  CHECK(!o.stopped);
  o = r.run(0.0f, 0.0f, r.hold_steps() / 2);
  CHECK(!o.stopped);
  o = r.run(0.0f, 0.0f, r.hold_steps());
  CHECK(o.stopped);
}

TEST(esc_forced_brake_then_coast) {
  EscRig r;
  r.run(1.0f, 4.0f, 10);
  EscOutput o = r.run(1.0f, 4.0f, 1, EscOverride::FORCED_BRAKE);
  CHECK_EQ(o.mode, APEX_BRAKE);
  CHECK_NEAR(o.duty, P::kFailsafeBrakeDuty, 1e-6);
  CHECK_EQ(o.state, APEX_ESC_FORCED_BRAKE);
  // slow and the estimate agrees on the direction: plug brake (drive against the motion)
  o = r.run(1.0f, 1.0f, 1, EscOverride::FORCED_BRAKE);
  CHECK_EQ(o.mode, APEX_REV);
  CHECK_EQ(o.state, APEX_ESC_ACTIVE_BRAKE);
  CHECK_NEAR(o.duty, P::kActiveBrakeMaxDuty, 1e-6);
  // the estimate says we already crossed zero: never drive, short brake instead
  o = r.run(1.0f, 1.0f, 1, EscOverride::FORCED_BRAKE, -0.5f);
  CHECK_EQ(o.mode, APEX_BRAKE);
  // once ended, the plug is never re-entered in this episode, even if the estimate swings back
  o = r.run(1.0f, 1.0f, 1, EscOverride::FORCED_BRAKE, 1.0f);
  CHECK_EQ(o.mode, APEX_BRAKE);
  CHECK_EQ(o.state, APEX_ESC_FORCED_BRAKE);
  // stopped: coast
  o = r.run(1.0f, 0.0f, r.hold_steps(), EscOverride::FORCED_BRAKE);
  CHECK(o.stopped);
  CHECK_EQ(o.mode, APEX_COAST);
  CHECK_EQ(o.state, APEX_ESC_CUT);
  // released: back to neutral, driver throttle works again
  o = r.run(0.0f, 0.0f);
  CHECK_EQ(o.state, APEX_ESC_NEUTRAL);
  // reverse direction plug brake uses FWD
  r.esc.reset();
  r.run(-1.0f, 0.0f, r.hold_steps());
  r.run(-1.0f, 1.0f, 5, EscOverride::NONE, -1.0f);
  o = r.run(0.0f, 1.0f, 1, EscOverride::FORCED_BRAKE, -1.0f);
  CHECK_EQ(o.mode, APEX_BRAKE);  // guard step: REV -> FWD never back to back
  o = r.run(0.0f, 1.0f, 1, EscOverride::FORCED_BRAKE, -1.0f);
  CHECK_EQ(o.mode, APEX_FWD);
}

TEST(esc_guard_step_fwd_to_plug_brake) {
  EscRig r;
  r.run(1.0f, 1.0f, 5);
  EscOutput o = r.run(1.0f, 1.0f, 1, EscOverride::FORCED_BRAKE);  // would be REV (plug) right after FWD
  CHECK_EQ(o.mode, APEX_BRAKE);
  CHECK_NEAR(o.duty, 1.0, 0);
  o = r.run(1.0f, 1.0f, 1, EscOverride::FORCED_BRAKE);
  CHECK_EQ(o.mode, APEX_REV);
}

TEST(esc_cut_coasts) {
  EscRig r;
  r.run(1.0f, 3.0f, 5);
  EscOutput o = r.run(1.0f, 3.0f, 1, EscOverride::CUT);
  CHECK_EQ(o.mode, APEX_COAST);
  CHECK_NEAR(o.duty, 0.0, 0);
  CHECK_EQ(o.state, APEX_ESC_CUT);
}

TEST(esc_never_fwd_rev_back_to_back_fuzz) {
  EscRig r;
  test::Lcg rng(12345);
  uint8_t prev = APEX_COAST;
  int bad = 0, revs = 0, fwds = 0;
  float t_q = 0.0f, v = 0.0f, ve = 0.0f;
  EscOverride ov = EscOverride::NONE;
  int hold = 0;
  for (int i = 0; i < 200000; ++i) {
    if (hold-- <= 0) {  // piecewise-constant stimulus segments of 1..200 steps
      hold = 1 + static_cast<int>(rng.uniform(0.0f, 200.0f));
      const float t = rng.uniform(-1.2f, 1.2f);
      t_q = std::fabs(t) < 0.3f ? 0.0f : t;  // plenty of exact neutral
      v = rng.uniform(0.0f, 1.0f) < 0.4f ? 0.0f : rng.uniform(0.0f, 5.0f);
      ve = v == 0.0f ? 0.0f : rng.uniform(-3.0f, 5.0f);
      const float u = rng.uniform(0.0f, 1.0f);
      ov = u < 0.08f ? EscOverride::FORCED_BRAKE : (u < 0.12f ? EscOverride::CUT : EscOverride::NONE);
    }
    const EscOutput o = r.esc.step(t_q, v, ve, ov, r.dt);
    if ((prev == APEX_FWD && o.mode == APEX_REV) || (prev == APEX_REV && o.mode == APEX_FWD)) ++bad;
    if (o.mode == APEX_REV) ++revs;
    if (o.mode == APEX_FWD) ++fwds;
    CHECK(o.duty >= 0.0f && o.duty <= 1.0f);
    prev = o.mode;
  }
  CHECK_EQ(bad, 0);
  CHECK(revs > 1000 && fwds > 1000);  // the fuzz actually exercised both directions
}

// ===================================================================== current limit
namespace {
const float kV = 8.0f;
const float kVhi = 12.0f;  // a pack whose stall current V / R exceeds the 60 A peak (so the limits bind)
// fixed motor current regardless of duty (sensing tests): the shunt averages i x duty in drive, 0 in
// brake/coast (DRV8701 SO, SLVSCX5B 7.3.4)
CurrentLimitOut cl_run(CurrentLimiter& c, uint8_t mode, float duty, float i_motor, float w, int n, bool plug = false,
                       bool snsout = false, float i_target = 0.0f) {
  CurrentLimitOut o{};
  float applied = 0.0f;
  uint8_t applied_mode = APEX_COAST;
  for (int k = 0; k < n; ++k) {
    const bool drv = applied_mode == APEX_FWD || applied_mode == APEX_REV;
    const float i_sense = drv ? i_motor * applied : 0.0f;
    o = c.step(mode, plug, duty, i_sense, w, kV, snsout, i_target, P::kControlDtS);
    applied = o.duty;
    applied_mode = mode;
  }
  return o;
}
// quasi-static brushed motor in the loop (drive): i = max(0, (V d - E) / R_true), E = Ke w
struct DrivePlant {
  float v = kVhi;
  float r_true = P::kDriveResistanceOhm;
  float w = 500.0f;
  float applied = 0.0f;
  bool drove = false;
  float i() const { return std::fmax(0.0f, (v * applied - P::kMotorKeVsPerRad * w) / r_true); }
  CurrentLimitOut step(CurrentLimiter& c, float duty_req, float i_target = 0.0f, bool snsout = false) {
    const float i_sense = drove ? i() * applied : 0.0f;
    const CurrentLimitOut o = c.step(APEX_FWD, false, duty_req, i_sense, w, v, snsout, i_target, P::kControlDtS);
    applied = o.duty;
    drove = true;
    return o;
  }
};
void spend_budget(CurrentLimiter& c) {
  DrivePlant p;
  for (int k = 0; k < static_cast<int>(P::kPeakTimeS / P::kControlDtS) + 300; ++k) p.step(c, 1.0f);
}
}  // namespace

TEST(current_limit_model_cap_without_measurement) {
  CurrentLimiter c;
  c.reset();
  const float r = P::kDriveResistanceOhm;
  // first drive step (nothing measured yet): model feed-forward d = (I R + Ke w) / V. On 2S at 8 V the
  // stall current V / R is ~56 A, below the 60 A peak: the cap is then 1
  CurrentLimitOut o = cl_run(c, APEX_FWD, 1.0f, 0.0f, 0.0f, 1);
  CHECK_NEAR(o.duty, std::fmin(1.0, P::kPeakCurrentA * r / kV), 1e-5);
  CHECK_NEAR(o.i_limit, P::kPeakCurrentA, 0);
  // spend the I^2t budget, coast one step, drive again: the continuous limit binds, d = (I_c R + Ke w) / V
  spend_budget(c);
  cl_run(c, APEX_COAST, 0.0f, 0.0f, 0.0f, 1);
  o = c.step(APEX_FWD, false, 1.0f, 0.0f, 0.0f, kV, false, 0.0f, P::kControlDtS);
  CHECK(o.budget_spent);
  CHECK_NEAR(o.i_limit, P::kCurrentLimitA, 0);
  CHECK_NEAR(o.duty, P::kCurrentLimitA * r / kV, 1e-5);
  CHECK(o.limiting);
  cl_run(c, APEX_COAST, 0.0f, 0.0f, 0.0f, 1);
  const float w = 300.0f;
  o = c.step(APEX_FWD, false, 1.0f, 0.0f, w, kV, false, 0.0f, P::kControlDtS);
  CHECK_NEAR(o.duty, (P::kCurrentLimitA * r + P::kMotorKeVsPerRad * w) / kV, 1e-5);
  // part throttle below the cap passes untouched
  c.reset();
  o = cl_run(c, APEX_FWD, 0.2f, 10.0f, 1500.0f, 50);
  CHECK_NEAR(o.duty, 0.2, 1e-6);
  CHECK(!o.limiting);
  // coast -> 0
  o = cl_run(c, APEX_COAST, 0.7f, 0.0f, 1500.0f, 1);
  CHECK_NEAR(o.duty, 0.0, 0);
}

TEST(current_limit_feedback_converges_despite_resistance_error) {
  // the plant's resistance is 40 % above the model: the feed-forward alone would settle at I R / R_true,
  // the measured-current loop converges to the limit (rate 1 - g, E unknown to it)
  CurrentLimiter c;
  c.reset();
  DrivePlant p;
  p.r_true = 1.4f * P::kDriveResistanceOhm;
  CurrentLimitOut o{};
  for (int k = 0; k < 200; ++k) o = p.step(c, 1.0f, 20.0f);  // traction-control target 20 A
  CHECK_NEAR(o.i_limit, 20.0, 0);
  CHECK_NEAR(p.i(), 20.0, 0.2);
  CHECK_NEAR(o.i_motor, 20.0, 0.3);
  CHECK(o.limiting);
  // a target above the peak is clipped to the peak
  c.reset();
  DrivePlant p2;
  for (int k = 0; k < 200; ++k) o = p2.step(c, 1.0f, 500.0f);
  CHECK_NEAR(o.i_limit, P::kPeakCurrentA, 0);
  CHECK(p2.i() <= P::kPeakCurrentA * 1.01f);
  CHECK(p2.i() >= P::kPeakCurrentA * 0.97f);
}

TEST(current_limit_back_emf_observer) {
  CurrentLimiter c;
  c.reset();
  DrivePlant p;
  p.v = kV;
  p.w = 800.0f;  // E = 3.47 V
  CurrentLimitOut o{};
  for (int k = 0; k < 100; ++k) o = p.step(c, 0.6f);
  CHECK(o.bemf_valid);
  CHECK_NEAR(o.e_bemf, P::kMotorKeVsPerRad * p.w, 0.05);
  // no current (duty below the back-EMF ratio is caught by the regen floor) or tiny duty: not a measurement,
  // the hall back-EMF is reported instead
  c.reset();
  o = cl_run(c, APEX_FWD, 0.03f, 1.0f, 800.0f, 20);
  CHECK(!o.bemf_valid);
  CHECK_NEAR(o.e_bemf, P::kMotorKeVsPerRad * 800.0f, 1e-4);
}

TEST(current_limit_sense_divides_by_duty) {
  CurrentLimiter c;
  c.reset();
  // 20 A motor current at 50 % duty reads 10 A average on the shunt; estimate must say 20 A
  CurrentLimitOut o = cl_run(c, APEX_FWD, 0.5f, 20.0f, 2000.0f, 200);
  CHECK_NEAR(o.i_motor, 20.0, 0.05);
  // below min_sense_duty: model / floor path, no divide-by-tiny blow-up
  c.reset();
  o = cl_run(c, APEX_FWD, 0.02f, 5.0f, 0.0f, 200);
  CHECK(o.i_motor >= 0.0f && o.i_motor < 10.0f);
}

TEST(current_limit_i2t_budget) {
  CurrentLimiter c;
  c.reset();
  DrivePlant p;  // 12 V: stall 83 A, the loop holds the peak
  const int n_peak = static_cast<int>(P::kPeakTimeS / P::kControlDtS);
  CurrentLimitOut o{};
  for (int k = 0; k < n_peak - 50; ++k) o = p.step(c, 1.0f);
  CHECK(!o.budget_spent);
  CHECK_NEAR(o.i_limit, P::kPeakCurrentA, 0);
  // held at the peak, or just under kHwChopMargin x I_chop when the DRV8701 chop current is below the peak (the
  // chop inference stops rises there). parts.yaml now sets the chop above the peak (80.4 A nominal), so the
  // peak binds; the min() keeps the check valid for either board revision.
  const float i_hold = std::fmin(P::kPeakCurrentA, P::kHwChopMargin * IO::kHwChopCurrentA);
  CHECK(p.i() >= i_hold - 0.5f && p.i() <= P::kPeakCurrentA * 1.01f);
  for (int k = 0; k < 200; ++k) o = p.step(c, 1.0f);
  CHECK(o.budget_spent);
  CHECK_NEAR(o.i_limit, P::kCurrentLimitA, 0);
  CHECK_NEAR(o.budget, 0.0, 0.03);
  CHECK_NEAR(p.i(), P::kCurrentLimitA, 0.5);
  // held at the continuous limit it does not recover
  for (int k = 0; k < 1000; ++k) o = p.step(c, 1.0f);
  CHECK(o.budget_spent);
  // refill rate at 0 A is I_cont^2 per second against (I_pk^2 - I_cont^2) peak_time_s of capacity
  const float t_refill = P::kBudgetRecoverFrac * (P::kPeakCurrentA * P::kPeakCurrentA - P::kCurrentLimitA * P::kCurrentLimitA) *
                         P::kPeakTimeS / (P::kCurrentLimitA * P::kCurrentLimitA);
  o = cl_run(c, APEX_COAST, 0.0f, 0.0f, 0.0f, static_cast<int>(t_refill / P::kControlDtS) + 10);
  CHECK(!o.budget_spent);
  CHECK(o.budget >= P::kBudgetRecoverFrac);
  CHECK_EQ(c.budget_fraction() >= P::kBudgetRecoverFrac, 1);
}

TEST(current_limit_rms_never_exceeds_continuous) {
  // stall plant at 12 V (i = V d / R up to 83 A): over 60 s the RMS current must stay within the continuous
  // rating plus the one-off budget spread over the window; the peak is never exceeded
  CurrentLimiter c;
  c.reset();
  DrivePlant p;
  p.w = 0.0f;
  double i2 = 0.0;
  const int n = static_cast<int>(60.0f / P::kControlDtS);
  float i_max = 0.0f;
  for (int k = 0; k < n; ++k) {
    p.step(c, 1.0f);
    const float i_next = p.i();
    i2 += static_cast<double>(i_next) * i_next;
    if (i_next > i_max) i_max = i_next;
  }
  const double rms = std::sqrt(i2 / n);
  const double budget = (P::kPeakCurrentA * P::kPeakCurrentA - P::kCurrentLimitA * P::kCurrentLimitA) * P::kPeakTimeS;
  CHECK(rms <= std::sqrt(P::kCurrentLimitA * P::kCurrentLimitA + budget / 60.0) + 0.5);
  CHECK(i_max <= P::kPeakCurrentA * 1.02f);
}

TEST(current_limit_short_brake_cap) {
  CurrentLimiter c;
  c.reset();
  const float r = P::kDriveResistanceOhm;
  const float w = 2500.0f;  // E = 10.85 V: full short-brake would draw E / R = 75 A
  const float e = P::kMotorKeVsPerRad * w;
  CurrentLimitOut o = cl_run(c, APEX_BRAKE, 1.0f, 0.0f, w, 1);
  CHECK_NEAR(o.duty, P::kPeakCurrentA * P::kBrakeCurrentFrac * r / e, 1e-5);
  CHECK_NEAR(o.i_limit, P::kPeakCurrentA * P::kBrakeCurrentFrac, 1e-4);
  // slow: E small, the short brake cannot exceed the limit -> full duty allowed
  o = cl_run(c, APEX_BRAKE, 1.0f, 0.0f, 50.0f, 1);
  CHECK_NEAR(o.duty, 1.0, 1e-6);
  o = cl_run(c, APEX_BRAKE, 1.0f, 0.0f, 0.0f, 1);
  CHECK_NEAR(o.duty, 1.0, 1e-6);
  // brake current estimate is modelled: d E / R
  o = cl_run(c, APEX_BRAKE, 0.1f, 0.0f, w, 100);
  CHECK_NEAR(o.i_motor, 0.1 * e / r, 0.5);
}

TEST(current_limit_plug_brake) {
  const float r = P::kDriveResistanceOhm;
  CurrentLimiter c;
  c.reset();
  // model start d = (I R - E) / V, never above E / V (the plug fades out with the wheel and cannot reverse it)
  float w = 100.0f, e = P::kMotorKeVsPerRad * w;
  const float ia = P::kActiveBrakeCurrentA;
  CurrentLimitOut o = cl_run(c, APEX_REV, 1.0f, 0.0f, w, 1, true, false, ia);
  CHECK_NEAR(o.duty, std::fmin((ia * r - e) / kV, e / kV), 1e-5);
  CHECK_NEAR(o.i_limit, ia, 1e-5);
  // zero target = no plug current (anti-lock fully released): duty 0
  c.reset();
  o = cl_run(c, APEX_REV, 1.0f, 0.0f, w, 1, true, false, 0.0f);
  CHECK_NEAR(o.duty, 0.0, 0);
  // fast: the short-circuit current alone exceeds the target, plugging is not allowed at all
  c.reset();
  o = cl_run(c, APEX_REV, 1.0f, 0.0f, 5000.0f, 1, true, false, ia);
  CHECK_NEAR(o.duty, 0.0, 0);
  // feedback with the real plug current i = (V d + E) / R: the observer sees E, duty stays <= E / V
  c.reset();
  w = 300.0f;
  e = P::kMotorKeVsPerRad * w;
  const float big = P::kPeakCurrentA;  // brake limit binds
  float applied = 0.0f;
  bool drove = false;
  for (int k = 0; k < 50; ++k) {
    const float i = (kV * applied + e) / r;
    o = c.step(APEX_REV, true, 1.0f, drove ? i * applied : 0.0f, w, kV, false, big, P::kControlDtS);
    applied = o.duty;
    drove = true;
    CHECK(o.duty <= e / kV + 1e-6f);
  }
  CHECK(o.bemf_valid);
  CHECK_NEAR(o.e_bemf, e, 0.05);
  CHECK(o.duty > 0.08f);
  // the wheel stops (or reverses) under the plug: the measured back-EMF is ~0 -> plug ends (duty 0) and
  // stays ended, whatever the hall says, until the plug mode is left
  const float i_stopped = kV * applied / r;  // E = 0
  o = c.step(APEX_REV, true, 1.0f, i_stopped * applied, w, kV, false, big, P::kControlDtS);
  CHECK_NEAR(o.duty, 0.0, 0);
  o = c.step(APEX_REV, true, 1.0f, 0.0f, w, kV, false, big, P::kControlDtS);
  CHECK_NEAR(o.duty, 0.0, 0);
  c.step(APEX_BRAKE, false, 1.0f, 0.0f, w, kV, false, 0.0f, P::kControlDtS);
  o = c.step(APEX_REV, true, 1.0f, 0.0f, w, kV, false, big, P::kControlDtS);
  CHECK(o.duty > 0.0f);
}

TEST(current_limit_regen_floor) {
  // spent budget (30 A) and a fast motor (E = 10.9 V at 2500 rad/s): a drive duty of 0 would short-brake
  // at E / R = 75 A through the unmeasured slow-decay path; the floor keeps it at the brake limit
  CurrentLimiter c;
  c.reset();
  spend_budget(c);
  const float w = 2500.0f, e = P::kMotorKeVsPerRad * w;
  CurrentLimitOut o = c.step(APEX_FWD, false, 0.0f, 0.0f, w, kV, false, 0.0f, P::kControlDtS);
  const float floor_d = (e - P::kCurrentLimitA * P::kBrakeCurrentFrac * P::kDriveResistanceOhm) / kV;
  CHECK_NEAR(o.duty, floor_d, 1e-5);
  CHECK(o.limiting);
  // slow: no floor
  o = c.step(APEX_FWD, false, 0.0f, 0.0f, 100.0f, kV, false, 0.0f, P::kControlDtS);
  CHECK_NEAR(o.duty, 0.0, 0);
}

TEST(current_limit_hw_chop) {
  CurrentLimiter c;
  c.reset();
  DrivePlant p;
  CurrentLimitOut o{};
  for (int k = 0; k < 100; ++k) o = p.step(c, 1.0f, 20.0f);
  // SNSOUT asserted: the hardware is chopping -> flag; the cap may not rise (more duty would not act) ...
  const float before = o.duty;
  o = p.step(c, 1.0f, 50.0f, true);
  CHECK(o.hw_chop);
  CHECK_NEAR(o.duty, before, 1e-6);
  // ... but it still falls when the firmware limit asks for less
  o = p.step(c, 1.0f, 5.0f, true);
  CHECK(o.duty < before);
  // current at the chop threshold also flags it, without SNSOUT. The shunt reads a fixed average that implies the
  // chop current at the first duty; the loop backs the duty off (the firmware limit may be below the chop
  // current), which only raises the implied current, so the flag must come up within a few steps.
  CurrentLimiter c2;
  c2.reset();
  bool flagged = false;
  o = cl_run(c2, APEX_FWD, 0.5f, 0.0f, 0.0f, 1);
  const float i_sense_chop = IO::kHwChopCurrentA * o.duty;
  for (int k = 0; k < 20 && !flagged; ++k) {
    o = c2.step(APEX_FWD, false, 0.5f, i_sense_chop, 0.0f, kV, false, 0.0f, P::kControlDtS);
    flagged = o.hw_chop;
  }
  CHECK(flagged);
  // firmware never asks for more than the hardware chop current
  CHECK(o.i_limit <= IO::kHwChopCurrentA);
}

// ===================================================================== hall speed
TEST(hall_constant_speed_exact) {
  HallSpeed h;
  const uint32_t t0 = 1000;
  h.reset(0, t0);
  const float v = 5.0f;
  const float edge_dt = P::kHallMetresPerEdge / v;
  uint32_t count = 0, last_edge = t0;
  double t_next = edge_dt;
  float out = 0.0f;
  for (int k = 1; k <= 500; ++k) {
    const double t = k * P::kControlDtS;
    while (t_next <= t) {
      ++count;
      last_edge = t0 + static_cast<uint32_t>(t_next * 1e6 + 0.5);
      t_next += edge_dt;
    }
    out = h.update(count, last_edge, t0 + static_cast<uint32_t>(t * 1e6));
  }
  CHECK_NEAR(out, v, 0.01);
  CHECK_NEAR(h.spur_rad_s(), v / P::kWheelSpeedPerSpurRadS, 1.0);
}

TEST(hall_wraparound_and_decay) {
  HallSpeed h;
  const uint32_t t0 = 0xFFFF0000u;  // ~65 ms before the microsecond clock wraps
  const uint32_t c0 = 0xFFFFFFF0u;  // edge counter wraps too
  h.reset(c0, t0);
  const float v = 3.0f;
  const uint32_t edge_us = static_cast<uint32_t>(P::kHallMetresPerEdge / v * 1e6f);
  uint32_t count = c0, last_edge = t0, t = t0;
  float out = 0.0f;
  for (int k = 0; k < 100; ++k) {  // 100 edges across both wraps
    t += edge_us;
    ++count;
    last_edge = t;
    out = h.update(count, last_edge, t);
  }
  CHECK_NEAR(out, v, 0.02);
  CHECK(!h.decaying());
  // the period is the mean speed over the last span: its age at the edge is half the span
  CHECK_NEAR(h.age_s(t), 0.5 * edge_us * 1e-6, 2e-6);
  CHECK_NEAR(h.age_s(t + 1000), 0.5 * edge_us * 1e-6 + 1e-3, 2e-6);
  // wheel stops: speed decays no slower than one edge per elapsed time (only an upper bound), then 0
  const uint32_t t_stop = t;
  out = h.update(count, last_edge, t_stop + 4 * edge_us);
  CHECK(out <= P::kHallMetresPerEdge / (4 * edge_us * 1e-6f) + 1e-4f);
  CHECK(h.decaying());
  out = h.update(count, last_edge, t_stop + s_to_us(P::kHallTimeoutS) + 1);
  CHECK_NEAR(out, 0.0, 0);
  CHECK(!h.decaying());
  CHECK_NEAR(h.age_s(t_stop + s_to_us(P::kHallTimeoutS) + 1), 0.0, 0);
  // a single edge after standstill gives no speed yet (no period), the next one does
  CHECK(h.valid());  // stopped is a valid 0
  out = h.update(count + 1, t_stop + 1000000, t_stop + 1000000);
  CHECK_NEAR(out, 0.0, 0);
  CHECK(!h.valid());  // turning, speed unknown
  out = h.update(count + 2, t_stop + 1000000 + edge_us, t_stop + 1000000 + edge_us);
  CHECK_NEAR(out, v, 0.02);
  CHECK(h.valid());
}

TEST(hall_window_groups_fast_edges) {
  HallSpeed h;
  h.reset(0, 0);
  // two edges 1 ms apart (< window): the second is held until the window is covered
  float out = h.update(1, 1000, 1000);
  out = h.update(2, 2000, 2000);
  CHECK_NEAR(out, 0.0, 0);
  out = h.update(4, 5000, 5000);  // 3 edges in 4 ms since the reference edge
  CHECK_NEAR(out, 3 * P::kHallMetresPerEdge / 0.004f, 0.05);
}

// ===================================================================== hall + back-EMF fusion
TEST(wheel_fusion_hall_only_without_bemf) {
  WheelFusion f;
  f.reset();
  WheelSpeed w = f.update(1.5f, true, 0.01f, 0.0f, false, P::kControlDtS, true);
  CHECK_NEAR(w.v, 1.5, 0);
  CHECK(w.valid && w.bound);
  CHECK_NEAR(w.age_s, 0.01, 1e-7);
  w = f.update(0.0f, false, 0.0f, 0.0f, false, P::kControlDtS);
  CHECK(!w.valid);
}

TEST(wheel_fusion_corrects_bemf_bias_with_delay_matching) {
  // back-EMF speed biased 10 % low (resistance error), hall exact but 20 ms old; the car accelerates.
  // The fused speed tracks the true speed now (not the old hall value) once the offset has settled.
  WheelFusion f;
  f.reset();
  const float dt = P::kControlDtS, age = 0.02f, a = 3.0f;
  WheelSpeed w{};
  float v = 1.0f;
  for (int k = 0; k < static_cast<int>(1.5f / dt); ++k) {
    v += a * dt;
    const float v_hall = v - a * age;  // what the old hall measurement says
    w = f.update(v_hall, true, age, 0.9f * v, true, dt);
  }
  CHECK(w.valid && !w.bound);
  CHECK_NEAR(w.age_s, 0.0, 0);
  // the residual is the bias change during the 0.15 s fusion lag (0.1 x a x tau): far below the hall lag a x age
  CHECK_NEAR(w.v, v, 0.1 * a * P::kFusionTauS + 0.01);
  CHECK(std::fabs(w.v - v) < a * age);  // better than the raw (old) hall reading
}

// ===================================================================== speed estimator
namespace {
struct EstRig {
  SpeedEstimator e;
  float dt = P::kControlDtS;
  EstRig() { e.reset(); }
};
}  // namespace

TEST(estimator_tracks_constant_accel_rolling) {
  EstRig r;
  const float a = 2.0f;
  float v = 0.0f;
  SpeedEstimate o{};
  for (int k = 0; k < 1000; ++k) {  // 2 s, no slip: wheel = car
    v += a * r.dt;
    o = r.e.update(a, v, true, 0.0f, 1, true, false, true, r.dt);
  }
  CHECK_NEAR(o.v, v, 0.02);
  CHECK_NEAR(o.slip, 0.0, 0.01);
  CHECK(o.rolling);
}

TEST(estimator_learns_accel_bias) {
  EstRig r;
  const float bias = 0.4f;
  SpeedEstimate o{};
  for (int k = 0; k < 5000; ++k) o = r.e.update(bias, 3.0f, true, 0.0f, 1, false, false, true, r.dt);  // coasting at 3 m/s
  CHECK_NEAR(o.bias, bias, 0.02);
  CHECK_NEAR(o.v, 3.0, 0.01);
}

TEST(estimator_ignores_wheelspin_and_reports_slip) {
  EstRig r;
  const float a = 1.5f;
  float v = 1.0f;
  SpeedEstimate o{};
  for (int k = 0; k < 2000; ++k) o = r.e.update(0.0f, v, true, 0.0f, 1, false, false, true, r.dt);  // settle at 1 m/s
  // 1 s of hard launch with the rear wheel spinning 30 % faster than the car
  for (int k = 0; k < 500; ++k) {
    v += a * r.dt;
    o = r.e.update(a, 1.3f * v, true, 0.0f, 1, true, false, true, r.dt);
  }
  CHECK(!o.rolling);
  CHECK_NEAR(o.v, v, 0.1 * v);         // IMU integration, weak wheel pull: within 10 %
  CHECK_NEAR(o.slip, 0.3, 0.06);
}

TEST(estimator_drive_and_brake_bounds) {
  EstRig r;
  SpeedEstimate o{};
  for (int k = 0; k < 500; ++k) o = r.e.update(0.0f, 2.0f, true, 0.0f, 1, false, false, true, r.dt);
  // driving: the car cannot be faster than the driven wheel even if the IMU says so: the strong gain holds
  // the error at the steady state a / k_nonslip of the soft constraint
  for (int k = 0; k < 1000; ++k) o = r.e.update(5.0f, 2.0f, true, 0.0f, 1, true, false, true, r.dt);
  CHECK(o.v <= 2.0f + 5.0f / P::kWheelNonslipPerS + 0.05f);
  CHECK(o.rolling);
  // braking with a locked wheel while sliding: the car is not slower than the wheel, decelerates by the IMU
  r.e.reset();
  for (int k = 0; k < 500; ++k) o = r.e.update(0.0f, 2.0f, true, 0.0f, 1, false, false, true, r.dt);
  for (int k = 0; k < 100; ++k) o = r.e.update(-3.0f, 0.0f, true, 0.0f, 1, false, true, true, r.dt);
  CHECK_NEAR(o.v, 2.0 - 3.0 * 0.2, 0.15);
  CHECK(o.slip < -0.5f);
  // reverse: same with the sign flipped
  r.e.reset();
  for (int k = 0; k < 2000; ++k) o = r.e.update(0.0f, 1.5f, true, 0.0f, -1, false, false, true, r.dt);
  CHECK_NEAR(o.v, -1.5, 0.01);
  for (int k = 0; k < 1000; ++k) o = r.e.update(-5.0f, 1.5f, true, 0.0f, -1, true, false, true, r.dt);
  CHECK(o.v >= -1.5f - 5.0f / P::kWheelNonslipPerS - 0.05f);
  // reverse braking with the wheel locked: the car keeps sliding backwards, slowing by the IMU
  for (int k = 0; k < 2000; ++k) o = r.e.update(0.0f, 1.5f, true, 0.0f, -1, false, false, true, r.dt);
  for (int k = 0; k < 100; ++k) o = r.e.update(3.0f, 0.0f, true, 0.0f, -1, false, true, true, r.dt);
  CHECK_NEAR(o.v, -1.5 + 3.0 * 0.2, 0.15);
  CHECK(o.slip * -1.0f < -0.5f);
  // braked wheel faster than the car is impossible: strong correction
  for (int k = 0; k < 1000; ++k) o = r.e.update(0.0f, 2.0f, true, 0.0f, 1, false, true, true, r.dt);
  CHECK_NEAR(o.v, 2.0, 0.01);
}

TEST(estimator_zero_velocity_update) {
  EstRig r;
  SpeedEstimate o{};
  // wheel still, accelerometer reads a small uncorrected offset: without ZUPT v would drift
  for (int k = 0; k < 1000; ++k) o = r.e.update(0.3f, 0.0f, true, 0.0f, 1, true, false, true, r.dt);
  CHECK_NEAR(o.v, 0.0, 1e-6);
}

TEST(estimator_wheel_not_yet_measured) {
  EstRig r;
  // first hall edge after standstill: no wheel speed yet -> IMU integration only, no clamp, slip 0
  SpeedEstimate o{};
  for (int k = 0; k < 50; ++k) o = r.e.update(4.0f, 0.0f, false, 0.0f, 1, true, false, true, r.dt);
  CHECK_NEAR(o.v, 4.0 * 50 * r.dt, 1e-4);
  CHECK_NEAR(o.slip, 0.0, 0);
  CHECK(!o.rolling);
  r.e.reset();
  o = r.e.update(4.0f, 0.0f, false, 0.0f, 1, true, false, false, r.dt);  // and without IMU: hold
  CHECK_NEAR(o.v, 0.0, 0);
}

TEST(estimator_without_imu_uses_wheel) {
  EstRig r;
  SpeedEstimate o = r.e.update(9.0f, 2.5f, true, 0.0f, 1, true, false, false, r.dt);
  CHECK_NEAR(o.v, 2.5, 1e-6);
  CHECK(o.rolling);
  CHECK_NEAR(slip_ratio(1.1f, 1.0f, 0.5f), 0.1, 1e-6);
  CHECK_NEAR(slip_ratio(0.5f, 0.0f, 0.5f), 1.0, 1e-6);
}

TEST(estimator_braking_prediction_never_speeds_up) {
  // braking, hall reading old (no strong trust) and the accelerometer reads +0.5 m/s^2 (bias error): the
  // estimate must not climb, though an equal coasting run does integrate the offset
  const float dt = P::kControlDtS;
  SpeedEstimator e, c;
  e.reset();
  c.reset();
  SpeedEstimate o{}, oc{};
  for (int k = 0; k < 3000; ++k) {
    o = e.update(0.0f, 0.5f, true, 0.0f, 1, false, false, true, dt);
    oc = c.update(0.0f, 0.5f, true, 0.0f, 1, false, false, true, dt);
  }
  const float v0 = o.v;
  for (int k = 0; k < 100; ++k) o = e.update(0.5f, 0.5f, true, 0.1f, 1, false, true, true, dt);
  CHECK(o.v <= v0 + 0.01f);
  for (int k = 0; k < 100; ++k) oc = c.update(0.5f, 0.5f, true, 0.1f, 1, false, false, true, dt, true);
  CHECK(oc.v > v0 + 0.05f);
}

TEST(estimator_hall_bound_never_pulls_up) {
  // braked to a stop: the hall 1/T decay still says 0.3 m/s (only an upper bound). It must not drag the
  // estimate up through the "slower than the braked wheel" rule; a bound below the estimate still pulls down.
  SpeedEstimator e;
  e.reset();
  const float dt = P::kControlDtS;
  SpeedEstimate o{};
  for (int k = 0; k < 3000; ++k) o = e.update(0.0f, 0.5f, true, 0.0f, 1, false, false, true, dt);
  CHECK_NEAR(o.v, 0.5, 0.01);
  for (int k = 0; k < 100; ++k) o = e.update(0.0f, 0.8f, true, 0.0f, 1, false, true, true, dt, true);
  CHECK_NEAR(o.v, 0.5, 0.02);
  SpeedEstimator e2;
  e2.reset();
  for (int k = 0; k < 3000; ++k) o = e2.update(0.0f, 0.5f, true, 0.0f, 1, false, false, true, dt);
  for (int k = 0; k < 300; ++k) o = e2.update(0.0f, 0.8f, true, 0.0f, 1, false, true, true, dt, false);
  CHECK(o.v > 0.75f);  // a real measurement does pull it up
  // coasting, bound below the estimate: it pulls down with the rolling gain
  for (int k = 0; k < 500; ++k) o = e.update(0.0f, 0.3f, true, 0.0f, 1, false, false, true, dt, true);
  CHECK(o.v < 0.32f);
}

// ===================================================================== traction control
TEST(traction_no_slip_no_cut) {
  TractionControl tc;
  tc.reset();
  for (int k = 0; k < 100; ++k) CHECK_NEAR(tc.step(0.05f, true, false, true, P::kControlDtS), 1.0, 0);
  CHECK(!tc.active());
}

TEST(traction_cuts_and_releases_at_bounded_rate) {
  TractionControl tc;
  tc.reset();
  const float dt = P::kControlDtS;
  float s = tc.step(0.5f, true, false, true, dt);
  const float err = 0.5f - P::kTractionSlipTarget;
  CHECK_NEAR(s, 1.0 - P::kTractionKp * err - P::kTractionKiPerS * err * dt, 1e-5);
  for (int k = 0; k < 50; ++k) s = tc.step(0.5f, true, false, true, dt);
  CHECK(s < 0.2f);
  CHECK(tc.active());
  // slip gone: the cut releases no faster than release_rate
  const float s0 = s;
  s = tc.step(0.0f, true, false, true, dt);
  CHECK(s <= s0 + P::kTractionReleaseRatePerS * dt + 1e-6f);
  for (int k = 0; k < 2000; ++k) s = tc.step(0.0f, true, false, true, dt);
  CHECK_NEAR(s, 1.0, 1e-6);
}

TEST(traction_brake_antilock_and_disable) {
  TractionControl tc;
  tc.reset();
  float s = 1.0f;
  for (int k = 0; k < 50; ++k) s = tc.step(-0.6f, false, true, true, P::kControlDtS);  // rear locking
  CHECK(s < 1.0f);
  s = tc.step(0.9f, true, false, false, P::kControlDtS);  // disabled
  CHECK_NEAR(s, 1.0, 0);
  s = tc.step(0.9f, false, false, true, P::kControlDtS);  // no torque applied
  CHECK_NEAR(s, 1.0, 0);
  CHECK_NEAR(tc.scale(), 1.0, 0);
}

TEST(traction_closed_loop_holds_target_slip) {
  // analytic wheel: with drive scale u the free wheel spins up to v (1 + 0.8 u) (slip 0.8 at full),
  // first-order with 30 ms time constant; the car is held at 2 m/s. The loop must settle at the target.
  TractionControl tc;
  tc.reset();
  const float dt = P::kControlDtS, v = 2.0f, tau = 0.03f;
  float vw = v, u = 1.0f;
  for (int k = 0; k < 3000; ++k) {
    const float vw_ss = v * (1.0f + 0.8f * u);
    vw += (vw_ss - vw) * dt / tau;
    u = tc.step((vw - v) / v, true, false, true, dt);
  }
  CHECK_NEAR((vw - v) / v, P::kTractionSlipTarget, 0.01);
}

// ===================================================================== yaw stability
TEST(yaw_reference_bicycle_and_saturation) {
  // linear range: r = v delta / (L + K v^2)
  const float v = 2.0f, d = 0.1f;
  CHECK_NEAR(yaw_rate_reference(v, d, P::kMuNominal), v * d / (P::kWheelbaseM + P::kUndersteerGradient * v * v), 1e-5);
  CHECK_NEAR(yaw_rate_reference(v, -d, P::kMuNominal), -v * d / (P::kWheelbaseM + P::kUndersteerGradient * v * v), 1e-5);
  // saturation at mu g / v
  CHECK_NEAR(yaw_rate_reference(8.0f, 0.4f, 0.9f), 0.9 * P::kGravity / 8.0, 1e-5);
  CHECK_NEAR(yaw_rate_reference(0.0f, 0.4f, 0.9f), 0.0, 0);
}

TEST(yaw_acts_only_on_excess) {
  YawControl y;
  y.reset();
  const float v = 4.0f, d = 0.1f, dt = P::kControlDtS;
  const float r_ref = yaw_rate_reference(v, d, P::kMuNominal);
  // understeer (yaw below reference) and small overshoot inside the deadband: no action
  YawOut o = y.step(v, d, 0.5f * r_ref, true, dt);
  CHECK_NEAR(o.steer_corr, 0.0, 0);
  CHECK_NEAR(o.throttle_scale, 1.0, 0);
  CHECK(!y.active());
  o = y.step(v, d, r_ref + 0.5f * P::kYawDeadbandRadS, true, dt);
  CHECK_NEAR(o.steer_corr, 0.0, 0);
  // oversteer: counter-steer right (negative) = -gain * excess, throttle cut
  const float exc = 0.3f;
  o = y.step(v, d, r_ref + P::kYawDeadbandRadS + exc, true, dt);
  CHECK(y.active());
  CHECK_NEAR(o.excess, exc, 1e-5);
  CHECK_NEAR(o.steer_corr, -P::kYawGain * exc, 1e-5);
  CHECK_NEAR(o.throttle_scale, 1.0 - P::kYawThrottleCutPerRadS * exc, 1e-5);
  // yaw opposite to the reference (spinning the wrong way): counter-steer left
  o = y.step(v, d, -0.6f, true, dt);
  CHECK(o.steer_corr > 0.0f);
  // big excess: counter-steer limited, throttle fully cut
  o = y.step(v, d, 10.0f, true, dt);
  CHECK_NEAR(o.steer_corr, -P::kYawMaxCountersteerFrac * P::kMaxRoadWheelRad, 1e-6);
  CHECK_NEAR(o.throttle_scale, 0.0, 0);
  // reversing: counter-steer sign flips with the direction of travel
  o = y.step(-v, d, 10.0f, true, dt);
  CHECK(o.steer_corr > 0.0f);
  // slow or disabled: nothing
  o = y.step(0.5f * P::kYawMinSpeedMps, d, 10.0f, true, dt);
  CHECK_NEAR(o.steer_corr, 0.0, 0);
  o = y.step(v, d, 10.0f, false, dt);
  CHECK_NEAR(o.steer_corr, 0.0, 0);
}

// ===================================================================== sensors
TEST(sensors_conversions) {
  // battery: counts -> pin volts -> divider
  const uint16_t c = test::counts_for_vbatt(8.0f);
  CHECK_NEAR(vbatt_from_adc(c), 8.0, IO::kAdcFullScaleV / IO::kAdcMaxCounts * IO::kVbattDividerGain);
  // motor current: 0 A sits at V_OFF, 50 A at V_OFF + 50 x 20 mV
  CHECK_NEAR(imotor_from_adc(test::counts_for_volts(IO::kImotorSoOffsetV)), 0.0, 0.05);
  CHECK_NEAR(imotor_from_adc(test::counts_for_imotor(50.0f)), 50.0, 0.05);
  CHECK_NEAR(imotor_from_adc(0), 0.0, 0);  // below the offset clamps at 0
  // NTC: R = R0 at T0 -> 25 C; the Beta equation at a second point
  CHECK_NEAR(ntc_celsius_from_adc(test::counts_for_temp(25.0f)), 25.0, 0.1);
  CHECK_NEAR(ntc_celsius_from_adc(test::counts_for_temp(90.0f)), 90.0, 0.3);
  const float r_ntc = 0.5f * IO::kNtcR0Ohm;  // analytic: 1/T = 1/T0 + ln(0.5)/B
  const float v_pin = IO::kNtcSupplyV * r_ntc / (r_ntc + IO::kNtcPullupOhm);
  const double t_expect = 1.0 / (1.0 / IO::kNtcT0K + std::log(0.5) / IO::kNtcBetaK) - 273.15;
  CHECK_NEAR(ntc_celsius_from_adc(test::counts_for_volts(v_pin)), t_expect, 0.3);
  // extreme counts stay finite
  CHECK(std::isfinite(ntc_celsius_from_adc(0)));
  CHECK(std::isfinite(ntc_celsius_from_adc(IO::kAdcMaxCounts)));
}

TEST(sensors_range_checks) {
  CHECK(adc_rail(0));
  CHECK(adc_rail(IO::kAdcMaxCounts));
  CHECK(!adc_rail(2000));
  SensorValues s = convert_sensors(test::counts_for_vbatt(8.0f), test::counts_for_imotor(0.0f),
                                   test::counts_for_temp(25.0f), test::counts_for_temp(25.0f));
  CHECK(!s.vbatt_bad && !s.imotor_bad && !s.ntc_mosfet_bad && !s.ntc_motor_bad);
  s = convert_sensors(0, IO::kAdcMaxCounts, 0, IO::kAdcMaxCounts);
  CHECK(s.vbatt_bad && s.imotor_bad && s.ntc_mosfet_bad && s.ntc_motor_bad);
  // a plausible ADC reading that is not a pack (2 V) is also a battery-sense fault
  s = convert_sensors(test::counts_for_vbatt(2.0f), test::counts_for_imotor(0.0f), test::counts_for_temp(25.0f),
                      test::counts_for_temp(25.0f));
  CHECK(s.vbatt_bad);
}

// ===================================================================== lights
TEST(lights_logic_all_paths) {
  const uint32_t on_phase = 0, off_phase = s_to_us(0.5f / P::kBlinkHz) + 1;
  LightsOut l = lights_logic(APEX_DISARMED, APEX_ESC_NEUTRAL, APEX_COAST, 0.0f, false, on_phase);
  CHECK_EQ(l.bits, 0);
  CHECK_NEAR(l.tail_duty, 0.0, 0);
  l = lights_logic(APEX_ARMED, APEX_ESC_DRIVE_FWD, APEX_FWD, 0.0f, false, on_phase);
  CHECK_EQ(l.bits, APEX_LIGHT_HEAD | APEX_LIGHT_TAIL);
  CHECK_NEAR(l.tail_duty, P::kTailDim, 0);
  l = lights_logic(APEX_ARMED, APEX_ESC_BRAKING, APEX_BRAKE, 0.0f, false, on_phase);
  CHECK(l.bits & APEX_LIGHT_BRAKE);
  CHECK_NEAR(l.tail_duty, 1.0, 0);
  l = lights_logic(APEX_ARMED, APEX_ESC_DRIVE_REV, APEX_REV, 0.0f, false, on_phase);
  CHECK(l.bits & APEX_LIGHT_REVERSE);
  CHECK(!(l.bits & APEX_LIGHT_BRAKE));
  l = lights_logic(APEX_ARMED, APEX_ESC_DRIVE_FWD, APEX_FWD, 0.8f, false, on_phase);  // + steer = left
  CHECK(l.bits & APEX_LIGHT_IND_LEFT);
  CHECK(!(l.bits & APEX_LIGHT_IND_RIGHT));
  l = lights_logic(APEX_ARMED, APEX_ESC_DRIVE_FWD, APEX_FWD, 0.8f, false, off_phase);
  CHECK(!(l.bits & APEX_LIGHT_IND_LEFT));  // blink off phase
  l = lights_logic(APEX_ARMED, APEX_ESC_DRIVE_FWD, APEX_FWD, -0.8f, false, on_phase);
  CHECK(l.bits & APEX_LIGHT_IND_RIGHT);
  l = lights_logic(APEX_FAILSAFE, APEX_ESC_FORCED_BRAKE, APEX_BRAKE, 0.0f, false, on_phase);
  CHECK((l.bits & APEX_LIGHT_IND_LEFT) && (l.bits & APEX_LIGHT_IND_RIGHT) && (l.bits & APEX_LIGHT_BRAKE));
  l = lights_logic(APEX_CUTOFF, APEX_ESC_CUT, APEX_COAST, 0.0f, false, on_phase);
  CHECK((l.bits & APEX_LIGHT_IND_LEFT) && !(l.bits & APEX_LIGHT_HEAD));
  l = lights_logic(APEX_ARMED, APEX_ESC_CUT, APEX_COAST, 0.0f, true, on_phase);
  CHECK((l.bits & APEX_LIGHT_IND_LEFT) && (l.bits & APEX_LIGHT_IND_RIGHT));
}

// ===================================================================== steering output
TEST(servo_mapping) {
  CHECK_NEAR(servo_rad_from_road_wheel(0.0f), 0.0, 1e-7);
  CHECK_NEAR(servo_rad_from_road_wheel(P::kMaxRoadWheelRad), P::kServoTableServo[P::kServoTableN - 1], 1e-6);
  CHECK_NEAR(servo_rad_from_road_wheel(-P::kMaxRoadWheelRad), P::kServoTableServo[0], 1e-6);
  CHECK_NEAR(servo_rad_from_road_wheel(2.0f), P::kServoTableServo[P::kServoTableN - 1], 0);  // end stop
  CHECK_NEAR(servo_rad_from_road_wheel(-2.0f), P::kServoTableServo[0], 0);
  // midway between table points interpolates linearly
  const float x = 0.5f * (P::kServoTableRoadWheel[12] + P::kServoTableRoadWheel[13]);
  CHECK_NEAR(servo_rad_from_road_wheel(x), 0.5 * (P::kServoTableServo[12] + P::kServoTableServo[13]), 1e-6);
  CHECK(servo_rad_from_road_wheel(0.1f) > 0.0f);  // + = left all the way through
  CHECK_NEAR(servo_pulse_us(0.0f), IO::kServoCentreUs, 0);
  CHECK_NEAR(servo_pulse_us(0.1f), IO::kServoCentreUs + 0.1 * IO::kServoUsPerRad, 1e-3);
  CHECK_NEAR(servo_pulse_us(10.0f), IO::kServoMaxUs, 0);
  CHECK_NEAR(servo_pulse_us(-10.0f), IO::kServoMinUs, 0);
  // full lock must fit inside the servo pulse range (else the end stops are never reached)
  CHECK(servo_pulse_us(P::kServoTableServo[P::kServoTableN - 1]) < IO::kServoMaxUs);
}
