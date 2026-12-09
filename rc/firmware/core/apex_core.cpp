#include "apex_core.hpp"

#include <stdio.h>

#include "apex_math.hpp"
#include "params.hpp"
#include "tunables.hpp"

namespace apex {

// piecewise-linear lookup in the generated linkage table (clamped at the end stops)
float servo_rad_from_road_wheel(float road_wheel_rad) {
  const float* x = params::kServoTableRoadWheel;
  const float* y = params::kServoTableServo;
  const int n = params::kServoTableN;
  if (road_wheel_rad <= x[0]) return y[0];
  if (road_wheel_rad >= x[n - 1]) return y[n - 1];
  int i = 0;
  while (i < n - 2 && road_wheel_rad > x[i + 1]) ++i;
  const float f = (road_wheel_rad - x[i]) / (x[i + 1] - x[i]);
  return y[i] + f * (y[i + 1] - y[i]);
}

float servo_pulse_us(float servo_rad) {
  return clampf(params::io::kServoCentreUs + servo_rad * params::io::kServoUsPerRad, params::io::kServoMinUs,
                params::io::kServoMaxUs);
}

void Controller::init(uint32_t now_us, uint32_t hall_count) {
  shaper_.reset();
  sup_.reset(now_us);
  hall_.reset(hall_count, now_us);
  fusion_.reset();
  est_.reset();
  esc_.reset();
  tc_.reset();
  yaw_.reset();
  ilim_.reset();
  last_us_ = now_us;
  first_ = true;
  applied_mode_ = APEX_COAST;
  applied_duty_ = 0.0f;
  applied_plug_ = false;
  i_motor_ = 0.0f;
  bemf_valid_ = false;
  e_bemf_ = 0.0f;
}

void Controller::step(const apex_inputs& in, apex_outputs& out) {
  // ---- time step (wrap-safe; a stalled loop never integrates a huge dt)
  float dt = params::kControlDtS;
  if (!first_) dt = clampf(us_to_s(elapsed_us(in.now_us, last_us_)), 0.0f, params::kMaxDtS);
  first_ = false;
  last_us_ = in.now_us;

  // ---- sense
  const SensorValues s = convert_sensors(in.adc_vbatt, in.adc_imotor, in.adc_ntc_mosfet, in.adc_ntc_motor);
  const float v_hall = hall_.update(in.hall_count, in.hall_last_edge_us, in.now_us);
  // back-EMF wheel speed from last step's current-controller measurement
  const float v_bemf = e_bemf_ / params::kMotorKeVsPerRad / params::kMotorPerSpur * params::kWheelSpeedPerSpurRadS;
  const WheelSpeed ws = fusion_.update(v_hall, hall_.valid(), hall_.age_s(in.now_us), v_bemf, bemf_valid_, dt,
                                       hall_.decaying());
  const float v_wheel = ws.v;
  ShapedInput sh = shaper_.step(in.throttle_trigger, in.brake_trigger, in.steer, dt);

  // ---- supervise
  SupervisorIn si;
  si.now_us = in.now_us;
  si.link_connected = in.link_connected != 0;
  si.link_last_rx_us = in.link_last_rx_us;
  si.throttle_neutral = sh.neutral;
  si.imu_ok = in.imu_ok != 0;
  si.imu_stamp_us = in.imu_stamp_us;
  si.ax = in.ax;
  si.ay = in.ay;
  si.gz = in.gz;
  si.driver_fault = in.driver_fault != 0;
  si.esc_stopped = esc_.stopped();
  const bool drove = applied_mode_ == APEX_FWD || applied_mode_ == APEX_REV;
  si.i_batt = drove ? i_motor_ * applied_duty_ : 0.0f;
  si.s = s;
  const SupervisorOut so = sup_.step(si, dt);
  if (!so.link_ok) {
    shaper_.force_neutral();
    sh.throttle = sh.steer = 0.0f;
  }

  // ---- estimate (torque sign from what the bridge applied last step: in slow-decay drive the motor only
  // drives while V d exceeds the back-EMF; below it, it brakes)
  const float e_prev = params::kMotorKeVsPerRad * v_wheel / params::kWheelSpeedPerSpurRadS * params::kMotorPerSpur;
  const bool motoring = s.vbatt * applied_duty_ > e_prev;
  const bool est_driving = drove && !applied_plug_ && motoring;
  const bool est_braking = (applied_mode_ == APEX_BRAKE && applied_duty_ > 0.0f) || applied_plug_ ||
                           (drove && !motoring && v_wheel > 0.0f);
  const SpeedEstimate e = est_.update(in.ax, v_wheel, ws.valid, ws.age_s, esc_.dir(), est_driving, est_braking,
                                       so.imu_usable, dt, ws.bound);

  // ---- ESC
  const float throttle = so.state == APEX_ARMED ? sh.throttle : 0.0f;
  const EscOutput eo = esc_.step(throttle, v_wheel, e.v, so.ov, dt);

  // ---- assists
  const float steer_in = so.centre_steering ? 0.0f : sh.steer;
  const float delta_cmd = steer_in * params::kMaxRoadWheelRad;
  const bool armed = so.state == APEX_ARMED;
  const YawOut yo = yaw_.step(e.v, delta_cmd, in.gz, in.yaw_enable && so.imu_usable && armed, dt);
  const bool plug = eo.state == APEX_ESC_ACTIVE_BRAKE;
  const bool driving_now = (eo.mode == APEX_FWD || eo.mode == APEX_REV) && !plug;
  const bool braking_now = (eo.mode == APEX_BRAKE || plug) && !eo.stopped;
  const float slip_dir = e.slip * static_cast<float>(eo.dir);
  const float tcs = tc_.step(slip_dir, driving_now, braking_now,
                             in.tc_enable && so.imu_usable && (armed || so.state == APEX_FAILSAFE), dt);

  // traction control limits drive TORQUE (a motor-current target for the current controller): duty is a
  // poor torque handle at low speed, where i = (V d - E) / R makes the current very sensitive to duty
  float duty = eo.duty;
  float i_tc = 0.0f;
  if (driving_now) {
    duty *= minf(so.derate, yo.throttle_scale);
    duty = minf(duty, tun(TUN_THROTTLE_LIMIT));  // runtime drive-duty ceiling (tunables.hpp); braking unaffected
    if (tc_.active()) i_tc = maxf(tcs * params::kPeakCurrentA, params::kTractionMinCurrentA);
  } else if (braking_now && !plug) {
    duty *= tcs;  // anti-lock; braking stays available under every derate
  }
  const float w_motor = v_wheel / params::kWheelSpeedPerSpurRadS * params::kMotorPerSpur;
  uint8_t bridge = eo.mode;
  bool plug_on = plug;
  if (plug) {
    i_tc = params::kActiveBrakeCurrentA * tcs;  // plug brake: traction-limited current, anti-lock scales it
    // while the short brake alone reaches that current (E / R >= i), use it with a partial duty: plugging
    // at duty 0 is a full short brake (slow decay) and would leave anti-lock no authority
    const float e_sb = params::kMotorKeVsPerRad * absf(w_motor);
    if (e_sb >= i_tc * params::kDriveResistanceOhm) {
      bridge = APEX_BRAKE;
      plug_on = false;
      duty = e_sb > 0.0f ? clampf(i_tc * params::kDriveResistanceOhm / e_sb, 0.0f, 1.0f) : 0.0f;
    }
  }

  // ---- current limit
  const CurrentLimitOut cl = ilim_.step(bridge, plug_on, duty, s.i_sense, w_motor, s.vbatt, in.hw_chop != 0, i_tc, dt);
  bemf_valid_ = cl.bemf_valid;
  e_bemf_ = cl.e_bemf;
  applied_mode_ = bridge;
  applied_duty_ = cl.duty;
  applied_plug_ = plug_on;
  i_motor_ = cl.i_motor;

  // ---- steering
  const float lim = params::kMaxRoadWheelRad;
  const float road_wheel = clampf(delta_cmd + yo.steer_corr, -lim, lim);
  const float servo = servo_rad_from_road_wheel(road_wheel);

  // ---- outputs
  uint32_t faults = so.faults;
  if (cl.limiting) faults |= APEX_F_CURRENT_LIMIT;
  if (cl.hw_chop) faults |= APEX_F_HW_CHOP;
  if (cl.budget_spent) faults |= APEX_F_I2T_SPENT;
  if (tc_.active()) faults |= APEX_F_TC_ACTIVE;
  if (yaw_.active()) faults |= APEX_F_YAW_ACTIVE;
  const bool hazard = (so.state == APEX_ARMED && so.derate <= 0.0f);
  const LightsOut lo = lights_logic(so.state, eo.state, bridge, steer_in, hazard, in.now_us);

  out.bridge_mode = bridge;
  out.state = so.state;
  out.esc_state = eo.state;
  out.lights = lo.bits;
  out.duty = cl.duty;
  out.servo_rad = servo;
  out.road_wheel_rad = road_wheel;
  out.servo_pulse_us = servo_pulse_us(servo);
  out.tail_duty = lo.tail_duty;
  out.faults = faults;
  out.v_wheel = v_wheel;
  out.v_est = e.v;
  out.slip_est = e.slip;
  out.accel_bias = e.bias;
  out.yaw_ref = yo.r_ref;
  out.yaw_excess = yo.excess;
  out.i_motor_est = cl.i_motor;
  out.i_limit = cl.i_limit;
  out.i2t_budget = cl.budget;
  out.vbatt = s.vbatt;
  out.vbatt_filt = so.vbatt_filt;
  out.t_mosfet_c = s.t_mosfet_c;
  out.t_motor_c = s.t_motor_c;
  out.derate = so.derate;
  out.tc_scale = tcs;
  out.yaw_scale = yo.throttle_scale;
  out.throttle_cmd = sh.throttle;
  out.steer_cmd = sh.steer;
}

const char* telemetry_csv_header() {
  return "t_us,state,esc,mode,duty,road_wheel,faults,v_wheel,v_est,slip,yaw_ref,yaw_exc,i_motor,i_lim,i2t,"
         "vbatt,vbatt_f,t_fet,t_mot,derate,tc,yaw";
}

int telemetry_csv(const apex_outputs& o, uint32_t now_us, char* buf, size_t n) {
  const int w = snprintf(buf, n,
                         "%lu,%u,%u,%u,%.3f,%.4f,0x%05lx,%.2f,%.2f,%.3f,%.3f,%.3f,%.1f,%.1f,%.2f,%.2f,%.2f,%.1f,%.1f,"
                         "%.2f,%.2f,%.2f",
                         static_cast<unsigned long>(now_us), static_cast<unsigned>(o.state),
                         static_cast<unsigned>(o.esc_state), static_cast<unsigned>(o.bridge_mode),
                         static_cast<double>(o.duty), static_cast<double>(o.road_wheel_rad),
                         static_cast<unsigned long>(o.faults), static_cast<double>(o.v_wheel),
                         static_cast<double>(o.v_est), static_cast<double>(o.slip_est),
                         static_cast<double>(o.yaw_ref), static_cast<double>(o.yaw_excess),
                         static_cast<double>(o.i_motor_est), static_cast<double>(o.i_limit),
                         static_cast<double>(o.i2t_budget), static_cast<double>(o.vbatt),
                         static_cast<double>(o.vbatt_filt), static_cast<double>(o.t_mosfet_c),
                         static_cast<double>(o.t_motor_c), static_cast<double>(o.derate),
                         static_cast<double>(o.tc_scale), static_cast<double>(o.yaw_scale));
  return (w > 0 && static_cast<size_t>(w) < n) ? w : 0;
}

}  // namespace apex
