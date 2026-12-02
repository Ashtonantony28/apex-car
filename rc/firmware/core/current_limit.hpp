// Motor current limit / current controller (docs/FIRMWARE.md "Current limit").
//  - Limit: peak_current_a while an I^2t budget lasts, current_limit_a (continuous) once it is spent.
//    Budget E integrates (i^2 - I_cont^2) dt, capacity (I_pk^2 - I_cont^2) * peak_time_s, so the long-run
//    RMS current can never exceed the continuous rating. A further target (traction control's torque
//    limit) can only lower it.
//  - Duty cap, drive: with a fresh measurement (drove last step at duty >= min_sense_duty) a discrete
//    current controller d_cap = d_prev + g R / V (I_lim - i_meas): for the quasi-static brushed motor
//    i = (V d - E) / R this converges geometrically (rate 1 - g) to d = (I_lim R + E) / V without knowing E.
//    Without a measurement, the model feed-forward d_cap = (I_lim R + Ke w_m) / V (w_m from the hall).
//  - Brake (short, both low sides, i ~ d E / R): d_cap = I_lim R / (Ke w_m); plug brake (drive against the
//    motion, i = (V d + E) / R): the same feedback loop on the measured current (it flows through the shunt),
//    model start d_cap = (I_plug R - Ke w_m) / V, always <= E / V so the plug fades out as the wheel
//    slows and cannot reverse it; a plug measurement with E ~ 0 ends the plug (short brake) until the mode
//    changes. I_plug = the caller's target (traction/anti-lock scaled; 0 = none). Regeneration floor in drive
//    d_min = (Ke w_m - I_brake R) / V (slow-decay drive below the back-EMF ratio brakes, unmeasured).
//  - Sensing (DRV8701 datasheet SLVSCX5B sec. 7.3.4): the SO amplifier only sees current while the bridge
//    drives; during slow decay it recirculates through the low sides. The averaged SO reading is therefore
//    ~ i_motor x duty (battery current) in drive and 0 in brake. Motor current = reading / duty in drive,
//    model E/R x duty in brake.
//  - Back-EMF observer: in drive with a measurement, E = V d - R i gives the motor speed every step
//    (w = E / Ke), far faster than the 2-magnet hall at low speed; used by the wheel-speed fusion.
//  - Hardware chopping awareness: the firmware limit never exceeds the DRV8701 chop current; SNSOUT (low while
//    the chopper acts, io_map MOT_SNSOUT) or a measured current at margin x I_chop flags it, and the feedback
//    cap then may fall but not rise (the hardware is in charge of the current, more duty would not act).
#pragma once
#include <stdint.h>

namespace apex {

struct CurrentLimitOut {
  float duty;          // limited duty
  float i_motor;       // A, motor current estimate used
  float i_limit;       // A, limit in force
  float budget;        // 0..1 remaining I^2t budget
  bool limiting;       // cap below request (or regen floor raised it)
  bool hw_chop;        // DRV8701 chopping detected
  bool budget_spent;
  bool bemf_valid;     // e_bemf is a measurement this step
  float e_bemf;        // V, |back-EMF| from V d - R i
};

class CurrentLimiter {
 public:
  void reset();
  // mode: apex_bridge_mode to apply; plug_brake: drive mode used against the motion; i_sense: averaged
  // shunt-amp current A; w_motor: |motor speed| rad/s (hall); vbatt: V; snsout: DRV8701 chopping;
  // i_target: extra current limit A (traction control in drive, the plug-brake current in plug), <= 0 none.
  CurrentLimitOut step(uint8_t mode, bool plug_brake, float duty_req, float i_sense, float w_motor, float vbatt,
                       bool snsout, float i_target, float dt);
  float budget_fraction() const;

 private:
  float energy_ = 0.0f;    // A^2 s used
  bool spent_ = false;
  float i_filt_ = 0.0f;
  float last_duty_ = 0.0f;
  uint8_t last_mode_ = 0;
  bool last_plug_ = false;
  bool plug_lockout_ = false;  // plug ended (wheel no longer turning forward) until the mode is left
};

}  // namespace apex
