// ESC state machine: a hobby brushed ESC made explicit (docs/FIRMWARE.md "ESC state machine").
//  - forward drive on +throttle;
//  - -throttle while rolling forward = brake (both low sides, DRV8701 slow decay), never reverse;
//  - reverse only once stopped AND the stick has come back through neutral;
//  - reverse -> forward brakes to a stop first, then drives forward (no neutral pass needed);
//  - optional drag brake at neutral while rolling;
//  - overrides from the supervisor: forced brake to a stop then coast (link loss), cut (coast).
// The bridge never goes FWD <-> REV in consecutive steps: one BRAKE step is inserted.
#pragma once
#include <stdint.h>

#include "apex_io.h"

namespace apex {

enum class EscOverride : uint8_t { NONE, FORCED_BRAKE, CUT };

struct EscOutput {
  uint8_t mode;    // apex_bridge_mode
  float duty;      // requested duty 0..1 before derates / current limit
  uint8_t state;   // apex_esc_state
  int8_t dir;      // last driven direction: +1 forward, -1 reverse
  bool stopped;
};

class Esc {
 public:
  void reset();
  // throttle: shaped -1..1; v_wheel: |rear wheel speed| m/s; v_est: estimated speed (signed);
  EscOutput step(float throttle, float v_wheel, float v_est, EscOverride ov, float dt);
  bool stopped() const { return stopped_; }
  int8_t dir() const { return dir_; }
  uint8_t last_mode() const { return last_mode_; }
  uint8_t state() const { return state_; }

 private:
  void update_stopped(float v_wheel, float v_est, float dt);
  uint8_t state_ = APEX_ESC_NEUTRAL;
  int8_t dir_ = 1;
  bool stopped_ = true;
  bool rev_armed_ = true;
  float stop_timer_ = 0.0f;
  uint8_t last_mode_ = APEX_COAST;
  bool plug_done_ = false;  // this forced-brake episode's plug brake has ended: never re-entered (no reversal)
};

}  // namespace apex
