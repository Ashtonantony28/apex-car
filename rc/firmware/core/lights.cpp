#include "lights.hpp"

#include "apex_io.h"
#include "apex_math.hpp"
#include "params.hpp"

namespace apex {

LightsOut lights_logic(uint8_t state, uint8_t esc_state, uint8_t bridge_mode, float steer, bool hazard, uint32_t now_us) {
  LightsOut o{0, 0.0f};
  const bool live = state == APEX_ARMED || state == APEX_FAILSAFE;
  const uint32_t half_period_us = s_to_us(0.5f / params::kBlinkHz);
  const bool blink_on = ((now_us / half_period_us) & 1u) == 0u;
  if (live) o.bits |= APEX_LIGHT_HEAD | APEX_LIGHT_TAIL;
  const bool braking = bridge_mode == APEX_BRAKE || esc_state == APEX_ESC_BRAKING ||
                       esc_state == APEX_ESC_FORCED_BRAKE || esc_state == APEX_ESC_ACTIVE_BRAKE;
  if (live && braking) o.bits |= APEX_LIGHT_BRAKE;
  if (live && esc_state == APEX_ESC_DRIVE_REV) o.bits |= APEX_LIGHT_REVERSE;
  bool left = false, right = false;
  if (hazard || state == APEX_FAILSAFE || state == APEX_CUTOFF) {
    left = right = true;
  } else if (live) {
    left = steer > params::kIndicatorThreshold;    // + steer = left (ADR 0001)
    right = steer < -params::kIndicatorThreshold;
  }
  if (blink_on && left) o.bits |= APEX_LIGHT_IND_LEFT;
  if (blink_on && right) o.bits |= APEX_LIGHT_IND_RIGHT;
  o.tail_duty = (o.bits & APEX_LIGHT_BRAKE) ? 1.0f : ((o.bits & APEX_LIGHT_TAIL) ? params::kTailDim : 0.0f);
  return o;
}

}  // namespace apex
