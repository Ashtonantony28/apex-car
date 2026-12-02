// Lights logic: head/tail (on while armed), brake, reverse, indicators from steering, hazards on failsafe/cut.
#pragma once
#include <stdint.h>

namespace apex {

struct LightsOut {
  uint8_t bits;     // apex_light_bits (blink phase applied)
  float tail_duty;  // tail PWM: dim, or full when braking
};

LightsOut lights_logic(uint8_t state, uint8_t esc_state, uint8_t bridge_mode, float steer, bool hazard, uint32_t now_us);

}  // namespace apex
