// Supervisor: arming, link failsafe, sensor faults, thermal and battery derate/cutoff
// (docs/FIRMWARE.md "Failsafe and derating"; every path has a unit test in tests/test_core.cpp).
#pragma once
#include <stdint.h>

#include "esc.hpp"
#include "sensors.hpp"

namespace apex {

struct SupervisorIn {
  uint32_t now_us;
  bool link_connected;
  uint32_t link_last_rx_us;
  bool throttle_neutral;
  bool imu_ok;          // driver health flag
  uint32_t imu_stamp_us;
  float ax, ay, gz;
  bool driver_fault;
  bool esc_stopped;
  float i_batt;         // A, battery current estimate (for IR compensation)
  SensorValues s;
};

struct SupervisorOut {
  uint8_t state;        // apex_state
  EscOverride ov;
  float derate;         // 0..1 throttle scale
  bool link_ok;
  bool imu_usable;      // TC / yaw control allowed
  bool centre_steering;
  uint32_t faults;      // apex_fault_bits (supervisor part)
  float vbatt_filt;
};

class Supervisor {
 public:
  void reset(uint32_t now_us);
  SupervisorOut step(const SupervisorIn& in, float dt);
  uint8_t state() const { return state_; }

 private:
  float thermal(float t, bool bad, float start, float cut, bool& latched, uint32_t& faults, uint32_t f_bad,
                uint32_t f_derate, uint32_t f_cut);
  uint8_t state_ = 0;
  bool armed_once_link_ = false;
  float neutral_timer_ = 0.0f;
  bool mosfet_cut_ = false;
  bool motor_cut_ = false;
  bool batt_init_ = false;
  float vbatt_filt_ = 0.0f;
  float batt_low_timer_ = 0.0f;
  bool batt_cutoff_ = false;
};

}  // namespace apex
