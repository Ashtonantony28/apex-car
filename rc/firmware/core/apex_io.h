/* Apex RC firmware core: plain-C input/output structs shared by the C++ core, the ESP32-S3 sketch and the
 * SIL C API (ctypes mirrors these in rc/firmware/sil/run.py; apex_core_sizeof_* guards the layout).
 * Units: ADR 0001 (SI, ISO 8855 x fwd / y left / z up, time in microseconds as wrap-safe uint32). */
#ifndef APEX_IO_H
#define APEX_IO_H
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* H-bridge command. Values match sim.rc_plant.RCPlant.step(bridge_mode, ...). */
enum apex_bridge_mode { APEX_COAST = 0, APEX_FWD = 1, APEX_REV = 2, APEX_BRAKE = 3 };

/* Everything the board can sense, once per control step. */
typedef struct apex_inputs {
  uint32_t now_us;            /* free-running microsecond clock (wraps every 71.6 min) */
  /* link (Bluepad32 BLE gamepad) */
  uint8_t link_connected;     /* controller connected */
  uint8_t tc_enable;          /* driver assist switches (gamepad buttons in the sketch) */
  uint8_t yaw_enable;
  uint8_t driver_fault;       /* DRV8701 nFAULT asserted (active low pin, already inverted) */
  uint32_t link_last_rx_us;   /* time of the last gamepad report */
  float throttle_trigger;     /* right trigger 0..1 */
  float brake_trigger;        /* left trigger 0..1 (brake, then reverse) */
  float steer;                /* left stick x, -1..1, positive = steer LEFT (ADR 0001) */
  /* IMU (ICM-42688-P), body frame ISO 8855, SI */
  uint8_t imu_ok;             /* driver-level health (WHO_AM_I, SPI reads OK) */
  uint8_t hw_chop;            /* DRV8701 SNSOUT asserted: the hardware chopper is limiting current */
  uint8_t pad0[2];
  uint32_t imu_stamp_us;      /* time the sample was read */
  float ax, ay, az;           /* m/s^2 */
  float gz;                   /* yaw rate rad/s, positive = CCW seen from above */
  /* spur-gear hall sensor: cumulative edge count and timestamp of the latest edge */
  uint32_t hall_count;
  uint32_t hall_last_edge_us;
  /* ADC1 raw counts (scaling from rc/ecad/io_map.yaml via params.hpp) */
  uint16_t adc_vbatt;
  uint16_t adc_imotor;        /* DRV8701 SO (shunt amp), averaged over the PWM period */
  uint16_t adc_ntc_mosfet;
  uint16_t adc_ntc_motor;
} apex_inputs;

/* Lights bitmask */
enum apex_light_bits {
  APEX_LIGHT_HEAD = 1u << 0, APEX_LIGHT_TAIL = 1u << 1, APEX_LIGHT_BRAKE = 1u << 2,
  APEX_LIGHT_REVERSE = 1u << 3, APEX_LIGHT_IND_LEFT = 1u << 4, APEX_LIGHT_IND_RIGHT = 1u << 5
};

/* Fault / status bits (telemetry and lights) */
enum apex_fault_bits {
  APEX_F_LINK_LOST = 1u << 0,
  APEX_F_ARM_BLOCKED = 1u << 1,    /* link up but throttle not neutral */
  APEX_F_IMU = 1u << 2,
  APEX_F_ADC_VBATT = 1u << 3,
  APEX_F_ADC_IMOTOR = 1u << 4,
  APEX_F_ADC_NTC_MOSFET = 1u << 5,
  APEX_F_ADC_NTC_MOTOR = 1u << 6,
  APEX_F_MOSFET_DERATE = 1u << 7,
  APEX_F_MOSFET_CUT = 1u << 8,
  APEX_F_MOTOR_DERATE = 1u << 9,
  APEX_F_MOTOR_CUT = 1u << 10,
  APEX_F_BATT_DERATE = 1u << 11,
  APEX_F_BATT_CUTOFF = 1u << 12,
  APEX_F_DRIVER = 1u << 13,
  APEX_F_CURRENT_LIMIT = 1u << 14,
  APEX_F_HW_CHOP = 1u << 15,
  APEX_F_TC_ACTIVE = 1u << 16,
  APEX_F_YAW_ACTIVE = 1u << 17,
  APEX_F_I2T_SPENT = 1u << 18
};

/* Supervisor state */
enum apex_state { APEX_DISARMED = 0, APEX_ARMED = 1, APEX_FAILSAFE = 2, APEX_CUTOFF = 3 };

/* ESC state machine state */
enum apex_esc_state {
  APEX_ESC_NEUTRAL = 0, APEX_ESC_DRIVE_FWD = 1, APEX_ESC_BRAKING = 2, APEX_ESC_DRIVE_REV = 3,
  APEX_ESC_FORCED_BRAKE = 4, APEX_ESC_ACTIVE_BRAKE = 5, APEX_ESC_CUT = 6
};

typedef struct apex_outputs {
  /* actuators */
  uint8_t bridge_mode;        /* apex_bridge_mode */
  uint8_t state;              /* apex_state */
  uint8_t esc_state;          /* apex_esc_state */
  uint8_t lights;             /* apex_light_bits (blink phase already applied) */
  float duty;                 /* 0..1 at electronics.pwm_frequency_hz */
  float servo_rad;            /* servo arm angle command */
  float road_wheel_rad;       /* commanded mean road-wheel angle (after yaw correction) */
  float servo_pulse_us;       /* servo PWM high time */
  float tail_duty;            /* tail-light PWM (dim / brake) */
  uint32_t faults;            /* apex_fault_bits */
  /* telemetry (estimates and controller internals) */
  float v_wheel;              /* rear wheel speed from the hall (m/s, magnitude) */
  float v_est;                /* estimated vehicle speed (m/s, signed, + forward) */
  float slip_est;             /* estimated rear slip */
  float accel_bias;           /* estimated accelerometer bias m/s^2 */
  float yaw_ref;              /* bicycle-model reference yaw rate rad/s */
  float yaw_excess;           /* rad/s acted on */
  float i_motor_est;          /* A, motor current estimate (measured in drive, modelled in brake) */
  float i_limit;              /* A, current limit in force */
  float i2t_budget;           /* 0..1 remaining peak budget */
  float vbatt;                /* V measured */
  float vbatt_filt;           /* V, IR-compensated + filtered */
  float t_mosfet_c, t_motor_c;
  float derate;               /* 0..1 combined throttle scale from supervisor */
  float tc_scale, yaw_scale;  /* 0..1 */
  float throttle_cmd;         /* shaped driver throttle -1..1 */
  float steer_cmd;            /* shaped driver steering -1..1 */
} apex_outputs;

#ifdef __cplusplus
}
#endif
#endif
