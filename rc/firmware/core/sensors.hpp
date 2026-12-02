// ADC conversion and range checks (scaling generated from rc/ecad/io_map.yaml into params.hpp).
#pragma once
#include <stdint.h>

namespace apex {

struct SensorValues {
  float vbatt;       // V at the pack
  float i_sense;     // A, averaged shunt-amp reading (see current_limit.hpp for what it means)
  float t_mosfet_c;
  float t_motor_c;
  bool vbatt_bad, imotor_bad, ntc_mosfet_bad, ntc_motor_bad;
};

float adc_to_volts(uint16_t counts);
float vbatt_from_adc(uint16_t counts);
float imotor_from_adc(uint16_t counts);
float ntc_celsius_from_adc(uint16_t counts);
bool adc_rail(uint16_t counts);  // stuck at a rail: open, short or saturated

SensorValues convert_sensors(uint16_t adc_vbatt, uint16_t adc_imotor, uint16_t adc_ntc_mosfet, uint16_t adc_ntc_motor);

}  // namespace apex
