#include "sensors.hpp"

#include <math.h>

#include "apex_math.hpp"
#include "params.hpp"

namespace apex {

// The sketch passes eFuse-calibrated readings expressed as ideal linear counts (analogReadMilliVolts ->
// counts), so the conversion here is linear: V_pin = counts * full_scale / max_counts.
float adc_to_volts(uint16_t counts) {
  return static_cast<float>(counts) * params::io::kAdcFullScaleV / static_cast<float>(params::io::kAdcMaxCounts);
}

float vbatt_from_adc(uint16_t counts) { return adc_to_volts(counts) * params::io::kVbattDividerGain; }

// DRV8701 SO = A_V * R_sense * I + V_OFF (datasheet SLVSCX5B eq. 1 / sec. 7.3.4), then the board divider/filter.
float imotor_from_adc(uint16_t counts) {
  const float v_so = adc_to_volts(counts) * params::io::kImotorPinToSoGain;
  return maxf(0.0f, (v_so - params::io::kImotorSoOffsetV) / (params::io::kShuntAmpGain * params::io::kShuntOhm));
}

// NTC from the pin to GND, fixed resistor from the pin to the supply; Beta equation.
float ntc_celsius_from_adc(uint16_t counts) {
  const float v = adc_to_volts(counts);
  const float vs = params::io::kNtcSupplyV;
  const float vv = clampf(v, 1.0e-3f, vs - 1.0e-3f);
  const float r = params::io::kNtcPullupOhm * vv / (vs - vv);
  const float inv_t = 1.0f / params::io::kNtcT0K + logf(r / params::io::kNtcR0Ohm) / params::io::kNtcBetaK;
  return 1.0f / inv_t - params::kKelvinOffset;
}

bool adc_rail(uint16_t counts) {
  return counts <= params::kAdcMinCounts || counts >= params::io::kAdcMaxCounts - params::kAdcMinCounts;
}

SensorValues convert_sensors(uint16_t adc_vbatt, uint16_t adc_imotor, uint16_t adc_ntc_mosfet, uint16_t adc_ntc_motor) {
  SensorValues s;
  s.vbatt = vbatt_from_adc(adc_vbatt);
  s.i_sense = imotor_from_adc(adc_imotor);
  s.t_mosfet_c = ntc_celsius_from_adc(adc_ntc_mosfet);
  s.t_motor_c = ntc_celsius_from_adc(adc_ntc_motor);
  s.vbatt_bad = adc_rail(adc_vbatt) || s.vbatt < params::kVbattMinPlausibleV;
  // current: 0 A sits at V_OFF (well above the low rail), so only the high rail (saturation) is a fault
  s.imotor_bad = adc_imotor >= params::io::kAdcMaxCounts - params::kAdcMinCounts;
  s.ntc_mosfet_bad = adc_rail(adc_ntc_mosfet);
  s.ntc_motor_bad = adc_rail(adc_ntc_motor);
  return s;
}

}  // namespace apex
