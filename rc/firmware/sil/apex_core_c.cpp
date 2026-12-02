#include "apex_core_c.h"

#include "apex_core.hpp"
#include "params.hpp"

namespace {
apex::Controller g_core;
}

extern "C" {
int apex_core_abi_version(void) { return APEX_CORE_ABI_VERSION; }
size_t apex_core_sizeof_inputs(void) { return sizeof(apex_inputs); }
size_t apex_core_sizeof_outputs(void) { return sizeof(apex_outputs); }
void apex_core_init(uint32_t now_us, uint32_t hall_count) { g_core.init(now_us, hall_count); }
void apex_core_step(const apex_inputs* in, apex_outputs* out) { g_core.step(*in, *out); }
float apex_core_vbatt_from_adc(uint16_t counts) { return apex::vbatt_from_adc(counts); }
float apex_core_imotor_from_adc(uint16_t counts) { return apex::imotor_from_adc(counts); }
float apex_core_ntc_c_from_adc(uint16_t counts) { return apex::ntc_celsius_from_adc(counts); }
float apex_core_control_dt(void) { return apex::params::kControlDtS; }
}
