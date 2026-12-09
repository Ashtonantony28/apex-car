#include "apex_core_c.h"

#include "apex_core.hpp"
#include "params.hpp"
#include "telemetry.hpp"
#include "tunables.hpp"

namespace {
apex::Controller g_core;
apex::tlm::Link g_link;
}

extern "C" {
int apex_core_abi_version(void) { return APEX_CORE_ABI_VERSION; }
size_t apex_core_sizeof_inputs(void) { return sizeof(apex_inputs); }
size_t apex_core_sizeof_outputs(void) { return sizeof(apex_outputs); }
void apex_core_init(uint32_t now_us, uint32_t hall_count) { g_core.init(now_us, hall_count); }
void apex_core_step(const apex_inputs* in, apex_outputs* out) {
  g_core.step(*in, *out);
  g_link.observe(*in, *out);
}
float apex_core_vbatt_from_adc(uint16_t counts) { return apex::vbatt_from_adc(counts); }
float apex_core_imotor_from_adc(uint16_t counts) { return apex::imotor_from_adc(counts); }
float apex_core_ntc_c_from_adc(uint16_t counts) { return apex::ntc_celsius_from_adc(counts); }
float apex_core_control_dt(void) { return apex::params::kControlDtS; }
void apex_core_tlm_reset(uint32_t now_us) { g_link.reset(now_us); }
void apex_core_tlm_rx(const uint8_t* data, size_t n) { g_link.rx(data, n); }
size_t apex_core_tlm_tx(uint32_t now_us, uint8_t* buf, size_t cap) { return g_link.tx(now_us, buf, cap); }
void apex_core_tlm_log(uint8_t level, const char* text, uint32_t now_us) { g_link.log(level, text, now_us); }
size_t apex_core_tlm_take_save(uint8_t* blob, size_t cap) {
  return g_link.save_requested() ? apex::tunables_serialize(blob, cap) : 0;
}
void apex_core_tlm_save_done(int ok) { g_link.save_done(ok != 0); }
int apex_core_params_load(const uint8_t* blob, size_t n) { return apex::tunables_deserialize(blob, n) ? 1 : 0; }
void apex_core_params_defaults(void) { apex::tunables_reset(); }
float apex_core_param_get(uint8_t id) { return id < apex::TUN_COUNT ? apex::tunables().v[id] : 0.0f; }
int apex_core_param_count(void) { return apex::TUN_COUNT; }
}
