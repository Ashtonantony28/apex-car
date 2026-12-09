/* C API of the Apex RC firmware core for firmware-in-the-loop simulation (rc/firmware/sil/run.py, ctypes).
 * The same Controller the ESP32-S3 sketch runs; one instance per process. */
#ifndef APEX_CORE_C_H
#define APEX_CORE_C_H
#include <stddef.h>
#include <stdint.h>

#include "apex_io.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APEX_CORE_ABI_VERSION 1

int apex_core_abi_version(void);
size_t apex_core_sizeof_inputs(void);
size_t apex_core_sizeof_outputs(void);
void apex_core_init(uint32_t now_us, uint32_t hall_count);
void apex_core_step(const apex_inputs* in, apex_outputs* out);
/* core conversions, so the SIL can check its sensor model against the firmware's inverse */
float apex_core_vbatt_from_adc(uint16_t counts);
float apex_core_imotor_from_adc(uint16_t counts);
float apex_core_ntc_c_from_adc(uint16_t counts);
float apex_core_control_dt(void);

/* Telemetry / parameter protocol (core/telemetry.hpp), for the ground-station SIL bridge (groundstation/bridge.py).
 * apex_core_step() also feeds the protocol link the step's inputs and outputs (Link::observe). */
void apex_core_tlm_reset(uint32_t now_us);
void apex_core_tlm_rx(const uint8_t* data, size_t n);
size_t apex_core_tlm_tx(uint32_t now_us, uint8_t* buf, size_t cap);
void apex_core_tlm_log(uint8_t level, const char* text, uint32_t now_us);
/* PARAM_SAVE: returns the blob length written to blob (0 if no save is pending); then call save_done */
size_t apex_core_tlm_take_save(uint8_t* blob, size_t cap);
void apex_core_tlm_save_done(int ok);
/* load a saved blob (1 = accepted); defaults restores the generated values */
int apex_core_params_load(const uint8_t* blob, size_t n);
void apex_core_params_defaults(void);
float apex_core_param_get(uint8_t id);
int apex_core_param_count(void);

#ifdef __cplusplus
}
#endif
#endif
