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

#ifdef __cplusplus
}
#endif
#endif
