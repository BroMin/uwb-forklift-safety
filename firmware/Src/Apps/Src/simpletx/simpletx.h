#pragma once
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#include "appConfig.h"
#include "error.h"
error_e simpletx_process_init(void);
error_e simpletx_process_start(void);
void simpletx_process_terminate(void);
void simpletx_send_frame(uint32_t period_ms, bool include_imu);
#ifdef __cplusplus
}
#endif
