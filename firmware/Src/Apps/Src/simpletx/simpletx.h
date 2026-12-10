#pragma once
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#include "appConfig.h"
#include "error.h"
#include "tag_period.h"
error_e simpletx_process_init(void);
error_e simpletx_process_start(void);
void simpletx_process_terminate(void);
void simpletx_send_frame(tag_period_t *period, bool include_imu);
#ifdef __cplusplus
}
#endif
