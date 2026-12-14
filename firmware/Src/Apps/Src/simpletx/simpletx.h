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
bool simpletx_bench(unsigned interval_us, unsigned count, unsigned hz);
bool simpletx_run_bench(void);
/* A full 41ms Sync receive window plus FreeRTOS scheduling margin. */
#define SIMPLETX_IDLE_LISTEN_MS 45U
void simpletx_send_frame(tag_period_t *period, bool include_imu);
void simpletx_listen_while_idle(tag_period_t *period);
#ifdef __cplusplus
}
#endif
