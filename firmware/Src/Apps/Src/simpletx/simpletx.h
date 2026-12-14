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
void simpletx_cycle(void);
unsigned simpletx_mac(unsigned mac);
#ifdef __cplusplus
}
#endif
