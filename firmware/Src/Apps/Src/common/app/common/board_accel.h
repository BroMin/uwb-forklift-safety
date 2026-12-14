#ifndef BOARD_ACCEL_H
#define BOARD_ACCEL_H

#include <stdbool.h>
#include <stdint.h>
#include "perf.h"

void board_accel_start(void);
void board_accel_stop(void);
bool board_accel_read(int16_t axes_mg[3], perf_sample_t *p);

#endif
