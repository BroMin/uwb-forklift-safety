#ifndef SIMPLETX_ACCEL_PROBE_H
#define SIMPLETX_ACCEL_PROBE_H

#include <stdbool.h>
#include <stdint.h>

void accel_probe_start(void);
void accel_probe_stop(void);
bool accel_probe_read(int16_t axes_mg[3]);

#endif
