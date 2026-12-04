#ifndef SIMPLETX_TAG_ACCEL_H
#define SIMPLETX_TAG_ACCEL_H

#include <stdbool.h>
#include <stdint.h>

void tag_accel_start(void);
void tag_accel_stop(void);
bool tag_accel_read(int16_t axes_mg[3]);

#endif
