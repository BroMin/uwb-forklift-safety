#pragma once

#include "perf.h"

typedef struct {
    uint32_t stamp;
    int16_t xyz[3];
    uint16_t seq;
} accel_sample_t;

typedef struct {
    uint32_t ready, hz, samples, lost, errors;
} accel_stats_t;

accel_stats_t board_accel_stats(void);
void board_accel_start(void);
void board_accel_stop(void);
bool board_accel_rate(unsigned hz);
unsigned board_accel_hz(void);
bool board_accel_valid_rate(unsigned hz);
unsigned board_accel_peek(accel_sample_t *out, unsigned limit, perf_sample_t *obs);
void board_accel_consume(unsigned count);
uint16_t board_accel_drops(void);
bool board_accel_read(int16_t axes_mg[3], perf_sample_t *p);
