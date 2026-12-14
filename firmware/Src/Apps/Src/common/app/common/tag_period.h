#pragma once

#include <stdbool.h>
#include <stdint.h>

#define TAG_PERIOD_BYTES 8U
#define TAG_PERIOD_MAX_MS 10000U

typedef struct
{
    uint32_t request_id;
    uint16_t period_ms;
} tag_period_t;

/* A6 01, request ID [BE32], Blink period [BE16, ms]. */
static inline void tag_period_write(uint8_t *data, const tag_period_t *period)
{
    data[0] = 0xA6;
    data[1] = 0x01;
    data[2] = (uint8_t)(period->request_id >> 24);
    data[3] = (uint8_t)(period->request_id >> 16);
    data[4] = (uint8_t)(period->request_id >> 8);
    data[5] = (uint8_t)period->request_id;
    data[6] = (uint8_t)(period->period_ms >> 8);
    data[7] = (uint8_t)period->period_ms;
}

static inline bool tag_period_read(const uint8_t *data, tag_period_t *period)
{
    const uint16_t ms = ((uint16_t)data[6] << 8) | data[7];
    if (data[0] != 0xA6 || data[1] != 0x01 || ms == 0 || ms > TAG_PERIOD_MAX_MS)
    {
        return false;
    }
    period->request_id = ((uint32_t)data[2] << 24) | ((uint32_t)data[3] << 16) |
                         ((uint32_t)data[4] << 8) | data[5];
    period->period_ms = ms;
    return true;
}
