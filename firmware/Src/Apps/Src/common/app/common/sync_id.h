#pragma once

#include <stdbool.h>
#include <stdint.h>

#define SYNC_ID_BYTES 6U

/* A7 01 뒤에 32비트 Sync ID를 상위 바이트부터 기록한다. */
static inline void sync_id_write(uint8_t *data, uint32_t id)
{
    data[0] = 0xA7;
    data[1] = 0x01;
    data[2] = (uint8_t)(id >> 24);
    data[3] = (uint8_t)(id >> 16);
    data[4] = (uint8_t)(id >> 8);
    data[5] = (uint8_t)id;
}

static inline bool sync_id_read(const uint8_t *data, uint8_t sequence, uint32_t *id)
{
    if (data[0] != 0xA7 || data[1] != 0x01 || data[5] != sequence)
    {
        return false;
    }
    *id = ((uint32_t)data[2] << 24) | ((uint32_t)data[3] << 16) |
          ((uint32_t)data[4] << 8) | data[5];
    return true;
}
