#pragma once
#include "board_accel.h"

/* DW3001C is little endian. Only transmit the active prefix. */
#define MAX_SLOTS ((127 - 25) / 4)
/* Schedule bounds only. Air time and RX recovery can exceed this gap. */
#define SCHEDULE_GAP_US 100U
typedef struct {
    uint16_t mac, delay_us;
} slot_t;
typedef struct {
    uint8_t marker, format;
    uint16_t revision, period_ms, hz;
    slot_t slots[MAX_SLOTS];
} schedule_t;
_Static_assert(sizeof(schedule_t) == 8 + 4*MAX_SLOTS, "Sync layout");

static inline bool valid_schedule(const schedule_t *s, unsigned count)
{
    if (!count || count > MAX_SLOTS || s->marker != 0xa9 || s->format != 1 || !s->revision ||
        s->period_ms < 1 || s->period_ms > 1000 || !board_accel_valid_rate(s->hz) ||
        s->period_ms*s->hz > 13000)
        return false;
    unsigned previous = 0;
    for (unsigned i = 0; i < count; ++i)
    {
        slot_t slot = s->slots[i];
        if (slot.mac < 2 || slot.mac == 65535 || (i && slot.delay_us < previous + SCHEDULE_GAP_US))
            return false;
        for (unsigned j = 0; j < i; ++j)
            if (slot.mac == s->slots[j].mac)
                return false;
        previous = slot.delay_us;
    }
    return previous + SCHEDULE_GAP_US <= s->period_ms * 1000U;
}
