#pragma once

#include "deca_device_api.h"

/* DW3xxx API Guide 5.3.16: DW3000 latches SYS_TIME until an SPI write.
 * A zero write to the write-one-to-clear status bits preserves pending events. */
static inline uint32_t uwb_now_hi32(void)
{
    dwt_writesysstatuslo(0U);
    return dwt_readsystimestamphi32();
}
