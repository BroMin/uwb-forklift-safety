#pragma once

#include <stdint.h>
#include <stdbool.h>

extern uint8_t *cir_dma_next;
extern bool cir_dma_failed;
#include <string.h>

/* The nano library copies a byte at a time. Fixed-size memcpy allows
 * Cortex-M4 word transfers even after the SPI header and dummy byte. */
static inline void cir_copy(uint8_t *dst, const uint8_t *src, unsigned size)
{
    while (size >= 4U)
    {
        memcpy(dst, src, 4U);
        dst += 4;
        src += 4;
        size -= 4;
    }
    memcpy(dst, src, size);
}

static inline void cir_clear(uint8_t *dst, unsigned size)
{
    while (size >= 4U)
    {
        memset(dst, 0, 4U);
        dst += 4;
        size -= 4;
    }
    memset(dst, 0, size);
}
