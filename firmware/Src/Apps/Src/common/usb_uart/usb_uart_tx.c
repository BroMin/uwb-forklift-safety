/**
 * @file      usb_uart_tx.c
 *
 * @brief     Puts message to circular buffer which will be transmitted by flushing thread
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#include <stdio.h>
#include <string.h>
#include "usb_uart_tx.h"
#include "circular_buffer.h"
#include "HAL_lock.h"
#include "HAL_uart.h"
#ifdef USB_ENABLE
#include "HAL_usb.h"
#include "wire_crc16.h"
#ifdef __ARM_FEATURE_SIMD32
#include <arm_acle.h>
#endif
#include "InterfUsb.h"
#endif
#include "HAL_error.h"
#include "app.h"
#include "flushTask.h"

#include "qmutex.h"
#include "qirq.h"

#include "minmax.h"
#include "driver_app_config.h"

/* The size is such long because of possible ACCUMULATORS sending. */
#ifdef TINY_BUILD
/* The size of report buffer, must be 1<<N, i.e. 0x800,0x1000 etc. */
#define USB_REPORT_BUFSIZE 0x800
#else
/* The size of report buffer, must be 1<<N, i.e. 0x800,0x1000 etc. */
#define USB_REPORT_BUFSIZE 0x4000
#endif
/* The max timeout to output of the whole report buffer on UART speed 115200, ms. */
#define USB_UART_TX_TIMEOUT_MS      ((USB_REPORT_BUFSIZE * 10) / 115)
#define UART_TX_CHUNK_SIZE          64
#ifdef USB_ENABLE
#define USB_UART_TX_BUFFER_SIZE     4096
#else
#define USB_UART_TX_BUFFER_SIZE     UART_TX_CHUNK_SIZE
#endif
#define BANDWIDTH_TEST_QUEUE_LIMIT       4096

/* Mutex timeout in ms. */
#define USB_UART_MUTEX_TIMEMOUT_MS USB_UART_TX_TIMEOUT_MS

/* Shared linear buffer for the next USB or UART transfer. */
static uint8_t ubuf[USB_UART_TX_BUFFER_SIZE];

static struct _txHandle
{
    dw_hal_lockTypeDef lock;
    /* Circular USB/UART Tx report buffer. */
    struct
    {
        uint16_t head;
        uint16_t tail;
        uint8_t buf[USB_REPORT_BUFSIZE];
    } Report;
} txHandle = {
    .lock = DW_HAL_NODE_UNLOCKED,
    .Report.head = 0,
    .Report.tail = 0};

/* Mutex for tx buffer access. */
static struct qmutex *tx_buffer_mutex = NULL;
#ifdef USB_ENABLE
static bool uart_test_active;
#endif

#ifdef USB_ENABLE
static void report_tx_done(void)
{
    perf_usb_done();
    NotifyFlushTask();
}
#endif

error_e init_tx_msg(void)
{
    tx_buffer_mutex = qmutex_init();
    if (!tx_buffer_mutex)
    {
        return _ERR;
    }

#ifdef USB_ENABLE
    Usb.setTxDoneCallback(report_tx_done);
#endif
    return _NO_ERR;
}

int reset_report_buf(void)
{
    if (qmutex_lock(tx_buffer_mutex, QOSAL_WAIT_FOREVER) != QERR_SUCCESS)
    {
        return _ERR;
    }

    txHandle.Report.head = txHandle.Report.tail = 0;

    qmutex_unlock(tx_buffer_mutex);

    return _NO_ERR;
}

/**
 * @brief Put message to circular report buffer it will be transmitted in background ASAP from flushing thread.
 *
 * @return HAL_BUSY - can not do it now, wait for release
 * HAL_ERROR - buffer overflow
 * HAL_OK - scheduled for transmission
 */
static error_e enqueue_tx_msg(uint8_t *str, int len, bool best_effort, perf_sample_t *p)
{
    error_e ret = _NO_ERR;
    uint16_t head, tail;
    const int bytes = len;
    uint32_t started = p ? perf_now() : 0;
    const uint16_t size = sizeof(txHandle.Report.buf) / sizeof(txHandle.Report.buf[0]);

    /* SDK waitForCommand echoes each key (or backspace) inside qirq_lock.
     * It cannot wait for the interrupted owner of this mutex to run.
     * Keep normal command replies on the existing timed path. */
    bool echo = (len == 1 || (len == 3 && !memcmp(str, "\b \b", 3))) && __get_BASEPRI() != 0;
    if (qmutex_lock(tx_buffer_mutex, (best_effort || echo) ? 0 : USB_UART_MUTEX_TIMEMOUT_MS) != QERR_SUCCESS)
    {
        return _ERR;
    }

    /* Add TX msg to circular buffer and increase circular buffer length. */
    head = txHandle.Report.head;
    tail = txHandle.Report.tail;

    /* Leave room for timestamp and CLI reports when bulk output backs up. */
    if (best_effort && CIRC_CNT(head, tail, size) >= BANDWIDTH_TEST_QUEUE_LIMIT)
    {
        ret = _ERR;
    }
    else if (CIRC_SPACE(head, tail, size) > len)
    {
        int first = MIN(len, size - head);
        memcpy(txHandle.Report.buf + head, str, first);
        memcpy(txHandle.Report.buf, str + first, len - first);
        head = (head + len) & (size - 1);

        txHandle.Report.head = head;
        if (p)
            perf_usb_mark(p, started, CIRC_CNT(head, tail, size), bytes);
    }
    else
    {
        /* If packet can not fit, setup TX Buffer overflow ERROR and exit. */
        if (!best_effort)
        {
            error_handler(0, _ERR_TxBuf_Overflow);
        }
        ret = _ERR_TxBuf_Overflow;
    }

    qmutex_unlock(tx_buffer_mutex);
    return ret;
}

error_e copy_tx_msg(uint8_t *str, int len)
{
    return enqueue_tx_msg(str, len, false, NULL);
}

#ifdef USB_ENABLE
static bool test_output_ready(bool uart)
{
    return uart ? is_uart_allowed() : !is_uart_allowed() && UsbGetState() == USB_CONFIGURED;
}

static volatile wire_stats_t stats;

wire_stats_t wire_stats(void)
{
    return stats;
}

uint32_t usb_report_session(void)
{
    return test_output_ready(false) ? Usb.getPortSession() : 0;
}

error_e queue_observed_report(uint8_t *data, int len, bool best_effort, perf_sample_t *p)
{
    error_e status = best_effort && !usb_report_session() ? _ERR : enqueue_tx_msg(data, len, best_effort, p);
    if (status != _NO_ERR && p)
        ++p->r.queue_fail;
    if (best_effort && status == _NO_ERR)
        NotifyFlushTask();
    return status;
}

void try_queue_usb_report(uint8_t *data, int len)
{
    queue_observed_report(data, len, true, NULL);
}

/* UW1 body is little-endian type, length, bytes and CCITT-FALSE. The line
 * delimiter and escape are quoted so old command responses can share J20. */
static inline uint16_t wire_crc(uint16_t crc, uint8_t byte)
{
    return (uint16_t)(crc << 8) ^ crc16_slice[0][(crc >> 8) ^ byte];
}

static inline __attribute__((always_inline)) uint16_t wire_crc_word(uint16_t crc, uint32_t word)
{
    /* The MCU loads the four bytes little-endian. The CRC is MSB-first. */
    return crc16_slice[3][(uint8_t)word ^ (crc >> 8)] ^
           crc16_slice[2][(uint8_t)(word >> 8) ^ (uint8_t)crc] ^
           crc16_slice[1][(uint8_t)(word >> 16)] ^
           crc16_slice[0][word >> 24];
}

static inline __attribute__((always_inline)) void wire_byte(unsigned *head, uint8_t byte, bool escape)
{
    if (escape && (byte == 10 || byte == 0x7d))
    {
        txHandle.Report.buf[(*head)++ & (USB_REPORT_BUFSIZE-1)] = 0x7d;
        byte ^= 0x20;
    }
    txHandle.Report.buf[(*head)++ & (USB_REPORT_BUFSIZE-1)] = byte;
}

/* A saturated 1 - (byte XOR target) is 1 only for a matching byte.
 * Test all four lanes independently on Cortex-M4. */
static inline uint32_t wire_escapes(uint32_t word)
{
#ifdef __ARM_FEATURE_SIMD32
    return __uqsub8(0x01010101U, word ^ 0x0a0a0a0aU) |
           __uqsub8(0x01010101U, word ^ 0x7d7d7d7dU);
#else
    uint32_t lf = word ^ 0x0a0a0a0aU, esc = word ^ 0x7d7d7d7dU;
    return (((lf - 0x01010101U) & ~lf) | ((esc - 0x01010101U) & ~esc)) & 0x80808080U;
#endif
}

static unsigned wire_payload(unsigned head, const uint8_t *src, unsigned len, uint16_t *checksum)
{
    uint16_t crc = *checksum;
    const unsigned mask = USB_REPORT_BUFSIZE - 1;
    uint8_t *ring = txHandle.Report.buf;
    while (len)
    {
        /* Check the ring boundary once per pair of words. Fixed-size memcpy
         * permits unaligned payloads and destinations after an escape. */
        unsigned pos = head & mask;
        if (len >= 8 && pos <= USB_REPORT_BUFSIZE - 8)
        {
            uint32_t a, b;
            memcpy(&a, src, 4);
            memcpy(&b, src + 4, 4);
            if ((wire_escapes(a) | wire_escapes(b)) == 0)
            {
                crc = wire_crc_word(wire_crc_word(crc, a), b);
                memcpy(ring + pos, &a, 4);
                memcpy(ring + pos + 4, &b, 4);
                head += 8;
                src += 8;
                len -= 8;
                continue;
            }
        }

        /* Escaped group, ring wrap or short tail. Keep head unmasked so
         * perf_usb_mark counts all bytes written across the wrap. */
        unsigned count = len < 8 ? len : 8;
        len -= count;
        do
        {
            crc = wire_crc(crc, *src);
            wire_byte(&head, *src++, true);
        } while (--count);
    }
    *checksum = crc;
    return head;
}

bool queue_wire(uint8_t kind, const void *payload, uint16_t len, perf_sample_t *obs)
{
    if (!usb_report_session())
    {
        unsigned key = qirq_lock();
        ++stats.closed;
        qirq_unlock(key);
        if (obs)
            ++obs->r.queue_fail;
        return false;
    }
    const uint8_t *bytes = payload;
    const uint8_t prefix[] = {'\n', 0, 'U', 'W', '1'};
    const uint8_t header[] = {kind, (uint8_t)len, len >> 8};
    uint32_t started = obs ? perf_now() : 0;
    uint16_t crc = 0xffff;
    for (unsigned i = 0; i < sizeof(header); ++i)
        crc = wire_crc(crc, header[i]);
    /* CRC and escaping now share a pass. Report the combined time in
     * enqueue, not as a separate CRC duration. */
    if (obs)
        obs->r.crc = UINT32_MAX;
    bool ok = false;
    /* At 1 kHz a one-tick wait can expire immediately at the tick boundary.
     * Allow one full tick for the flush task to release the ring. */
    if (qmutex_lock(tx_buffer_mutex, 2) == QERR_SUCCESS)
    {
        unsigned head = txHandle.Report.head, tail = txHandle.Report.tail;
        unsigned depth = CIRC_CNT(head, tail, USB_REPORT_BUFSIZE);
        bool bulk = kind == WIRE_CIR || kind == WIRE_ACCEL;
        if ((!bulk || depth < 3800U) &&
            CIRC_SPACE(head, tail, USB_REPORT_BUFSIZE) >= 16U + 2U * len)
        {
            unsigned first = head;
            for (unsigned i = 0; i < sizeof(prefix); ++i)
                wire_byte(&head, prefix[i], false);
            for (unsigned i = 0; i < sizeof(header); ++i)
                wire_byte(&head, header[i], true);
            head = wire_payload(head, bytes, len, &crc);
            wire_byte(&head, crc, true);
            wire_byte(&head, crc >> 8, true);
            wire_byte(&head, '\n', false);
            txHandle.Report.head = head & (USB_REPORT_BUFSIZE-1);
            if (obs)
                perf_usb_mark(obs, started, depth + head - first, head - first);
            ++stats.queued;
            ok = true;
        }
        else
            ++stats.full;
        qmutex_unlock(tx_buffer_mutex);
    }
    else
    {
        unsigned key = qirq_lock();
        ++stats.busy;
        qirq_unlock(key);
    }
    if (!ok && obs)
        ++obs->r.queue_fail;
    if (ok)
        NotifyFlushTask();
    return ok;
}

bool bandwidth_test_queue(uint8_t *frame, int size, bool uart)
{
    if (!test_output_ready(uart))
    {
        return false;
    }
    error_e result = enqueue_tx_msg(frame, size, true, NULL);
    NotifyFlushTask();
    return result == _NO_ERR;
}

bool bandwidth_test_tx_idle(bool uart)
{
    if (!test_output_ready(uart) || qmutex_lock(tx_buffer_mutex, 0) != QERR_SUCCESS)
    {
        return false;
    }
    bool idle = txHandle.Report.head == txHandle.Report.tail &&
                (uart ? deca_uart_tx_idle() : Usb.isTxBufferEmpty());
    qmutex_unlock(tx_buffer_mutex);
    return idle;
}

void bandwidth_test_uart_active(bool active)
{
    if (qmutex_lock(tx_buffer_mutex, QOSAL_WAIT_FOREVER) == QERR_SUCCESS)
    {
        uart_test_active = active;
        qmutex_unlock(tx_buffer_mutex);
    }
}
#endif

/**
 * @brief Wrap for copy_tx_msg. Puts message to circular report buffer.
 *
 * @return see copy_tx_msg()
 */
error_e port_tx_msg(uint8_t *str, int len)
{
    error_e ret = copy_tx_msg(str, len);
    NotifyFlushTask();
    return (ret);
}

static void copy_tx_span(uint8_t *dst, const uint8_t *src, unsigned len)
{
    /* Constant sizes allow word transfers even on unaligned ring offsets. */
    while (len >= 16U)
    {
        memcpy(dst, src, 16U);
        src += 16U;
        dst += 16U;
        len -= 16U;
    }
    if (len)
        memcpy(dst, src, len);
}

/**
 * @brief FLUSH should have higher priority than reporter_instance.print().
 * This shall be called periodically from process, which can not be locked,
 * i.e. from independent high priority thread / timer etc.
 */
static error_e flush_pending(unsigned timeout)
{
    int size = sizeof(txHandle.Report.buf) / sizeof(txHandle.Report.buf[0]);
    int chunk;
    error_e ret = _NO_ERR;

    /* Check if buffer available. */
    if (qmutex_lock(tx_buffer_mutex, timeout) != QERR_SUCCESS)
    {
        return _ERR;
    }

    int head = txHandle.Report.head;
    int tail = txHandle.Report.tail;

    int len = CIRC_CNT(head, tail, size);

#ifdef USB_ENABLE
    int old_tail = txHandle.Report.tail;
#endif

    if (len > 0)
    {
#ifdef USB_ENABLE
        /* Check USB status - ready to TX. */
        if (!uart_test_active && (UsbGetState() == USB_CONFIGURED) && !Usb.isTxBufferEmpty())
        {
            /* USB did not send the buffer: no connection to the terminal. */
            ret = _ERR;
            goto exit;
        }
#endif

        const bool uart = is_uart_allowed();
        const int capacity = uart ? UART_TX_CHUNK_SIZE : (int)sizeof(ubuf);
        chunk = MIN(capacity, len);

        int first = MIN(chunk, size - tail);
        copy_tx_span(ubuf, txHandle.Report.buf + tail, first);
        if (first < chunk)
            copy_tx_span(ubuf + first, txHandle.Report.buf, chunk - first);
        tail = (tail + chunk) & (size - 1);
        txHandle.Report.tail = tail;

        if (uart)
        {
#ifdef USB_ENABLE
            if (uart_test_active)
            {
                /* Keep any bytes that did not fit in the UART FIFO. */
                uint16_t written = deca_uart_enqueue(ubuf, chunk);
                txHandle.Report.tail = (old_tail + written) & (size - 1);
                goto exit;
            }
#endif
            /* Setup UART DMA transfer. */
            if (deca_uart_transmit(ubuf, chunk))
            {
                /* Indicate UART transmit error. */
                error_handler(0, _ERR_UART_TX);
                ret = _ERR_UART_TX;
                goto exit;
            }
        }
        else
        {
#ifdef USB_ENABLE
            /* Setup USB IT transfer. */
            perf_usb_submit(chunk);
            if (!Usb.transmit(ubuf, chunk))
            {
                ++stats.submit_fail;
                perf_usb_cancel();
                /* Indicate USB transmit error. */
                error_handler(0, _ERR_Usb_Tx);
                txHandle.Report.tail = old_tail;
                ret = _ERR_Usb_Tx;
                goto exit;
            }
            else
            {
                old_tail = tail;
            }
#endif
        }
    }

exit:
    qmutex_unlock(tx_buffer_mutex);
    return ret;
}

error_e flush_report_buf(void)
{
    return flush_pending(QOSAL_WAIT_FOREVER);
}

#ifdef USB_ENABLE
void try_flush_before_cir(void)
{
    /* The regular flush thread remains responsible for busy endpoints. */
    (void)flush_pending(0);
}
#endif
