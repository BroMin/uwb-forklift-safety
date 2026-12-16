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
#define USB_UART_TX_BUFFER_SIZE     512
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

    /* Check if buffer available, wait if not .*/
    if (qmutex_lock(tx_buffer_mutex, best_effort ? 0 : USB_UART_MUTEX_TIMEMOUT_MS) != QERR_SUCCESS)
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
    /* CCITT polynomial 0x1021, one MSB-first byte per entry. */
    static const uint16_t table[256] = {
        0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7,
        0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef,
        0x1231, 0x0210, 0x3273, 0x2252, 0x52b5, 0x4294, 0x72f7, 0x62d6,
        0x9339, 0x8318, 0xb37b, 0xa35a, 0xd3bd, 0xc39c, 0xf3ff, 0xe3de,
        0x2462, 0x3443, 0x0420, 0x1401, 0x64e6, 0x74c7, 0x44a4, 0x5485,
        0xa56a, 0xb54b, 0x8528, 0x9509, 0xe5ee, 0xf5cf, 0xc5ac, 0xd58d,
        0x3653, 0x2672, 0x1611, 0x0630, 0x76d7, 0x66f6, 0x5695, 0x46b4,
        0xb75b, 0xa77a, 0x9719, 0x8738, 0xf7df, 0xe7fe, 0xd79d, 0xc7bc,
        0x48c4, 0x58e5, 0x6886, 0x78a7, 0x0840, 0x1861, 0x2802, 0x3823,
        0xc9cc, 0xd9ed, 0xe98e, 0xf9af, 0x8948, 0x9969, 0xa90a, 0xb92b,
        0x5af5, 0x4ad4, 0x7ab7, 0x6a96, 0x1a71, 0x0a50, 0x3a33, 0x2a12,
        0xdbfd, 0xcbdc, 0xfbbf, 0xeb9e, 0x9b79, 0x8b58, 0xbb3b, 0xab1a,
        0x6ca6, 0x7c87, 0x4ce4, 0x5cc5, 0x2c22, 0x3c03, 0x0c60, 0x1c41,
        0xedae, 0xfd8f, 0xcdec, 0xddcd, 0xad2a, 0xbd0b, 0x8d68, 0x9d49,
        0x7e97, 0x6eb6, 0x5ed5, 0x4ef4, 0x3e13, 0x2e32, 0x1e51, 0x0e70,
        0xff9f, 0xefbe, 0xdfdd, 0xcffc, 0xbf1b, 0xaf3a, 0x9f59, 0x8f78,
        0x9188, 0x81a9, 0xb1ca, 0xa1eb, 0xd10c, 0xc12d, 0xf14e, 0xe16f,
        0x1080, 0x00a1, 0x30c2, 0x20e3, 0x5004, 0x4025, 0x7046, 0x6067,
        0x83b9, 0x9398, 0xa3fb, 0xb3da, 0xc33d, 0xd31c, 0xe37f, 0xf35e,
        0x02b1, 0x1290, 0x22f3, 0x32d2, 0x4235, 0x5214, 0x6277, 0x7256,
        0xb5ea, 0xa5cb, 0x95a8, 0x8589, 0xf56e, 0xe54f, 0xd52c, 0xc50d,
        0x34e2, 0x24c3, 0x14a0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
        0xa7db, 0xb7fa, 0x8799, 0x97b8, 0xe75f, 0xf77e, 0xc71d, 0xd73c,
        0x26d3, 0x36f2, 0x0691, 0x16b0, 0x6657, 0x7676, 0x4615, 0x5634,
        0xd94c, 0xc96d, 0xf90e, 0xe92f, 0x99c8, 0x89e9, 0xb98a, 0xa9ab,
        0x5844, 0x4865, 0x7806, 0x6827, 0x18c0, 0x08e1, 0x3882, 0x28a3,
        0xcb7d, 0xdb5c, 0xeb3f, 0xfb1e, 0x8bf9, 0x9bd8, 0xabbb, 0xbb9a,
        0x4a75, 0x5a54, 0x6a37, 0x7a16, 0x0af1, 0x1ad0, 0x2ab3, 0x3a92,
        0xfd2e, 0xed0f, 0xdd6c, 0xcd4d, 0xbdaa, 0xad8b, 0x9de8, 0x8dc9,
        0x7c26, 0x6c07, 0x5c64, 0x4c45, 0x3ca2, 0x2c83, 0x1ce0, 0x0cc1,
        0xef1f, 0xff3e, 0xcf5d, 0xdf7c, 0xaf9b, 0xbfba, 0x8fd9, 0x9ff8,
        0x6e17, 0x7e36, 0x4e55, 0x5e74, 0x2e93, 0x3eb2, 0x0ed1, 0x1ef0,
    };
    return (uint16_t)(crc << 8) ^ table[(crc >> 8) ^ byte];
}

static inline void wire_byte(unsigned *head, uint8_t byte, bool escape)
{
    if (escape && (byte == 10 || byte == 0x7d))
    {
        txHandle.Report.buf[(*head)++ & (USB_REPORT_BUFSIZE-1)] = 0x7d;
        byte ^= 0x20;
    }
    txHandle.Report.buf[(*head)++ & (USB_REPORT_BUFSIZE-1)] = byte;
}

/* Copy four ordinary bytes at once. memcpy permits unaligned payloads and
 * ring positions. Fall back to individual bytes at escapes and the seam. */
static inline bool has_zero_byte(uint32_t word)
{
    return ((word - 0x01010101U) & ~word & 0x80808080U) != 0;
}

static unsigned wire_payload(unsigned head, const uint8_t *src, unsigned len)
{
    while (len >= 4)
    {
        uint32_t word;
        memcpy(&word, src, sizeof(word));
        unsigned pos = head & (USB_REPORT_BUFSIZE - 1);
        if (pos <= USB_REPORT_BUFSIZE - 4 &&
            !has_zero_byte(word ^ 0x0a0a0a0aU) && !has_zero_byte(word ^ 0x7d7d7d7dU))
        {
            memcpy(txHandle.Report.buf + pos, &word, sizeof(word));
            head += 4;
        }
        else
        {
            for (unsigned i = 0; i < 4; ++i)
                wire_byte(&head, src[i], true);
        }
        src += 4;
        len -= 4;
    }
    for (unsigned i = 0; i < len; ++i)
        wire_byte(&head, src[i], true);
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
    for (unsigned i = 0; i < len; ++i)
        crc = wire_crc(crc, bytes[i]);
    if (obs)
    {
        obs->r.crc += perf_now() - started;
        started = perf_now();
    }
    bool ok = false;
    if (qmutex_lock(tx_buffer_mutex, 1) == QERR_SUCCESS)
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
            head = wire_payload(head, bytes, len);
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

/**
 * @brief FLUSH should have higher priority than reporter_instance.print().
 * This shall be called periodically from process, which can not be locked,
 * i.e. from independent high priority thread / timer etc.
 */
error_e flush_report_buf(void)
{
    int size = sizeof(txHandle.Report.buf) / sizeof(txHandle.Report.buf[0]);
    int chunk;
    error_e ret = _NO_ERR;

    /* Check if buffer available. */
    if (qmutex_lock(tx_buffer_mutex, QOSAL_WAIT_FOREVER) != QERR_SUCCESS)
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

        for (int i = 0; i < chunk; i++)
        {
            ubuf[i] = txHandle.Report.buf[tail];
            tail = (tail + 1) & (size - 1);
        }

        len -= chunk;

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
