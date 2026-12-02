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

#include "minmax.h"
#include "driver_app_config.h"

/* The size is such long because of possible ACCUMULATORS sending. */
#ifdef TINY_BUILD
/* The size of report buffer, must be 1<<N, i.e. 0x800,0x1000 etc. */
#define USB_REPORT_BUFSIZE 0x800
#else
/* The size of report buffer, must be 1<<N, i.e. 0x800,0x1000 etc. */
#define USB_REPORT_BUFSIZE 0x8000
#endif
/* The max timeout to output of the whole report buffer on UART speed 115200, ms. */
#define USB_UART_TX_TIMEOUT_MS      ((USB_REPORT_BUFSIZE * 10) / 115)
#define UART_TX_CHUNK_SIZE           64
#define BANDWIDTH_TEST_QUEUE_LIMIT       4096

/* Mutex timeout in ms. */
#define USB_UART_MUTEX_TIMEMOUT_MS USB_UART_TX_TIMEOUT_MS

static uint8_t uart_tx_buffer[UART_TX_CHUNK_SIZE];
#ifdef USB_ENABLE
#define USB_TX_TRANSFER_SIZE 512
/* The USB driver retains the buffer until the transfer completes. */
static uint8_t usb_tx_buffer[USB_TX_TRANSFER_SIZE] __attribute__((aligned(4)));
#endif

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

error_e init_tx_msg(void)
{
    tx_buffer_mutex = qmutex_init();
    if (!tx_buffer_mutex)
    {
        return _ERR;
    }

#ifdef USB_ENABLE
    Usb.setTxDoneCallback(NotifyFlushTask);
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
static error_e enqueue_tx_msg(uint8_t *str, int len, bool benchmark)
{
    error_e ret = _NO_ERR;
    uint16_t head, tail;
    const uint16_t size = sizeof(txHandle.Report.buf) / sizeof(txHandle.Report.buf[0]);

    /* Check if buffer available, wait if not .*/
    if (qmutex_lock(tx_buffer_mutex, benchmark ? 0 : USB_UART_MUTEX_TIMEMOUT_MS) != QERR_SUCCESS)
    {
        return _ERR;
    }

    /* Add TX msg to circular buffer and increase circular buffer length. */
    head = txHandle.Report.head;
    tail = txHandle.Report.tail;

    /* Leave room for CLI output if a USB bandwidth test stalls. */
    if (benchmark && CIRC_CNT(head, tail, size) >= BANDWIDTH_TEST_QUEUE_LIMIT)
    {
        ret = _ERR;
    }
    else if (CIRC_SPACE(head, tail, size) > len)
    {
        while (len > 0)
        {
            txHandle.Report.buf[head] = *(str++);
            head = (head + 1) & (size - 1);
            len--;
        }

        txHandle.Report.head = head;
    }
    else
    {
        /* If packet can not fit, setup TX Buffer overflow ERROR and exit. */
        if (!benchmark)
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
    return enqueue_tx_msg(str, len, false);
}

#ifdef USB_ENABLE
static bool test_output_ready(bool uart)
{
    return uart ? is_uart_allowed() : !is_uart_allowed() && UsbGetState() == USB_CONFIGURED;
}

bool bandwidth_test_queue(uint8_t *frame, int size, bool uart)
{
    if (!test_output_ready(uart))
    {
        return false;
    }
    error_e result = enqueue_tx_msg(frame, size, true);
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
    error_e ret = _NO_ERR;

    if (qmutex_lock(tx_buffer_mutex, QOSAL_WAIT_FOREVER) != QERR_SUCCESS)
    {
        return _ERR;
    }

    int tail = txHandle.Report.tail;
    int len = CIRC_CNT(txHandle.Report.head, tail, size);
    if (len == 0)
    {
        goto exit;
    }

    bool uart = is_uart_allowed();
    uint8_t *buffer = uart_tx_buffer;
    int capacity = sizeof(uart_tx_buffer);
#ifdef USB_ENABLE
    if (!uart)
    {
        if (!Usb.isTxBufferEmpty())
        {
            ret = _ERR;
            goto exit;
        }

        buffer = usb_tx_buffer;
        capacity = sizeof(usb_tx_buffer);
    }
#endif

    int chunk = MIN(capacity, len);
    int contiguous = MIN(chunk, size - tail);
    memcpy(buffer, &txHandle.Report.buf[tail], contiguous);
    memcpy(buffer + contiguous, txHandle.Report.buf, chunk - contiguous);
    txHandle.Report.tail = (tail + chunk) & (size - 1);

    if (uart)
    {
#ifdef USB_ENABLE
        if (uart_test_active)
        {
            /* Keep any bytes that did not fit in the UART FIFO. */
            uint16_t written = deca_uart_enqueue(buffer, chunk);
            txHandle.Report.tail = (tail + written) & (size - 1);
            goto exit;
        }
#endif
        if (deca_uart_transmit(buffer, chunk))
        {
            error_handler(0, _ERR_UART_TX);
            ret = _ERR_UART_TX;
        }
    }
#ifdef USB_ENABLE
    else if (!Usb.transmit(buffer, chunk))
    {
        txHandle.Report.tail = tail;
        error_handler(0, _ERR_Usb_Tx);
        ret = _ERR_Usb_Tx;
    }
#endif

exit:
    qmutex_unlock(tx_buffer_mutex);
    return ret;
}
