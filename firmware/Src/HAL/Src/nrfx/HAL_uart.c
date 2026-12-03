/**
 * @file      HAL_uart.c
 *
 * @brief     HAL implementation of UART functionalities
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#include "HAL_uart.h"

#include <stdint.h>
#include <stdbool.h>

#include "boards.h"
#include "nrf_uart.h"
#include "app_uart.h"
#include "circular_buffer.h"
#include "HAL_error.h"
#include "qlog.h"
#include "qirq.h"

#define UART_RX_BUF_SIZE 0x200

static struct cc_buff uart_rx_buff = {};
static uint8_t uart_rx_buffer[UART_RX_BUF_SIZE] = {};
static CommRxCallback uart_rx_callback = NULL;

static bool discard_next_symbol = false;
static bool UART_is_down = false;
static volatile bool uart_tx_pending = false;
static bool uart_initialized;

bool IsUartDown(void)
{
    return UART_is_down;
}

void SetUartDown(bool val)
{
    UART_is_down = val;
}

/**
 * @brief Uart event handler
 * @param p_event Pointer to UART event.
 */
void deca_uart_event_handle(app_uart_evt_t *p_event)
{
    if (p_event->evt_type == APP_UART_COMMUNICATION_ERROR)
    {
        error_handler(0, _ERR_General_Error);
    }
    else if (p_event->evt_type == APP_UART_FIFO_ERROR)
    {
        error_handler(0, _ERR_General_Error);
    }
    else if (p_event->evt_type == APP_UART_TX_EMPTY)
    {
        uart_tx_pending = false;
    }
    /* This event indicates that UART data has been received  */
    else if (p_event->evt_type == APP_UART_DATA_READY)
    {
        deca_uart_receive();
    }
}

/**
 * @brief Function for initializing the UART module.
 */
static bool uart_init(CommRxCallback callback, uint32_t baudrate)
{
    uint32_t err_code;
    const app_uart_comm_params_t comm_params = {
        UART_0_RX_PIN,
        UART_0_TX_PIN,
        RTS_PIN_NUMBER,
        CTS_PIN_NUMBER,
        APP_UART_FLOW_CONTROL_DISABLED,
        false,
        baudrate};

    assert(callback);
    uart_rx_callback = callback;
    cc_buff_init(&uart_rx_buff, uart_rx_buffer, sizeof(uart_rx_buffer), sizeof(uint8_t));

    /* Tx and Rx buffers have the same size. */
    APP_UART_FIFO_INIT(&comm_params, UART_RX_BUF_SIZE, UART_RX_BUF_SIZE, deca_uart_event_handle, APP_IRQ_PRIORITY_LOW, err_code);
    uart_initialized = err_code == NRF_SUCCESS;
    if (!uart_initialized)
        QLOGE("UART: Init failed with error code: %u", err_code);
    return uart_initialized;
}

static uint32_t uart_baudrate_config(uint32_t baudrate)
{
    switch (baudrate)
    {
        case 28800U: return UARTE_BAUDRATE_BAUDRATE_Baud28800;
        case 31250U: return UARTE_BAUDRATE_BAUDRATE_Baud31250;
        case 38400U: return UARTE_BAUDRATE_BAUDRATE_Baud38400;
        case 56000U: return UARTE_BAUDRATE_BAUDRATE_Baud56000;
        case 57600U: return UARTE_BAUDRATE_BAUDRATE_Baud57600;
        case 76800U: return UARTE_BAUDRATE_BAUDRATE_Baud76800;
        case 115200U: return UARTE_BAUDRATE_BAUDRATE_Baud115200;
        case DECA_UART_DEFAULT_BAUD: return UART_BAUDRATE_BAUDRATE_Baud230400;
        case 250000U: return UARTE_BAUDRATE_BAUDRATE_Baud250000;
        case 460800U: return UARTE_BAUDRATE_BAUDRATE_Baud460800;
        case 921600U: return UARTE_BAUDRATE_BAUDRATE_Baud921600;
        case 1000000U: return UARTE_BAUDRATE_BAUDRATE_Baud1M;
        default: return 0;
    }
}

void deca_uart_init(CommRxCallback callback)
{
    uart_init(callback, uart_baudrate_config(DECA_UART_DEFAULT_BAUD));
}

void deca_uart_close(void)
{
    if (uart_initialized)
    {
        app_uart_flush();
        app_uart_close();
        uart_initialized = false;
    }
    uart_tx_pending = false;
}

bool deca_uart_supports_baudrate(uint32_t baudrate)
{
    return uart_baudrate_config(baudrate) != 0;
}

bool deca_uart_set_baudrate(uint32_t baudrate)
{
    uint32_t config = uart_baudrate_config(baudrate);
    if (!config || !uart_rx_callback)
    {
        return false;
    }

    deca_uart_close();
    return uart_init(uart_rx_callback, config);
}

/**
 * @brief  Function for transmitting data on UART
 *
 * @param  ptr Pointer is contain base address of data.
 */
int deca_uart_transmit(uint8_t *ptr, uint16_t size)
{
    return deca_uart_enqueue(ptr, size) == size ? NRF_SUCCESS : _ERR_UART_TX;
}

uint16_t deca_uart_enqueue(uint8_t *ptr, uint16_t size)
{
    uint16_t written = 0;
    while (written < size)
    {
        /* TX_EMPTY can clear the flag as soon as the last queued byte leaves. */
        unsigned int lock = qirq_lock();
        uint32_t result = app_uart_put(ptr[written]);
        if (result == NRF_SUCCESS)
        {
            uart_tx_pending = true;
        }
        qirq_unlock(lock);
        if (result != NRF_SUCCESS)
        {
            break;
        }
        written++;
    }
    return written;
}

bool deca_uart_tx_idle(void)
{
    return !uart_tx_pending;
}

/**
 * @brief Function for receive data from UART and store into rx_buf (global array).
 */
void deca_uart_receive(void)
{
    uint8_t rx_data;

    if (app_uart_get(&rx_data))
        return;
    if (discard_next_symbol)
    {
        discard_next_symbol = false;
    }
    else
    {
        if (!cc_buff_write_byte(&uart_rx_buff, rx_data))
            QLOGE("UART: RX buffer overflow");

        uart_rx_callback(&uart_rx_buff);
    }
}

/**
 * @brief Discard next incoming symbol, used while wakening up UART
 * from sleep as the first receiving symbol is a garbage).
 */
void deca_discard_next_symbol(void)
{
    discard_next_symbol = true;
}
