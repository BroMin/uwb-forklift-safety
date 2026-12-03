/**
 * @file      HAL_uart.h
 *
 * @brief     Interface for HAL_uart
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#pragma once

#include "comm_helpers.h"

#include <stdbool.h>
#include <stdint.h>

#define UART_OFF_TIMEOUT 30000
#define DECA_UART_DEFAULT_BAUD 230400U

bool IsUartDown(void);
void SetUartDown(bool val);
void deca_discard_next_symbol(void);
void deca_uart_close(void);
void deca_uart_init(CommRxCallback callback);
bool deca_uart_supports_baudrate(uint32_t baudrate);
bool deca_uart_set_baudrate(uint32_t baudrate);
void deca_uart_receive(void);
int deca_uart_transmit(uint8_t *ptr, uint16_t sz);
uint16_t deca_uart_enqueue(uint8_t *ptr, uint16_t size);
bool deca_uart_tx_idle(void);
void deca_uart_flush(void);
