/**
 * @file      usb_uart_tx.h
 *
 * @brief     Interface for usb_uart_tx
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif
#include <stdbool.h>
#include <stdint.h>
#include "deca_error.h"

error_e copy_tx_msg(uint8_t *str, int len);
error_e flush_report_buf(void);
error_e port_tx_msg(uint8_t *str, int len);
int reset_report_buf(void);
error_e init_tx_msg(void);

#ifdef USB_ENABLE
uint32_t usb_report_session(void);
void try_queue_usb_report(uint8_t *data, int len);
bool bandwidth_test_queue(uint8_t *frame, int size, bool uart);
bool bandwidth_test_tx_idle(bool uart);
void bandwidth_test_uart_active(bool active);
#endif


#ifdef __cplusplus
}
#endif
