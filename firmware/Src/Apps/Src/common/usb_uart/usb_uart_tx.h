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
#include "perf.h"
typedef struct {
    uint32_t queued, closed, full, busy, submit_fail;
} wire_stats_t;

wire_stats_t wire_stats(void);
uint32_t usb_report_session(void);
error_e queue_observed_report(uint8_t *data, int len, bool best_effort, perf_sample_t *p);
void try_flush_before_cir(void);
void try_queue_usb_report(uint8_t *data, int len);
bool bandwidth_test_queue(uint8_t *frame, int size, bool uart);
bool bandwidth_test_tx_idle(bool uart);
void bandwidth_test_uart_active(bool active);
enum { WIRE_RX = 1, WIRE_TX, WIRE_CIR, WIRE_ACCEL };
bool queue_wire(uint8_t kind, const void *payload, uint16_t len, perf_sample_t *obs);
#endif


#ifdef __cplusplus
}
#endif
