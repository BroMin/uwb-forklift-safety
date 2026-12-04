/**
 * @file      HAL_usb.h
 *
 * @brief     Interface for HAL_usb
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "comm_helpers.h"

typedef void (*UsbTxDoneCallback)(void);

struct hal_usb_s
{
    void (*init)(CommRxCallback rx_callback);
    void (*deinit)(void);
    bool (*transmit)(uint8_t *tx_buffer, int size);
    void (*receive)(void);
    void (*update)(void);
    bool (*isTxBufferEmpty)(void);
    uint32_t (*getPortSession)(void);
    /* Register a callback that runs in the USB event context and must not block. */
    void (*setTxDoneCallback)(UsbTxDoneCallback callback);
};

extern const struct hal_usb_s Usb;
