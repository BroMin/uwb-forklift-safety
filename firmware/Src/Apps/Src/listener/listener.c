/**
 * @file      listener.c
 *
 * @brief     Listener application implementation
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

/* Includes */
#include "listener.h"
#include "perf.h"
#include "deca_dbg.h"
#include "circular_buffer.h"
#include "HAL_error.h"
#include "task_listener.h"
#include "listener_cir.h"
#include "driver_app_config.h"
#include "qirq.h"
#include "qplatform.h"
#include "uwb_utils.h"
#ifdef USB_ENABLE
#include "deca_rsl.h"
#include "dw3000/dw3000_deca_regs.h"
#endif

#define NODE_MALLOC qmalloc
#define NODE_FREE   qfree

/** @brief holds all Listener's process parameters. */
static listener_info_t *psListenerInfo = NULL;

static int listener_mode = 0;

/**
 * @brief ISR level (need to be protected if called from APP level)
 * low-level configuration for DW3000.
 *
 * @note If called from app, shall be performed with DW IRQ off &
 * qirq_lock(); / qirq_unlock();
 * The SPI for selected UWB chip shall already be chosen.
 */
static void rxtx_listener_configure(dwt_config_t *pdwCfg, uint16_t frameFilter)
{
    /* Configure the Physical Channel parameters (PLEN, PRF, etc). */
    pdwCfg->phrMode = DWT_PHRMODE_STD;
    if (dwt_configure(pdwCfg))
    {
        error_handler(1, _ERR_INIT);
    }
    /* Any delays are set by default : part of config of receiver on Tx sending. */
    dwt_setrxaftertxdelay(0);
    dwt_setrxtimeout(0);
    dwt_configureframefilter(DWT_FF_DISABLE, 0);
}

/* Q8.8 dBm to the centi-dBm used by the CLI reports. */
static int power_centi_dbm(int16_t power)
{
    int value = (int)power * 100 / 256;
    return value >= -12000 && value <= 0 ? value : 0;
}

#ifdef USB_ENABLE
/* Lifetime follows rxPcktBuf: the ISR owns head until publication and
 * ReportTask owns tail until both the RX and CIR records are written. */
typedef struct {
    uint32_t power, f1, f2, f3;
    uint16_t count;
    uint8_t dgc, rssi_code, fp_code;
} signal_snapshot_t;
static signal_snapshot_t signals[EVENT_BUF_L_SIZE];

static uint16_t capture_signal(unsigned index, perf_sample_t *obs)
{
    dwt_cirdiags_t diag = {0};
    signal_snapshot_t *s = &signals[index];
    uint32_t start = obs ? perf_now() : 0;
    s->count = 0;
    if (dwt_readdiagnostics_acc(&diag, DWT_ACC_IDX_IP_M) == DWT_SUCCESS && diag.accumCount)
    {
        s->power = diag.power;
        s->f1 = diag.F1;
        s->f2 = diag.F2;
        s->f3 = diag.F3;
        s->count = diag.accumCount;
        s->dgc = dwt_get_dgcdecision();
        uint32_t channel = dwt_read_reg(CHAN_CTRL_ID);
        /* Preserve both SDK 1.1.1 DW3000 expressions, including their
         * different shift precedence. Do not change calibration here. */
        s->rssi_code = channel & (CHAN_CTRL_RX_PCODE_BIT_MASK >> CHAN_CTRL_RX_PCODE_BIT_OFFSET);
        s->fp_code = (channel & CHAN_CTRL_RX_PCODE_BIT_MASK) >> CHAN_CTRL_RX_PCODE_BIT_OFFSET;
    }
    if (obs)
        obs->r.diagnostics = perf_now() - start;
    return s->count ? diag.FpIndex : UINT16_MAX;
}

void listener_signal(unsigned index, rx_listener_pckt_t *p, perf_sample_t *obs)
{
    const signal_snapshot_t *s = &signals[index];
    p->rsl100 = p->fsl100 = 0;
    if (!s->count)
        return;
    /* DW3000 Ipatov quantization factor from the SDK. No radio I/O here. */
    uint32_t started = obs ? perf_now() : 0;
    p->rsl100 = power_centi_dbm(rsl_calculate_signal_power(
        (int32_t)s->power, 21, s->count, s->dgc, s->rssi_code, false));
    if (obs)
    {
        obs->r.rsl = perf_now() - started;
        started = perf_now();
    }
    p->fsl100 = power_centi_dbm(rsl_calculate_first_path_power(
        s->f1, s->f2, s->f3, s->count, s->dgc, s->fp_code, false));
    if (obs)
        obs->r.fsl = perf_now() - started;
}
#else
static uint16_t listener_diagnostics(int *rsl100, int *fsl100, perf_sample_t *obs)
{
    dwt_cirdiags_t diag = {0};
    int16_t power;
    *rsl100 = 0;
    *fsl100 = 0;
    uint32_t start = obs ? perf_now() : 0;
    int status = dwt_readdiagnostics_acc(&diag, DWT_ACC_IDX_IP_M);
    if (obs)
        obs->r.diagnostics = perf_now() - start;
    if (status != DWT_SUCCESS || diag.accumCount == 0)
    {
        return UINT16_MAX;
    }
    if (obs)
        start = perf_now();
    if (dwt_calculate_rssi(&diag, DWT_ACC_IDX_IP_M, &power) == DWT_SUCCESS)
    {
        *rsl100 = power_centi_dbm(power);
    }
    if (obs)
    {
        obs->r.rsl = perf_now() - start;
        start = perf_now();
    }
    if (dwt_calculate_first_path_power(&diag, DWT_ACC_IDX_IP_M, &power) == DWT_SUCCESS)
    {
        *fsl100 = power_centi_dbm(power);
    }
    if (obs)
        obs->r.fsl = perf_now() - start;
    return diag.FpIndex;
}

#endif

static void listener_timeout_cb(const dwt_cb_data_t *rxd)
{
    listener_info_t *pListenerInfo = getListenerInfoPtr();
    dwt_readeventcounters(&pListenerInfo->event_counts);
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
}


static void listener_configure_uwb(dwt_cb_t cbRxOk, dwt_cb_t cbRxTo, dwt_cb_t cbRxErr)
{
    dwt_callbacks_s cbs = {0};

    /* DEBUG I/O 2&3 : configure the GPIOs which control the LEDs on HW. */
    dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);
    /* DEBUG I/O 5&6 : configure TX/RX states to output on GPIOs. */
    dwt_setlnapamode(DWT_PA_ENABLE | DWT_LNA_ENABLE);

    cbs.cbTxDone = listener_sync_sent;
    cbs.cbRxOk = cbRxOk;
    cbs.cbRxTo = cbRxTo;
    cbs.cbRxErr = cbRxErr;
    dwt_setcallbacks(&cbs);

    dwt_setinterrupt(DWT_INT_TXFRS_BIT_MASK | DWT_INT_RXFCG_BIT_MASK | (DWT_INT_ARFE_BIT_MASK | DWT_INT_RXFSL_BIT_MASK | DWT_INT_RXSTO_BIT_MASK | DWT_INT_RXPHE_BIT_MASK | DWT_INT_RXFCE_BIT_MASK | DWT_INT_RXFTO_BIT_MASK), 0, 2);
    dwt_configciadiag(DW_CIA_DIAG_LOG_ALL);

    dwt_configeventcounters(1);

    dwt_app_config_t *dwt_app_config = get_app_dwt_config();
    dwt_setxtaltrim(dwt_app_config->xtal_trim);
}

/** @brief Get pointer to the twrInfo structure. */
listener_info_t *getListenerInfoPtr(void)
{
    return (psListenerInfo);
}

void listener_set_mode(int mode)
{
    listener_mode = mode;
}

int listener_get_mode(void)
{
    return listener_mode;
}

/** @brief ISR level TWR application Rx callback to be called from dwt_isr() as an Rx call-back. */
void rx_listener_cb(const dwt_cb_data_t *rxd)
{
    listener_info_t *pListenerInfo = getListenerInfoPtr();

    if (!pListenerInfo)
    {
        return;
    }

    const int size = sizeof(pListenerInfo->rxPcktBuf.buf) / sizeof(pListenerInfo->rxPcktBuf.buf[0]);
    int head = pListenerInfo->rxPcktBuf.head;
    int tail = pListenerInfo->rxPcktBuf.tail;

    bool hold_rx = false;
    perf_sample_t *obs = NULL;
    uint32_t started;
    if (CIRC_SPACE(head, tail, size) > 0)
    {
        rx_listener_pckt_t *p = &pListenerInfo->rxPcktBuf.buf[head];

        /* Raw Rx TimeStamp (STS or IPATOV based on STS config). */
        obs = perf_rx_begin(head);
        started = obs ? perf_now() : 0;
        dwt_readrxtimestamp(p->timeStamp, DWT_COMPAT_NONE);
        if (obs)
        {
            obs->r.timestamp = perf_now() - started;
            started = perf_now();
        }
        /* Reading Clock offset for any Rx packets. */
        p->clock_offset = dwt_readclockoffset();
        if (obs)
            obs->r.clock = perf_now() - started;
        p->status = rxd->status;

        pListenerInfo->event_counts_sfd_detect++;

        /* Check if this is an SP3 packet. */
        if (rxd->rx_flags & DWT_CB_DATA_RX_FLAG_ND)
        {
            p->rxDataLen = 0;
        }
        else
        {
            p->rxDataLen = MIN(rxd->datalength, sizeof(p->msg));
            /* Raw message. */
            if (obs)
                started = perf_now();
            dwt_readrxdata((uint8_t *)&p->msg, p->rxDataLen, 0);
            if (obs)
                obs->r.rx_data = perf_now() - started;
        }

#ifdef USB_ENABLE
        uint16_t fp_index_q6 = capture_signal(head, obs);
#else
        listener_diagnostics(&p->rsl100, &p->fsl100, obs);
#endif
        /* RTOS : listenerTask can be not started yet. */
        if (listener_task_started())
        {
#ifdef USB_ENABLE
            hold_rx = listener_hold_rx_for_cir(p, fp_index_q6, obs);
#endif
            head = (head + 1) & (size - 1);
            /* ISR level : do not need to protect. */
            pListenerInfo->rxPcktBuf.head = head;
        }
    }
    else
        perf_rx_overflow();

    listener_task_notify();

    /* LSTAT reads the hardware counters on demand. Keep error snapshots
     * in listener_timeout_cb without delaying successful receptions. */
    /* Leave the accumulator intact until ListenerTask reads this Blink. */
    if (!hold_rx)
    {
        started = obs ? perf_now() : 0;
        int result = dwt_rxenable(DWT_START_RX_IMMEDIATE);
        if (obs)
        {
            obs->r.rx_cmd = perf_now() - started;
            if (result == DWT_SUCCESS)
                obs->r.ready = perf_now() - obs->r.start;
            else
                obs->r.flags |= PERF_RX_ERROR;
        }
    }
    /* ready to serve next raw reception */
}

void listener_error_cb(const dwt_cb_data_t *rxd)
{
    listener_timeout_cb(rxd);
}

/**
 * @brief App level RTOS-independent application level function
 * initializing of a TWR Node functionality.
 */
error_e listener_process_init()
{
    enum qerr err = qplatform_init();
    if (err != QERR_SUCCESS)
    {
        error_handler(1, _ERR_INIT);
        return _ERR_INIT;
    }

    if (!psListenerInfo)
    {
        psListenerInfo = NODE_MALLOC(sizeof(listener_info_t));
    }

    listener_info_t *pListenerInfo = getListenerInfoPtr();

    if (!pListenerInfo)
    {
        return (_ERR_Cannot_Alloc_NodeMemory);
    }

    /* Switch off receiver's rxTimeOut, RxAfterTxDelay, delayedRxTime,
     * autoRxEnable, dblBufferMode and autoACK,
     * clear all initial counters, etc. */
    memset(pListenerInfo, 0, sizeof(listener_info_t));
    memset(&pListenerInfo->event_counts, 0, sizeof(pListenerInfo->event_counts));

    pListenerInfo->event_counts_sfd_detect = 0;

    /* Configure non-zero initial variables.1 : from app parameters
     * The Listener has its configuration in the app->pConfig, see DEFAULT_CONFIG. */
    dwt_config_t *dwt_config = get_dwt_config();

    /* dwt_xx calls in app level Must be in protected mode (DW3000 IRQ disabled). */
    err = qplatform_uwb_interrupt_disable();
    if (err != QERR_SUCCESS)
    {
        error_handler(1, _ERR_INIT);
        return _ERR_INIT;
    }

    unsigned int lock = qirq_lock();
    /* Set callbacks to NULL inside dwt_initialise. */
    if (dwt_initialise(0) != DWT_SUCCESS)
    {
        qirq_unlock(lock);
        return (_ERR_INIT);
    }

    qplatform_uwb_spi_set_fast_rate_freq();

    const aoa_supported_t is_aoa = uwb_device_is_aoa(dwt_readdevid());
    if (is_aoa == AOA_SUPPORTED)
    {
        diag_printf("Found AOA chip. PDoA is available.\r\n");
    }
    else if (is_aoa == AOA_NOT_SUPPORTED)
    {
        dwt_config->pdoaMode = DWT_PDOA_M0;
        diag_printf("Found non-AOA chip. PDoA is not available.\r\n");
    }
    else
    {
        diag_printf("Found unknown chip 0x%04X. Stop.\r\n", (unsigned int)dwt_readdevid());
        qirq_unlock(lock);
        return DWT_ERROR;
    }

    /* Configure DW IC's UWB mode, no frame filtering for Listener. */
    rxtx_listener_configure(dwt_config, DWT_FF_DISABLE);
    listener_configure_uwb(rx_listener_cb, listener_timeout_cb, listener_error_cb);

    qirq_unlock(lock);

    return (_NO_ERR);
}

/**
 * @brief Enable DW3000 IRQ to start
 */
error_e listener_process_start(void)
{
    enum qerr r = qplatform_uwb_interrupt_enable();
    if (r != QERR_SUCCESS)
    {
        diag_printf("Listener Top Application: Failed to start, error %d\r\n", r);
        error_handler(1, _ERR_INIT);
        return (_ERR_INIT);
    }

    diag_printf("Listener Top Application: Started\r\n");

    return (_NO_ERR);
}

/**
 * @brief app level RTOS-independent application level function.
 * Deinitialize the pListenerInfo structure.
 * This must be executed in protected mode.
 */
void listener_process_terminate(void)
{
    if (psListenerInfo)
    {
        NODE_FREE(psListenerInfo);
        psListenerInfo = NULL;
    }
}
