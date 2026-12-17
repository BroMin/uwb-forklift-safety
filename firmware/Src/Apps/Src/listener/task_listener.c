/**
 * @file      task_listener.c
 *
 * @brief     Listener task functionalities
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#include <math.h>
#include <string.h>

#include "app.h"
#include "usb_uart_tx.h"
#include "listener.h"
#include "task_listener.h"
#include "listener_cir.h"
#include "driver_app_config.h"
#include "task_signal.h"
#include "deca_dbg.h"
#include "deca_device_api.h"
#include "HAL_error.h"
#include "circular_buffer.h"
#include "usb_uart_tx.h"
#include "cmd_fn.h"
#include "flushTask.h"
#include "cmd.h"
#include "int_priority.h"
#include "qmalloc.h"
#include "qirq.h"
#include "qplatform.h"
#include "qpwr.h"

#include "FreeRTOS.h"
#include "task.h"
#include "qtime.h"
#include "sync_id.h"
#include "uwb_clock.h"
#if defined(USB_ENABLE) && defined(BOARD_ACCEL_ENABLED)
#include "board_accel.h"
#endif

static task_signal_t listenerTask;

#ifdef USB_ENABLE
#define CIR_SAMPLE_BYTES 6
#define CIR_MAX_SAMPLES DWT_CIR_LEN_IP_PRF64
#define CIR_HEADER_BYTES 16

/* The radio owns one pending capture. USB may still be draining its predecessor. */
typedef struct {
    const rx_listener_pckt_t *volatile owner;
    uint32_t session, window;
    uint16_t fp, first, samples;
    perf_sample_t *obs;
    uint8_t line[CIR_HEADER_BYTES + CIR_MAX_SAMPLES * CIR_SAMPLE_BYTES];
} capture_t;
/* Opt in only while the listener owns the radio and the capture header.
 * The SPI header and accumulator dummy byte fit before the first sample. */
uint8_t *cir_dma_next;
bool cir_dma_failed;
static capture_t captures[2];
static capture_t *volatile pending;
static volatile uint32_t cir_session;
static volatile uint32_t cir_window = (32U << 16) | 128U;
static volatile listener_stats_t stats = {.imu_requested = 50};

listener_stats_t listener_stats(void)
{
    return stats;
}

void listener_imu_rate(unsigned rate)
{
    stats.imu_requested = rate;
}

void listener_set_cir(bool enabled)
{
    /* A new USB open must explicitly request capture again. */
    cir_session = enabled ? usb_report_session() : 0;
}

bool listener_get_cir(void)
{
    return cir_session != 0 && cir_session == usb_report_session();
}

bool listener_set_cir_window(unsigned before, unsigned after)
{
    if (before >= CIR_MAX_SAMPLES || after == 0 || after > CIR_MAX_SAMPLES - before)
    {
        return false;
    }
    cir_window = (before << 16) | after;
    return true;
}

uint32_t listener_get_cir_window(void)
{
    return cir_window;
}

static bool is_tag_blink(const rx_listener_pckt_t *packet)
{
    const uint8_t *data = packet->msg.data;
    unsigned len = packet->rxDataLen;
    bool batch = len >= 43 && len <= 127 && (len-43)%6 == 0 && data[27] == 0xa8 && data[28] == 1;
    return (batch || packet->rxDataLen == 23 || packet->rxDataLen == 31 || packet->rxDataLen == 39 ||
            packet->rxDataLen == 31 + SYNC_ID_BYTES || packet->rxDataLen == 39 + SYNC_ID_BYTES) &&
           data[0] == 0x41 && data[1] == 0x88 &&
           data[3] == 0x26 && data[4] == 0x00 &&
           data[5] == 0xFF && data[6] == 0xFF &&
           (data[8] || data[7] >= 2) && !(data[7] == 0xff && data[8] == 0xff);
}

#ifdef BOARD_ACCEL_ENABLED
static void report_anchor_accel(const rx_listener_pckt_t *packet, perf_sample_t *obs)
{
    static accel_sample_t samples[16];
    static uint8_t payload[10 + sizeof(samples)];
    if (!usb_report_session() || !board_accel_hz())
        return;
    unsigned n = board_accel_peek(samples, 16, obs);
    if (!n)
        return;
    uint16_t hz = board_accel_hz(), lost = board_accel_drops();
    payload[0] = packet ? packet->msg.data[2] : 0;
    if (packet)
        memcpy(payload+1, packet->timeStamp, 5);
    else
        memset(payload+1, 0, 5);
    memcpy(payload+6, &hz, 2);
    memcpy(payload+8, &lost, 2);
    memcpy(payload+10, samples, sizeof(*samples)*n);
    if (queue_wire(WIRE_ACCEL, payload, 10 + sizeof(*samples)*n, obs))
        board_accel_consume(n);
}
#endif

bool listener_hold_rx_for_cir(const rx_listener_pckt_t *packet, uint16_t fp_index_q6, perf_sample_t *obs)
{
    if (!is_tag_blink(packet))
        return false;
    if (obs)
    {
        perf_blink(obs, packet->msg.data[2]);
        obs->r.mac = packet->msg.data[7] | (packet->msg.data[8] << 8);
    }
    if (!listener_get_cir())
        return false;
    if (obs)
        obs->r.flags |= PERF_CIR_REQUEST;
    capture_t *c = captures[0].owner ? &captures[1] : &captures[0];
    if (pending || c->owner || fp_index_q6 == UINT16_MAX)
        return false;

    c->owner = packet;
    c->obs = obs;
    c->session = cir_session;
    c->window = cir_window;
    c->fp = fp_index_q6;
    pending = c;
    return true;
}

static void read_pending_cir(capture_t *c, uint32_t awake)
{
    perf_sample_t *obs = c->obs;
    if (obs)
        obs->r.task = (int32_t)(awake - obs->r.start) < 0 ? perf_now() - obs->r.start : awake - obs->r.start;
    uint16_t samples = 0;
    /* The RX callback left the radio idle, so the saved CIR is still current. */
    bool read_cir = c->session == cir_session && listener_get_cir() &&
                    qplatform_uwb_interrupt_disable() == QERR_SUCCESS;
    if (read_cir)
    {
        /* Same PRF selection as the Listener's Ipatov RSSI diagnostics. */
        const uint16_t limit = get_dwt_config()->rxCode > 8 ? DWT_CIR_LEN_IP_PRF64 : DWT_CIR_LEN_IP_PRF16;
        const uint16_t first_path = c->fp / 64U;
        if (first_path < limit)
        {
            const uint16_t before = c->window >> 16;
            const uint16_t from_first = c->window & UINT16_MAX;
            c->first = first_path > before ? first_path - before : 0;
            const uint16_t end = MIN(limit, first_path + from_first);
            samples = end - c->first;
            uint32_t started = obs ? perf_now() : 0;
            cir_dma_failed = false;
            cir_dma_next = c->line + CIR_HEADER_BYTES;
            int result = dwt_readcir_48b(cir_dma_next, DWT_ACC_IDX_IP_M, c->first, samples);
            cir_dma_next = NULL;
            if (result != DWT_SUCCESS || cir_dma_failed)
            {
                samples = 0;
            }
            if (obs)
            {
                obs->r.cir = perf_now() - started;
                obs->r.cir_samples = samples;
                if (samples)
                    obs->r.cir_ready = perf_now() - obs->r.start;
            }
        }
    }

    unsigned int lock = qirq_lock();
    c->samples = samples;
    pending = NULL;
    uint32_t started = obs ? perf_now() : 0;
    int result = dwt_rxenable(DWT_START_RX_IMMEDIATE);
    if (obs)
    {
        obs->r.rx_cmd = perf_now() - started;
        if (result == DWT_SUCCESS)
            obs->r.ready = perf_now() - obs->r.start;
        else
            obs->r.flags |= PERF_RX_ERROR;
    }
    if (read_cir)
    {
        qplatform_uwb_interrupt_enable();
    }
    qirq_unlock(lock);
}

static void report_pending_cir(const rx_listener_pckt_t *p, perf_sample_t *obs)
{
    capture_t *c = captures[0].owner == p ? &captures[0] : &captures[1];
    if (c->owner != p)
        return;
    if (c->samples && c->session == cir_session && listener_get_cir())
    {
        /* Overlap the short RX/IMU USB transfer with building the CIR. */
        try_flush_before_cir();
        uint32_t started = obs ? perf_now() : 0;
        memcpy(c->line, p->msg.data+7, 2);
        c->line[2] = p->msg.data[2];
        memcpy(c->line+3, p->timeStamp, 5);
        memcpy(c->line+8, &c->first, 2);
        memcpy(c->line+10, &c->fp, 2);
        int16_t signal[2] = {p->rsl100, p->fsl100};
        memcpy(c->line+12, signal, 4);
        if (obs)
            obs->r.binary += perf_now() - started;
        queue_wire(WIRE_CIR, c->line, CIR_HEADER_BYTES + 6*c->samples, obs);
    }
    c->owner = NULL;
}
#endif

volatile bool g_tsync_req       = false;
volatile bool g_listener_active = false;

/* RX1 broadcasts a complete schedule every period. Updates take effect on the next Sync. */
volatile bool g_sync_master = false;
static schedule_t schedule = {0xa9, 1, 1, 20, 400, {{2, 2000}}};
static unsigned slot_count = 1;

void listener_schedule(const schedule_t *s, unsigned count)
{
    unsigned lock = qirq_lock();
    schedule = *s;
    slot_count = count;
    g_sync_master = true;
    qirq_unlock(lock);
    listener_task_notify();
}

#define TICKS_MS 249600U
static uint32_t sync_wait_ms(void)
{
    static uint32_t id, target;
    static bool armed;
    static uint8_t frame[127] = {0x41, 0x88, 0, 0x26, 0, 0xff, 0xff, 1, 0};
    if (!g_sync_master)
    {
        armed = false;
        return 20;
    }
    unsigned lock = qirq_lock();
    uint32_t now = uwb_now_hi32();
    if (!armed)
    {
        target = now + TICKS_MS;
        armed = true;
    }
    int32_t remaining = (int32_t)(target - now);
    if (remaining > (int32_t)(TICKS_MS * 3 / 2))
    {
        qirq_unlock(lock);
        return MAX(1, remaining / (int32_t)TICKS_MS - 1);
    }
    if (pending || qplatform_uwb_interrupt_disable() != QERR_SUCCESS)
    {
        ++stats.sync_defer;
        qirq_unlock(lock);
        return 1;
    }
    unsigned length = 25 + 4*slot_count;
    memcpy(frame+15, &schedule, length-17);
    uint32_t period = TICKS_MS * schedule.period_ms;
    qirq_unlock(lock);

    /* Do not transmit immediately if the slot is already late. */
    if (remaining > (int32_t)(TICKS_MS/8))
    {
        dwt_forcetrxoff();
        frame[2] = (uint8_t)id;
        sync_id_write(frame+9, id);
        dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
        dwt_writetxdata(length-2, frame, 0);
        dwt_writetxfctrl(length, 0, 0);
        dwt_setdelayedtrxtime(target);
        ++stats.sync_try;
        bool ok = dwt_starttx(DWT_START_TX_DELAYED) == DWT_SUCCESS;
        if (!ok)
            ++stats.sync_reject;
        while (ok && !(dwt_readsysstatuslo() & DWT_INT_TXFRS_BIT_MASK))
            if ((int32_t)(uwb_now_hi32() - target) > (int32_t)TICKS_MS)
            {
                ++stats.sync_timeout;
                ok = false;
            }
        uint8_t report[9];
        if (ok)
        {
            ++stats.sync_ok;
            memcpy(report, &id, 4);
            dwt_readtxtimestamp(report+4);
        }
        else
            dwt_forcetrxoff();
        dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
        dwt_rxenable(DWT_START_RX_IMMEDIATE);
        qplatform_uwb_interrupt_enable();
        if (ok)
            queue_wire(WIRE_TX, report, sizeof(report), NULL);
    }
    else
    {
        ++stats.sync_late;
        qplatform_uwb_interrupt_enable();
    }
    ++id;
    target += period;
    if (remaining < -(int32_t)period)
        target = now + period;
    return 1;
}

extern const struct command_s known_subcommands_listener;

#define LISTENER_TASK_STACK_SIZE_BYTES 2048

static void report_rx(const rx_listener_pckt_t *p, perf_sample_t *obs)
{
    if (p->rxDataLen < 11 || p->rxDataLen > 127)
        return;
    uint32_t started = obs ? perf_now() : 0;
    uint8_t bytes[11+127];
    int16_t fields[3] = {p->clock_offset, p->rsl100, p->fsl100};
    memcpy(bytes, p->timeStamp, 5);
    memcpy(bytes+5, fields, sizeof(fields));
    memcpy(bytes+11, p->msg.data, p->rxDataLen);
    if (obs)
        obs->r.binary += perf_now() - started;
    queue_wire(WIRE_RX, bytes, 11+p->rxDataLen, obs);
}

/**
 * @brief DW3000 RX : Listener RTOS implementation
 */
static task_signal_t reportTask;
static volatile unsigned ready_head;

static void ReportTask(void *arg)
{
    (void)arg;
    listener_info_t *info = getListenerInfoPtr();
    const unsigned size = sizeof(info->rxPcktBuf.buf) / sizeof(info->rxPcktBuf.buf[0]);
    int signal;
    unsigned requested_hz = UINT32_MAX;
    TickType_t last_probe = 0;
    while (!reportTask.Exit)
    {
        ++stats.report_loops;
        (void)qsignal_wait(reportTask.signal, &signal, 5);
        TickType_t now = xTaskGetTickCount();
        unsigned imu_rate = stats.imu_requested;
        if (board_accel_hz() != imu_rate &&
            (imu_rate != requested_hz || now - last_probe >= pdMS_TO_TICKS(1000)))
        {
            requested_hz = imu_rate;
            last_probe = now;
            if (!board_accel_rate(requested_hz))
                ++stats.imu_init_fail;
        }
        unsigned tail = info->rxPcktBuf.tail;
        if (tail == ready_head)
            report_anchor_accel(NULL, NULL);
        while (tail != ready_head && !reportTask.Exit)
        {
            rx_listener_pckt_t *p = &info->rxPcktBuf.buf[tail];
            perf_sample_t *obs = perf_rx_get(tail);
            if (obs && obs->r.seq == UINT32_MAX)
                obs = NULL;
            if (obs && obs->r.task == UINT32_MAX)
                obs->r.task = perf_now() - obs->r.start;
            listener_signal(tail, p, obs);
            report_rx(p, obs);
            report_anchor_accel(p, obs);
            report_pending_cir(p, obs);
            if (obs)
            {
                obs->reports_finished = true;
                perf_finish(obs);
            }
            tail = (tail + 1) & (size - 1);
            unsigned lock = qirq_lock();
            info->rxPcktBuf.tail = tail;
            qirq_unlock(lock);
            NotifyFlushTask();
            perf_poll();
        }
        perf_poll();
    }
    board_accel_stop();
    reportTask.Exit = 2;
    while (reportTask.Exit == 2)
        qtime_msleep(1);
}

static void ListenerTask(void *arg)
{
    g_listener_active = true;
    (void)arg;
    listener_info_t *pListenerInfo;
    int signal_value;
    unsigned int lock;
    enum qerr wr;

    while (!(pListenerInfo = getListenerInfoPtr()))
    {
        qtime_msleep(5);
    }

    lock = qirq_lock();
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
    qirq_unlock(lock);

    while (listenerTask.Exit == 0)
    {
        /* 타임아웃을 두어 수신이 없어도 주기적으로 깨어난다. */
        ++stats.listener_loops;
        wr = qsignal_wait(listenerTask.signal, &signal_value, sync_wait_ms());
        if (wr == QERR_SUCCESS && signal_value == STOP_TASK)
        {
            break;
        }
        /* Freeze both positions before rearming the radio. New ISR entries wait for the next pass. */
        lock = qirq_lock();
        unsigned head = pListenerInfo->rxPcktBuf.head;
        capture_t *capture = pending;
        qirq_unlock(lock);
        if (capture)
            read_pending_cir(capture, capture->obs ? perf_now() : 0);
        if (ready_head != head)
        {
            ready_head = head;
            (void)qsignal_raise(reportTask.signal, LISTENER_DATA);
        }

        /* CLI TSYNC (구방식, 호환용) */
        if (g_tsync_req)
        {
            g_tsync_req = false;

            lock = qirq_lock();
            uint32_t sys_ts = uwb_now_hi32();
            qirq_unlock(lock);
            uint32_t id_lo  = *(volatile uint32_t *)0x10000060;
            uint32_t id_hi  = *(volatile uint32_t *)0x10000064;

            char tsync_str[80];
            int  len = sprintf(tsync_str, "TSYNC: 0x%08lX ID: %08lX%08lX\r\n",
                               sys_ts, id_hi, id_lo);
            port_tx_msg((uint8_t *)tsync_str, len);
        }

    }
    g_sync_master = false;
    listenerTask.Exit = 2;
    while (listenerTask.Exit == 2)
    {
        qtime_msleep(1);
    }
    g_listener_active = false;
}

void listener_task_notify(void)
{
    if (listenerTask.thread)
    {
        /* A queued wakeup also covers this packet. */
        (void)qsignal_raise(listenerTask.signal, LISTENER_DATA);
    }
}

bool listener_task_started(void)
{
    return (listenerTask.thread != NULL);
}

/**
 * @brief Setup Listener task. Only setup, do not start.
 */
static void listener_setup_tasks(void)
{
    ready_head = getListenerInfoPtr()->rxPcktBuf.tail;
    reportTask.Exit = listenerTask.Exit = 0;
    reportTask.signal = qsignal_init();
    reportTask.task_stack = qmalloc(LISTENER_TASK_STACK_SIZE_BYTES);
    if (!reportTask.signal || !reportTask.task_stack)
        error_handler(1, _ERR_Create_Task_Bad);
    reportTask.thread = qthread_create(ReportTask, NULL, "Reports", reportTask.task_stack,
                                      LISTENER_TASK_STACK_SIZE_BYTES, QTHREAD_PRIORITY_ABOVE_NORMAL);
    if (!reportTask.thread)
        error_handler(1, _ERR_Create_Task_Bad);
    listenerTask.signal = qsignal_init();
    if (!listenerTask.signal)
    {
        error_handler(1, _ERR_Create_Task_Bad);
    }

    size_t task_size = LISTENER_TASK_STACK_SIZE_BYTES;
    listenerTask.task_stack = qmalloc(task_size);

    listenerTask.thread = qthread_create(ListenerTask, NULL, "Listener", listenerTask.task_stack, LISTENER_TASK_STACK_SIZE_BYTES, PRIO_RxTask);
    if (!listenerTask.thread)
    {
        error_handler(1, _ERR_Create_Task_Bad);
    }
}

void listener_terminate(void)
{
    g_sync_master = false;
#ifdef USB_ENABLE
    listener_set_cir(false);
    perf_enable(false);
#endif

    listenerTask.Exit = reportTask.Exit = 1;
    (void)qsignal_raise(listenerTask.signal, STOP_TASK);
    (void)qsignal_raise(reportTask.signal, STOP_TASK);
    while (listenerTask.Exit != 2 || reportTask.Exit != 2)
        qtime_msleep(1);
    g_listener_active = false;
    terminate_task(&reportTask);
    enum qerr r = qplatform_deinit();
    if (r != QERR_SUCCESS)
    {
        diag_printf("qplatform_deinit() failed, error %d.\r\n", r);
        error_handler(1, _ERR_INIT);
    }

    terminate_task(&listenerTask);
#ifdef USB_ENABLE
    pending = NULL;
    captures[0].owner = captures[1].owner = NULL;
#endif
    listener_process_terminate();

    qplatform_uwb_reset();
    qpwr_uwb_sleep();
}

void listener_helper(void const *argument)
{
    (void)argument;

    error_e err = listener_process_init();
    if (err != _NO_ERR)
    {
        diag_printf("listener_process_init() failed, error %d\r\n", err);
        error_handler(1, err);
    }

    listener_setup_tasks();

    err = listener_process_start();
    if (err != _NO_ERR)
    {
        listener_terminate();
    }
}

#ifdef USB_ENABLE
#define LISTENER_SUBCOMMAND_COUNT 6
#else
#define LISTENER_SUBCOMMAND_COUNT 2
#endif
static const struct subcommand_group_s listener_subcommands = {
    "LISTENER Options", &known_subcommands_listener, LISTENER_SUBCOMMAND_COUNT};

const app_definition_t helpers_app_listener[] __attribute__((section(".known_apps"))) = {
    {"LISTENER", mAPP, listener_helper, listener_terminate, waitForCommand, command_parser, &listener_subcommands}};
