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
#if defined(USB_ENABLE) && defined(BOARD_ACCEL_ENABLED)
#include "board_accel.h"
#endif

static task_signal_t listenerTask;

#ifdef USB_ENABLE
#define CIR_SAMPLE_BYTES 6
#define CIR_MAX_SAMPLES DWT_CIR_LEN_IP_PRF64
#define CIR_HEADER_BYTES 16
#define TAG_RELAY_TIMEOUT_MS 24000U

/* The radio owns one pending capture. USB may still be draining its predecessor. */
typedef struct {
    const rx_listener_pckt_t *volatile owner;
    uint32_t session, window;
    uint16_t fp, first, samples;
    perf_sample_t *obs;
    uint8_t line[CIR_HEADER_BYTES + CIR_MAX_SAMPLES * CIR_SAMPLE_BYTES];
} capture_t;
static capture_t captures[2];
static capture_t *volatile pending;
static volatile uint32_t cir_session;
static volatile uint32_t cir_window = (32U << 16) | 128U;
static volatile unsigned imu_rate = 50;

void listener_imu_rate(unsigned rate)
{
    imu_rate = rate;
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
            if (dwt_readcir_48b(c->line + CIR_HEADER_BYTES, DWT_ACC_IDX_IP_M, c->first, samples) != DWT_SUCCESS)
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

/* ------------------------------------------------------------------
 * 동기 마스터
 *
 * 앵커 4대 중 1대가 시각 기준 역할을 겸한다. CLI 'SYNCM 1' 로 켠다.
 *
 * 별도 스레드를 만들지 않고 ListenerTask 안에서 처리한다.
 *  - 이 태스크에서 SPI 를 쓰는 것은 기존 TSYNC 블록으로 이미 검증됨
 *  - qsignal_wait 에 타임아웃을 주어 수신이 없어도 주기적으로 깨어남
 *
 * 송신 간격은 규칙적일 필요가 없다. 실제 송신 시각을 그대로 보고하므로
 * 호스트는 들어온 타임스탬프를 쓰면 된다.
 * ------------------------------------------------------------------ */

volatile bool g_sync_master = false;

#ifdef USB_ENABLE
static tag_period_t tag_relay;
static uint32_t tag_relay_session;
static uint32_t tag_relay_started_tick;

bool listener_set_tag_period(const tag_period_t *period)
{
    const uint32_t session = usb_report_session();
    unsigned int lock = qirq_lock();
    const bool accepted = session && g_sync_master;
    if (accepted)
    {
        tag_relay = *period;
        tag_relay_session = session;
        tag_relay_started_tick = (uint32_t)qtime_get_uptime_ticks();
    }
    qirq_unlock(lock);
    return accepted;
}

static void finish_tag_relay(const rx_listener_pckt_t *packet)
{
    tag_period_t reply;
    if (packet->rxDataLen < 23 + TAG_PERIOD_BYTES || !is_tag_blink(packet) ||
        !tag_period_read(packet->msg.data + packet->rxDataLen - 2 - TAG_PERIOD_BYTES, &reply))
    {
        return;
    }
    unsigned int lock = qirq_lock();
    if (tag_relay.request_id == reply.request_id && tag_relay.period_ms == reply.period_ms)
    {
        tag_relay.request_id = 0;
    }
    qirq_unlock(lock);
}
#endif

/* qsignal_wait 타임아웃(ms). 수신이 전혀 없을 때의 동기 주기가 된다. */
#define SYNC_WAIT_MS   20
/* 수신이 활발할 때: 몇 패킷마다 동기를 보낼지 */
#define SYNC_EVERY_N   10
/* TXFRS 대기 가드 — 무한 루프로 보드가 굳는 것을 방지 */
#define SYNC_TX_GUARD  200000

#define SYNC_HEADER_LEN 9U
#define SYNC_FCS_LEN 2U
#define SYNC_FRAME_LEN (SYNC_HEADER_LEN + SYNC_ID_BYTES + SYNC_FCS_LEN)
static uint8_t sync_frame[SYNC_FRAME_LEN + TAG_PERIOD_BYTES] = {
    0x41, 0x88, 0x00,        /* 0-2  FC, FC, SeqNum        */
    0x26, 0x00,              /* 3-4  PAN ID                */
    0xFF, 0xFF,              /* 5-6  Broadcast             */
    0x01, 0x00,              /* 7-8  Source MAC = 0x0001   */
    /* 9부터 Sync ID와 선택적 주기 요청을 기록한다. FCS는 칩이 붙인다. */
};

/**
 * @brief 동기 프레임 1회 송신 후 실제 송신 시각을 UART 로 보고한다.
 *
 * 마스터는 라즈베리파이에 USB 로 직접 연결되어 있으므로 송신 시각을
 * UWB 페이로드에 실을 필요가 없다.
 */
static void sync_tx_once(void)
{
    static uint32_t id = 0;
    uint8_t  ts[5] = {0};
    uint32_t guard = SYNC_TX_GUARD;
    bool     ok;
    uint16_t length = SYNC_FRAME_LEN;

    unsigned int lock = qirq_lock();

#ifdef USB_ENABLE
    if (pending)
    {
        qirq_unlock(lock);
        return;
    }
    if (tag_relay.request_id)
    {
        /* Subtract tick counts directly. The SDK's 32-bit microsecond conversion wraps early. */
        const uint32_t elapsed_ticks = (uint32_t)qtime_get_uptime_ticks() - tag_relay_started_tick;
        if (tag_relay_session == usb_report_session() && elapsed_ticks < pdMS_TO_TICKS(TAG_RELAY_TIMEOUT_MS))
        {
            tag_period_write(sync_frame + SYNC_FRAME_LEN - SYNC_FCS_LEN, &tag_relay);
            length += TAG_PERIOD_BYTES;
        }
        else
        {
            tag_relay.request_id = 0;
        }
    }
#endif
    dwt_forcetrxoff();
    sync_frame[2] = (uint8_t)id;
    sync_id_write(sync_frame + SYNC_HEADER_LEN, id);
    dwt_writetxdata(length - SYNC_FCS_LEN, sync_frame, 0);
    dwt_writetxfctrl(length, 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);

    while (!(dwt_readsysstatuslo() & DWT_INT_TXFRS_BIT_MASK) && --guard)
    {
        /* busy wait */
    }
    ok = (guard != 0);

    if (ok)
    {
        dwt_readtxtimestamp(ts);          /* ts[0] = LSB */
    }
    dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
    dwt_rxenable(DWT_START_RX_IMMEDIATE); /* 수신 복귀 */

    qirq_unlock(lock);

    if (ok)
    {
        uint8_t report[9];
        memcpy(report, &id, 4);
        memcpy(report+4, ts, 5);
        queue_wire(WIRE_TX, report, sizeof(report), NULL);
    }

    id++;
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
    board_accel_start();
    while (!reportTask.Exit)
    {
        (void)qsignal_wait(reportTask.signal, &signal, 5);
        if (board_accel_hz() != imu_rate)
            board_accel_rate(imu_rate);
        unsigned tail = info->rxPcktBuf.tail;
        if (tail == ready_head)
            report_anchor_accel(NULL, NULL);
        while (tail != ready_head && !reportTask.Exit)
        {
            const rx_listener_pckt_t *p = &info->rxPcktBuf.buf[tail];
            perf_sample_t *obs = perf_rx_get(tail);
            if (obs && obs->r.seq == UINT32_MAX)
                obs = NULL;
            if (obs && obs->r.task == UINT32_MAX)
                obs->r.task = perf_now() - obs->r.start;
            report_rx(p, obs);
            if (g_sync_master)
                finish_tag_relay(p);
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
    uint32_t rx_since_sync = 0;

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
        wr = qsignal_wait(listenerTask.signal, &signal_value, SYNC_WAIT_MS);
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

        /* ---- 동기 마스터: 수신 유무와 무관하게 주기적 송신 ---- */
        if (g_sync_master)
        {
            if (wr != QERR_SUCCESS || ++rx_since_sync >= SYNC_EVERY_N)
            {
                rx_since_sync = 0;
                sync_tx_once();
            }
        }

        /* CLI TSYNC (구방식, 호환용) */
        if (g_tsync_req)
        {
            g_tsync_req = false;

            uint32_t sys_ts = dwt_readsystimestamphi32();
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
    unsigned int lock = qirq_lock();
    tag_relay.request_id = 0;
    qirq_unlock(lock);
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
