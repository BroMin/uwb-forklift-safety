/**
 * @file      listener_fn.c
 *
 * @brief     Command implementation for Listener application
 *
 * @author    Qorvo Applications
 *
 * @copyright SPDX-FileCopyrightText: Copyright (c) 2024 Qorvo US, Inc.
 *            SPDX-License-Identifier: LicenseRef-QORVO-2
 *
 */

#include <stdio.h>
#include <string.h>

#include "cmd_fn.h"
#include "cmd.h"
#include "EventManager.h"
#include "listener.h"
#include "listener_cir.h"
#include "board_accel.h"
#include "reporter.h"
#include "qmalloc.h"
#include "qirq.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usb_uart_tx.h"
#include "deca_dbg.h"

const char COMMENT_LSTAT[] = {"Displays the statistics inside the Listener application."};
const char COMMENT_LISTENER[] = {"Listen for the UWB packets using the UWB configuration and displays.\r\n"
                                 "1/ Maximum 127 bytes of a payload. \r\n"
                                 "2/ \"TS4ns\":Timestamp of each valid frame reception. \r\n"
                                 "3/ \"O\": Crystal frequency offset in ppm units. \r\n"
                                 "4/ RSL,FSL: RX Level and First Path Power level (dBm)."};

extern const app_definition_t helpers_app_listener[];

extern volatile bool g_sync_master;

#ifdef USB_ENABLE
static const char COMMENT_CIR[] = {"Enable/disable J20 CIR reports for tag Blinks. Usage: CIR 1"};

REG_FN(f_imurate)
{
    unsigned hz;
    char extra;
    if (sscanf(text, "%*s %3u %c", &hz, &extra) != 1 || !board_accel_valid_rate(hz))
        return CMD_FN_RET_KO;
    listener_imu_rate(hz);
    diag_printf("IMURATE: %u\r\n", hz);
    return CMD_FN_RET_OK;
}

REG_FN(f_cir)
{
    int value;
    char extra;
    int fields = sscanf(text, "%*s %d %c", &value, &extra);
    if (fields == 1 && (value == 0 || value == 1))
    {
        listener_set_cir(value == 1);
    }
    else if (fields > 0)
    {
        return CMD_FN_RET_KO;
    }
    diag_printf("CIR: %d\r\n", listener_get_cir() ? 1 : 0);
    return CMD_FN_RET_OK;
}

REG_FN(f_cirwin)
{
    unsigned before, after;
    char extra;
    int fields = sscanf(text, "%*s %4u %4u %c", &before, &after, &extra);
    if (fields > 0 && (fields != 2 || !listener_set_cir_window(before, after)))
    {
        return CMD_FN_RET_KO;
    }
    uint32_t window = listener_get_cir_window();
    diag_printf("CIRWIN: %u %u\r\n", (unsigned)(window >> 16), (unsigned)(window & UINT16_MAX));
    return CMD_FN_RET_OK;
}

REG_FN(f_schedule)
{
    schedule_t s = {.marker = 0xa9, .format = 1};
    unsigned revision, period, rate, count = 0;
    int used = 0;
    if (sscanf(text, "%*s %5u %4u %3u%n", &revision, &period, &rate, &used) != 3 ||
        !used || revision > UINT16_MAX || period > 1000 || rate > 400)
        return CMD_FN_RET_KO;
    s.revision = revision;
    s.period_ms = period;
    s.hz = rate;
    const char *p = text + used;
    while (*p)
    {
        if (!strchr(" \t\r\n", *p))
            return CMD_FN_RET_KO;
        p += strspn(p, " \t\r\n");
        if (!*p)
            break;
        unsigned mac, delay;
        used = 0;
        if (count == MAX_SLOTS || sscanf(p, "%5u:%5u%n", &mac, &delay, &used) != 2 ||
            !used || mac > UINT16_MAX || delay > UINT16_MAX)
            return CMD_FN_RET_KO;
        s.slots[count++] = (slot_t){mac, delay};
        p += used;
    }
    if (!valid_schedule(&s, count))
        return CMD_FN_RET_KO;
    listener_schedule(&s, count);
    diag_printf("SCHED: %u\r\n", revision);
    return CMD_FN_RET_OK;
}
#endif

const char COMMENT_SYNCM[] = {"Enable/disable sync master TX. Usage: SYNCM 1"};

REG_FN(f_syncm)
{
    char cmd[10];
    int  v = 0;
    if (sscanf(text, "%9s %d", cmd, &v) == 2)
    {
        g_sync_master = (v != 0);
    }
    diag_printf("SYNCM: %d\r\n", g_sync_master ? 1 : 0);
    return (CMD_FN_RET_OK);
}

/**
 * @brief   defaultTask will start listener user application
 */
REG_FN(f_listen_start)
{
    /* Set mode to 2*/
    listener_set_mode(2);

    app_definition_t *app_ptr = (app_definition_t *)&helpers_app_listener[0];
    EventManagerRegisterApp((void *)&app_ptr);

    return (CMD_FN_RET_OK);
}

REG_FN(f_lstat)
{
    enum { capacity = 960, prefix = 6 };
    char *str = qmalloc(capacity);
    if (!str)
        return CMD_FN_RET_KO;

    /* Only the snapshot needs a critical section. USB output may block. */
    unsigned lock = qirq_lock();
    listener_info_t *info = getListenerInfoPtr();
    dwt_readeventcounters(&info->event_counts);
    const dwt_deviceentcnts_t e = info->event_counts;
    const unsigned sfdd = info->event_counts_sfd_detect;
    const unsigned ticks = xTaskGetTickCount();
    const listener_stats_t d = listener_stats();
    const accel_stats_t a = board_accel_stats();
    const wire_stats_t w = wire_stats();
    qirq_unlock(lock);

    int len = snprintf(str + prefix, capacity - prefix,
        "{\"RX Events\":{\"CRCG\":%u,\"CRCB\":%u,\"ARFE\":%u,\"PHE\":%u,\"RSL\":%u,"
        "\"SFDTO\":%u,\"PTO\":%u,\"FTO\":%u,\"SFDD\":%u,\"TXF\":%u,"
        "\"Diag\":{\"ticks\":%u,\"listener\":%u,\"reports\":%u,"
        "\"sync_try\":%u,\"sync_ok\":%u,\"sync_fail\":%u,\"reject\":%u,\"timeout\":%u,"
        "\"late\":%u,\"defer\":%u,\"imu_request\":%u,\"imu_hz\":%u,\"imu_ready\":%u,"
        "\"imu_fail\":%u,\"samples\":%u,\"lost\":%u,\"i2c_err\":%u,"
        "\"usb_open\":%u,\"queued\":%u,\"queue_fail\":%u,\"closed\":%u,"
        "\"full\":%u,\"busy\":%u,\"submit_fail\":%u}}}\r\n",
        (unsigned)e.CRCG, (unsigned)e.CRCB, (unsigned)e.ARFE, (unsigned)e.PHE, (unsigned)e.RSL,
        (unsigned)e.SFDTO, (unsigned)e.PTO, (unsigned)e.RTO, sfdd, (unsigned)e.TXF,
        ticks, (unsigned)d.listener_loops, (unsigned)d.report_loops,
        (unsigned)d.sync_try, (unsigned)d.sync_ok, (unsigned)(d.sync_reject + d.sync_timeout),
        (unsigned)d.sync_reject, (unsigned)d.sync_timeout, (unsigned)d.sync_late,
        (unsigned)d.sync_defer, (unsigned)d.imu_requested, (unsigned)a.hz, (unsigned)a.ready,
        (unsigned)d.imu_init_fail, (unsigned)a.samples, (unsigned)a.lost, (unsigned)a.errors,
        (unsigned)(usb_report_session() != 0), (unsigned)w.queued, (unsigned)(w.closed + w.full + w.busy),
        (unsigned)w.closed, (unsigned)w.full, (unsigned)w.busy, (unsigned)w.submit_fail);

    bool ok = false;
    if (len > 2 && len < capacity - prefix)
    {
        /* STAT lengths exclude both the JS header and trailing CRLF. */
        char header[prefix + 1];
        snprintf(header, sizeof(header), "JS%04X", (unsigned)(len - 2));
        memcpy(str, header, prefix);
        ok = reporter_instance.print(str, prefix + len) == _NO_ERR;
    }
    qfree(str);
    return ok ? CMD_FN_RET_OK : CMD_FN_RET_KO;
}

const struct command_s known_app_listener[] __attribute__((section(".known_commands_app"))) = {
    {"LISTENER", mIDLE, f_listen_start, COMMENT_LISTENER},
};

const struct command_s known_subcommands_listener[] __attribute__((section(".known_app_subcommands"))) = {
    {"LSTAT", mAPP, f_lstat,  COMMENT_LSTAT},
    {"SYNCM", mAPP, f_syncm,  COMMENT_SYNCM},
#ifdef USB_ENABLE
    {"IMURATE", mAPP, f_imurate, "Set accelerometer ODR in Hz (0 off)"},
    {"CIR", mAPP, f_cir, COMMENT_CIR},
    {"CIRWIN", mAPP, f_cirwin, "Read/set CIR window: CIRWIN <before> <from first path>"},
    {"SCHED", mAPP, f_schedule, "SCHED revision period_ms hz mac:delay_us ..."},
#endif
};
