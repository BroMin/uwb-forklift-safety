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

#include <assert.h>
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
    char *str = qmalloc(MAX_STR_SIZE);

    if (str)
    {
        unsigned int lock = qirq_lock();
        int hlen, str_len;
        /* Listener RX Event Counts object. */
        listener_info_t *info = getListenerInfoPtr();
        dwt_readeventcounters(&info->event_counts);
        /* Reserve space for length of JS object. */
        str_len = sprintf(str, "JS%04X", 0x5A5A);
        hlen = str_len;
        str_len += sprintf(&str[str_len], "{\"RX Events\":{\r\n");
        str_len += sprintf(&str[str_len], "\"CRCG\":%d,\r\n", (int)info->event_counts.CRCG);
        str_len += sprintf(&str[str_len], "\"CRCB\":%d,\r\n", (int)info->event_counts.CRCB);
        str_len += sprintf(&str[str_len], "\"ARFE\":%d,\r\n", (int)info->event_counts.ARFE);
        str_len += sprintf(&str[str_len], "\"PHE\":%d,\r\n", (int)info->event_counts.PHE);
        str_len += sprintf(&str[str_len], "\"RSL\":%d,\r\n", (int)info->event_counts.RSL);
        str_len += sprintf(&str[str_len], "\"SFDTO\":%d,\r\n", (int)info->event_counts.SFDTO);
        str_len += sprintf(&str[str_len], "\"PTO\":%d,\r\n", (int)info->event_counts.PTO);
        str_len += sprintf(&str[str_len], "\"FTO\":%d,\r\n", (int)info->event_counts.RTO);
        str_len += sprintf(&str[str_len], "\"SFDD\":%d}}", (int)info->event_counts_sfd_detect);
        /* Add formatted 4X of length, this will erase first '{'. */
        sprintf(&str[2], "%04X", str_len - hlen);
        /* Restore the start bracket. */
        str[hlen] = '{';
        str_len += sprintf(&str[strlen(str)], "\r\n");
        reporter_instance.print((char *)str, str_len);

        assert(str_len <= MAX_STR_SIZE);

        qfree(str);

        qirq_unlock(lock);
    }
    return (CMD_FN_RET_OK);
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
