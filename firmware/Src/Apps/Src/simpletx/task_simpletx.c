#include "simpletx.h"
#include "app.h"
#include "cmd.h"
#include "cmd_fn.h"
#include "HAL_error.h"
#include "int_priority.h"
#include "qmalloc.h"
#include "qtime.h"
#include "qthread.h"
#include "qpwr.h"
#include "qplatform.h"
#include "EventManager.h"
#include "deca_dbg.h"
#include "FreeRTOS.h"
#include "task.h"
#include "qirq.h"
#include <stdio.h>
#include <string.h>
#ifdef BOARD_ACCEL_ENABLED
#include "board_accel.h"
#endif

#define SIMPLETX_TASK_STACK_SIZE 2048
#define TX_INTERVAL_MS 75U
#define TX_SLEEP_SLICE_MS 20U
#define IDLE_SYNC_INTERVAL_MS 200U
#ifdef BOARD_ACCEL_ENABLED
#define TAG_IMU_DEFAULT 1U
#else
#define TAG_IMU_DEFAULT 0U
#endif

static struct qthread *simpletx_thread = NULL;
static uint8_t *simpletx_stack = NULL;
static volatile int simpletx_exit = 0;
/* Period and IMU enable are read together by the TX task. */
static volatile uint32_t tag_settings = (TX_INTERVAL_MS << 1) | TAG_IMU_DEFAULT;
static uint32_t tag_period_request_id;

static bool apply_wireless_period(const tag_period_t *period)
{
    if (period->request_id == tag_period_request_id)
    {
        return false;
    }
    unsigned int lock = qirq_lock();
    tag_period_request_id = period->request_id;
    tag_settings = ((uint32_t)period->period_ms << 1) | (tag_settings & 1U);
    qirq_unlock(lock);
    return true;
}

static void SimpleTXTask(void *arg)
{
    (void)arg;
#ifdef BOARD_ACCEL_ENABLED
    bool imu_started = false;
#endif
    const uint32_t tick_rate = configTICK_RATE_HZ;
    while (!simpletx_exit) {
        if (simpletx_run_bench())
        {
            perf_poll();
            continue;
        }
        const uint32_t settings = tag_settings;
        tag_period_t period = {tag_period_request_id, (uint16_t)(settings >> 1)};
        const bool use_imu = (settings & 1U) != 0;
#ifdef BOARD_ACCEL_ENABLED
        if (use_imu != imu_started)
        {
            if (use_imu) board_accel_start();
            else board_accel_stop();
            imu_started = use_imu;
        }
#endif
        const uint32_t started = (uint32_t)qtime_get_uptime_ticks();
        simpletx_send_frame(&period, use_imu);
#ifdef BOARD_ACCEL_ENABLED
        perf_poll();
#endif
        apply_wireless_period(&period);
        /* Wait from this Blink's start and listen for changes during long periods. */
        uint32_t effective_settings = tag_settings;
        uint32_t next_idle_listen_ms = IDLE_SYNC_INTERVAL_MS;
        bool slept = false;
        while (!simpletx_exit && tag_settings == effective_settings)
        {
            const uint32_t elapsed_ticks = (uint32_t)qtime_get_uptime_ticks() - started;
            const uint32_t elapsed_ms = elapsed_ticks * 1000U / tick_rate;
            const uint32_t period_ms = effective_settings >> 1;
            if (elapsed_ms >= period_ms)
                break;
            const uint32_t remaining = period_ms - elapsed_ms;
            if (elapsed_ms >= next_idle_listen_ms && remaining >= SIMPLETX_IDLE_LISTEN_MS)
            {
                next_idle_listen_ms = elapsed_ms + IDLE_SYNC_INTERVAL_MS;
                simpletx_listen_while_idle(&period);
                if (apply_wireless_period(&period))
                {
                    effective_settings = tag_settings;
                }
                continue;
            }
            qtime_msleep_yield(remaining < TX_SLEEP_SLICE_MS ? remaining : TX_SLEEP_SLICE_MS);
            slept = true;
        }
        if (!slept && !simpletx_exit)
            qtime_msleep_yield(1);
    }
#ifdef BOARD_ACCEL_ENABLED
    board_accel_stop();
#endif
    simpletx_exit = 2;
    while (simpletx_exit == 2) qtime_msleep_yield(1);
}

void simpletx_terminate(void)
{
    simpletx_exit = 1;
    while (simpletx_exit != 2 && simpletx_thread) qtime_msleep_yield(5);
    if (simpletx_thread) { qthread_delete(simpletx_thread); simpletx_thread = NULL; }
    if (simpletx_stack)  { qfree(simpletx_stack); simpletx_stack = NULL; }
#ifdef BOARD_ACCEL_ENABLED
    perf_enable(false);
#endif
    simpletx_process_terminate();
    qplatform_uwb_reset();
    qpwr_uwb_sleep();
}

void simpletx_helper(void const *argument)
{
    (void)argument;
    error_e err = simpletx_process_init();
    if (err != _NO_ERR) { diag_printf("simpletx_process_init() failed: %d\r\n", err); return; }
    err = simpletx_process_start();
    if (err != _NO_ERR) { simpletx_terminate(); return; }
        simpletx_stack = qmalloc(SIMPLETX_TASK_STACK_SIZE);
    if (!simpletx_stack) {
        diag_printf("TAG: qmalloc failed\r\n");
        return;
    }
    simpletx_exit = 0;
    simpletx_thread = qthread_create(SimpleTXTask, NULL, "SimpleTX",
                                     simpletx_stack, SIMPLETX_TASK_STACK_SIZE, PRIO_RxTask);
    if (!simpletx_thread) {
        diag_printf("TAG: qthread_create failed\r\n");
        qfree(simpletx_stack); simpletx_stack = NULL;
        return;                      /* error_handler 호출하지 않음 */
    }
    diag_printf("TAG: thread ok\r\n");
}

REG_FN(f_bench)
{
    unsigned interval, count, hz;
    char extra;
    if (sscanf(text, "%*s %6u %5u %3u %c", &interval, &count, &hz, &extra) != 3 ||
        !simpletx_bench(interval, count, hz))
        return CMD_FN_RET_KO;
    diag_printf("BENCH: %u %u %u\r\n", interval, count, hz);
    return CMD_FN_RET_OK;
}

REG_FN(f_tagcfg)
{
    const char *args = text + strcspn(text, " \t");
    args += strspn(args, " \t");
    if (*args)
    {
        unsigned imu, period_ms;
        char extra;
        if (strpbrk(args, " \t") == NULL || sscanf(args, "%1u %5u %c", &imu, &period_ms, &extra) != 2 ||
            imu > TAG_IMU_DEFAULT || period_ms < 1 || period_ms > TAG_PERIOD_MAX_MS)
            return CMD_FN_RET_KO;
        tag_settings = (period_ms << 1) | imu;
    }
    const uint32_t settings = tag_settings;
    diag_printf("TAGCFG: %u %u\r\n", (unsigned)(settings & 1U), (unsigned)(settings >> 1));
    return CMD_FN_RET_OK;
}

const struct command_s known_subcommands_simpletx[] __attribute__((section(".known_app_subcommands"))) = {
    {"BENCH", mAPP, f_bench, "Single tag: BENCH <us> <count> <Hz>"},
    {"TAGCFG", mAPP, f_tagcfg, "Read/set tag settings: TAGCFG <imu 0/1> <period ms>"},
};
static const struct subcommand_group_s simpletx_subcommands = {
    "SIMPLETX Options", known_subcommands_simpletx, 2};

const app_definition_t known_app_simpletx[] __attribute__((section(".known_apps"))) = {
    {"SIMPLETX", mAPP, simpletx_helper, simpletx_terminate, waitForCommand, command_parser, &simpletx_subcommands}
};

REG_FN(f_simpletx)
{
    const app_definition_t *app_ptr = known_app_simpletx;
    EventManagerRegisterApp(&app_ptr);
    return CMD_FN_RET_OK;
}

const struct command_s known_commands_app_simpletx[] __attribute__((section(".known_commands_app"))) = {
    {"SIMPLETX", mIDLE, f_simpletx, "Start simple UWB TX broadcasting"},
};
