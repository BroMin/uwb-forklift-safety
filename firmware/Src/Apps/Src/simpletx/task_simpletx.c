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
static struct qthread *simpletx_thread;
static uint8_t *simpletx_stack;
static volatile int simpletx_exit;

static void SimpleTXTask(void *arg)
{
    (void)arg;
    while (!simpletx_exit)
    {
        if (!simpletx_run_bench())
            simpletx_cycle();
        perf_poll();
    }
    board_accel_stop();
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
                                     simpletx_stack, SIMPLETX_TASK_STACK_SIZE, QTHREAD_PRIORITY_NORMAL);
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

REG_FN(f_tagid)
{
    unsigned mac = 0;
    char extra;
    int n = sscanf(text, "%*s %5u %c", &mac, &extra);
    if (n > 1 || (n == 1 && (mac < 2 || mac >= UINT16_MAX)))
        return CMD_FN_RET_KO;
    diag_printf("TAGID: %u\r\n", simpletx_mac(mac));
    return CMD_FN_RET_OK;
}

const struct command_s known_subcommands_simpletx[] __attribute__((section(".known_app_subcommands"))) = {
    {"BENCH", mAPP, f_bench, "Single tag: BENCH <us> <count> <Hz>"},
    {"TAGID", mAPP, f_tagid, "Read/set volatile MAC: TAGID [2..65534]"},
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
