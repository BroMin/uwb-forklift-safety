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
#ifdef SIMPLETX_ACCEL_PROBE
#include "accel_probe.h"
#endif

#define SIMPLETX_TASK_STACK_SIZE 2048
#define TX_INTERVAL_MS 75

static struct qthread *simpletx_thread = NULL;
static uint8_t *simpletx_stack = NULL;
static volatile int simpletx_exit = 0;

static void SimpleTXTask(void *arg)
{
    (void)arg;
    simpletx_exit = 0;
#ifdef SIMPLETX_ACCEL_PROBE
    accel_probe_start();
#endif
    while (!simpletx_exit) {
        simpletx_send_frame();
        // Let the UART control and flush tasks run between sends.
        qtime_msleep_yield(TX_INTERVAL_MS);
    }
#ifdef SIMPLETX_ACCEL_PROBE
    accel_probe_stop();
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
    simpletx_thread = qthread_create(SimpleTXTask, NULL, "SimpleTX",
                                     simpletx_stack, SIMPLETX_TASK_STACK_SIZE, PRIO_RxTask);
    if (!simpletx_thread) {
        diag_printf("TAG: qthread_create failed\r\n");
        qfree(simpletx_stack); simpletx_stack = NULL;
        return;                      /* error_handler 호출하지 않음 */
    }
    diag_printf("TAG: thread ok\r\n");
}

const app_definition_t known_app_simpletx[] __attribute__((section(".known_apps"))) = {
    {"SIMPLETX", mAPP, simpletx_helper, simpletx_terminate, waitForCommand, command_parser, NULL}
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
