#include "simpletx.h"
#include "sync_id.h"
#include "deca_device_api.h"
#include "uwb_clock.h"
#include "deca_dbg.h"
#include "HAL_error.h"
#include "driver_app_config.h"
#include "qplatform.h"
#include "qirq.h"
#include "FreeRTOS.h"
#include "task.h"
#include "qtime.h"
#include <string.h>
#ifdef BOARD_ACCEL_ENABLED
#include "board_accel.h"
#endif

#include "schedule.h"
#include "usb_uart_tx.h"

#ifndef TAG_MAC
#define TAG_MAC 2U
#endif
static volatile uint16_t tag_mac = TAG_MAC;
static uint16_t last_sender;
static volatile unsigned bench_left;
static unsigned bench_interval, bench_rate;
static uint32_t bench_target;
static bool bench_start;
static uint8_t sync_windows;
static uint32_t next_sync, sync_period;

static uint32_t ticks_us(unsigned us)
{
    return (uint32_t)((uint64_t)us * 1248U / 5U);
}

/* 41 bytes of metadata and two FCS bytes leave room for 14 xyz triples. */
static uint8_t blink[127] = {0x41, 0x88, 0, 0x26, 0, 0xff, 0xff};
static void transmit(uint16_t mac, uint32_t target, bool immediate, uint16_t version,
                     uint32_t sync_id, const uint8_t rx[5])
{
    perf_sample_t *obs = perf_tag_begin(blink[2]);
    uint16_t hz = board_accel_hz(), lost = board_accel_drops();
    if (mac != last_sender)
        memset(blink+9, 0, 6);
    if (obs)
        obs->r.mac = mac;
    accel_sample_t samples[14];
    unsigned count = board_accel_peek(samples, 14, obs);
    memcpy(blink+7, &mac, 2);
    blink[15] = (uint8_t)sync_id;
    for (unsigned i = 0; i < 5; ++i)
        blink[16+i] = rx ? rx[4-i] : 0;
    sync_id_write(blink+21, sync_id);
    blink[27] = 0xa8;
    blink[28] = 1;
    memcpy(blink+29, &version, 2);
    memcpy(blink+31, &hz, 2);
    memset(blink+33, 0, 6);
    if (count)
    {
        memcpy(blink+33, &samples[0].seq, 2);
        memcpy(blink+35, &samples[0].stamp, 4);
    }
    memcpy(blink+39, &lost, 2);
    for (unsigned i = 0; i < count; ++i)
        memcpy(blink+41+6*i, samples[i].xyz, 6);
    unsigned len = 43+6*count;
    dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
    dwt_writetxdata(len-2, blink, 0);
    dwt_writetxfctrl(len, 0, 0);
    /* A positive delay may wrap to timestamp zero. Only the requested
     * delay selects immediate TX. Never retry a missed slot as immediate. */
    bool ok = false;
    if (immediate)
    {
        target = uwb_now_hi32(); /* Timeout origin only. */
        ok = dwt_starttx(DWT_START_TX_IMMEDIATE) == DWT_SUCCESS;
    }
    else
    {
        dwt_setdelayedtrxtime(target);
        uint32_t checked_at = uwb_now_hi32();
        if ((int32_t)(target - checked_at) <= 0)
        {
            if (obs)
                obs->r.flags |= PERF_TX_LATE;
        }
        else
        {
            ok = dwt_starttx(DWT_START_TX_DELAYED) == DWT_SUCCESS;
            if (!ok && obs)
                obs->r.flags |= PERF_TX_REJECTED;
        }
        /* Tag PM2 task_us: Sync RX timestamp to the delayed TX deadline check.
         * Use the existing DW clock read, including on missed slots. */
        if (obs && rx)
        {
            uint32_t stamp;
            memcpy(&stamp, rx+1, 4);
            obs->r.task = (uint32_t)(((uint64_t)(checked_at - stamp) * 5U + 624U) / 1248U);
        }
    }
    while (ok && !(dwt_readsysstatuslo() & DWT_INT_TXFRS_BIT_MASK))
    {
        int32_t left = (int32_t)(target - uwb_now_hi32());
        if (left > (int32_t)ticks_us(2000))
            qtime_msleep_yield(1);
        if (left < -(int32_t)ticks_us(3000))
            ok = false;
    }
    if (ok)
    {
        uint8_t actual[5];
        dwt_readtxtimestamp(actual);
        last_sender = mac;
        blink[9] = blink[2]++;
        for (unsigned i = 0; i < 5; ++i)
            blink[10+i] = actual[4-i];
        board_accel_consume(count);
    }
    else
    {
        dwt_forcetrxoff();
        if (obs)
            obs->r.flags |= PERF_TX_FAILED;
    }
    dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
    if (obs)
    {
        obs->reports_finished = true;
        perf_finish(obs);
    }
}

bool simpletx_bench(unsigned us, unsigned count, unsigned hz)
{
    if (!count)
    {
        bench_left = 0;
        return true;
    }
    if (bench_left || us < 1000 || us > 100000 || count > 60000 ||
        !board_accel_valid_rate(hz) || hz*us > 13000000U)
        return false;
    bench_interval = us;
    bench_rate = hz;
    bench_start = true;
    bench_left = count;
    return true;
}

bool simpletx_run_bench(void)
{
    if (!bench_left)
        return false;
    if (!usb_report_session())
    {
        bench_left = 0;
        return false;
    }
    if (bench_start)
    {
        bench_start = false;
        sync_windows = 0;
        memset(blink+9, 0, 6);
        board_accel_rate(bench_rate);
        bench_target = uwb_now_hi32() + ticks_us(3000);
    }
    transmit(tag_mac, bench_target, false, 0, 0, NULL);
    bench_target += ticks_us(bench_interval);
    unsigned lock = qirq_lock();
    if (bench_left && !--bench_left)
        memset(blink+9, 0, 6);
    qirq_unlock(lock);
    return true;
}

static bool synced;
static uint32_t previous_id;

unsigned simpletx_mac(unsigned mac)
{
    if (mac >= 2 && mac < UINT16_MAX)
        tag_mac = mac;
    return tag_mac;
}

#define RX_ERR_BITS  (DWT_INT_RXPHE_BIT_MASK | DWT_INT_RXFCE_BIT_MASK \
                    | DWT_INT_RXFSL_BIT_MASK | DWT_INT_RXSTO_BIT_MASK \
                    | DWT_INT_ARFE_BIT_MASK)


error_e simpletx_process_init(void)
{
    enum qerr err = qplatform_init();
    if (err != QERR_SUCCESS) return _ERR_INIT;

    dwt_config_t *dwt_config = get_dwt_config();
    unsigned int lock = qirq_lock();

    if (dwt_initialise(0) != DWT_SUCCESS) { qirq_unlock(lock); return _ERR_INIT; }
    qplatform_uwb_spi_set_fast_rate_freq();
    dwt_config->phrMode = DWT_PHRMODE_STD;
    if (dwt_configure(dwt_config)) { qirq_unlock(lock); return _ERR_INIT; }

    /* Broadcast Sync is filtered by the application. */
    dwt_setrxaftertxdelay(0);
    dwt_setrxtimeout(0);
    dwt_configureframefilter(DWT_FF_DISABLE, 0);

    dwt_app_config_t *dwt_app_config = get_app_dwt_config();
    dwt_setxtaltrim(dwt_app_config->xtal_trim);

    qirq_unlock(lock);
    return _NO_ERR;
}


error_e simpletx_process_start(void)
{
    synced = false;
    sync_windows = 0;
    bench_left = 0;
    memset(blink+9, 0, 6);
    enum qerr r = qplatform_uwb_interrupt_disable();
    if (r != QERR_SUCCESS) return _ERR_INIT;
    diag_printf("SimpleTX(Sync): Started\r\n");
    return _NO_ERR;
}

void simpletx_process_terminate(void) { qplatform_deinit(); }


/* Poll only the tag's radio. A missing or unassigned Sync never triggers a fallback Blink. */
void simpletx_cycle(void)
{
    static uint8_t buf[127];
    static schedule_t schedule;
    static unsigned requested_hz;
    static TickType_t last_probe;
    const uint32_t mask = DWT_INT_RXFCG_BIT_MASK | DWT_INT_RXFTO_BIT_MASK | RX_ERR_BITS;
    dwt_writesysstatuslo(mask);
    dwt_setrxtimeout(40000);
    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS)
    {
        dwt_forcetrxoff();
        qtime_msleep_yield(1);
        return;
    }
    uint32_t start = uwb_now_hi32();
    while (!(dwt_readsysstatuslo() & mask))
    {
        uint32_t now = uwb_now_hi32();
        if (now - start > ticks_us(45000))
            break;
        /* Keep sleeping away from the expected Sync. Allow one RTOS tick
         * plus SPI overhead, then stop fast polling if this Sync is lost. */
        if (sync_windows)
        {
            int32_t until_sync = (int32_t)(next_sync - now);
            if (until_sync < -(int32_t)ticks_us(500))
            {
                --sync_windows;
                next_sync += sync_period;
            }
            else if (until_sync <= (int32_t)ticks_us(1150))
                continue;
        }
        qtime_msleep_yield(1);
    }
    bool good = (dwt_readsysstatuslo() & DWT_INT_RXFCG_BIT_MASK) != 0;
    uint8_t ranging, ts[5];
    unsigned len = good ? dwt_getframelength(&ranging) : 0;
    if (len >= 29 && len <= 127 && (len-25)%4 == 0)
    {
        dwt_readrxtimestamp(ts, DWT_COMPAT_NONE);
        dwt_readrxdata(buf, len-2, 0);
    }
    else
        good = false;
    dwt_forcetrxoff();
    uint32_t id;
    if (!good || buf[0] != 0x41 || buf[1] != 0x88 ||
        memcmp(buf+3, blink+3, 4) || buf[7] != 1 || buf[8] ||
        !sync_id_read(buf+9, buf[2], &id) || (synced && previous_id == id))
        return;
    unsigned count = (len-25)/4;
    memcpy(&schedule, buf+15, len-17);
    if (!valid_schedule(&schedule, count))
        return;
    synced = true;
    previous_id = id;
    sync_windows = 0;
    for (unsigned i = 0; i < count; ++i)
    {
        slot_t slot = schedule.slots[i];
        if (slot.mac != tag_mac)
            continue;
        uint32_t rx_high;
        memcpy(&rx_high, ts+1, 4);
        /* Cover up to two missed Syncs for short slots, then return to
         * normal polling. Only a fresh assigned Sync can authorize TX. */
        if (slot.delay_us <= 2000)
        {
            sync_period = ticks_us(schedule.period_ms * 1000U);
            next_sync = rx_high + sync_period;
            sync_windows = 3;
        }
        /* A missing sensor must not cost every radio slot. */
        TickType_t now = xTaskGetTickCount();
        if (board_accel_hz() != schedule.hz &&
            (requested_hz != schedule.hz || now - last_probe >= pdMS_TO_TICKS(1000)))
        {
            requested_hz = schedule.hz;
            last_probe = now;
            board_accel_rate(schedule.hz);
        }
        if (slot.mac == tag_mac)
            transmit(slot.mac, rx_high + ticks_us(slot.delay_us), slot.delay_us == 0,
                     schedule.revision, id, ts);
        return;
    }
}
