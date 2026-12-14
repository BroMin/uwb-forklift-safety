#include "simpletx.h"
#include "sync_id.h"
#include "deca_device_api.h"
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

/* ------------------------------------------------------------------
 * 방식 B 태그
 *
 * Blink 직후와 긴 주기의 대기 중에 마스터의 동기 프레임을 듣는다.
 * 자기 송신 시각 t1 과 동기 프레임 수신 시각 t4 를 다음 blink 에 실어
 * 보고하면, 호스트가 태그 시계를 마스터 시계에 묶어 절대 거리를 낸다.
 *
 * ⚠️ UART 출력을 쓰지 않는다.
 *    SimpleTX 태스크 컨텍스트에서 diag_printf / port_tx_msg 가 동작하지
 *    않는 것으로 확인됐고, sprintf 는 스택(2048)을 넘겨 리셋을 유발했다.
 *    진단은 프레임 페이로드로 한다 — 앵커 로그에서 확인.
 *
 *    idx 10~14 ≠ 0  →  자기 송신 시각 기록 성공
 *    idx 15~20 ≠ 0  →  동기 프레임 수신 성공
 * ------------------------------------------------------------------ */

#include "usb_uart_tx.h"

#ifndef TAG_MAC
#define TAG_MAC 2U
#endif
static volatile uint16_t tag_mac = TAG_MAC;
static volatile unsigned bench_left;
static unsigned bench_interval, bench_rate;
static uint32_t bench_target;
static bool bench_start;

static uint32_t ticks_us(unsigned us)
{
    return (uint32_t)((uint64_t)us * 1248U / 5U);
}

/* 41 bytes of metadata and two FCS bytes leave room for 14 xyz triples. */
static uint8_t blink[127] = {0x41, 0x88, 0, 0x26, 0, 0xff, 0xff};
static void transmit(uint32_t target, uint16_t version, uint32_t sync_id, const uint8_t rx[5])
{
    perf_sample_t *obs = perf_tag_begin(blink[2]);
    uint16_t mac = tag_mac, hz = board_accel_hz(), lost = board_accel_drops();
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
    dwt_setdelayedtrxtime(target);
    bool ok = (int32_t)(target - dwt_readsystimestamphi32()) > 0 &&
              dwt_starttx(DWT_START_TX_DELAYED) == DWT_SUCCESS;
    while (ok && !(dwt_readsysstatuslo() & DWT_INT_TXFRS_BIT_MASK))
    {
        int32_t left = (int32_t)(target - dwt_readsystimestamphi32());
        if (left > (int32_t)ticks_us(2000))
            qtime_msleep_yield(1);
        if (left < -(int32_t)ticks_us(3000))
            ok = false;
    }
    if (ok)
    {
        uint8_t actual[5];
        dwt_readtxtimestamp(actual);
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
        board_accel_rate(bench_rate);
        bench_target = dwt_readsystimestamphi32() + ticks_us(3000);
    }
    transmit(bench_target, 0, 0, NULL);
    bench_target += ticks_us(bench_interval);
    if (bench_left)
        --bench_left;
    return true;
}

#define TX_FCS_LEN     2U
#define TX_LEGACY_LEN  23U
#define TX_ACCEL_LEN   8U
static uint8_t tx_frame[TX_LEGACY_LEN + TX_ACCEL_LEN + SYNC_ID_BYTES + TAG_PERIOD_BYTES] = {
    0x41, 0x88, 0x00,             /* 0-2   FC, FC, SeqNum            */
    0x26, 0x00,                   /* 3-4   PAN ID                    */
    0xFF, 0xFF,                   /* 5-6   Broadcast                 */
    0x02, 0x00,                   /* 7-8   Source MAC = 0x0002 (Tag) */
    0x00,                         /* 9     직전 blink SeqNum          */
    0x00, 0x00, 0x00, 0x00, 0x00, /* 10-14 직전 blink 송신 시각 t1     */
    0x00,                         /* 15    들은 동기 프레임 SeqNum     */
    0x00, 0x00, 0x00, 0x00, 0x00, /* 16-20 그 동기 수신 시각 t4        */
    /* 21 이후는 가속도, Sync ID와 현재 Blink 주기 확장. FCS는 DW3000이 붙인다. */
};
#ifdef BOARD_ACCEL_ENABLED
#define TX_ACCEL_IDX   21
#endif
#define TX_SEQ_IDX     2
#define TX_PSEQ_IDX    9
#define TX_PTS_IDX     10
#define TX_SSEQ_IDX    15
#define TX_STS_IDX     16

/* 수신 프레임에서 볼 위치 (마스터 동기 프레임 기준) */
#define RX_SEQ_IDX     2
#define RX_MAC_IDX     7
#define SYNC_MAC       0x0001
#define RX_PEEK_LEN    9              /* seq 와 MAC 까지만 읽으면 충분 */

/* 폴링 가드
 * dwt_readsysstatuslo() 는 SPI 트랜잭션이라 1회 5~10us.
 * 가드를 크게 잡으면 blink 주기가 수십 초로 늘어난다.
 * 수신 종료는 하드웨어 타임아웃(RXFTO)에 맡기고 가드는 안전망으로만. */
#define TX_GUARD       200000
#define RX_GUARD       16000

/* 마스터의 20ms 대기는 Blink와 센서 보고 처리 뒤에 시작한다.
 * Sync 수신 창에는 이 처리 시간까지 포함한다.
 * 타임아웃 단위 약 1.026 us. 장치 시각 상위 32비트에서 단위당 256 count. */
#define RX_TIMEOUT_U   40000U
#define UUS_PER_MS    975U
#define HIGH_TS_PER_UUS 256U
#define SYNC_REACQUIRE_MS 200U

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
    if (dwt_configure(dwt_config)) { qirq_unlock(lock); return _ERR_INIT; }

    /* ---- 수신 설정 (방식 B 신규) ----
     * 프레임 필터를 끄면 브로드캐스트 동기 프레임을 그대로 받는다. */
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
    enum qerr r = qplatform_uwb_interrupt_enable();
    if (r != QERR_SUCCESS) return _ERR_INIT;
    diag_printf("SimpleTX(TagB): Started\r\n");
    return _NO_ERR;
}

void simpletx_process_terminate(void) { qplatform_deinit(); }


static bool listen_for_sync(uint32_t start, uint16_t window)
{
    const uint32_t used = (dwt_readsystimestamphi32() - start) / HIGH_TS_PER_UUS;
    if (used >= window)
    {
        return false;
    }
    dwt_setrxtimeout((uint16_t)(window - used));
    return dwt_rxenable(DWT_START_RX_IMMEDIATE) == DWT_SUCCESS;
}

static uint8_t sync_seq;
static uint32_t last_sync_id;
static bool have_sync_id;
static uint8_t sync_ts_be[5];
static bool sync_window_started;
static uint32_t last_sync_or_probe;

static void receive_sync(tag_period_t *period, uint32_t listen_start, uint16_t window, bool idle)
{
    if (!window)
    {
        return;
    }
    dwt_writesysstatuslo(DWT_INT_RXFCG_BIT_MASK | DWT_INT_RXFTO_BIT_MASK | RX_ERR_BITS);
    if (!listen_for_sync(listen_start, window))
    {
        return;
    }

    uint8_t rxbuf[RX_PEEK_LEN];
    uint8_t ts[5];
    uint32_t guard = RX_GUARD;
    const uint32_t idle_start = idle ? (uint32_t)qtime_get_uptime_ticks() : 0U;
    while (--guard)
    {
        const uint32_t st = dwt_readsysstatuslo();

        if (st & DWT_INT_RXFCG_BIT_MASK)
        {
            /* seq 와 MAC 까지만 읽는다. 프레임 길이를 몰라도 안전. */
            dwt_readrxdata(rxbuf, RX_PEEK_LEN, 0);

            if (((uint16_t)rxbuf[RX_MAC_IDX]
                 | ((uint16_t)rxbuf[RX_MAC_IDX + 1] << 8)) == SYNC_MAC)
            {
                dwt_readrxtimestamp(ts, DWT_COMPAT_NONE);
                sync_ts_be[0]=ts[4]; sync_ts_be[1]=ts[3]; sync_ts_be[2]=ts[2];
                sync_ts_be[3]=ts[1]; sync_ts_be[4]=ts[0];
                sync_seq = rxbuf[RX_SEQ_IDX];
                last_sync_or_probe = listen_start;
                sync_window_started = true;
                uint8_t ranging;
                const uint16_t frame_len = dwt_getframelength(&ranging);
                uint16_t payload_offset = RX_PEEK_LEN;
                have_sync_id = false;
                if (frame_len == RX_PEEK_LEN + SYNC_ID_BYTES + TX_FCS_LEN ||
                    frame_len == RX_PEEK_LEN + SYNC_ID_BYTES + TAG_PERIOD_BYTES + TX_FCS_LEN)
                {
                    uint8_t extension[SYNC_ID_BYTES];
                    dwt_readrxdata(extension, sizeof(extension), payload_offset);
                    have_sync_id = sync_id_read(extension, sync_seq, &last_sync_id);
                    payload_offset += SYNC_ID_BYTES;
                }
                if (frame_len == payload_offset + TAG_PERIOD_BYTES + TX_FCS_LEN &&
                    rxbuf[0] == 0x41 && rxbuf[1] == 0x88 && rxbuf[3] == 0x26 &&
                    rxbuf[4] == 0x00 && rxbuf[5] == 0xFF && rxbuf[6] == 0xFF)
                {
                    uint8_t extension[TAG_PERIOD_BYTES];
                    tag_period_t request;
                    dwt_readrxdata(extension, sizeof(extension), payload_offset);
                    if (tag_period_read(extension, &request) && request.request_id &&
                        request.request_id != period->request_id)
                    {
                        *period = request;
                    }
                }
                dwt_writesysstatuslo(DWT_INT_RXFCG_BIT_MASK);
                break;
            }

            /* 다른 태그의 blink → 버리고 계속 듣는다 */
            dwt_writesysstatuslo(DWT_INT_RXFCG_BIT_MASK);
            if (!listen_for_sync(listen_start, window))
                break;
        }

        else if (st & DWT_INT_RXFTO_BIT_MASK)
            break;
        /* 수신 오류 → 클리어하고 재무장 */
        else if (st & RX_ERR_BITS)
        {
            dwt_writesysstatuslo(RX_ERR_BITS);
            if (!listen_for_sync(listen_start, window))
                break;
        }
        if (idle)
        {
            if ((uint32_t)qtime_get_uptime_ticks() - idle_start >= pdMS_TO_TICKS(SIMPLETX_IDLE_LISTEN_MS))
            {
                break;
            }
            qtime_msleep_yield(1);
        }
    }

    dwt_forcetrxoff();
}

void simpletx_listen_while_idle(tag_period_t *period)
{
    receive_sync(period, dwt_readsystimestamphi32(), RX_TIMEOUT_U, true);
}

void simpletx_send_frame(tag_period_t *period, bool include_imu)
{
    static uint8_t prev_seq = 0;
    static uint8_t prev_ts_be[5] = {0};

    uint8_t  ts[5];
    uint32_t guard;

    /* ---------------- 송신 ---------------- */
    const uint32_t frame_start = dwt_readsystimestamphi32();
    tx_frame[TX_PSEQ_IDX] = prev_seq;
    memcpy(&tx_frame[TX_PTS_IDX], prev_ts_be, 5);
    tx_frame[TX_SSEQ_IDX] = sync_seq;
    memcpy(&tx_frame[TX_STS_IDX], sync_ts_be, 5);

    uint16_t frame_len = TX_LEGACY_LEN;
#ifdef BOARD_ACCEL_ENABLED
    int16_t axes_mg[3];
    perf_sample_t *obs = perf_tag_begin(tx_frame[TX_SEQ_IDX]);
    uint32_t started = obs ? perf_now() : 0;
    bool got_imu = include_imu && board_accel_read(axes_mg, obs);
    if (obs && include_imu)
        obs->r.wait = perf_now() - started;
    if (got_imu)
    {
        tx_frame[TX_ACCEL_IDX] = 0xA5;
        tx_frame[TX_ACCEL_IDX + 1] = 0x01;
        for (unsigned int axis = 0; axis < 3; ++axis)
        {
            uint16_t value = (uint16_t)axes_mg[axis];
            tx_frame[TX_ACCEL_IDX + 2 + 2 * axis] = (uint8_t)(value >> 8);
            tx_frame[TX_ACCEL_IDX + 3 + 2 * axis] = (uint8_t)value;
        }
        frame_len += TX_ACCEL_LEN;
    }
#else
    (void)include_imu;
#endif
    if (have_sync_id)
    {
        sync_id_write(tx_frame + frame_len - TX_FCS_LEN, last_sync_id);
        frame_len += SYNC_ID_BYTES;
    }
    tag_period_write(tx_frame + frame_len - TX_FCS_LEN, period);
    frame_len += TAG_PERIOD_BYTES;
    dwt_writetxdata(frame_len - TX_FCS_LEN, tx_frame, 0);
    dwt_writetxfctrl(frame_len, 0, 0);

    if (dwt_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS)
    {
#ifdef BOARD_ACCEL_ENABLED
        if (obs)
        {
            obs->r.flags |= PERF_TX_FAILED;
            obs->reports_finished = true;
            perf_finish(obs);
        }
#endif
        dwt_forcetrxoff();
        return;
    }

    guard = TX_GUARD;
    while (!(dwt_readsysstatuslo() & DWT_INT_TXFRS_BIT_MASK) && --guard) {}
#ifdef BOARD_ACCEL_ENABLED
    if (obs)
    {
        if (!guard)
            obs->r.flags |= PERF_TX_FAILED;
        obs->reports_finished = true;
        perf_finish(obs);
    }
#endif
    if (!guard)
    {
        dwt_forcetrxoff();
        dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);
        return;
    }

    /* 하드웨어가 찍은 실제 송신 시각 → 다음 blink 에 실어 보고 */
    dwt_readtxtimestamp(ts);
    prev_ts_be[0]=ts[4]; prev_ts_be[1]=ts[3]; prev_ts_be[2]=ts[2];
    prev_ts_be[3]=ts[1]; prev_ts_be[4]=ts[0];
    dwt_writesysstatuslo(DWT_INT_TXFRS_BIT_MASK);

    prev_seq = tx_frame[TX_SEQ_IDX];
    tx_frame[TX_SEQ_IDX]++;

    /* ---------------- 수신: 동기 프레임 한 번 듣기 ---------------- */
    const uint32_t listen_start = dwt_readsystimestamphi32();
    const uint32_t used = (listen_start - frame_start) / HIGH_TS_PER_UUS;
    const uint32_t budget = (uint32_t)period->period_ms * UUS_PER_MS;
    const uint32_t remaining = used < budget ? budget - used : 0;
    uint16_t window = remaining < RX_TIMEOUT_U ? (uint16_t)remaining : RX_TIMEOUT_U;
    /* Keep Sync and wireless commands reachable when the requested Blink interval is very short. */
    if (window < RX_TIMEOUT_U && (!sync_window_started ||
        (listen_start - last_sync_or_probe) / HIGH_TS_PER_UUS >= SYNC_REACQUIRE_MS * UUS_PER_MS))
    {
        window = RX_TIMEOUT_U;
        last_sync_or_probe = listen_start;
        sync_window_started = true;
    }
    receive_sync(period, listen_start, window, false);
}
