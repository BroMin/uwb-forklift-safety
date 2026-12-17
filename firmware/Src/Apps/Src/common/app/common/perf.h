#pragma once
#include <stdbool.h>
#include <stdint.h>

/* PM2 wire order, little-endian uint32_t. Elapsed times in us, UINT32_MAX = unavailable. */
typedef struct {
    uint32_t id, start, seq, flags, interval;
    uint32_t isr, timestamp, clock, rx_data, diagnostics, rsl, fsl, counters;
    uint32_t cir, rx_cmd, ready, task, cir_ready;
    uint32_t i2c, conversion, wait, imu_interval;
    uint32_t lstn, base64, enqueue, queue_bytes, report_bytes, queue_fail;
    uint32_t queued, queue_wait, transfer, done, cir_samples, rx_overflow, drops;
    uint32_t binary, crc, imu_age, imu_lost, mac;
} perf_record_t;

typedef struct {
    perf_record_t r;
    uint32_t generation, target;
    bool queued, reports_finished, cir_finished;
} perf_sample_t;

enum {
    PERF_CIR_REQUEST = 1, PERF_IMU_OK = 2, PERF_I2C_ERROR = 4,
    PERF_NO_NEW_DATA = 8, PERF_TAG = 16, PERF_IMU_OVERRUN = 32,
    PERF_USB_TIMEOUT = 64, PERF_RX_ERROR = 128, PERF_TX_FAILED = 256,
    PERF_TX_LATE = 512, PERF_TX_REJECTED = 1024
};

bool perf_enable(bool enable);
bool perf_active(void);
uint32_t perf_now(void);
perf_sample_t *perf_rx_begin(unsigned index);
perf_sample_t *perf_rx_get(unsigned index);
void perf_rx_overflow(void);
void perf_blink(perf_sample_t *p, uint8_t seq);
perf_sample_t *perf_tag_begin(uint8_t seq);
void perf_imu_sample(perf_sample_t *p);
void perf_finish(perf_sample_t *p);
void perf_poll(void);
void perf_usb_submit(unsigned bytes);
void perf_usb_cancel(void);
void perf_usb_done(void);
void perf_usb_mark(perf_sample_t *p, uint32_t started, unsigned depth, unsigned len);
