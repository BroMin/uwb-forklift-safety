#include "perf.h"
#include "nrf.h"
#include "qirq.h"
#include "usb_uart_tx.h"
#include <string.h>

/* One sidecar for each listener ring index. Only the application task drains pending. */
#define RX_SLOTS 16U
#define PENDING 12U
#define BATCH 3U
#define HISTORY 64U
_Static_assert(sizeof(perf_record_t) == 40 * 4, "PM2 size");
static perf_sample_t rx[RX_SLOTS], tag, pending[PENDING];
static volatile uint32_t session, generation, overflow;
static uint32_t next_id, last_start, last_imu, drops;
static bool have_imu;
static unsigned tail, count;
static uint32_t irq_start;
static perf_sample_t *irq_sample;

typedef struct {
    uint32_t end, bytes, submitted, completed;
} usb_chunk_t;

static volatile usb_chunk_t in_flight, history[HISTORY];
static volatile uint32_t sent, completions;
static uint8_t frame[6 + 2 * (BATCH * sizeof(perf_record_t) + 2)];

bool perf_active(void)
{
    return session && session == usb_report_session();
}

bool perf_enable(bool enable)
{
    uint32_t port = enable ? usb_report_session() : 0;
    unsigned key = qirq_lock();
    session = 0;
    ++generation;
    next_id = overflow = drops = 0;
    have_imu = false;
    in_flight.bytes = 0;
    completions = 0;
    /* TIMER4 belongs to the SDK. TIMER3 runs at 1 MHz with no IRQ. */
    NRF_TIMER3->TASKS_STOP = 1;
    if (port)
    {
        NRF_TIMER3->MODE = TIMER_MODE_MODE_Timer;
        NRF_TIMER3->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
        NRF_TIMER3->PRESCALER = 4;
        NRF_TIMER3->TASKS_CLEAR = 1;
        NRF_TIMER3->TASKS_START = 1;
        session = port;
    }
    qirq_unlock(key);
    return port != 0;
}

uint32_t perf_now(void)
{
    /* Keep capture + read atomic even if the flush task preempts the listener. */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    unsigned channel = __get_IPSR() ? 1U : 0U;
    NRF_TIMER3->TASKS_CAPTURE[channel] = 1;
    uint32_t now = NRF_TIMER3->CC[channel];
    __set_PRIMASK(mask);
    return now;
}

/* Measure driver entry through return, including SPI before the good-frame callback. */
extern void __real_dwt_isr(void);
void __wrap_dwt_isr(void)
{
    if (!session)
    {
        __real_dwt_isr();
        return;
    }
    irq_start = perf_now();
    irq_sample = NULL;
    __real_dwt_isr();
    if (irq_sample)
        irq_sample->r.isr = perf_now() - irq_start;
}

static perf_sample_t *begin(perf_sample_t *p, uint32_t start)
{
    memset(&p->r, 0xff, sizeof(p->r));
    p->generation = generation;
    p->queued = p->reports_finished = false;
    p->cir_finished = true;
    p->r.start = start;
    p->r.binary = p->r.crc = 0;

    p->r.flags = p->r.enqueue = p->r.report_bytes = p->r.queue_fail = 0;
    p->r.rx_overflow = overflow;
    return p;
}

perf_sample_t *perf_rx_begin(unsigned index)
{
    if (!perf_active() || index >= RX_SLOTS)
        return NULL;
    irq_sample = begin(&rx[index], irq_start);
    return irq_sample;
}

perf_sample_t *perf_rx_get(unsigned index)
{
    if (!session || index >= RX_SLOTS || rx[index].generation != generation)
        return NULL;
    return &rx[index];
}

void perf_rx_overflow(void)
{
    if (session)
        ++overflow;
}

void perf_blink(perf_sample_t *p, uint8_t seq)
{
    p->r.seq = seq;
    p->r.id = ++next_id;
    if (next_id > 1)
        p->r.interval = p->r.start - last_start;
    last_start = p->r.start;
}

perf_sample_t *perf_tag_begin(uint8_t seq)
{
    if (!perf_active())
        return NULL;
    begin(&tag, perf_now());
    perf_blink(&tag, seq);
    tag.r.flags = PERF_TAG;
    return &tag;
}

void perf_imu_sample(perf_sample_t *p)
{
    uint32_t now = perf_now();
    if (have_imu)
        p->r.imu_interval = now - last_imu;
    last_imu = now;
    have_imu = true;
    p->r.flags |= PERF_IMU_OK;
}

/* Called with the TX mutex held. Match the last enqueued byte even across ring wrap,
 * mixed CLI messages and USB transfer boundaries. Keep the callback constant time. */
void perf_usb_mark(perf_sample_t *p, uint32_t started, unsigned depth, unsigned len)
{
    uint32_t now = perf_now();
    p->target = sent + depth;
    p->queued = true;
    p->r.queue_bytes = depth;
    p->r.report_bytes += len;
    p->r.enqueue += now - started;
    p->r.queued = now - p->r.start;
}

void perf_usb_cancel(void)
{
    sent -= in_flight.bytes;
    in_flight.bytes = 0;
}

void perf_usb_submit(unsigned bytes)
{
    if (!session)
        return;
    sent += bytes;
    in_flight.end = sent;
    in_flight.bytes = bytes;
    in_flight.submitted = perf_now();
}

void perf_usb_done(void)
{
    if (session && in_flight.bytes)
    {
        in_flight.completed = perf_now();
        history[completions % HISTORY] = in_flight;
        ++completions;
    }
    in_flight.bytes = 0;
}

static bool completed(perf_sample_t *p)
{
    if (!p->queued)
        return true;
    uint32_t n = completions;
    for (unsigned i = 0; i < HISTORY && i < n; ++i)
    {
        usb_chunk_t chunk = history[(n - 1 - i) % HISTORY];
        if ((uint32_t)(chunk.end - p->target) >= chunk.bytes)
            continue;
        uint32_t wait = chunk.submitted - (p->r.start + p->r.queued);
        if (wait > 1000000U)
            continue;
        p->r.queue_wait = wait;
        p->r.transfer = chunk.completed - chunk.submitted;
        p->r.done = chunk.completed - p->r.start;
        return true;
    }
    if (perf_now() - p->r.start < 1000000U)
        return false;
    p->r.flags |= PERF_USB_TIMEOUT;
    return true;
}

void perf_finish(perf_sample_t *p)
{
    if (!p || !p->reports_finished || !p->cir_finished || p->generation != generation || !session)
        return;
    if (count == PENDING)
    {
        ++drops;
        return;
    }
    pending[(tail + count++) % PENDING] = *p;
}

/* Escape LF and the escape byte so legacy text lines and binary share J20.
 * CRC-16/CCITT-FALSE covers the concatenated unescaped records. */
static void put_byte(unsigned *offset, uint8_t byte)
{
    if (byte == 10 || byte == 0x7d)
    {
        frame[(*offset)++] = 0x7d;
        byte ^= 0x20;
    }
    frame[(*offset)++] = byte;
}

void perf_poll(void)
{
    if (!session)
        return;
    if (!perf_active())
    {
        perf_enable(false);
        return;
    }
    if (!count)
        return;
    uint32_t batch_generation = generation;
    unsigned used = 0, offset = 5;
    uint16_t crc = 0xffff;
    memcpy(frame, "\n\0PM2", offset);
    while (count && used < BATCH)
    {
        perf_sample_t *p = &pending[tail];
        if (p->generation == batch_generation)
        {
            if (!completed(p))
                break;
            p->r.drops = drops;
            const uint8_t *bytes = (const uint8_t *)&p->r;
            for (unsigned i = 0; i < sizeof(p->r); ++i)
            {
                crc ^= (uint16_t)bytes[i] << 8;
                for (unsigned bit = 0; bit < 8; ++bit)
                    crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
                put_byte(&offset, bytes[i]);
            }
            ++used;
        }
        tail = (tail + 1) % PENDING;
        --count;
    }
    if (used && batch_generation == generation && perf_active())
    {
        put_byte(&offset, (uint8_t)crc);
        put_byte(&offset, crc >> 8);
        frame[offset++] = '\n';
        if (!bandwidth_test_queue(frame, offset, false))
            drops += used;
    }
}
