#include "board_accel.h"
#include "nrf_gpio.h"
#include "nrf_twim.h"
#include "qtime.h"

#define ACCEL_BUS       NRF_TWIM1
#define ACCEL_SDA       NRF_GPIO_PIN_MAP(0, 24)
#define ACCEL_SCL       NRF_GPIO_PIN_MAP(1, 4)
#define ACCEL_ADDR      0x19
#define WHO_AM_I_REG    0x0F
#define LIS2DH12_ID     0x33
#define CTRL_REG1       0x20
#define CTRL_REG4       0x23
#define STATUS_REG      0x27
#define AUTO_INCREMENT  0x80
#define XYZ_DATA_READY  0x08

static bool sensor_ready;

static bool wait_for_stop(void)
{
    for (int remaining = 50; remaining > 0; --remaining)
    {
        if (nrf_twim_event_check(ACCEL_BUS, NRF_TWIM_EVENT_STOPPED))
            return true;
        if (nrf_twim_event_check(ACCEL_BUS, NRF_TWIM_EVENT_ERROR))
            return false;
        qtime_usleep(100);
    }
    return false;
}

static bool transfer(uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len)
{
    nrf_twim_event_clear(ACCEL_BUS, NRF_TWIM_EVENT_STOPPED);
    nrf_twim_event_clear(ACCEL_BUS, NRF_TWIM_EVENT_ERROR);
    nrf_twim_event_clear(ACCEL_BUS, NRF_TWIM_EVENT_LASTTX);
    nrf_twim_event_clear(ACCEL_BUS, NRF_TWIM_EVENT_LASTRX);
    (void)nrf_twim_errorsrc_get_and_clear(ACCEL_BUS);
    nrf_twim_tx_buffer_set(ACCEL_BUS, tx, tx_len);
    if (rx_len)
    {
        nrf_twim_rx_buffer_set(ACCEL_BUS, rx, rx_len);
        nrf_twim_shorts_set(ACCEL_BUS, NRF_TWIM_SHORT_LASTTX_STARTRX_MASK |
                                       NRF_TWIM_SHORT_LASTRX_STOP_MASK);
    }
    else
    {
        nrf_twim_shorts_set(ACCEL_BUS, NRF_TWIM_SHORT_LASTTX_STOP_MASK);
    }
    __DMB();
    nrf_twim_task_trigger(ACCEL_BUS, NRF_TWIM_TASK_RESUME);
    nrf_twim_task_trigger(ACCEL_BUS, NRF_TWIM_TASK_STARTTX);
    bool stopped = wait_for_stop();
    __DMB();
    bool ok = stopped && !nrf_twim_event_check(ACCEL_BUS, NRF_TWIM_EVENT_ERROR) &&
              nrf_twim_txd_amount_get(ACCEL_BUS) == tx_len &&
              (!rx_len || nrf_twim_rxd_amount_get(ACCEL_BUS) == rx_len);

    nrf_twim_shorts_set(ACCEL_BUS, 0);
    if (!stopped)
    {
        nrf_twim_event_clear(ACCEL_BUS, NRF_TWIM_EVENT_ERROR);
        nrf_twim_task_trigger(ACCEL_BUS, NRF_TWIM_TASK_RESUME);
        nrf_twim_task_trigger(ACCEL_BUS, NRF_TWIM_TASK_STOP);
        if (!wait_for_stop())
        {
            // Stop EasyDMA before its buffers leave scope, even on a stuck bus.
            nrf_twim_disable(ACCEL_BUS);
            nrf_twim_enable(ACCEL_BUS);
        }
    }
    return ok;
}

static bool write_register(uint8_t reg, uint8_t value)
{
    uint8_t data[] = {reg, value};
    return transfer(data, sizeof(data), NULL, 0);
}

static void configure_pin(uint32_t pin)
{
    // Release the open-drain output before assigning the pin to TWIM.
    nrf_gpio_pin_set(pin);
    nrf_gpio_cfg(pin, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT,
                 NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);
}

/* TIMER2 keeps a free-running microsecond clock. Poll twice per ODR; only
 * data-ready transfers produce a sample. TWIM1 owns its DMA buffers until STOP. */
#define IMU_TIMER NRF_TIMER2
#define IMU_IRQ SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQn
#define DEPTH 64U
static accel_sample_t samples[DEPTH];
static volatile uint32_t head, tail, lost, errors, overruns;
static uint16_t sequence;
static unsigned rate, interval;
static uint8_t reg = STATUS_REG | AUTO_INCREMENT, raw[7];
static volatile bool busy;
static volatile uint32_t requested, duration, conversion, spacing, previous;
static bool sampled;
static const uint16_t rates[] = {0, 10, 25, 50, 100, 200, 400};

static uint32_t now_us(void)
{
    IMU_TIMER->TASKS_CAPTURE[1] = 1;
    return IMU_TIMER->CC[1];
}

void TIMER2_IRQHandler(void)
{
    IMU_TIMER->EVENTS_COMPARE[0] = 0;
    uint32_t now = now_us();
    uint32_t next = IMU_TIMER->CC[0] + interval;
    IMU_TIMER->CC[0] = (int32_t)(next - now) > 10 ? next : now + interval;
    if (busy)
    {
        if (now - requested > 3000)
        {
            ++errors;
            ACCEL_BUS->TASKS_STOP = 1;
        }
        return;
    }
    busy = true;
    requested = now;
    ACCEL_BUS->EVENTS_STOPPED = ACCEL_BUS->EVENTS_ERROR = 0;
    ACCEL_BUS->EVENTS_LASTTX = ACCEL_BUS->EVENTS_LASTRX = 0;
    (void)nrf_twim_errorsrc_get_and_clear(ACCEL_BUS);
    nrf_twim_tx_buffer_set(ACCEL_BUS, &reg, 1);
    nrf_twim_rx_buffer_set(ACCEL_BUS, raw, sizeof(raw));
    nrf_twim_shorts_set(ACCEL_BUS, NRF_TWIM_SHORT_LASTTX_STARTRX_MASK | NRF_TWIM_SHORT_LASTRX_STOP_MASK);
    __DMB();
    ACCEL_BUS->TASKS_STARTTX = 1;
}

void SPIM1_SPIS1_TWIM1_TWIS1_SPI1_TWI1_IRQHandler(void)
{
    if (ACCEL_BUS->EVENTS_ERROR)
    {
        ACCEL_BUS->EVENTS_ERROR = 0;
        ++errors;
        ACCEL_BUS->TASKS_STOP = 1;
    }
    if (!ACCEL_BUS->EVENTS_STOPPED)
        return;
    ACCEL_BUS->EVENTS_STOPPED = 0;
    __DMB();
    uint32_t now = now_us();
    busy = false;
    if (ACCEL_BUS->RXD.AMOUNT != sizeof(raw) || ACCEL_BUS->ERRORSRC || !(raw[0] & XYZ_DATA_READY))
        return;
    if (raw[0] & 0x80U)
    {
        ++overruns;
        ++lost;
        ++sequence; /* Preserve a gap between batches on sensor overrun. */
    }
    ++sequence;
    if (head - tail >= DEPTH)
    {
        ++lost;
        return;
    }
    accel_sample_t *s = &samples[head % DEPTH];
    s->stamp = now;
    s->seq = sequence;
    for (unsigned i = 0; i < 3; ++i)
        s->xyz[i] = (int16_t)((uint16_t)raw[1 + i*2] | ((uint16_t)raw[2 + i*2] << 8)) / 16;
    duration = now - requested;
    conversion = now_us() - now;
    spacing = sampled ? now - previous : UINT32_MAX;
    previous = now;
    sampled = true;
    __DMB();
    ++head;
}

void board_accel_stop(void)
{
    if (!sensor_ready)
        return;
    NVIC_DisableIRQ(TIMER2_IRQn);
    NVIC_DisableIRQ(IMU_IRQ);
    IMU_TIMER->TASKS_STOP = 1;
    IMU_TIMER->INTENCLR = 0xffffffff;
    ACCEL_BUS->INTENCLR = 0xffffffff;
    if (busy)
    {
        ACCEL_BUS->TASKS_STOP = 1;
        (void)wait_for_stop();
        busy = false;
    }
    write_register(CTRL_REG1, 0);
    nrf_twim_disable(ACCEL_BUS);
    nrf_gpio_cfg_default(ACCEL_SCL);
    nrf_gpio_cfg_default(ACCEL_SDA);
    sensor_ready = false;
    rate = 0;
    lost += head - tail;
    tail = head;
}

bool board_accel_valid_rate(unsigned hz)
{
    for (unsigned i = 0; i < sizeof(rates)/sizeof(rates[0]); ++i)
        if (rates[i] == hz)
            return true;
    return false;
}

bool board_accel_rate(unsigned hz)
{
    if (!board_accel_valid_rate(hz))
        return false;
    if (hz == rate)
        return true;
    board_accel_stop();
    if (!hz)
        return true;
    if (ACCEL_BUS->ENABLE)
        return false;
    configure_pin(ACCEL_SCL);
    configure_pin(ACCEL_SDA);
    nrf_twim_pins_set(ACCEL_BUS, ACCEL_SCL, ACCEL_SDA);
    nrf_twim_address_set(ACCEL_BUS, ACCEL_ADDR);
    /* nRF52833 erratum 219, fast-mode SCL low time. */
    ACCEL_BUS->FREQUENCY = 0x06200000UL;
    nrf_twim_enable(ACCEL_BUS);
    unsigned i = 1;
    while (rates[i] != hz)
        ++i;
    uint8_t who = WHO_AM_I_REG, id = 0;
    sensor_ready = transfer(&who, 1, &id, 1) && id == LIS2DH12_ID &&
                   write_register(CTRL_REG4, 0x88) && write_register(CTRL_REG1, ((i+1) << 4) | 7);
    if (!sensor_ready)
    {
        nrf_twim_disable(ACCEL_BUS);
        nrf_gpio_cfg_default(ACCEL_SCL);
        nrf_gpio_cfg_default(ACCEL_SDA);
        return false;
    }
    rate = hz;
    interval = 500000U / rate;
    sampled = false;
    IMU_TIMER->MODE = TIMER_MODE_MODE_Timer;
    IMU_TIMER->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
    IMU_TIMER->PRESCALER = 4;
    IMU_TIMER->TASKS_CLEAR = 1;
    IMU_TIMER->CC[0] = interval;
    IMU_TIMER->EVENTS_COMPARE[0] = 0;
    IMU_TIMER->INTENSET = TIMER_INTENSET_COMPARE0_Msk;
    ACCEL_BUS->EVENTS_STOPPED = ACCEL_BUS->EVENTS_ERROR = 0;
    ACCEL_BUS->INTENSET = NRF_TWIM_INT_STOPPED_MASK | NRF_TWIM_INT_ERROR_MASK;
    NVIC_ClearPendingIRQ(IMU_IRQ);
    NVIC_ClearPendingIRQ(TIMER2_IRQn);
    NVIC_SetPriority(IMU_IRQ, 6);
    NVIC_SetPriority(TIMER2_IRQn, 6);
    NVIC_EnableIRQ(IMU_IRQ);
    NVIC_EnableIRQ(TIMER2_IRQn);
    IMU_TIMER->TASKS_START = 1;
    return true;
}

/* Called from LSTAT with the task and TWIM interrupt held off. */
accel_stats_t board_accel_stats(void)
{
    return (accel_stats_t){sensor_ready, rate, head, lost, errors};
}

void board_accel_start(void) { (void)board_accel_rate(50); }
unsigned board_accel_hz(void) { return rate; }
uint16_t board_accel_drops(void) { return (uint16_t)lost; }

unsigned board_accel_peek(accel_sample_t *out, unsigned limit, perf_sample_t *obs)
{
    static uint32_t old_errors, old_overruns;
    uint32_t started = obs ? perf_now() : 0;
    unsigned n = head - tail;
    __DMB();
    if (n > limit)
        n = limit;
    for (unsigned i = 0; i < n; ++i)
    {
        accel_sample_t s = samples[(tail + i) % DEPTH];
        if (i && (uint16_t)(s.seq - out[i-1].seq) != 1)
        {
            n = i;
            break;
        }
        out[i] = s;
    }
    if (obs)
    {
        if (errors != old_errors) obs->r.flags |= PERF_I2C_ERROR;
        if (overruns != old_overruns) obs->r.flags |= PERF_IMU_OVERRUN;
        old_errors = errors;
        old_overruns = overruns;
        obs->r.wait = perf_now() - started;
        obs->r.imu_lost = lost;
        if (n)
        {
            IMU_TIMER->TASKS_CAPTURE[2] = 1;
            obs->r.imu_age = IMU_TIMER->CC[2] - out[n-1].stamp;
        }
        if (n)
        {
            obs->r.flags |= PERF_IMU_OK;
            obs->r.i2c = duration;
            obs->r.conversion = conversion;
            obs->r.imu_interval = spacing;
        }
        else
            obs->r.flags |= PERF_NO_NEW_DATA;
    }
    return n;
}

void board_accel_consume(unsigned count) { tail += count; }

bool board_accel_read(int16_t axes_mg[3], perf_sample_t *obs)
{
    accel_sample_t s;
    if (!board_accel_peek(&s, 1, obs))
        return false;
    for (unsigned i = 0; i < 3; ++i)
        axes_mg[i] = s.xyz[i];
    board_accel_consume(1);
    return true;
}
