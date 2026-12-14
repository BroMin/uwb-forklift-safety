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

void board_accel_start(void)
{
    if (ACCEL_BUS->ENABLE)
        return;

    configure_pin(ACCEL_SCL);
    configure_pin(ACCEL_SDA);
    nrf_twim_pins_set(ACCEL_BUS, ACCEL_SCL, ACCEL_SDA);
    nrf_twim_address_set(ACCEL_BUS, ACCEL_ADDR);
    ACCEL_BUS->FREQUENCY = 0x06200000UL; /* 390 kHz, anomaly 219 */
    nrf_twim_enable(ACCEL_BUS);

    uint8_t reg = WHO_AM_I_REG;
    uint8_t id = 0;
    // Select normal mode at 50 Hz, all axes, +/-2 g, block data update.
    sensor_ready = transfer(&reg, 1, &id, 1) && id == LIS2DH12_ID &&
                   write_register(CTRL_REG4, 0x80) &&
                   write_register(CTRL_REG1, 0x47);
    if (!sensor_ready)
    {
        nrf_twim_disable(ACCEL_BUS);
        nrf_gpio_cfg_default(ACCEL_SCL);
        nrf_gpio_cfg_default(ACCEL_SDA);
    }
}

void board_accel_stop(void)
{
    if (!sensor_ready)
        return;

    write_register(CTRL_REG1, 0);
    sensor_ready = false;
    nrf_twim_disable(ACCEL_BUS);
    nrf_gpio_cfg_default(ACCEL_SCL);
    nrf_gpio_cfg_default(ACCEL_SDA);
}

bool board_accel_read(int16_t axes_mg[3], perf_sample_t *p)
{
    if (!sensor_ready)
        return false;

    uint8_t reg = STATUS_REG | AUTO_INCREMENT;
    uint8_t data[7];
    uint32_t started = p ? perf_now() : 0;
    bool ok = transfer(&reg, 1, data, sizeof(data));
    if (p)
    {
        p->r.i2c = perf_now() - started;
        if (!ok)
            p->r.flags |= PERF_I2C_ERROR;
        else if (!(data[0] & XYZ_DATA_READY))
            p->r.flags |= PERF_NO_NEW_DATA;
        else if (data[0] & 0x80U)
            p->r.flags |= PERF_IMU_OVERRUN;
    }
    if (!ok || !(data[0] & XYZ_DATA_READY))
        return false;
    if (p)
        started = perf_now();

    for (unsigned int axis = 0; axis < 3; ++axis)
    {
        size_t offset = 1 + axis * 2;
        uint16_t raw = (uint16_t)data[offset] | ((uint16_t)data[offset + 1] << 8);
        int32_t signed_raw = raw < 0x8000 ? raw : (int32_t)raw - 0x10000;
        axes_mg[axis] = (int16_t)((signed_raw / 64) * 4);
    }
    if (p)
    {
        p->r.conversion = perf_now() - started;
        perf_imu_sample(p);
    }
    return true;
}
