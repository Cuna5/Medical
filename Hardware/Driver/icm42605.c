#include "icm42605.h"

#include <string.h>

#define REG_DEVICE_CONFIG  0x11U
#define REG_TEMP_DATA1     0x1DU
#define REG_PWR_MGMT0      0x4EU
#define REG_GYRO_CONFIG0   0x4FU
#define REG_ACCEL_CONFIG0  0x50U
#define REG_WHO_AM_I       0x75U
#define WHO_AM_I_VALUE     0x42U
#define SOFT_RESET         0x01U
#define IO_TIMEOUT_MS      2U
#define WHO_AM_I_RETRIES   3U
#define REGISTER_READY_MS  2U
#define SENSOR_STARTUP_MS  50U

static int16_t read_be_i16(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

app_status_t icm42605_init(icm42605_t *device, const app_spi_device_t *spi)
{
    uint8_t who_am_i = 0U;
    uint8_t attempt;
    app_status_t status;

    if ((device == NULL) || (spi == NULL) || (spi->read_regs == NULL) ||
        (spi->write_reg == NULL) || (spi->delay_ms == NULL)) {
        return APP_EINVAL;
    }
    (void)memset(device, 0, sizeof(*device));
    device->spi = spi;
    device->init_status = APP_ENOTREADY;

    /* Allow supplies and the serial register interface to settle, then retry
     * WHO_AM_I so one transient power-up read cannot disable the IMU forever. */
    spi->delay_ms(REGISTER_READY_MS);
    status = APP_ENOTREADY;
    for (attempt = 0U; attempt < WHO_AM_I_RETRIES; ++attempt) {
        status = spi->read_regs(REG_WHO_AM_I, &who_am_i, 1U,
                                IO_TIMEOUT_MS);
        if (status == APP_OK) {
            device->who_am_i = who_am_i;
            if (who_am_i == WHO_AM_I_VALUE) break;
        }
        if ((attempt + 1U) < WHO_AM_I_RETRIES) {
            spi->delay_ms(REGISTER_READY_MS);
        }
    }
    if ((status != APP_OK) || (who_am_i != WHO_AM_I_VALUE)) {
        device->init_status = (status == APP_OK) ? APP_EIO : status;
        return device->init_status;
    }
    status = spi->write_reg(REG_DEVICE_CONFIG, SOFT_RESET, IO_TIMEOUT_MS);
    if (status != APP_OK) {
        device->init_status = status;
        return status;
    }
    spi->delay_ms(REGISTER_READY_MS);

    /* ±2000 dps @ 100 Hz, ±16 g @ 100 Hz. */
    status = spi->write_reg(REG_GYRO_CONFIG0, 0x08U, IO_TIMEOUT_MS);
    if (status == APP_OK) status = spi->write_reg(REG_ACCEL_CONFIG0, 0x08U, IO_TIMEOUT_MS);
    /* Low-noise gyro and accelerometer modes. */
    if (status == APP_OK) status = spi->write_reg(REG_PWR_MGMT0, 0x0FU, IO_TIMEOUT_MS);
    if (status != APP_OK) {
        device->init_status = status;
        return status;
    }
    /* Low-noise gyro startup is much slower than a register transaction. */
    spi->delay_ms(SENSOR_STARTUP_MS);
    device->initialized = true;
    device->init_status = APP_OK;
    return APP_OK;
}

app_status_t icm42605_read(icm42605_t *device, uint64_t timestamp_us,
                           icm42605_sample_t *sample)
{
    uint8_t raw[14];
    app_status_t status;

    if ((device == NULL) || (sample == NULL) || !device->initialized) {
        return APP_EINVAL;
    }
    status = device->spi->read_regs(REG_TEMP_DATA1, raw, sizeof(raw), IO_TIMEOUT_MS);
    if (status != APP_OK) {
        ++device->io_errors;
        (void)memset(sample, 0, sizeof(*sample));
        return status;
    }
    sample->temperature_raw = read_be_i16(&raw[0]);
    sample->ax = read_be_i16(&raw[2]);
    sample->ay = read_be_i16(&raw[4]);
    sample->az = read_be_i16(&raw[6]);
    sample->gx = read_be_i16(&raw[8]);
    sample->gy = read_be_i16(&raw[10]);
    sample->gz = read_be_i16(&raw[12]);
    sample->read_timestamp_us = timestamp_us;
    sample->valid = true;
    return APP_OK;
}
