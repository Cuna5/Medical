#include "ms5837.h"

#include <string.h>

#define MS5837_CMD_RESET       0x1EU
#define MS5837_CMD_ADC_READ    0x00U
#define MS5837_CMD_D1          0x40U
#define MS5837_CMD_D2          0x50U
#define MS5837_CMD_PROM        0xA0U
#define MS5837_IO_TIMEOUT_MS   2U

static uint32_t conversion_time_us(uint8_t osr_code)
{
    switch (osr_code & 0x0EU) {
    case 0x00U: return 700U;
    case 0x02U: return 1300U;
    case 0x04U: return 2500U;
    case 0x06U: return 4700U;
    case 0x08U: return 9300U;
    case 0x0AU: return 18500U;
    default:    return 0U;
    }
}

uint8_t ms5837_crc4(const uint16_t prom[8])
{
    uint16_t copy[8];
    uint16_t remainder = 0U;
    uint8_t byte_index;
    uint8_t bit;

    if (prom == NULL) {
        return 0xFFU;
    }
    (void)memcpy(copy, prom, sizeof(copy));
    copy[0] &= 0x0FFFU;
    copy[7] = 0U;

    for (byte_index = 0U; byte_index < 16U; ++byte_index) {
        remainder ^= ((byte_index & 1U) != 0U)
            ? (uint16_t)(copy[byte_index >> 1] & 0x00FFU)
            : (uint16_t)(copy[byte_index >> 1] >> 8);
        for (bit = 0U; bit < 8U; ++bit) {
            remainder = ((remainder & 0x8000U) != 0U)
                ? (uint16_t)((remainder << 1) ^ 0x3000U)
                : (uint16_t)(remainder << 1);
        }
    }
    return (uint8_t)((remainder >> 12) & 0x0FU);
}

app_status_t ms5837_compensate_02ba(const uint16_t prom[8], uint32_t pressure_raw,
                                    uint32_t temperature_raw, int32_t *pressure_pa,
                                    int32_t *temperature_centi_c)
{
    int64_t d_t;
    int64_t temperature;
    int64_t offset;
    int64_t sensitivity;
    int64_t t2 = 0;
    int64_t off2 = 0;
    int64_t sens2 = 0;
    int64_t delta;
    int64_t pressure;

    if ((prom == NULL) || (pressure_pa == NULL) || (temperature_centi_c == NULL) ||
        (pressure_raw == 0U) || (pressure_raw == 0xFFFFFFU) ||
        (temperature_raw == 0U) || (temperature_raw == 0xFFFFFFU)) {
        return APP_EINVAL;
    }

    d_t = (int64_t)temperature_raw - ((int64_t)prom[5] << 8);
    temperature = 2000LL + ((d_t * prom[6]) >> 23);
    offset = ((int64_t)prom[2] << 17) + ((prom[4] * d_t) >> 6);
    sensitivity = ((int64_t)prom[1] << 16) + ((prom[3] * d_t) >> 7);

    delta = temperature - 2000LL;
    if (temperature < 2000LL) {
        t2 = (11LL * d_t * d_t) >> 35;
        off2 = (31LL * delta * delta) >> 3;
        sens2 = (63LL * delta * delta) >> 5;
    } else {
        t2 = (2LL * d_t * d_t) >> 37;
        off2 = (delta * delta) >> 4;
    }

    temperature -= t2;
    offset -= off2;
    sensitivity -= sens2;
    pressure = ((((int64_t)pressure_raw * sensitivity) >> 21) - offset) >> 15;

    if ((pressure < INT32_MIN) || (pressure > INT32_MAX) ||
        (temperature < INT32_MIN) || (temperature > INT32_MAX)) {
        return APP_EOVERFLOW;
    }
    /* For MS5837-02BA, one compensated pressure count equals 1 Pa. */
    *pressure_pa = (int32_t)pressure;
    *temperature_centi_c = (int32_t)temperature;
    return APP_OK;
}

app_status_t ms5837_init(ms5837_t *device, const app_i2c_bus_t *bus, uint8_t osr_code)
{
    uint8_t command = MS5837_CMD_RESET;
    uint8_t bytes[2];
    uint8_t index;
    bool all_zero = true;
    bool all_one = true;
    app_status_t status;

    if ((device == NULL) || (bus == NULL) || (bus->write == NULL) ||
        (bus->read == NULL) || (bus->delay_ms == NULL) ||
        (conversion_time_us(osr_code) == 0U)) {
        return APP_EINVAL;
    }
    (void)memset(device, 0, sizeof(*device));
    device->bus = bus;
    device->osr_code = osr_code & 0x0EU;
    device->init_status = APP_ENOTREADY;
    device->init_prom_index = 0xFFU;
    device->init_command = command;

    status = bus->write(bus->context, MS5837_I2C_ADDRESS, &command, 1U,
                        MS5837_IO_TIMEOUT_MS);
    if (status != APP_OK) {
        device->init_status = status;
        return status;
    }
    bus->delay_ms(3U);

    /* The MS5837 PROM holds words C0 through C6 (112 bits).  prom[7] is
       only a zero-filled auxiliary word required by the CRC-4 algorithm. */
    for (index = 0U; index < MS5837_PROM_WORD_COUNT; ++index) {
        command = (uint8_t)(MS5837_CMD_PROM + (index * 2U));
        device->init_prom_index = index;
        device->init_command = command;
        status = bus->write(bus->context, MS5837_I2C_ADDRESS, &command, 1U,
                            MS5837_IO_TIMEOUT_MS);
        if (status != APP_OK) {
            device->init_status = status;
            return status;
        }
        status = bus->read(bus->context, MS5837_I2C_ADDRESS, bytes, 2U,
                           MS5837_IO_TIMEOUT_MS);
        if (status != APP_OK) {
            device->init_status = status;
            return status;
        }
        device->prom[index] = ((uint16_t)bytes[0] << 8) | bytes[1];
        all_zero = all_zero && (device->prom[index] == 0U);
        all_one = all_one && (device->prom[index] == 0xFFFFU);
    }
    device->prom[7] = 0U;
    device->init_prom_index = MS5837_PROM_WORD_COUNT;
    if (all_zero || all_one) {
        device->init_status = APP_EIO;
        return APP_EIO;
    }
    if (ms5837_crc4(device->prom) != (uint8_t)(device->prom[0] >> 12)) {
        device->init_status = APP_ECRC;
        return APP_ECRC;
    }
    device->initialized = true;
    device->init_status = APP_OK;
    return APP_OK;
}

app_status_t ms5837_start(ms5837_t *device, ms5837_conversion_t conversion,
                          uint64_t now_us)
{
    uint8_t command;
    app_status_t status;

    if ((device == NULL) || !device->initialized ||
        ((conversion != MS5837_CONVERSION_PRESSURE) &&
         (conversion != MS5837_CONVERSION_TEMPERATURE))) {
        return APP_EINVAL;
    }
    if (device->pending != MS5837_CONVERSION_NONE) {
        return APP_EBUSY;
    }
    command = (conversion == MS5837_CONVERSION_PRESSURE)
        ? (uint8_t)(MS5837_CMD_D1 | device->osr_code)
        : (uint8_t)(MS5837_CMD_D2 | device->osr_code);
    status = device->bus->write(device->bus->context, MS5837_I2C_ADDRESS,
                                &command, 1U, MS5837_IO_TIMEOUT_MS);
    if (status != APP_OK) {
        ++device->io_errors;
        return status;
    }
    device->pending = conversion;
    device->ready_at_us = now_us + conversion_time_us(device->osr_code);
    return APP_OK;
}

app_status_t ms5837_read_ready(ms5837_t *device, uint64_t now_us,
                               ms5837_conversion_t *completed)
{
    uint8_t command = MS5837_CMD_ADC_READ;
    uint8_t bytes[3];
    uint32_t raw;
    app_status_t status;
    ms5837_conversion_t conversion;

    if ((device == NULL) || (completed == NULL) || !device->initialized) {
        return APP_EINVAL;
    }
    *completed = MS5837_CONVERSION_NONE;
    if (device->pending == MS5837_CONVERSION_NONE) {
        return APP_ENOTREADY;
    }
    if (now_us < device->ready_at_us) {
        return APP_EBUSY;
    }

    status = device->bus->write(device->bus->context, MS5837_I2C_ADDRESS,
                                &command, 1U, MS5837_IO_TIMEOUT_MS);
    if (status == APP_OK) {
        status = device->bus->read(device->bus->context, MS5837_I2C_ADDRESS,
                                   bytes, 3U, MS5837_IO_TIMEOUT_MS);
    }
    conversion = device->pending;
    device->pending = MS5837_CONVERSION_NONE;
    if (status != APP_OK) {
        ++device->io_errors;
        device->sample.valid = false;
        return status;
    }

    raw = ((uint32_t)bytes[0] << 16) | ((uint32_t)bytes[1] << 8) | bytes[2];
    if ((raw == 0U) || (raw == 0xFFFFFFU)) {
        device->sample.valid = false;
        return APP_EIO;
    }
    if (conversion == MS5837_CONVERSION_PRESSURE) {
        device->sample.pressure_raw = raw;
    } else {
        device->sample.temperature_raw = raw;
    }
    *completed = conversion;

    if ((device->sample.pressure_raw != 0U) &&
        (device->sample.temperature_raw != 0U)) {
        status = ms5837_compensate_02ba(device->prom,
                                        device->sample.pressure_raw,
                                        device->sample.temperature_raw,
                                        &device->sample.pressure_pa,
                                        &device->sample.temperature_centi_c);
        device->sample.valid = (status == APP_OK);
        return status;
    }
    device->sample.valid = false;
    return APP_OK;
}

const ms5837_sample_t *ms5837_sample(const ms5837_t *device)
{
    return (device != NULL) ? &device->sample : NULL;
}
