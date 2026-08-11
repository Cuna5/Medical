#include "max30100.h"

#include <string.h>

#define REG_FIFO_WR_PTR    0x02U
#define REG_OVF_COUNTER    0x03U
#define REG_FIFO_RD_PTR    0x04U
#define REG_FIFO_DATA      0x05U
#define REG_MODE_CONFIG    0x06U
#define REG_SPO2_CONFIG    0x07U
#define REG_LED_CONFIG     0x09U
#define REG_PART_ID        0xFFU
#define MODE_RESET         0x40U
#define MODE_SHUTDOWN      0x80U
#define MODE_SPO2          0x03U
#define MAX30100_PART_ID   0x11U
#define IO_TIMEOUT_MS      2U

static app_status_t write_reg(max30100_t *device, uint8_t reg, uint8_t value)
{
    return device->bus->mem_write(device->bus->context, MAX30100_I2C_ADDRESS,
                                  reg, &value, 1U, IO_TIMEOUT_MS);
}

static app_status_t read_reg(max30100_t *device, uint8_t reg, uint8_t *value)
{
    return device->bus->mem_read(device->bus->context, MAX30100_I2C_ADDRESS,
                                 reg, value, 1U, IO_TIMEOUT_MS);
}

app_status_t max30100_init(max30100_t *device, const app_i2c_bus_t *bus,
                           uint8_t spo2_config, uint8_t led_config)
{
    uint8_t value = 0U;
    uint8_t retry;
    app_status_t status;

    if ((device == NULL) || (bus == NULL) || (bus->mem_read == NULL) ||
        (bus->mem_write == NULL) || (bus->delay_ms == NULL)) {
        return APP_EINVAL;
    }
    (void)memset(device, 0, sizeof(*device));
    device->bus = bus;
    device->init_status = APP_ENOTREADY;

    status = read_reg(device, REG_PART_ID, &value);
    if (status == APP_OK) {
        device->part_id = value;
    }
    if ((status != APP_OK) || (value != MAX30100_PART_ID)) {
        device->init_status = (status == APP_OK) ? APP_EIO : status;
        return device->init_status;
    }
    status = write_reg(device, REG_MODE_CONFIG, MODE_RESET);
    if (status != APP_OK) {
        device->init_status = status;
        return status;
    }
    for (retry = 0U; retry < 10U; ++retry) {
        bus->delay_ms(1U);
        status = read_reg(device, REG_MODE_CONFIG, &value);
        if ((status == APP_OK) && ((value & MODE_RESET) == 0U)) {
            break;
        }
    }
    if ((status != APP_OK) || ((value & MODE_RESET) != 0U)) {
        device->init_status = APP_ETIMEOUT;
        return APP_ETIMEOUT;
    }

    status = write_reg(device, REG_FIFO_WR_PTR, 0U);
    if (status == APP_OK) status = write_reg(device, REG_OVF_COUNTER, 0U);
    if (status == APP_OK) status = write_reg(device, REG_FIFO_RD_PTR, 0U);
    if (status == APP_OK) status = write_reg(device, REG_SPO2_CONFIG, spo2_config);
    if (status == APP_OK) status = write_reg(device, REG_LED_CONFIG, led_config);
    if (status == APP_OK) status = write_reg(device, REG_MODE_CONFIG, MODE_SPO2);
    if (status != APP_OK) {
        device->init_status = status;
        return status;
    }
    device->initialized = true;
    device->init_status = APP_OK;
    return APP_OK;
}

app_status_t max30100_shutdown(max30100_t *device)
{
    app_status_t status;

    if ((device == NULL) || (device->bus == NULL) || !device->initialized) {
        return APP_EINVAL;
    }
    status = write_reg(device, REG_MODE_CONFIG, MODE_SHUTDOWN);
    if (status != APP_OK) {
        ++device->io_errors;
        return status;
    }
    device->initialized = false;
    return APP_OK;
}

app_status_t max30100_fifo_available(max30100_t *device, uint8_t *available)
{
    uint8_t pointers[3];
    app_status_t status;

    if ((device == NULL) || (available == NULL) || !device->initialized) {
        return APP_EINVAL;
    }
    status = device->bus->mem_read(device->bus->context, MAX30100_I2C_ADDRESS,
                                   REG_FIFO_WR_PTR, pointers, sizeof(pointers),
                                   IO_TIMEOUT_MS);
    if (status != APP_OK) {
        ++device->io_errors;
        return status;
    }
    pointers[0] &= 0x0FU;
    pointers[1] &= 0x0FU;
    pointers[2] &= 0x0FU;
    if (pointers[1] != 0U) {
        device->fifo_overflows += pointers[1];
        (void)write_reg(device, REG_OVF_COUNTER, 0U);
    }
    *available = (uint8_t)((pointers[0] - pointers[2]) & 0x0FU);
    return APP_OK;
}

app_status_t max30100_read_fifo(max30100_t *device, max30100_sample_t *samples,
                                size_t capacity, size_t *sample_count)
{
    uint8_t buffer[MAX30100_FIFO_DEPTH * 4U];
    uint8_t available;
    size_t count;
    size_t first;
    size_t index;
    app_status_t status;

    if ((device == NULL) || (samples == NULL) || (capacity == 0U) ||
        (sample_count == NULL)) {
        return APP_EINVAL;
    }
    *sample_count = 0U;
    status = max30100_fifo_available(device, &available);
    if ((status != APP_OK) || (available == 0U)) {
        return status;
    }
    count = available;
    status = device->bus->mem_read(device->bus->context, MAX30100_I2C_ADDRESS,
                                   REG_FIFO_DATA, buffer, count * 4U, IO_TIMEOUT_MS);
    if (status != APP_OK) {
        ++device->io_errors;
        return status;
    }
    first = (count > capacity) ? (count - capacity) : 0U;
    device->samples_dropped += (uint32_t)first;
    for (index = 0U; index < count; ++index) {
        const uint8_t *raw = &buffer[index * 4U];
        uint32_t sequence = device->sample_sequence++;
        if (index < first) continue;
        /* MAX30100 FIFO order is IR word followed by RED word. */
        samples[index - first].ir_raw = ((uint16_t)raw[0] << 8) | raw[1];
        samples[index - first].red_raw = ((uint16_t)raw[2] << 8) | raw[3];
        samples[index - first].sequence = sequence;
    }
    *sample_count = count - first;
    return APP_OK;
}
