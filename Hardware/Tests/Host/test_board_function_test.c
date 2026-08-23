#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "board_function_test.h"

static uint64_t mock_now_us;

uint64_t bsp_time_us(void)
{
    return mock_now_us;
}

typedef struct {
    uint8_t jedec_id[3];
    uint8_t pending_instruction;
    uint32_t command_calls;
    uint32_t receive_calls;
} flash_mock_t;

static app_status_t flash_command(void *context,
                                  const app_qspi_command_t *command,
                                  uint32_t timeout_ms)
{
    flash_mock_t *mock = (flash_mock_t *)context;

    assert(command != NULL);
    assert(command->instruction == 0x9FU);
    assert(command->instruction_lines == APP_QSPI_LINES_1);
    assert(command->address_lines == APP_QSPI_LINES_NONE);
    assert(command->data_lines == APP_QSPI_LINES_1);
    assert(command->data_length == 3U);
    assert(timeout_ms > 0U);
    mock->pending_instruction = command->instruction;
    ++mock->command_calls;
    return APP_OK;
}

static app_status_t flash_receive(void *context, uint8_t *data,
                                  size_t length, uint32_t timeout_ms)
{
    flash_mock_t *mock = (flash_mock_t *)context;

    assert(mock->pending_instruction == 0x9FU);
    assert(data != NULL && length == 3U && timeout_ms > 0U);
    (void)memcpy(data, mock->jedec_id, length);
    ++mock->receive_calls;
    return APP_OK;
}

static app_qspi_bus_t make_flash_bus(flash_mock_t *mock)
{
    app_qspi_bus_t bus;

    (void)memset(&bus, 0, sizeof(bus));
    bus.context = mock;
    bus.command = flash_command;
    bus.receive = flash_receive;
    return bus;
}

static void test_flash_read_only_probe(void)
{
    flash_mock_t mock;
    app_qspi_bus_t bus;
    board_flash_probe_report_t report;

    (void)memset(&mock, 0, sizeof(mock));
    mock.jedec_id[0] = 0xEFU;
    mock.jedec_id[1] = 0x40U;
    mock.jedec_id[2] = 0x16U;
    bus = make_flash_bus(&mock);
    assert(board_flash_probe(&bus, &report) == APP_OK);
    assert(report.model == BOARD_FLASH_W25Q32);
    assert(report.capacity_bytes == W25Q32_CAPACITY_BYTES);
    assert(report.current_driver_supported);
    assert(mock.command_calls == 1U && mock.receive_calls == 1U);

    mock.jedec_id[2] = 0x15U;
    assert(board_flash_probe(&bus, &report) == APP_OK);
    assert(report.model == BOARD_FLASH_UNKNOWN);
    assert(report.capacity_bytes == 0U);
    assert(!report.current_driver_supported);

    mock.jedec_id[0] = 0xFFU;
    mock.jedec_id[1] = 0xFFU;
    mock.jedec_id[2] = 0xFFU;
    assert(board_flash_probe(&bus, &report) == APP_EIO);
    assert(report.jedec_id == UINT32_C(0x00FFFFFF));
}

typedef struct {
    app_status_t calibrate_status;
    app_status_t start_status;
    app_status_t read_status;
    uint32_t raw;
    uint32_t now_ms;
    uint32_t calibrate_calls;
    uint32_t start_calls;
    uint32_t read_calls;
    uint32_t stop_calls;
} adc_mock_t;

static app_status_t adc_calibrate(void *context)
{
    adc_mock_t *mock = (adc_mock_t *)context;
    ++mock->calibrate_calls;
    return mock->calibrate_status;
}

static app_status_t adc_start(void *context)
{
    adc_mock_t *mock = (adc_mock_t *)context;
    ++mock->start_calls;
    return mock->start_status;
}

static app_status_t adc_read(void *context, uint32_t *raw)
{
    adc_mock_t *mock = (adc_mock_t *)context;
    ++mock->read_calls;
    if (mock->read_status == APP_OK) {
        *raw = mock->raw;
    }
    return mock->read_status;
}

static void adc_stop(void *context)
{
    ++((adc_mock_t *)context)->stop_calls;
}

static uint32_t adc_tick(void *context)
{
    return ((adc_mock_t *)context)->now_ms;
}

static app_adc_channel_t make_adc_channel(adc_mock_t *mock)
{
    app_adc_channel_t channel;

    channel.context = mock;
    channel.calibrate = adc_calibrate;
    channel.start = adc_start;
    channel.read_ready = adc_read;
    channel.stop = adc_stop;
    channel.tick_ms = adc_tick;
    return channel;
}

static app_battery_config_t make_battery_config(void)
{
    app_battery_config_t config;

    (void)memset(&config, 0, sizeof(config));
    config.parameters_valid = true;
    config.adc_reference_mv = 3300U;
    config.divider_top_ohm = 100000U;
    config.divider_bottom_ohm = 100000U;
    config.low_voltage_mv = 3600U;
    config.undervoltage_mv = 3300U;
    config.hysteresis_mv = 100U;
    return config;
}

static void test_adc_raw_begin_poll_and_timeout(void)
{
    adc_mock_t mock;
    app_adc_channel_t channel;
    board_adc_raw_test_t test;

    (void)memset(&mock, 0, sizeof(mock));
    mock.calibrate_status = APP_OK;
    mock.start_status = APP_OK;
    mock.read_status = APP_EBUSY;
    channel = make_adc_channel(&mock);
    assert(board_adc_raw_test_begin(&test, &channel) == APP_OK);
    assert(test.report.state == BOARD_TEST_RUNNING);
    assert(board_adc_raw_test_poll(&test) == APP_EBUSY);

    mock.raw = 12345U;
    mock.read_status = APP_OK;
    mock.now_ms = 1U;
    assert(board_adc_raw_test_poll(&test) == APP_OK);
    assert(test.report.state == BOARD_TEST_COMPLETE);
    assert(test.report.valid && test.report.raw == 12345U);
    assert(mock.stop_calls == 1U);

    (void)memset(&mock, 0, sizeof(mock));
    mock.calibrate_status = APP_OK;
    mock.start_status = APP_OK;
    mock.read_status = APP_EBUSY;
    channel = make_adc_channel(&mock);
    assert(board_adc_raw_test_begin(&test, &channel) == APP_OK);
    mock.now_ms = BATTERY_ADC_CONVERSION_TIMEOUT_MS;
    assert(board_adc_raw_test_poll(&test) == APP_ETIMEOUT);
    assert(test.report.state == BOARD_TEST_ERROR);
    assert(!test.report.valid && mock.stop_calls == 1U);
}

static void test_battery_samples_and_safe_disable(void)
{
    adc_mock_t mock;
    app_adc_channel_t channel;
    app_battery_config_t config;
    board_battery_test_t test;

    (void)memset(&mock, 0, sizeof(mock));
    mock.calibrate_status = APP_OK;
    mock.start_status = APP_OK;
    mock.read_status = APP_OK;
    channel = make_adc_channel(&mock);
    config = make_battery_config();
    assert(board_battery_test_begin(&test, &channel, &config, 3U) == APP_OK);

    mock.raw = 1000U;
    assert(board_battery_test_poll(&test) == APP_EBUSY);
    mock.raw = 2000U;
    assert(board_battery_test_poll(&test) == APP_EBUSY);
    mock.raw = 3000U;
    mock.now_ms = 2U;
    assert(board_battery_test_poll(&test) == APP_OK);
    assert(test.report.state == BOARD_TEST_COMPLETE);
    assert(test.report.samples_ok == 3U);
    assert(test.report.raw_min == 1000U && test.report.raw_max == 3000U);
    assert(test.report.raw_average == 2000U);
    assert(test.report.latest.raw == 3000U);
    assert(mock.start_calls == 3U && mock.stop_calls == 3U);

    (void)memset(&mock, 0, sizeof(mock));
    channel = make_adc_channel(&mock);
    config.parameters_valid = false;
    assert(board_battery_test_begin(&test, &channel, &config, 1U) ==
           APP_ENOTREADY);
    assert(mock.calibrate_calls == 0U);
    assert(test.report.state == BOARD_TEST_ERROR);
}

typedef struct {
    uint16_t prom[8];
    uint8_t last_command;
    ms5837_conversion_t pending_conversion;
    uint32_t temperature_raw;
    uint32_t pressure_raw[4];
    size_t pressure_count;
    size_t pressure_index;
    uint32_t write_calls;
    uint32_t read_calls;
    uint32_t delay_ms;
    app_status_t write_status;
    app_status_t read_status;
} pressure_mock_t;

static pressure_mock_t *pressure_delay_mock;

static void pressure_mock_load_valid_prom(pressure_mock_t *mock)
{
    static const uint16_t valid_prom[8] = {
        0x5000U, 0x86A6U, 0x8A44U, 0x4B4BU,
        0x4EFAU, 0x6A08U, 0x6F25U, 0x0000U
    };

    (void)memcpy(mock->prom, valid_prom, sizeof(valid_prom));
}

static app_status_t pressure_write(void *context, uint8_t address_7bit,
                                   const uint8_t *data, size_t length,
                                   uint32_t timeout_ms)
{
    pressure_mock_t *mock = (pressure_mock_t *)context;

    assert(mock != NULL);
    assert(address_7bit == MS5837_I2C_ADDRESS);
    assert(data != NULL && length == 1U && timeout_ms > 0U);
    ++mock->write_calls;
    if (mock->write_status != APP_OK) return mock->write_status;
    mock->last_command = data[0];
    if ((data[0] & 0xF0U) == 0x40U) {
        mock->pending_conversion = MS5837_CONVERSION_PRESSURE;
    } else if ((data[0] & 0xF0U) == 0x50U) {
        mock->pending_conversion = MS5837_CONVERSION_TEMPERATURE;
    }
    return APP_OK;
}

static app_status_t pressure_read(void *context, uint8_t address_7bit,
                                  uint8_t *data, size_t length,
                                  uint32_t timeout_ms)
{
    pressure_mock_t *mock = (pressure_mock_t *)context;
    uint32_t raw;

    assert(mock != NULL);
    assert(address_7bit == MS5837_I2C_ADDRESS);
    assert(data != NULL && timeout_ms > 0U);
    ++mock->read_calls;
    if (mock->read_status != APP_OK) return mock->read_status;
    if ((mock->last_command >= 0xA0U) &&
        (mock->last_command <= 0xAEU) &&
        ((mock->last_command & 1U) == 0U)) {
        size_t index = (size_t)((mock->last_command - 0xA0U) / 2U);
        assert(length == 2U && index < MS5837_PROM_WORD_COUNT);
        data[0] = (uint8_t)(mock->prom[index] >> 8);
        data[1] = (uint8_t)mock->prom[index];
        return APP_OK;
    }
    assert(mock->last_command == 0x00U && length == 3U);
    if (mock->pending_conversion == MS5837_CONVERSION_TEMPERATURE) {
        raw = mock->temperature_raw;
    } else {
        assert(mock->pending_conversion == MS5837_CONVERSION_PRESSURE);
        assert(mock->pressure_count != 0U);
        assert(mock->pressure_index < mock->pressure_count);
        raw = mock->pressure_raw[mock->pressure_index++];
    }
    data[0] = (uint8_t)(raw >> 16);
    data[1] = (uint8_t)(raw >> 8);
    data[2] = (uint8_t)raw;
    return APP_OK;
}

static void pressure_delay(uint32_t delay_ms)
{
    assert(pressure_delay_mock != NULL);
    pressure_delay_mock->delay_ms += delay_ms;
}

static app_i2c_bus_t make_pressure_bus(pressure_mock_t *mock)
{
    app_i2c_bus_t bus;

    (void)memset(&bus, 0, sizeof(bus));
    pressure_delay_mock = mock;
    bus.context = mock;
    bus.write = pressure_write;
    bus.read = pressure_read;
    bus.delay_ms = pressure_delay;
    return bus;
}

static void test_pressure_success_timeout_and_invalid_parameters(void)
{
    pressure_mock_t mock;
    app_i2c_bus_t bus;
    board_pressure_test_t test;
    uint32_t reads_after_complete;

    (void)memset(&mock, 0, sizeof(mock));
    pressure_mock_load_valid_prom(&mock);
    mock.temperature_raw = 8077636U;
    mock.pressure_raw[0] = 6465444U;
    mock.pressure_raw[1] = 6467444U;
    mock.pressure_count = 2U;
    bus = make_pressure_bus(&mock);
    mock_now_us = UINT64_C(100000);
    assert(board_pressure_test_begin(&test, HEAD_CUN, &bus, 0x06U,
                                     2U, 100U) == APP_OK);
    assert(test.report.state == BOARD_TEST_RUNNING);
    assert(test.report.prom_crc_valid);
    assert(test.report.started_us == mock_now_us);
    assert(mock.delay_ms == 3U);
    assert(board_pressure_test_poll(&test) == APP_EBUSY);

    mock_now_us += UINT64_C(4700);
    assert(board_pressure_test_poll(&test) == APP_EBUSY);
    assert(mock.pending_conversion == MS5837_CONVERSION_PRESSURE);
    mock_now_us += UINT64_C(4700);
    assert(board_pressure_test_poll(&test) == APP_EBUSY);
    assert(test.report.samples_ok == 1U);
    mock_now_us += UINT64_C(4700);
    assert(board_pressure_test_poll(&test) == APP_OK);
    assert(test.report.state == BOARD_TEST_COMPLETE);
    assert(test.report.status == APP_OK);
    assert(test.report.samples_ok == 2U);
    assert(test.report.pressure_raw_min == 6465444U);
    assert(test.report.pressure_raw_max == 6467444U);
    assert(test.report.pressure_raw_average == 6466444U);
    assert(test.report.latest.valid);
    assert(test.report.latest.pressure_raw == 6467444U);
    reads_after_complete = mock.read_calls;
    assert(board_pressure_test_poll(&test) == APP_OK);
    assert(mock.read_calls == reads_after_complete);

    (void)memset(&mock, 0, sizeof(mock));
    pressure_mock_load_valid_prom(&mock);
    mock.temperature_raw = 8077636U;
    mock.pressure_raw[0] = 6465444U;
    mock.pressure_count = 1U;
    bus = make_pressure_bus(&mock);
    mock_now_us = UINT64_C(5000);
    assert(board_pressure_test_begin(&test, HEAD_GUAN, &bus, 0x06U,
                                     1U, 1U) == APP_OK);
    mock_now_us += UINT64_C(1000);
    assert(board_pressure_test_poll(&test) == APP_ETIMEOUT);
    assert(test.report.state == BOARD_TEST_ERROR);
    assert(test.report.status == APP_ETIMEOUT);

    assert(board_pressure_test_begin(NULL, HEAD_CUN, &bus, 0x06U,
                                     1U, 1U) == APP_EINVAL);
    assert(board_pressure_test_begin(&test, (head_id_t)HEAD_COUNT, &bus,
                                     0x06U, 1U, 1U) == APP_EINVAL);
    assert(board_pressure_test_begin(&test, HEAD_CUN, NULL, 0x06U,
                                     1U, 1U) == APP_EINVAL);
    assert(board_pressure_test_begin(&test, HEAD_CUN, &bus, 0x06U,
                                     0U, 1U) == APP_EINVAL);
    assert(board_pressure_test_begin(&test, HEAD_CUN, &bus, 0x0CU,
                                     1U, 1U) == APP_EINVAL);
    assert(test.report.state == BOARD_TEST_ERROR);
    assert(board_pressure_test_poll(NULL) == APP_EINVAL);
}

typedef struct {
    uint8_t part_id;
    uint8_t write_pointer;
    uint8_t read_pointer;
    uint8_t overflow_counter;
    uint16_t ir[8];
    uint16_t red[8];
    size_t fifo_count;
    uint32_t mem_read_calls;
    uint32_t mem_write_calls;
    uint32_t delay_ms;
    uint32_t shutdown_calls;
    bool reset_stuck;
    bool shutdown_fails;
} ppg_mock_t;

static ppg_mock_t *ppg_delay_mock;

static app_status_t ppg_mem_write(void *context, uint8_t address_7bit,
                                  uint8_t reg, const uint8_t *data,
                                  size_t length, uint32_t timeout_ms)
{
    ppg_mock_t *mock = (ppg_mock_t *)context;

    assert(mock != NULL);
    assert(address_7bit == MAX30100_I2C_ADDRESS);
    assert(data != NULL && length == 1U && timeout_ms > 0U);
    ++mock->mem_write_calls;
    if ((reg == 0x06U) && (data[0] == 0x80U)) {
        ++mock->shutdown_calls;
        return mock->shutdown_fails ? APP_EIO : APP_OK;
    }
    if (reg == 0x03U) mock->overflow_counter = 0U;
    return APP_OK;
}

static app_status_t ppg_mem_read(void *context, uint8_t address_7bit,
                                 uint8_t reg, uint8_t *data,
                                 size_t length, uint32_t timeout_ms)
{
    ppg_mock_t *mock = (ppg_mock_t *)context;
    size_t index;

    assert(mock != NULL);
    assert(address_7bit == MAX30100_I2C_ADDRESS);
    assert(data != NULL && timeout_ms > 0U);
    ++mock->mem_read_calls;
    if (reg == 0xFFU) {
        assert(length == 1U);
        data[0] = mock->part_id;
        return APP_OK;
    }
    if (reg == 0x06U) {
        assert(length == 1U);
        data[0] = mock->reset_stuck ? 0x40U : 0U;
        return APP_OK;
    }
    if (reg == 0x02U) {
        assert(length == 3U);
        data[0] = mock->write_pointer;
        data[1] = mock->overflow_counter;
        data[2] = mock->read_pointer;
        return APP_OK;
    }
    assert(reg == 0x05U);
    assert(length == mock->fifo_count * 4U);
    for (index = 0U; index < mock->fifo_count; ++index) {
        data[index * 4U] = (uint8_t)(mock->ir[index] >> 8);
        data[index * 4U + 1U] = (uint8_t)mock->ir[index];
        data[index * 4U + 2U] = (uint8_t)(mock->red[index] >> 8);
        data[index * 4U + 3U] = (uint8_t)mock->red[index];
    }
    mock->read_pointer = mock->write_pointer;
    mock->fifo_count = 0U;
    return APP_OK;
}

static void ppg_delay(uint32_t delay_ms)
{
    assert(ppg_delay_mock != NULL);
    ppg_delay_mock->delay_ms += delay_ms;
}

static app_i2c_bus_t make_ppg_bus(ppg_mock_t *mock)
{
    app_i2c_bus_t bus;

    (void)memset(&bus, 0, sizeof(bus));
    ppg_delay_mock = mock;
    bus.context = mock;
    bus.mem_write = ppg_mem_write;
    bus.mem_read = ppg_mem_read;
    bus.delay_ms = ppg_delay;
    return bus;
}

static void ppg_mock_init(ppg_mock_t *mock)
{
    (void)memset(mock, 0, sizeof(*mock));
    mock->part_id = 0x11U;
}

static void test_ppg_success_timeout_invalid_and_shutdown(void)
{
    ppg_mock_t mock;
    app_i2c_bus_t bus;
    board_ppg_test_t test;
    max30100_t device;

    ppg_mock_init(&mock);
    mock.write_pointer = 2U;
    mock.read_pointer = 0U;
    mock.fifo_count = 2U;
    mock.ir[0] = 1000U;
    mock.red[0] = 2000U;
    mock.ir[1] = 3000U;
    mock.red[1] = 4000U;
    bus = make_ppg_bus(&mock);
    mock_now_us = UINT64_C(200000);
    assert(board_ppg_test_begin(&test, HEAD_CHI, &bus, 0x4FU, 0x33U,
                                2U, 100U) == APP_OK);
    assert(test.report.state == BOARD_TEST_RUNNING);
    assert(test.device.initialized);
    mock.overflow_counter = 1U;
    assert(board_ppg_test_poll(&test) == APP_OK);
    assert(test.report.state == BOARD_TEST_COMPLETE);
    assert(test.report.samples_ok == 2U);
    assert(test.report.red_min == 2000U && test.report.red_max == 4000U);
    assert(test.report.red_average == 3000U);
    assert(test.report.ir_min == 1000U && test.report.ir_max == 3000U);
    assert(test.report.ir_average == 2000U);
    assert(test.report.fifo_overflows == 1U);
    assert(test.report.samples_dropped == 0U);
    assert(test.report.latest.sequence == 1U);
    assert(mock.shutdown_calls == 1U);
    assert(!test.device.initialized);
    assert(board_ppg_test_poll(&test) == APP_OK);

    ppg_mock_init(&mock);
    bus = make_ppg_bus(&mock);
    mock_now_us = UINT64_C(300000);
    assert(board_ppg_test_begin(&test, HEAD_CUN, &bus, 0x4FU, 0x33U,
                                1U, 1U) == APP_OK);
    assert(board_ppg_test_poll(&test) == APP_EBUSY);
    mock_now_us += UINT64_C(1000);
    assert(board_ppg_test_poll(&test) == APP_ETIMEOUT);
    assert(test.report.state == BOARD_TEST_ERROR);
    assert(test.report.status == APP_ETIMEOUT);
    assert(mock.shutdown_calls == 1U);
    assert(!test.device.initialized);

    ppg_mock_init(&mock);
    mock.write_pointer = 1U;
    mock.fifo_count = 1U;
    mock.ir[0] = 123U;
    mock.red[0] = 456U;
    mock.shutdown_fails = true;
    bus = make_ppg_bus(&mock);
    mock_now_us = UINT64_C(400000);
    assert(board_ppg_test_begin(&test, HEAD_GUAN, &bus, 0x4FU, 0x33U,
                                1U, 100U) == APP_OK);
    assert(board_ppg_test_poll(&test) == APP_EIO);
    assert(test.report.state == BOARD_TEST_ERROR);
    assert(test.report.io_errors == 1U);
    assert(test.device.initialized);

    assert(board_ppg_test_begin(NULL, HEAD_CUN, &bus, 0U, 0U,
                                1U, 1U) == APP_EINVAL);
    assert(board_ppg_test_begin(&test, (head_id_t)HEAD_COUNT, &bus, 0U, 0U,
                                1U, 1U) == APP_EINVAL);
    assert(board_ppg_test_begin(&test, HEAD_CUN, NULL, 0U, 0U,
                                1U, 1U) == APP_EINVAL);
    assert(board_ppg_test_begin(&test, HEAD_CUN, &bus, 0U, 0U,
                                0U, 1U) == APP_EINVAL);
    assert(board_ppg_test_poll(NULL) == APP_EINVAL);

    ppg_mock_init(&mock);
    bus = make_ppg_bus(&mock);
    assert(max30100_shutdown(NULL) == APP_EINVAL);
    (void)memset(&device, 0, sizeof(device));
    assert(max30100_shutdown(&device) == APP_EINVAL);
    assert(max30100_init(&device, &bus, 0x4FU, 0x33U) == APP_OK);
    mock.shutdown_fails = true;
    assert(max30100_shutdown(&device) == APP_EIO);
    assert(device.initialized);
    assert(device.io_errors == 1U);
    mock.shutdown_fails = false;
    assert(max30100_shutdown(&device) == APP_OK);
    assert(!device.initialized);
    assert(max30100_shutdown(&device) == APP_EINVAL);
}

typedef struct {
    uint8_t who_am_i;
    int16_t frame[4][7];
    size_t frame_count;
    size_t frame_index;
    uint32_t read_calls;
    uint32_t sample_reads;
    uint32_t write_calls;
    uint32_t delay_ms;
    app_status_t sample_status;
    app_status_t write_status;
} imu_mock_t;

static imu_mock_t *imu_mock;

static void put_be_i16(uint8_t *data, int16_t value)
{
    uint16_t raw = (uint16_t)value;
    data[0] = (uint8_t)(raw >> 8);
    data[1] = (uint8_t)raw;
}

static app_status_t imu_write_reg(uint8_t reg, uint8_t value,
                                  uint32_t timeout_ms)
{
    assert(imu_mock != NULL);
    assert(timeout_ms > 0U);
    assert((reg == 0x11U) || (reg == 0x4FU) ||
           (reg == 0x50U) || (reg == 0x4EU));
    (void)value;
    ++imu_mock->write_calls;
    return imu_mock->write_status;
}

static app_status_t imu_read_regs(uint8_t reg, uint8_t *data,
                                  size_t length, uint32_t timeout_ms)
{
    size_t index;

    assert(imu_mock != NULL);
    assert(data != NULL && timeout_ms > 0U);
    ++imu_mock->read_calls;
    if (reg == 0x75U) {
        assert(length == 1U);
        data[0] = imu_mock->who_am_i;
        return APP_OK;
    }
    assert(reg == 0x1DU && length == 14U);
    ++imu_mock->sample_reads;
    if (imu_mock->sample_status != APP_OK) return imu_mock->sample_status;
    assert(imu_mock->frame_index < imu_mock->frame_count);
    for (index = 0U; index < 7U; ++index) {
        put_be_i16(&data[index * 2U],
                   imu_mock->frame[imu_mock->frame_index][index]);
    }
    ++imu_mock->frame_index;
    return APP_OK;
}

static void imu_delay(uint32_t delay_ms)
{
    assert(imu_mock != NULL);
    imu_mock->delay_ms += delay_ms;
}

static app_spi_device_t make_imu_spi(imu_mock_t *mock)
{
    app_spi_device_t spi;

    imu_mock = mock;
    spi.write_reg = imu_write_reg;
    spi.read_regs = imu_read_regs;
    spi.delay_ms = imu_delay;
    return spi;
}

static void test_imu_success_timeout_and_invalid_parameters(void)
{
    imu_mock_t mock;
    app_spi_device_t spi;
    board_imu_test_t test;

    (void)memset(&mock, 0, sizeof(mock));
    mock.who_am_i = 0x42U;
    mock.frame_count = 2U;
    mock.frame[0][0] = 10;
    mock.frame[0][1] = 100;
    mock.frame[0][2] = -200;
    mock.frame[0][3] = 300;
    mock.frame[0][4] = -400;
    mock.frame[0][5] = 500;
    mock.frame[0][6] = -600;
    mock.frame[1][0] = 20;
    mock.frame[1][1] = 200;
    mock.frame[1][2] = -100;
    mock.frame[1][3] = 400;
    mock.frame[1][4] = -200;
    mock.frame[1][5] = 700;
    mock.frame[1][6] = -500;
    spi = make_imu_spi(&mock);
    mock_now_us = UINT64_C(500000);
    assert(board_imu_test_begin(&test, &spi, 2U, 100U) == APP_OK);
    assert(test.report.state == BOARD_TEST_RUNNING);
    assert(mock.write_calls == 4U && mock.delay_ms == 54U);
    assert(board_imu_test_poll(&test) == APP_EBUSY);
    assert(test.report.samples_ok == 1U);
    assert(board_imu_test_poll(&test) == APP_EBUSY);
    assert(mock.sample_reads == 1U);
    mock_now_us += BOARD_IMU_TEST_INTERVAL_US;
    assert(board_imu_test_poll(&test) == APP_OK);
    assert(test.report.state == BOARD_TEST_COMPLETE);
    assert(test.report.samples_ok == 2U);
    assert(test.report.accel_min[0] == 100);
    assert(test.report.accel_max[0] == 200);
    assert(test.report.accel_average[0] == 150);
    assert(test.report.accel_average[1] == -150);
    assert(test.report.accel_average[2] == 350);
    assert(test.report.gyro_average[0] == -300);
    assert(test.report.gyro_average[1] == 600);
    assert(test.report.gyro_average[2] == -550);
    assert(test.report.latest.temperature_raw == 20);
    assert(test.report.latest.read_timestamp_us == mock_now_us);
    assert(board_imu_test_poll(&test) == APP_OK);

    (void)memset(&mock, 0, sizeof(mock));
    mock.who_am_i = 0x42U;
    spi = make_imu_spi(&mock);
    mock_now_us = UINT64_C(600000);
    assert(board_imu_test_begin(&test, &spi, 1U, 1U) == APP_OK);
    mock_now_us += UINT64_C(1000);
    assert(board_imu_test_poll(&test) == APP_ETIMEOUT);
    assert(test.report.state == BOARD_TEST_ERROR);
    assert(test.report.status == APP_ETIMEOUT);
    assert(mock.sample_reads == 0U);

    assert(board_imu_test_begin(NULL, &spi, 1U, 1U) == APP_EINVAL);
    assert(board_imu_test_begin(&test, NULL, 1U, 1U) == APP_EINVAL);
    assert(board_imu_test_begin(&test, &spi, 0U, 1U) == APP_EINVAL);
    assert(board_imu_test_begin(&test, &spi, 1U, 0U) == APP_EINVAL);
    assert(board_imu_test_poll(NULL) == APP_EINVAL);
}

typedef struct {
    uint32_t enable_calls;
    uint32_t direction_calls;
    uint32_t start_pwm_calls;
    uint32_t stop_pwm_calls;
    uint32_t stop_all_calls;
    head_id_t last_axis;
    bool last_enable_pin_high;
    bool last_direction_pin_high;
    app_status_t enable_status;
    app_status_t direction_status;
    app_status_t start_status;
} axis_mock_t;

static axis_mock_t axis_mock;

app_status_t bsp_axis_write_enable(head_id_t axis, bool pin_high)
{
    ++axis_mock.enable_calls;
    axis_mock.last_axis = axis;
    axis_mock.last_enable_pin_high = pin_high;
    return axis_mock.enable_status;
}

app_status_t bsp_axis_write_direction(head_id_t axis, bool pin_high)
{
    ++axis_mock.direction_calls;
    axis_mock.last_axis = axis;
    axis_mock.last_direction_pin_high = pin_high;
    return axis_mock.direction_status;
}

app_status_t bsp_axis_start_pwm(head_id_t axis, uint32_t period_us,
                                uint32_t high_us)
{
    ++axis_mock.start_pwm_calls;
    axis_mock.last_axis = axis;
    (void)period_us;
    (void)high_us;
    return axis_mock.start_status;
}

void bsp_axis_stop_pwm(head_id_t axis)
{
    ++axis_mock.stop_pwm_calls;
    axis_mock.last_axis = axis;
}

void bsp_axis_stop_all(void)
{
    ++axis_mock.stop_all_calls;
}

static app_axis_config_t make_axis_config(void)
{
    app_axis_config_t config;

    (void)memset(&config, 0, sizeof(config));
    config.parameters_valid = true;
    config.enable_active_low = true;
    config.step_high_us = 2U;
    config.step_period_us = 1000U;
    config.max_step_rate_hz = 1000U;
    config.direction_setup_us = 10U;
    config.enable_setup_ms = 200U;
    return config;
}

static void test_dm542_requires_setup_sequence(void)
{
    app_axis_config_t config = make_axis_config();
    dm542_axis_t axis;

    (void)memset(&axis_mock, 0, sizeof(axis_mock));
    assert(dm542_init(&axis, HEAD_CUN, &config) == APP_OK);
    assert(!axis.output_enabled);
    assert(dm542_start(&axis, true, 500U) == APP_ENOTREADY);
    assert(axis_mock.start_pwm_calls == 0U);

    assert(dm542_prepare_enable(&axis) == APP_OK);
    assert(axis.output_enabled);
    assert(!axis.direction_prepared);
    assert(dm542_start(&axis, true, 500U) == APP_ENOTREADY);
    assert(axis_mock.start_pwm_calls == 0U);

    assert(dm542_prepare_direction(&axis, true) == APP_OK);
    assert(axis.direction_prepared);
    assert(dm542_start(&axis, false, 500U) == APP_ENOTREADY);
    assert(axis_mock.start_pwm_calls == 0U);
    assert(dm542_start(&axis, true, 500U) == APP_OK);
    assert(axis.state == DM542_RUNNING);
    assert(axis_mock.start_pwm_calls == 1U);

    dm542_stop(&axis, false);
    assert(axis.state == DM542_STOPPED);
    assert(axis.output_enabled);
}

static void test_motor_interface_never_starts_pwm(void)
{
    app_axis_config_t config = make_axis_config();
    board_motor_test_t test;

    (void)memset(&axis_mock, 0, sizeof(axis_mock));
    assert(board_motor_interface_test(&test, HEAD_GUAN, &config, true) == APP_OK);
    assert(test.report.state == BOARD_TEST_COMPLETE);
    assert(test.report.configuration_valid);
    assert(test.report.step_output_stopped);
    assert(test.report.direction_written);
    assert(test.report.driver_output_disabled);
    assert(test.device.state == DM542_DISABLED);
    assert(axis_mock.stop_pwm_calls == 2U);
    assert(axis_mock.enable_calls == 2U);
    assert(axis_mock.direction_calls == 1U);
    assert(axis_mock.start_pwm_calls == 0U);
    assert(axis_mock.last_axis == HEAD_GUAN);
    assert(axis_mock.last_enable_pin_high);
    assert(axis_mock.last_direction_pin_high);

    board_motor_test_abort(&test);
    assert(test.report.state == BOARD_TEST_ABORTED);
    assert(test.report.status == APP_ESAFETY);
    assert(test.report.step_output_stopped);
    assert(test.report.driver_output_disabled);
    assert(axis_mock.stop_pwm_calls == 3U);
    assert(axis_mock.start_pwm_calls == 0U);

    (void)memset(&axis_mock, 0, sizeof(axis_mock));
    config.parameters_valid = false;
    assert(board_motor_interface_test(&test, HEAD_CUN, &config, false) ==
           APP_ENOTREADY);
    assert(test.report.state == BOARD_TEST_ERROR);
    assert(!test.report.configuration_valid);
    assert(test.report.step_output_stopped);
    assert(axis_mock.stop_pwm_calls == 1U);
    assert(axis_mock.enable_calls == 0U);
    assert(axis_mock.start_pwm_calls == 0U);
    board_motor_test_abort(&test);
    assert(axis_mock.start_pwm_calls == 0U);

    (void)memset(&axis_mock, 0, sizeof(axis_mock));
    config = make_axis_config();
    axis_mock.direction_status = APP_EIO;
    assert(board_motor_interface_test(&test, HEAD_CHI, &config, false) == APP_EIO);
    assert(test.report.state == BOARD_TEST_ERROR);
    assert(!test.report.direction_written);
    assert(test.report.driver_output_disabled);
    assert(axis_mock.direction_calls == 1U);
    assert(axis_mock.stop_pwm_calls == 2U);
    assert(axis_mock.start_pwm_calls == 0U);

    (void)memset(&axis_mock, 0, sizeof(axis_mock));
    assert(board_motor_interface_test(NULL, HEAD_CUN, &config, false) == APP_EINVAL);
    assert(board_motor_interface_test(&test, (head_id_t)HEAD_COUNT,
                                      &config, false) == APP_EINVAL);
    assert(board_motor_interface_test(&test, HEAD_CUN, NULL, false) == APP_EINVAL);
    board_motor_test_abort(NULL);
    assert(axis_mock.stop_pwm_calls == 0U);
    assert(axis_mock.start_pwm_calls == 0U);
}

int main(void)
{
    test_flash_read_only_probe();
    test_adc_raw_begin_poll_and_timeout();
    test_battery_samples_and_safe_disable();
    test_pressure_success_timeout_and_invalid_parameters();
    test_ppg_success_timeout_invalid_and_shutdown();
    test_imu_success_timeout_and_invalid_parameters();
    test_dm542_requires_setup_sequence();
    test_motor_interface_never_starts_pwm();
    puts("board function tests passed");
    return 0;
}
