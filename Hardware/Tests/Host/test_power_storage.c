#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "battery_adc.h"
#include "w25q32.h"

typedef struct {
    app_status_t calibrate_status;
    app_status_t start_status;
    app_status_t read_status;
    uint32_t raw;
    uint32_t calibrate_calls;
    uint32_t start_calls;
    uint32_t read_calls;
    uint32_t stop_calls;
    uint32_t now_ms;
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

static app_status_t adc_read_ready(void *context, uint32_t *raw)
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
    adc_mock_t *mock = (adc_mock_t *)context;
    ++mock->stop_calls;
}

static uint32_t adc_tick_ms(void *context)
{
    return ((adc_mock_t *)context)->now_ms;
}

static app_battery_config_t valid_battery_config(void)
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

static uint32_t raw_for_battery_mv(uint32_t battery_mv)
{
    /* The test divider is 1:2, so full scale represents 6600 mV. */
    return (uint32_t)(((uint64_t)battery_mv * BATTERY_ADC_FULL_SCALE + 3300U) /
                      6600U);
}

static void sample_battery(battery_adc_t *device, adc_mock_t *mock,
                           uint32_t battery_mv)
{
    mock->raw = raw_for_battery_mv(battery_mv);
    mock->read_status = APP_OK;
    assert(battery_adc_start(device) == APP_OK);
    assert(battery_adc_poll(device) == APP_OK);
}

static void test_battery_safe_disable_and_conversion(void)
{
    app_battery_config_t config = valid_battery_config();
    adc_mock_t mock;
    app_adc_channel_t channel;
    battery_adc_t device;
    uint32_t pin_mv;
    uint32_t battery_mv;

    (void)memset(&mock, 0, sizeof(mock));
    mock.calibrate_status = APP_OK;
    mock.start_status = APP_OK;
    channel.context = &mock;
    channel.calibrate = adc_calibrate;
    channel.start = adc_start;
    channel.read_ready = adc_read_ready;
    channel.stop = adc_stop;
    channel.tick_ms = adc_tick_ms;

    config.parameters_valid = false;
    assert(!battery_adc_config_valid(&config));
    assert(battery_adc_init(&device, &channel, &config) == APP_ENOTREADY);
    assert(mock.calibrate_calls == 0U);
    assert(device.state == BATTERY_ADC_UNINITIALIZED);
    assert(battery_adc_start(&device) == APP_ENOTREADY);

    config = valid_battery_config();
    assert(battery_adc_config_valid(&config));
    assert(battery_adc_convert_raw(&config, 32768U, &pin_mv, &battery_mv) == APP_OK);
    assert(pin_mv == 1650U);
    assert(battery_mv == 3300U);
    assert(battery_adc_convert_raw(&config, BATTERY_ADC_FULL_SCALE + 1U,
                                   &pin_mv, &battery_mv) == APP_EINVAL);
}

static void test_battery_nonblocking_state_and_hysteresis(void)
{
    app_battery_config_t config = valid_battery_config();
    adc_mock_t mock;
    app_adc_channel_t channel;
    battery_adc_t device;
    const battery_adc_sample_t *sample;

    (void)memset(&mock, 0, sizeof(mock));
    mock.calibrate_status = APP_OK;
    mock.start_status = APP_OK;
    mock.read_status = APP_EBUSY;
    channel.context = &mock;
    channel.calibrate = adc_calibrate;
    channel.start = adc_start;
    channel.read_ready = adc_read_ready;
    channel.stop = adc_stop;
    channel.tick_ms = adc_tick_ms;

    assert(battery_adc_init(&device, &channel, &config) == APP_OK);
    assert(mock.calibrate_calls == 1U);
    assert(device.state == BATTERY_ADC_READY);
    assert(battery_adc_start(&device) == APP_OK);
    assert(device.state == BATTERY_ADC_CONVERTING);
    assert(battery_adc_start(&device) == APP_EBUSY);
    assert(battery_adc_poll(&device) == APP_EBUSY);
    assert(device.state == BATTERY_ADC_CONVERTING);
    assert(mock.stop_calls == 0U);

    mock.raw = raw_for_battery_mv(3800U);
    mock.read_status = APP_OK;
    assert(battery_adc_poll(&device) == APP_OK);
    sample = battery_adc_sample(&device);
    assert(sample != NULL && sample->valid);
    assert(sample->sequence == 1U);
    assert(sample->level == BATTERY_LEVEL_NORMAL);
    assert(mock.stop_calls == 1U);

    sample_battery(&device, &mock, 3550U);
    assert(device.sample.level == BATTERY_LEVEL_LOW);
    sample_battery(&device, &mock, 3650U);
    assert(device.sample.level == BATTERY_LEVEL_LOW);
    sample_battery(&device, &mock, 3750U);
    assert(device.sample.level == BATTERY_LEVEL_NORMAL);
    sample_battery(&device, &mock, 3250U);
    assert(device.sample.level == BATTERY_LEVEL_UNDERVOLTAGE);
    sample_battery(&device, &mock, 3350U);
    assert(device.sample.level == BATTERY_LEVEL_UNDERVOLTAGE);
    sample_battery(&device, &mock, 3450U);
    assert(device.sample.level == BATTERY_LEVEL_LOW);
    assert(device.sample.sequence == 7U);
}

static void test_battery_conversion_timeout(void)
{
    app_battery_config_t config = valid_battery_config();
    adc_mock_t mock;
    app_adc_channel_t channel;
    battery_adc_t device;

    (void)memset(&mock, 0, sizeof(mock));
    mock.calibrate_status = APP_OK;
    mock.start_status = APP_OK;
    mock.read_status = APP_EBUSY;
    channel.context = &mock;
    channel.calibrate = adc_calibrate;
    channel.start = adc_start;
    channel.read_ready = adc_read_ready;
    channel.stop = adc_stop;
    channel.tick_ms = adc_tick_ms;

    assert(battery_adc_init(&device, &channel, &config) == APP_OK);
    assert(battery_adc_start(&device) == APP_OK);
    mock.now_ms = device.conversion_deadline_ms;
    assert(battery_adc_poll(&device) == APP_ETIMEOUT);
    assert(device.state == BATTERY_ADC_ERROR);
    assert(!device.sample.valid);
    assert(device.conversion_errors == 1U);
    assert(mock.stop_calls == 1U);
}

enum {
    CMD_WRITE_ENABLE = 0x06U,
    CMD_READ_STATUS_1 = 0x05U,
    CMD_READ_STATUS_2 = 0x35U,
    CMD_WRITE_STATUS_2 = 0x31U,
    CMD_JEDEC_ID = 0x9FU,
    CMD_QUAD_READ = 0x6BU,
    CMD_QUAD_PAGE_PROGRAM = 0x32U,
    CMD_SECTOR_ERASE = 0x20U,
    CMD_ENABLE_RESET = 0x66U,
    CMD_RESET_DEVICE = 0x99U,
    STATUS_1_BUSY = 0x01U,
    STATUS_1_WRITE_ENABLE = 0x02U,
    STATUS_2_QUAD_ENABLE = 0x02U
};

typedef struct {
    uint8_t status_1;
    uint8_t status_2;
    uint8_t jedec[3];
    uint8_t read_payload[32];
    size_t read_payload_length;
    uint8_t transmitted[W25Q32_PAGE_SIZE];
    size_t transmitted_length;
    app_qspi_command_t last_command;
    uint8_t pending_instruction;
    int32_t busy_reads_remaining;
    int32_t status_write_busy_reads;
    int32_t program_busy_reads;
    int32_t erase_busy_reads;
    uint32_t now_ms;
    uint32_t delay_calls;
    uint32_t command_count[256];
} qspi_mock_t;

static qspi_mock_t *active_qspi_mock;

static void qspi_begin_busy(qspi_mock_t *mock, int32_t reads)
{
    mock->status_1 &= (uint8_t)~STATUS_1_WRITE_ENABLE;
    mock->status_1 |= STATUS_1_BUSY;
    mock->busy_reads_remaining = reads;
}

static app_status_t qspi_command(void *context,
                                 const app_qspi_command_t *command,
                                 uint32_t timeout_ms)
{
    qspi_mock_t *mock = (qspi_mock_t *)context;
    (void)timeout_ms;

    mock->last_command = *command;
    mock->pending_instruction = command->instruction;
    ++mock->command_count[command->instruction];
    switch (command->instruction) {
    case CMD_WRITE_ENABLE:
        mock->status_1 |= STATUS_1_WRITE_ENABLE;
        break;
    case CMD_SECTOR_ERASE:
        assert((mock->status_1 & STATUS_1_WRITE_ENABLE) != 0U);
        qspi_begin_busy(mock, mock->erase_busy_reads);
        break;
    case CMD_ENABLE_RESET:
    case CMD_RESET_DEVICE:
    case CMD_READ_STATUS_1:
    case CMD_READ_STATUS_2:
    case CMD_WRITE_STATUS_2:
    case CMD_JEDEC_ID:
    case CMD_QUAD_READ:
    case CMD_QUAD_PAGE_PROGRAM:
        break;
    default:
        assert(!"unexpected QSPI command");
        break;
    }
    return APP_OK;
}

static app_status_t qspi_transmit(void *context, const uint8_t *data,
                                  size_t length, uint32_t timeout_ms)
{
    qspi_mock_t *mock = (qspi_mock_t *)context;
    (void)timeout_ms;

    assert((mock->status_1 & STATUS_1_WRITE_ENABLE) != 0U);
    if (mock->pending_instruction == CMD_WRITE_STATUS_2) {
        assert(length == 1U);
        mock->status_2 = data[0];
        qspi_begin_busy(mock, mock->status_write_busy_reads);
    } else {
        assert(mock->pending_instruction == CMD_QUAD_PAGE_PROGRAM);
        assert(length <= sizeof(mock->transmitted));
        (void)memcpy(mock->transmitted, data, length);
        mock->transmitted_length = length;
        qspi_begin_busy(mock, mock->program_busy_reads);
    }
    return APP_OK;
}

static app_status_t qspi_receive(void *context, uint8_t *data,
                                 size_t length, uint32_t timeout_ms)
{
    qspi_mock_t *mock = (qspi_mock_t *)context;
    (void)timeout_ms;

    switch (mock->pending_instruction) {
    case CMD_READ_STATUS_1:
        assert(length == 1U);
        data[0] = mock->status_1;
        if ((mock->status_1 & STATUS_1_BUSY) != 0U &&
            mock->busy_reads_remaining > 0) {
            --mock->busy_reads_remaining;
            if (mock->busy_reads_remaining == 0) {
                mock->status_1 &= (uint8_t)~STATUS_1_BUSY;
            }
        }
        break;
    case CMD_READ_STATUS_2:
        assert(length == 1U);
        data[0] = mock->status_2;
        break;
    case CMD_JEDEC_ID:
        assert(length == sizeof(mock->jedec));
        (void)memcpy(data, mock->jedec, length);
        break;
    case CMD_QUAD_READ:
        assert(length == mock->read_payload_length);
        (void)memcpy(data, mock->read_payload, length);
        break;
    default:
        assert(!"receive without a read command");
        break;
    }
    return APP_OK;
}

static void qspi_delay_ms(uint32_t delay_ms)
{
    assert(active_qspi_mock != NULL);
    active_qspi_mock->now_ms += delay_ms;
    ++active_qspi_mock->delay_calls;
}

static uint32_t qspi_tick_ms(void)
{
    assert(active_qspi_mock != NULL);
    return active_qspi_mock->now_ms;
}

static app_qspi_bus_t make_qspi_bus(qspi_mock_t *mock)
{
    app_qspi_bus_t bus;

    bus.context = mock;
    bus.command = qspi_command;
    bus.transmit = qspi_transmit;
    bus.receive = qspi_receive;
    bus.delay_ms = qspi_delay_ms;
    bus.tick_ms = qspi_tick_ms;
    active_qspi_mock = mock;
    return bus;
}

static void init_qspi_mock(qspi_mock_t *mock)
{
    (void)memset(mock, 0, sizeof(*mock));
    mock->jedec[0] = 0xEFU;
    mock->jedec[1] = 0x40U;
    mock->jedec[2] = 0x16U;
    mock->status_write_busy_reads = 1;
    mock->program_busy_reads = 1;
    mock->erase_busy_reads = 1;
}

static void test_w25q32_init_jedec_qe_and_quad_read(void)
{
    qspi_mock_t mock;
    app_qspi_bus_t bus;
    w25q32_t flash;
    uint32_t jedec_id = 0U;
    uint8_t data[4];
    size_t index;

    init_qspi_mock(&mock);
    mock.status_2 = 0x40U;
    bus = make_qspi_bus(&mock);
    assert(w25q32_init(&flash, &bus) == APP_OK);
    assert(flash.state == W25Q32_READY);
    assert(flash.jedec_id == W25Q32_JEDEC_ID_4016);
    assert(w25q32_jedec_id_supported(W25Q32_JEDEC_ID_4016));
    assert(w25q32_jedec_id_supported(W25Q32_JEDEC_ID_7016));
    assert(!w25q32_jedec_id_supported(UINT32_C(0x00EF4015)));
    assert(!w25q32_jedec_id_supported(UINT32_C(0x00C84016)));
    assert(mock.status_2 == (uint8_t)(0x40U | STATUS_2_QUAD_ENABLE));
    assert(mock.command_count[CMD_ENABLE_RESET] == 1U);
    assert(mock.command_count[CMD_RESET_DEVICE] == 1U);
    assert(mock.command_count[CMD_WRITE_STATUS_2] == 1U);
    assert(mock.delay_calls >= 2U);

    assert(w25q32_read_jedec_id(&flash, &jedec_id) == APP_OK);
    assert(jedec_id == W25Q32_JEDEC_ID_4016);
    assert(w25q32_read(&flash, 0U, data, W25Q32_MAX_READ_SIZE + 1U) ==
           APP_EINVAL);

    mock.read_payload_length = sizeof(data);
    for (index = 0U; index < sizeof(data); ++index) {
        mock.read_payload[index] = (uint8_t)(0xA0U + index);
    }
    assert(w25q32_read(&flash, 0x00123456U, data, sizeof(data)) == APP_OK);
    assert(mock.last_command.instruction == CMD_QUAD_READ);
    assert(mock.last_command.instruction_lines == APP_QSPI_LINES_1);
    assert(mock.last_command.address == 0x00123456U);
    assert(mock.last_command.address_lines == APP_QSPI_LINES_1);
    assert(mock.last_command.address_bits == 24U);
    assert(mock.last_command.dummy_cycles == 8U);
    assert(mock.last_command.data_lines == APP_QSPI_LINES_4);
    assert(memcmp(data, mock.read_payload, sizeof(data)) == 0);
}

static void test_w25q32_alternate_jedec_id(void)
{
    qspi_mock_t mock;
    app_qspi_bus_t bus;
    w25q32_t flash;

    init_qspi_mock(&mock);
    mock.jedec[1] = 0x70U;
    mock.status_2 = STATUS_2_QUAD_ENABLE;
    bus = make_qspi_bus(&mock);
    assert(w25q32_init(&flash, &bus) == APP_OK);
    assert(flash.jedec_id == W25Q32_JEDEC_ID_7016);
}

static void test_w25q32_rejects_unexpected_ids(void)
{
    qspi_mock_t mock;
    app_qspi_bus_t bus;
    w25q32_t flash;

    init_qspi_mock(&mock);
    mock.jedec[2] = 0x15U;
    mock.status_2 = STATUS_2_QUAD_ENABLE;
    bus = make_qspi_bus(&mock);
    assert(w25q32_init(&flash, &bus) == APP_EIO);
    assert(flash.state == W25Q32_ERROR);

    init_qspi_mock(&mock);
    mock.jedec[0] = 0xC8U;
    mock.status_2 = STATUS_2_QUAD_ENABLE;
    bus = make_qspi_bus(&mock);
    assert(w25q32_init(&flash, &bus) == APP_EIO);
    assert(flash.state == W25Q32_ERROR);
}

static void test_w25q32_capacity_boundaries(void)
{
    qspi_mock_t mock;
    app_qspi_bus_t bus;
    w25q32_t flash;
    uint8_t read_data[2] = {0U};
    uint8_t page[W25Q32_PAGE_SIZE];

    init_qspi_mock(&mock);
    mock.status_2 = STATUS_2_QUAD_ENABLE;
    bus = make_qspi_bus(&mock);
    assert(w25q32_init(&flash, &bus) == APP_OK);

    mock.read_payload[0] = 0xA5U;
    mock.read_payload_length = 1U;
    assert(w25q32_read(&flash, W25Q32_CAPACITY_BYTES - 1U,
                       read_data, 1U) == APP_OK);
    assert(read_data[0] == 0xA5U);
    assert(w25q32_read(&flash, W25Q32_CAPACITY_BYTES - 1U,
                       read_data, 2U) == APP_EOVERFLOW);
    assert(w25q32_read(&flash, W25Q32_CAPACITY_BYTES,
                       read_data, 1U) == APP_EOVERFLOW);

    (void)memset(page, 0x5AU, sizeof(page));
    assert(w25q32_start_page_program(
               &flash, W25Q32_CAPACITY_BYTES - W25Q32_PAGE_SIZE,
               page, sizeof(page)) == APP_OK);
    assert(mock.last_command.address ==
           W25Q32_CAPACITY_BYTES - W25Q32_PAGE_SIZE);
    assert(w25q32_poll(&flash) == APP_EBUSY);
    assert(w25q32_poll(&flash) == APP_OK);
    assert(w25q32_start_page_program(
               &flash, W25Q32_CAPACITY_BYTES - 1U,
               page, 2U) == APP_EOVERFLOW);
    assert(w25q32_start_page_program(
               &flash, W25Q32_CAPACITY_BYTES,
               page, 1U) == APP_EOVERFLOW);

    assert(w25q32_start_sector_erase(
               &flash, W25Q32_CAPACITY_BYTES - W25Q32_SECTOR_SIZE) == APP_OK);
    assert(mock.last_command.address ==
           W25Q32_CAPACITY_BYTES - W25Q32_SECTOR_SIZE);
    assert(w25q32_poll(&flash) == APP_EBUSY);
    assert(w25q32_poll(&flash) == APP_OK);
    assert(w25q32_start_sector_erase(
               &flash, W25Q32_CAPACITY_BYTES) == APP_EINVAL);
}

static void test_w25q32_program_erase_boundaries_and_poll(void)
{
    static const uint8_t program_data[] = {0x11U, 0x22U, 0x33U, 0x44U};
    qspi_mock_t mock;
    app_qspi_bus_t bus;
    w25q32_t flash;
    uint32_t write_enable_count;

    init_qspi_mock(&mock);
    mock.status_2 = STATUS_2_QUAD_ENABLE;
    bus = make_qspi_bus(&mock);
    assert(w25q32_init(&flash, &bus) == APP_OK);

    write_enable_count = mock.command_count[CMD_WRITE_ENABLE];
    assert(w25q32_start_page_program(&flash, W25Q32_PAGE_SIZE - 1U,
                                     program_data, 2U) == APP_EOVERFLOW);
    assert(mock.command_count[CMD_WRITE_ENABLE] == write_enable_count);

    assert(w25q32_start_page_program(&flash, 0x00000200U,
                                     program_data, sizeof(program_data)) == APP_OK);
    assert(flash.state == W25Q32_PROGRAMMING);
    assert(mock.last_command.instruction == CMD_QUAD_PAGE_PROGRAM);
    assert(mock.last_command.address == 0x00000200U);
    assert(mock.last_command.data_lines == APP_QSPI_LINES_4);
    assert(mock.transmitted_length == sizeof(program_data));
    assert(memcmp(mock.transmitted, program_data, sizeof(program_data)) == 0);
    assert(w25q32_poll(&flash) == APP_EBUSY);
    assert(w25q32_poll(&flash) == APP_OK);
    assert(flash.state == W25Q32_READY);

    write_enable_count = mock.command_count[CMD_WRITE_ENABLE];
    assert(w25q32_start_sector_erase(&flash, 1U) == APP_EINVAL);
    assert(mock.command_count[CMD_WRITE_ENABLE] == write_enable_count);
    assert(w25q32_start_sector_erase(&flash, W25Q32_SECTOR_SIZE) == APP_OK);
    assert(mock.last_command.instruction == CMD_SECTOR_ERASE);
    assert(mock.last_command.address == W25Q32_SECTOR_SIZE);
    assert(w25q32_poll(&flash) == APP_EBUSY);
    assert(w25q32_poll(&flash) == APP_OK);
    assert(flash.state == W25Q32_READY);
}

static void test_w25q32_poll_timeout(void)
{
    qspi_mock_t mock;
    app_qspi_bus_t bus;
    w25q32_t flash;

    init_qspi_mock(&mock);
    mock.status_2 = STATUS_2_QUAD_ENABLE;
    mock.erase_busy_reads = -1;
    bus = make_qspi_bus(&mock);
    assert(w25q32_init(&flash, &bus) == APP_OK);
    assert(w25q32_start_sector_erase(&flash, 0U) == APP_OK);
    mock.now_ms = flash.deadline_ms;
    assert(w25q32_poll(&flash) == APP_ETIMEOUT);
    assert(flash.state == W25Q32_ERROR);
    assert(flash.timeout_errors == 1U);
}

int main(void)
{
    test_battery_safe_disable_and_conversion();
    test_battery_nonblocking_state_and_hysteresis();
    test_battery_conversion_timeout();
    test_w25q32_init_jedec_qe_and_quad_read();
    test_w25q32_alternate_jedec_id();
    test_w25q32_rejects_unexpected_ids();
    test_w25q32_capacity_boundaries();
    test_w25q32_program_erase_boundaries_and_poll();
    test_w25q32_poll_timeout();
    puts("power/storage tests passed");
    return 0;
}
