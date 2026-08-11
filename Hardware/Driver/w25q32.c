#include "w25q32.h"

#include <string.h>

#define CMD_WRITE_ENABLE       0x06U
#define CMD_READ_STATUS_1      0x05U
#define CMD_READ_STATUS_2      0x35U
#define CMD_WRITE_STATUS_2     0x31U
#define CMD_JEDEC_ID           0x9FU
#define CMD_QUAD_READ          0x6BU
#define CMD_QUAD_PAGE_PROGRAM  0x32U
#define CMD_SECTOR_ERASE       0x20U
#define CMD_ENABLE_RESET       0x66U
#define CMD_RESET_DEVICE       0x99U

#define STATUS_1_BUSY          0x01U
#define STATUS_1_WRITE_ENABLE  0x02U
#define STATUS_2_QUAD_ENABLE   0x02U

#define QSPI_COMMAND_TIMEOUT_MS  5U
#define QSPI_READ_BYTES_PER_MS  1000U
#define PROGRAM_TIMEOUT_MS     10U
#define ERASE_TIMEOUT_MS       500U
#define STATUS_WRITE_TIMEOUT_MS 20U

static app_qspi_command_t make_command(uint8_t instruction,
                                       app_qspi_lines_t address_lines,
                                       uint32_t address,
                                       uint8_t dummy_cycles,
                                       app_qspi_lines_t data_lines,
                                       size_t data_length)
{
    app_qspi_command_t command;
    command.instruction = instruction;
    command.instruction_lines = APP_QSPI_LINES_1;
    command.address = address;
    command.address_lines = address_lines;
    command.address_bits = 24U;
    command.dummy_cycles = dummy_cycles;
    command.data_lines = data_lines;
    command.data_length = data_length;
    return command;
}

static app_status_t send_command(w25q32_t *device,
                                 const app_qspi_command_t *command)
{
    app_status_t status = device->bus->command(device->bus->context, command,
                                                QSPI_COMMAND_TIMEOUT_MS);
    if (status != APP_OK) ++device->io_errors;
    return status;
}

static uint32_t read_timeout_ms(size_t length)
{
    return QSPI_COMMAND_TIMEOUT_MS +
           (uint32_t)((length + QSPI_READ_BYTES_PER_MS - 1U) /
                      QSPI_READ_BYTES_PER_MS);
}

bool w25q32_jedec_id_supported(uint32_t jedec_id)
{
    return (jedec_id == W25Q32_JEDEC_ID_4016) ||
           (jedec_id == W25Q32_JEDEC_ID_7016);
}

static app_status_t command_only(w25q32_t *device, uint8_t instruction)
{
    app_qspi_command_t command = make_command(instruction, APP_QSPI_LINES_NONE,
                                               0U, 0U, APP_QSPI_LINES_NONE, 0U);
    return send_command(device, &command);
}

static app_status_t read_register(w25q32_t *device, uint8_t instruction,
                                  uint8_t *value)
{
    app_qspi_command_t command = make_command(instruction, APP_QSPI_LINES_NONE,
                                               0U, 0U, APP_QSPI_LINES_1, 1U);
    app_status_t status = send_command(device, &command);
    if (status == APP_OK) {
        status = device->bus->receive(device->bus->context, value, 1U,
                                      QSPI_COMMAND_TIMEOUT_MS);
        if (status != APP_OK) ++device->io_errors;
    }
    return status;
}

static app_status_t write_enable(w25q32_t *device)
{
    uint8_t status_reg;
    app_status_t status = command_only(device, CMD_WRITE_ENABLE);
    if (status == APP_OK) status = read_register(device, CMD_READ_STATUS_1, &status_reg);
    if ((status == APP_OK) && ((status_reg & STATUS_1_WRITE_ENABLE) == 0U)) {
        status = APP_EIO;
        ++device->io_errors;
    }
    return status;
}

static bool deadline_elapsed(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static app_status_t wait_ready_during_init(w25q32_t *device, uint32_t timeout_ms)
{
    uint32_t deadline = device->bus->tick_ms() + timeout_ms;
    uint8_t status_reg;
    app_status_t status;

    for (;;) {
        status = read_register(device, CMD_READ_STATUS_1, &status_reg);
        if (status != APP_OK) return status;
        if ((status_reg & STATUS_1_BUSY) == 0U) return APP_OK;
        if (deadline_elapsed(device->bus->tick_ms(), deadline)) {
            ++device->timeout_errors;
            return APP_ETIMEOUT;
        }
        device->bus->delay_ms(1U);
    }
}

static app_status_t enable_quad_mode(w25q32_t *device)
{
    uint8_t status_2;
    app_qspi_command_t command;
    app_status_t status = read_register(device, CMD_READ_STATUS_2, &status_2);

    if (status != APP_OK) return status;
    if ((status_2 & STATUS_2_QUAD_ENABLE) != 0U) return APP_OK;
    status = write_enable(device);
    if (status != APP_OK) return status;
    status_2 |= STATUS_2_QUAD_ENABLE;
    command = make_command(CMD_WRITE_STATUS_2, APP_QSPI_LINES_NONE, 0U, 0U,
                           APP_QSPI_LINES_1, 1U);
    status = send_command(device, &command);
    if (status == APP_OK) {
        status = device->bus->transmit(device->bus->context, &status_2, 1U,
                                       QSPI_COMMAND_TIMEOUT_MS);
        if (status != APP_OK) ++device->io_errors;
    }
    if (status == APP_OK) status = wait_ready_during_init(device, STATUS_WRITE_TIMEOUT_MS);
    if (status == APP_OK) status = read_register(device, CMD_READ_STATUS_2, &status_2);
    if ((status == APP_OK) && ((status_2 & STATUS_2_QUAD_ENABLE) == 0U)) {
        ++device->io_errors;
        return APP_EIO;
    }
    return status;
}

app_status_t w25q32_read_jedec_id(w25q32_t *device, uint32_t *jedec_id)
{
    uint8_t id[3];
    app_qspi_command_t command;
    app_status_t status;

    if ((device == NULL) || (device->bus == NULL) || (jedec_id == NULL)) {
        return APP_EINVAL;
    }
    *jedec_id = 0U;
    command = make_command(CMD_JEDEC_ID, APP_QSPI_LINES_NONE, 0U, 0U,
                           APP_QSPI_LINES_1, sizeof(id));
    status = send_command(device, &command);
    if (status == APP_OK) {
        status = device->bus->receive(device->bus->context, id, sizeof(id),
                                      QSPI_COMMAND_TIMEOUT_MS);
        if (status != APP_OK) ++device->io_errors;
    }
    if (status == APP_OK) {
        *jedec_id = ((uint32_t)id[0] << 16) | ((uint32_t)id[1] << 8) | id[2];
    }
    return status;
}

app_status_t w25q32_init(w25q32_t *device, const app_qspi_bus_t *bus)
{
    app_status_t status;

    if ((device == NULL) || (bus == NULL) || (bus->command == NULL) ||
        (bus->transmit == NULL) || (bus->receive == NULL) ||
        (bus->delay_ms == NULL) || (bus->tick_ms == NULL)) {
        return APP_EINVAL;
    }
    (void)memset(device, 0, sizeof(*device));
    device->bus = bus;
    status = command_only(device, CMD_ENABLE_RESET);
    if (status == APP_OK) status = command_only(device, CMD_RESET_DEVICE);
    if (status != APP_OK) {
        device->state = W25Q32_ERROR;
        return status;
    }
    bus->delay_ms(1U);
    status = wait_ready_during_init(device, STATUS_WRITE_TIMEOUT_MS);
    if (status == APP_OK) status = w25q32_read_jedec_id(device, &device->jedec_id);
    if ((status == APP_OK) && !w25q32_jedec_id_supported(device->jedec_id)) {
        ++device->io_errors;
        status = APP_EIO;
    }
    if (status == APP_OK) status = enable_quad_mode(device);
    device->state = (status == APP_OK) ? W25Q32_READY : W25Q32_ERROR;
    return status;
}

app_status_t w25q32_read(w25q32_t *device, uint32_t address,
                         uint8_t *data, size_t length)
{
    app_qspi_command_t command;
    app_status_t status;

    if ((device == NULL) || (data == NULL) || (length == 0U) ||
        (length > W25Q32_MAX_READ_SIZE)) return APP_EINVAL;
    if (device->state != W25Q32_READY) return APP_EBUSY;
    if ((address >= W25Q32_CAPACITY_BYTES) ||
        (length > (W25Q32_CAPACITY_BYTES - address))) return APP_EOVERFLOW;

    command = make_command(CMD_QUAD_READ, APP_QSPI_LINES_1, address, 8U,
                           APP_QSPI_LINES_4, length);
    status = send_command(device, &command);
    if (status == APP_OK) {
        status = device->bus->receive(device->bus->context, data, length,
                                      read_timeout_ms(length));
        if (status != APP_OK) ++device->io_errors;
    }
    return status;
}

app_status_t w25q32_start_page_program(w25q32_t *device, uint32_t address,
                                       const uint8_t *data, size_t length)
{
    app_qspi_command_t command;
    app_status_t status;

    if ((device == NULL) || (data == NULL) || (length == 0U) ||
        (length > W25Q32_PAGE_SIZE)) return APP_EINVAL;
    if (device->state != W25Q32_READY) return APP_EBUSY;
    if ((address >= W25Q32_CAPACITY_BYTES) ||
        (length > (W25Q32_CAPACITY_BYTES - address)) ||
        (((address & (W25Q32_PAGE_SIZE - 1U)) + length) > W25Q32_PAGE_SIZE)) {
        return APP_EOVERFLOW;
    }
    status = write_enable(device);
    if (status != APP_OK) return status;
    command = make_command(CMD_QUAD_PAGE_PROGRAM, APP_QSPI_LINES_1, address, 0U,
                           APP_QSPI_LINES_4, length);
    status = send_command(device, &command);
    if (status == APP_OK) {
        status = device->bus->transmit(device->bus->context, data, length,
                                       QSPI_COMMAND_TIMEOUT_MS);
        if (status != APP_OK) ++device->io_errors;
    }
    if (status != APP_OK) {
        device->state = W25Q32_ERROR;
        return status;
    }
    device->deadline_ms = device->bus->tick_ms() + PROGRAM_TIMEOUT_MS;
    device->state = W25Q32_PROGRAMMING;
    return APP_OK;
}

app_status_t w25q32_start_sector_erase(w25q32_t *device, uint32_t address)
{
    app_qspi_command_t command;
    app_status_t status;

    if (device == NULL) return APP_EINVAL;
    if (device->state != W25Q32_READY) return APP_EBUSY;
    if ((address >= W25Q32_CAPACITY_BYTES) ||
        ((address & (W25Q32_SECTOR_SIZE - 1U)) != 0U)) return APP_EINVAL;
    status = write_enable(device);
    if (status != APP_OK) return status;
    command = make_command(CMD_SECTOR_ERASE, APP_QSPI_LINES_1, address, 0U,
                           APP_QSPI_LINES_NONE, 0U);
    status = send_command(device, &command);
    if (status != APP_OK) {
        device->state = W25Q32_ERROR;
        return status;
    }
    device->deadline_ms = device->bus->tick_ms() + ERASE_TIMEOUT_MS;
    device->state = W25Q32_ERASING;
    return APP_OK;
}

app_status_t w25q32_poll(w25q32_t *device)
{
    uint8_t status_reg;
    app_status_t status;

    if (device == NULL) return APP_EINVAL;
    if (device->state == W25Q32_READY) return APP_OK;
    if ((device->state != W25Q32_PROGRAMMING) &&
        (device->state != W25Q32_ERASING)) return APP_ESTATE;
    status = read_register(device, CMD_READ_STATUS_1, &status_reg);
    if (status != APP_OK) {
        device->state = W25Q32_ERROR;
        return status;
    }
    if ((status_reg & STATUS_1_BUSY) != 0U) {
        if (deadline_elapsed(device->bus->tick_ms(), device->deadline_ms)) {
            ++device->timeout_errors;
            device->state = W25Q32_ERROR;
            return APP_ETIMEOUT;
        }
        return APP_EBUSY;
    }
    device->state = W25Q32_READY;
    return APP_OK;
}

