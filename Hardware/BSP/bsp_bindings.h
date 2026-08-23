#ifndef BSP_BINDINGS_H
#define BSP_BINDINGS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_types.h"

typedef struct {
    void *context;
    app_status_t (*write)(void *context, uint8_t address_7bit,
                          const uint8_t *data, size_t length, uint32_t timeout_ms);
    app_status_t (*read)(void *context, uint8_t address_7bit,
                         uint8_t *data, size_t length, uint32_t timeout_ms);
    app_status_t (*mem_write)(void *context, uint8_t address_7bit, uint8_t reg,
                              const uint8_t *data, size_t length, uint32_t timeout_ms);
    app_status_t (*mem_read)(void *context, uint8_t address_7bit, uint8_t reg,
                             uint8_t *data, size_t length, uint32_t timeout_ms);
    void (*delay_ms)(uint32_t delay_ms);
} app_i2c_bus_t;

typedef struct {
    app_status_t (*write_reg)(uint8_t reg, uint8_t value, uint32_t timeout_ms);
    app_status_t (*read_regs)(uint8_t reg, uint8_t *data, size_t length,
                              uint32_t timeout_ms);
    void (*delay_ms)(uint32_t delay_ms);
} app_spi_device_t;

typedef enum {
    APP_QSPI_LINES_NONE = 0,
    APP_QSPI_LINES_1 = 1,
    APP_QSPI_LINES_2 = 2,
    APP_QSPI_LINES_4 = 4
} app_qspi_lines_t;

typedef struct {
    uint8_t instruction;
    app_qspi_lines_t instruction_lines;
    uint32_t address;
    app_qspi_lines_t address_lines;
    uint8_t address_bits;
    uint8_t dummy_cycles;
    app_qspi_lines_t data_lines;
    size_t data_length;
} app_qspi_command_t;

typedef struct {
    void *context;
    app_status_t (*command)(void *context, const app_qspi_command_t *command,
                            uint32_t timeout_ms);
    app_status_t (*transmit)(void *context, const uint8_t *data, size_t length,
                             uint32_t timeout_ms);
    app_status_t (*receive)(void *context, uint8_t *data, size_t length,
                            uint32_t timeout_ms);
    void (*delay_ms)(uint32_t delay_ms);
    uint32_t (*tick_ms)(void);
} app_qspi_bus_t;

typedef struct {
    void *context;
    app_status_t (*calibrate)(void *context);
    app_status_t (*start)(void *context);
    app_status_t (*read_ready)(void *context, uint32_t *raw);
    void (*stop)(void *context);
    uint32_t (*tick_ms)(void *context);
} app_adc_channel_t;

void bsp_bindings_init(void);
const app_i2c_bus_t *bsp_head_i2c(head_id_t head);
const app_spi_device_t *bsp_imu_spi(void);
const app_qspi_bus_t *bsp_w25q32_qspi(void);
const app_adc_channel_t *bsp_battery_adc(void);

app_status_t bsp_runtime_start(void);
uint64_t bsp_time_us(void);
uint32_t bsp_time_ms(void);
bool bsp_imu_interrupt_pending(void);

app_status_t bsp_axis_write_enable(head_id_t axis, bool pin_high);
app_status_t bsp_axis_write_direction(head_id_t axis, bool pin_high);
app_status_t bsp_axis_start_pwm(head_id_t axis, uint32_t period_us, uint32_t high_us);
void bsp_axis_stop_pwm(head_id_t axis);
void bsp_axis_stop_all(void);

app_status_t bsp_uart_write(const uint8_t *data, size_t length, uint32_t timeout_ms);
app_status_t bsp_tjc_write(const uint8_t *data, size_t length, uint32_t timeout_ms);
app_status_t bsp_tjc_set_baudrate(uint32_t baudrate);
app_status_t bsp_tjc_rx_start(void);
size_t bsp_tjc_read(uint8_t *data, uint32_t *arrival_ms, size_t capacity);
bool bsp_tjc_rx_fault_pending(void);
bool bsp_tjc_rx_faulted(void);
void bsp_watchdog_refresh(void);

#endif
