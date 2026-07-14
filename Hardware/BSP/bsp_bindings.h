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

void bsp_bindings_init(void);
const app_i2c_bus_t *bsp_head_i2c(head_id_t head);
const app_spi_device_t *bsp_imu_spi(void);

app_status_t bsp_runtime_start(void);
uint64_t bsp_time_us(void);
bool bsp_imu_interrupt_pending(void);

app_status_t bsp_axis_write_enable(head_id_t axis, bool pin_high);
app_status_t bsp_axis_write_direction(head_id_t axis, bool pin_high);
app_status_t bsp_axis_start_pwm(head_id_t axis, uint32_t period_us, uint32_t high_us);
void bsp_axis_stop_pwm(head_id_t axis);
void bsp_axis_stop_all(void);

app_status_t bsp_uart_write(const uint8_t *data, size_t length, uint32_t timeout_ms);
void bsp_watchdog_refresh(void);

#endif
