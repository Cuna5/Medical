#include "bsp_bindings.h"

#include <string.h>

#include "i2c.h"
#include "iwdg.h"
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

#define BSP_SPI_TRANSFER_MAX 32U

typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
    GPIO_TypeDef *enable_port;
    uint16_t enable_pin;
    GPIO_TypeDef *direction_port;
    uint16_t direction_pin;
} bsp_axis_binding_t;

static volatile bool imu_interrupt_pending;
static uint32_t time_last_counter;
static uint64_t time_high_word;

static app_status_t status_from_hal(HAL_StatusTypeDef status)
{
    switch (status) {
    case HAL_OK:
        return APP_OK;
    case HAL_BUSY:
        return APP_EBUSY;
    case HAL_TIMEOUT:
        return APP_ETIMEOUT;
    default:
        return APP_EIO;
    }
}

static app_status_t i2c_write(void *context, uint8_t address_7bit,
                              const uint8_t *data, size_t length, uint32_t timeout_ms)
{
    if ((context == NULL) || (data == NULL) || (length == 0U) ||
        (length > UINT16_MAX)) {
        return APP_EINVAL;
    }
    return status_from_hal(HAL_I2C_Master_Transmit((I2C_HandleTypeDef *)context,
                                                   (uint16_t)address_7bit << 1,
                                                   (uint8_t *)data, (uint16_t)length,
                                                   timeout_ms));
}

static app_status_t i2c_read(void *context, uint8_t address_7bit,
                             uint8_t *data, size_t length, uint32_t timeout_ms)
{
    if ((context == NULL) || (data == NULL) || (length == 0U) ||
        (length > UINT16_MAX)) {
        return APP_EINVAL;
    }
    return status_from_hal(HAL_I2C_Master_Receive((I2C_HandleTypeDef *)context,
                                                  (uint16_t)address_7bit << 1,
                                                  data, (uint16_t)length, timeout_ms));
}

static app_status_t i2c_mem_write(void *context, uint8_t address_7bit, uint8_t reg,
                                  const uint8_t *data, size_t length,
                                  uint32_t timeout_ms)
{
    if ((context == NULL) || (data == NULL) || (length == 0U) ||
        (length > UINT16_MAX)) {
        return APP_EINVAL;
    }
    return status_from_hal(HAL_I2C_Mem_Write((I2C_HandleTypeDef *)context,
                                             (uint16_t)address_7bit << 1, reg,
                                             I2C_MEMADD_SIZE_8BIT, (uint8_t *)data,
                                             (uint16_t)length, timeout_ms));
}

static app_status_t i2c_mem_read(void *context, uint8_t address_7bit, uint8_t reg,
                                 uint8_t *data, size_t length, uint32_t timeout_ms)
{
    if ((context == NULL) || (data == NULL) || (length == 0U) ||
        (length > UINT16_MAX)) {
        return APP_EINVAL;
    }
    return status_from_hal(HAL_I2C_Mem_Read((I2C_HandleTypeDef *)context,
                                            (uint16_t)address_7bit << 1, reg,
                                            I2C_MEMADD_SIZE_8BIT, data,
                                            (uint16_t)length, timeout_ms));
}

static void bsp_delay_ms(uint32_t delay_ms)
{
    HAL_Delay(delay_ms);
}

static app_status_t imu_write_reg(uint8_t reg, uint8_t value, uint32_t timeout_ms)
{
    uint8_t data[2] = {(uint8_t)(reg & 0x7FU), value};
    HAL_StatusTypeDef status;

    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
    status = HAL_SPI_Transmit(&hspi1, data, 2U, timeout_ms);
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
    return status_from_hal(status);
}

static app_status_t imu_read_regs(uint8_t reg, uint8_t *data, size_t length,
                                  uint32_t timeout_ms)
{
    uint8_t tx[BSP_SPI_TRANSFER_MAX + 1U] = {0};
    uint8_t rx[BSP_SPI_TRANSFER_MAX + 1U] = {0};
    HAL_StatusTypeDef status;

    if ((data == NULL) || (length == 0U) || (length > BSP_SPI_TRANSFER_MAX)) {
        return APP_EINVAL;
    }
    tx[0] = reg | 0x80U;
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, (uint16_t)(length + 1U), timeout_ms);
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
    if (status == HAL_OK) {
        (void)memcpy(data, &rx[1], length);
    }
    return status_from_hal(status);
}

static app_i2c_bus_t head_bus[HEAD_COUNT] = {
    {&hi2c1, i2c_write, i2c_read, i2c_mem_write, i2c_mem_read, bsp_delay_ms},
    {&hi2c2, i2c_write, i2c_read, i2c_mem_write, i2c_mem_read, bsp_delay_ms},
    {&hi2c3, i2c_write, i2c_read, i2c_mem_write, i2c_mem_read, bsp_delay_ms}
};

static const app_spi_device_t imu_device = {
    imu_write_reg, imu_read_regs, bsp_delay_ms
};

static const bsp_axis_binding_t axis_binding[HEAD_COUNT] = {
    {&htim3, TIM_CHANNEL_1, CUN_ENA_GPIO_Port, CUN_ENA_Pin,
     CUN_DIR_GPIO_Port, CUN_DIR_Pin},
    {&htim1, TIM_CHANNEL_1, GUAN_ENA_GPIO_Port, GUAN_ENA_Pin,
     GUAN_DIR_GPIO_Port, GUAN_DIR_Pin},
    {&htim4, TIM_CHANNEL_1, CHI_ENA_GPIO_Port, CHI_ENA_Pin,
     CHI_DIR_GPIO_Port, CHI_DIR_Pin}
};

void bsp_bindings_init(void)
{
    imu_interrupt_pending = false;
    time_last_counter = 0U;
    time_high_word = 0U;
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
    bsp_axis_stop_all();
}

const app_i2c_bus_t *bsp_head_i2c(head_id_t head)
{
    return (head < HEAD_COUNT) ? &head_bus[head] : NULL;
}

const app_spi_device_t *bsp_imu_spi(void)
{
    return &imu_device;
}

app_status_t bsp_runtime_start(void)
{
    HAL_StatusTypeDef time_status = HAL_TIM_Base_Start(&htim2);
    HAL_StatusTypeDef tick_status = HAL_TIM_Base_Start_IT(&htim7);

    if (((time_status != HAL_OK) && (time_status != HAL_BUSY)) ||
        ((tick_status != HAL_OK) && (tick_status != HAL_BUSY))) {
        return APP_EIO;
    }
    return APP_OK;
}

uint64_t bsp_time_us(void)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t counter;
    uint64_t value;

    __disable_irq();
    counter = __HAL_TIM_GET_COUNTER(&htim2);
    if (counter < time_last_counter) {
        time_high_word += (UINT64_C(1) << 32);
    }
    time_last_counter = counter;
    value = time_high_word | counter;
    if (primask == 0U) {
        __enable_irq();
    }
    return value;
}

bool bsp_imu_interrupt_pending(void)
{
    uint32_t primask = __get_PRIMASK();
    bool pending;

    __disable_irq();
    pending = imu_interrupt_pending;
    imu_interrupt_pending = false;
    if (primask == 0U) {
        __enable_irq();
    }
    return pending;
}

static const bsp_axis_binding_t *get_axis(head_id_t axis)
{
    return (axis < HEAD_COUNT) ? &axis_binding[axis] : NULL;
}

app_status_t bsp_axis_write_enable(head_id_t axis, bool pin_high)
{
    const bsp_axis_binding_t *binding = get_axis(axis);
    if (binding == NULL) {
        return APP_EINVAL;
    }
    HAL_GPIO_WritePin(binding->enable_port, binding->enable_pin,
                      pin_high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return APP_OK;
}

app_status_t bsp_axis_write_direction(head_id_t axis, bool pin_high)
{
    const bsp_axis_binding_t *binding = get_axis(axis);
    if (binding == NULL) {
        return APP_EINVAL;
    }
    HAL_GPIO_WritePin(binding->direction_port, binding->direction_pin,
                      pin_high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return APP_OK;
}

app_status_t bsp_axis_start_pwm(head_id_t axis, uint32_t period_us, uint32_t high_us)
{
    const bsp_axis_binding_t *binding = get_axis(axis);

    if ((binding == NULL) || (period_us < 2U) || (high_us == 0U) ||
        (high_us >= period_us) || (period_us > 65536U)) {
        return APP_EINVAL;
    }
    __HAL_TIM_SET_AUTORELOAD(binding->timer, period_us - 1U);
    __HAL_TIM_SET_COMPARE(binding->timer, binding->channel, high_us);
    __HAL_TIM_SET_COUNTER(binding->timer, 0U);
    return status_from_hal(HAL_TIM_PWM_Start(binding->timer, binding->channel));
}

void bsp_axis_stop_pwm(head_id_t axis)
{
    const bsp_axis_binding_t *binding = get_axis(axis);
    if (binding != NULL) {
        (void)HAL_TIM_PWM_Stop(binding->timer, binding->channel);
        __HAL_TIM_SET_COMPARE(binding->timer, binding->channel, 0U);
    }
}

void bsp_axis_stop_all(void)
{
    head_id_t axis;
    for (axis = HEAD_CUN; axis < HEAD_COUNT; axis = (head_id_t)(axis + 1)) {
        bsp_axis_stop_pwm(axis);
    }
}

app_status_t bsp_uart_write(const uint8_t *data, size_t length, uint32_t timeout_ms)
{
    if ((data == NULL) || (length == 0U) || (length > UINT16_MAX)) {
        return APP_EINVAL;
    }
    return status_from_hal(HAL_UART_Transmit(&huart3, (uint8_t *)data,
                                             (uint16_t)length, timeout_ms));
}

void bsp_watchdog_refresh(void)
{
    (void)HAL_IWDG_Refresh(&hiwdg1);
}

void HAL_GPIO_EXTI_Callback(uint16_t gpio_pin)
{
    if (gpio_pin == IMU_INT_Pin) {
        imu_interrupt_pending = true;
    }
}
