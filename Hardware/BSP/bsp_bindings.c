#include "bsp_bindings.h"

#include <string.h>

#include "adc.h"
#include "i2c.h"
#include "iwdg.h"
#include "main.h"
#include "quadspi.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

#define BSP_SPI_TRANSFER_MAX 32U
#define BSP_TJC_RX_BUFFER_SIZE 128U
#define BSP_TJC_RX_BUFFER_MASK (BSP_TJC_RX_BUFFER_SIZE - 1U)

#if (BSP_TJC_RX_BUFFER_SIZE & BSP_TJC_RX_BUFFER_MASK) != 0U
#error "BSP_TJC_RX_BUFFER_SIZE must be a power of two"
#endif

/* Keep a legacy PG5 fallback for projects generated before GUAN_ENA was named. */
#if defined(GUAN_ENA_GPIO_Port) && defined(GUAN_ENA_Pin)
#define BSP_GUAN_ENA_GPIO_Port GUAN_ENA_GPIO_Port
#define BSP_GUAN_ENA_Pin       GUAN_ENA_Pin
#else
#define BSP_GUAN_ENA_GPIO_Port GPIOG
#define BSP_GUAN_ENA_Pin       GPIO_PIN_5
#endif

typedef struct {
    QSPI_HandleTypeDef *handle;
    size_t pending_length;
} bsp_qspi_context_t;

typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
    GPIO_TypeDef *enable_port;
    uint16_t enable_pin;
    GPIO_TypeDef *direction_port;
    uint16_t direction_pin;
} bsp_axis_binding_t;

static volatile bool imu_interrupt_pending;
static uint8_t tjc_rx_buffer[BSP_TJC_RX_BUFFER_SIZE];
static uint32_t tjc_rx_arrival_ms[BSP_TJC_RX_BUFFER_SIZE];
static uint8_t tjc_rx_irq_byte;
static volatile uint8_t tjc_rx_head;
static volatile uint8_t tjc_rx_tail;
static volatile bool tjc_rx_fault;
static uint32_t time_last_counter;
static uint64_t time_high_word;
static bsp_qspi_context_t qspi_context = {&hqspi, 0U};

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

static uint32_t qspi_instruction_mode(app_qspi_lines_t lines)
{
    switch (lines) {
    case APP_QSPI_LINES_NONE: return QSPI_INSTRUCTION_NONE;
    case APP_QSPI_LINES_1:    return QSPI_INSTRUCTION_1_LINE;
    case APP_QSPI_LINES_2:    return QSPI_INSTRUCTION_2_LINES;
    case APP_QSPI_LINES_4:    return QSPI_INSTRUCTION_4_LINES;
    default:                  return UINT32_MAX;
    }
}

static uint32_t qspi_address_mode(app_qspi_lines_t lines)
{
    switch (lines) {
    case APP_QSPI_LINES_NONE: return QSPI_ADDRESS_NONE;
    case APP_QSPI_LINES_1:    return QSPI_ADDRESS_1_LINE;
    case APP_QSPI_LINES_2:    return QSPI_ADDRESS_2_LINES;
    case APP_QSPI_LINES_4:    return QSPI_ADDRESS_4_LINES;
    default:                  return UINT32_MAX;
    }
}

static uint32_t qspi_data_mode(app_qspi_lines_t lines)
{
    switch (lines) {
    case APP_QSPI_LINES_NONE: return QSPI_DATA_NONE;
    case APP_QSPI_LINES_1:    return QSPI_DATA_1_LINE;
    case APP_QSPI_LINES_2:    return QSPI_DATA_2_LINES;
    case APP_QSPI_LINES_4:    return QSPI_DATA_4_LINES;
    default:                  return UINT32_MAX;
    }
}

static app_status_t qspi_command(void *context, const app_qspi_command_t *command,
                                 uint32_t timeout_ms)
{
    bsp_qspi_context_t *binding = (bsp_qspi_context_t *)context;
    QSPI_CommandTypeDef hal_command = {0};
    uint32_t instruction_mode;
    uint32_t address_mode;
    uint32_t data_mode;
    HAL_StatusTypeDef status;

    if ((binding == NULL) || (binding->handle == NULL) || (command == NULL)) {
        return APP_EINVAL;
    }
#if SIZE_MAX > UINT32_MAX
    if (command->data_length > UINT32_MAX) {
        return APP_EINVAL;
    }
#endif
    instruction_mode = qspi_instruction_mode(command->instruction_lines);
    address_mode = qspi_address_mode(command->address_lines);
    data_mode = qspi_data_mode(command->data_lines);
    if ((instruction_mode == UINT32_MAX) || (address_mode == UINT32_MAX) ||
        (data_mode == UINT32_MAX) || (command->instruction_lines == APP_QSPI_LINES_NONE) ||
        ((command->address_lines != APP_QSPI_LINES_NONE) &&
         (command->address_bits != 24U)) ||
        ((command->data_lines == APP_QSPI_LINES_NONE) !=
         (command->data_length == 0U))) {
        return APP_EINVAL;
    }

    hal_command.Instruction = command->instruction;
    hal_command.Address = command->address;
    hal_command.AlternateBytes = 0U;
    hal_command.AddressSize = QSPI_ADDRESS_24_BITS;
    hal_command.AlternateBytesSize = QSPI_ALTERNATE_BYTES_8_BITS;
    hal_command.DummyCycles = command->dummy_cycles;
    hal_command.InstructionMode = instruction_mode;
    hal_command.AddressMode = address_mode;
    hal_command.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    hal_command.DataMode = data_mode;
    hal_command.NbData = (uint32_t)command->data_length;
    hal_command.DdrMode = QSPI_DDR_MODE_DISABLE;
    hal_command.DdrHoldHalfCycle = QSPI_DDR_HHC_ANALOG_DELAY;
    hal_command.SIOOMode = QSPI_SIOO_INST_EVERY_CMD;

    binding->pending_length = 0U;
    status = HAL_QSPI_Command(binding->handle, &hal_command, timeout_ms);
    if (status != HAL_OK) return status_from_hal(status);
    binding->pending_length = command->data_length;
    return APP_OK;
}

static app_status_t qspi_transmit(void *context, const uint8_t *data, size_t length,
                                  uint32_t timeout_ms)
{
    bsp_qspi_context_t *binding = (bsp_qspi_context_t *)context;
    HAL_StatusTypeDef status;

    if ((binding == NULL) || (binding->handle == NULL) || (data == NULL) ||
        (length == 0U) ||
        (length != binding->pending_length)) {
        return APP_EINVAL;
    }
    status = HAL_QSPI_Transmit(binding->handle, (uint8_t *)data, timeout_ms);
    binding->pending_length = 0U;
    return status_from_hal(status);
}

static app_status_t qspi_receive(void *context, uint8_t *data, size_t length,
                                 uint32_t timeout_ms)
{
    bsp_qspi_context_t *binding = (bsp_qspi_context_t *)context;
    HAL_StatusTypeDef status;

    if ((binding == NULL) || (binding->handle == NULL) || (data == NULL) ||
        (length == 0U) ||
        (length != binding->pending_length)) {
        return APP_EINVAL;
    }
    status = HAL_QSPI_Receive(binding->handle, data, timeout_ms);
    binding->pending_length = 0U;
    return status_from_hal(status);
}

static uint32_t bsp_tick_ms(void)
{
    return HAL_GetTick();
}

uint32_t bsp_time_ms(void)
{
    return HAL_GetTick();
}

static const app_qspi_bus_t w25q32_bus = {
    &qspi_context, qspi_command, qspi_transmit, qspi_receive,
    bsp_delay_ms, bsp_tick_ms
};

static app_status_t battery_adc_calibrate(void *context)
{
    ADC_HandleTypeDef *adc = (ADC_HandleTypeDef *)context;

    if (adc == NULL) {
        return APP_EINVAL;
    }
    if ((adc->Instance != ADC3) ||
        (adc->Init.Resolution != ADC_RESOLUTION_16B) ||
        (adc->Init.ClockPrescaler != ADC_CLOCK_ASYNC_DIV4)) {
        return APP_ESTATE;
    }
    return status_from_hal(HAL_ADCEx_Calibration_Start(adc,
                                                        ADC_CALIB_OFFSET_LINEARITY,
                                                        ADC_SINGLE_ENDED));
}

static app_status_t battery_adc_start(void *context)
{
    ADC_HandleTypeDef *adc = (ADC_HandleTypeDef *)context;

    if (adc == NULL) {
        return APP_EINVAL;
    }
    if ((adc->Instance != ADC3) ||
        (adc->Init.Resolution != ADC_RESOLUTION_16B) ||
        (adc->Init.ClockPrescaler != ADC_CLOCK_ASYNC_DIV4)) {
        return APP_ESTATE;
    }
    return status_from_hal(HAL_ADC_Start(adc));
}

static app_status_t battery_adc_read_ready(void *context, uint32_t *raw)
{
    HAL_StatusTypeDef status;

    if ((context == NULL) || (raw == NULL)) {
        return APP_EINVAL;
    }
    if (!__HAL_ADC_GET_FLAG((ADC_HandleTypeDef *)context, ADC_FLAG_EOC)) {
        return APP_EBUSY;
    }
    status = HAL_ADC_PollForConversion((ADC_HandleTypeDef *)context, 0U);
    if (status == HAL_TIMEOUT) {
        return APP_EBUSY;
    }
    if (status != HAL_OK) {
        return status_from_hal(status);
    }
    *raw = HAL_ADC_GetValue((ADC_HandleTypeDef *)context);
    return APP_OK;
}

static void battery_adc_stop(void *context)
{
    if (context != NULL) {
        (void)HAL_ADC_Stop((ADC_HandleTypeDef *)context);
    }
}

static uint32_t battery_adc_tick_ms(void *context)
{
    (void)context;
    return HAL_GetTick();
}

static const app_adc_channel_t battery_adc = {
    &hadc3, battery_adc_calibrate, battery_adc_start,
    battery_adc_read_ready, battery_adc_stop, battery_adc_tick_ms
};

static const bsp_axis_binding_t axis_binding[HEAD_COUNT] = {
    {&htim8, TIM_CHANNEL_1, CUN_ENA_GPIO_Port, CUN_ENA_Pin,
     CUN_DIR_GPIO_Port, CUN_DIR_Pin},
    {&htim5, TIM_CHANNEL_1, BSP_GUAN_ENA_GPIO_Port, BSP_GUAN_ENA_Pin,
     GUAN_DIR_GPIO_Port, GUAN_DIR_Pin},
    {&htim4, TIM_CHANNEL_1, CHI_ENA_GPIO_Port, CHI_ENA_Pin,
     CHI_DIR_GPIO_Port, CHI_DIR_Pin}
};

void bsp_bindings_init(void)
{
    imu_interrupt_pending = false;
    tjc_rx_head = 0U;
    tjc_rx_tail = 0U;
    tjc_rx_fault = false;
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

const app_qspi_bus_t *bsp_w25q32_qspi(void)
{
    return &w25q32_bus;
}

const app_adc_channel_t *bsp_battery_adc(void)
{
    return &battery_adc;
}

app_status_t bsp_runtime_start(void)
{
    HAL_StatusTypeDef time_status = HAL_OK;
    HAL_StatusTypeDef tick_status = HAL_OK;

    /* TIM2 is also the FreeRTOS run-time statistics clock.  The kernel starts
     * it before the acquisition task runs, and HAL_TIM_Base_Start() returns
     * HAL_ERROR (not HAL_BUSY) when asked to start an already-running timer. */
    if (htim2.State == HAL_TIM_STATE_READY) {
        time_status = HAL_TIM_Base_Start(&htim2);
    }
    if (htim7.State == HAL_TIM_STATE_READY) {
        tick_status = HAL_TIM_Base_Start_IT(&htim7);
    }

    if ((time_status != HAL_OK) || (tick_status != HAL_OK)) {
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
    /*
     * TIM4 uses ARR preload.  Force the new ARR/CCR values into the active
     * registers before enabling the counter so its first PWM cycle has the
     * requested period and duty cycle too.
     */
    if (HAL_TIM_GenerateEvent(binding->timer, TIM_EVENTSOURCE_UPDATE) != HAL_OK) {
        return APP_EIO;
    }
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

app_status_t bsp_tjc_write(const uint8_t *data, size_t length, uint32_t timeout_ms)
{
    if ((data == NULL) || (length == 0U) || (length > UINT16_MAX)) {
        return APP_EINVAL;
    }
    return status_from_hal(HAL_UART_Transmit(&huart4, (uint8_t *)data,
                                             (uint16_t)length, timeout_ms));
}

app_status_t bsp_tjc_set_baudrate(uint32_t baudrate)
{
    if ((baudrate < 2400U) || (baudrate > 921600U)) {
        return APP_EINVAL;
    }
    if (HAL_UART_DeInit(&huart4) != HAL_OK) {
        return APP_EIO;
    }
    huart4.Init.BaudRate = baudrate;
    return status_from_hal(HAL_UART_Init(&huart4));
}

app_status_t bsp_tjc_rx_start(void)
{
    tjc_rx_head = 0U;
    tjc_rx_tail = 0U;
    tjc_rx_fault = false;
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    return status_from_hal(HAL_UART_Receive_IT(&huart4, &tjc_rx_irq_byte, 1U));
}

size_t bsp_tjc_read(uint8_t *data, uint32_t *arrival_ms, size_t capacity)
{
    size_t length = 0U;
    uint8_t tail;

    if ((data == NULL) || (arrival_ms == NULL) || (capacity == 0U)) return 0U;
    tail = tjc_rx_tail;
    while ((length < capacity) && (tail != tjc_rx_head)) {
        __DMB();
        data[length] = tjc_rx_buffer[tail];
        arrival_ms[length] = tjc_rx_arrival_ms[tail];
        ++length;
        tail = (uint8_t)((tail + 1U) & BSP_TJC_RX_BUFFER_MASK);
    }
    __DMB();
    tjc_rx_tail = tail;
    return length;
}

bool bsp_tjc_rx_faulted(void)
{
    uint32_t primask = __get_PRIMASK();
    bool faulted;

    __disable_irq();
    faulted = tjc_rx_fault;
    tjc_rx_fault = false;
    if (primask == 0U) {
        __enable_irq();
    }
    return faulted;
}

bool bsp_tjc_rx_fault_pending(void)
{
    return tjc_rx_fault;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if ((uart != NULL) && (uart->Instance == UART4)) {
        uint8_t head = tjc_rx_head;
        uint8_t next = (uint8_t)((head + 1U) & BSP_TJC_RX_BUFFER_MASK);

        if (next != tjc_rx_tail) {
            tjc_rx_buffer[head] = tjc_rx_irq_byte;
            tjc_rx_arrival_ms[head] = HAL_GetTick();
            __DMB();
            tjc_rx_head = next;
        } else {
            tjc_rx_fault = true;
        }
        if (HAL_UART_Receive_IT(&huart4, &tjc_rx_irq_byte, 1U) != HAL_OK) {
            tjc_rx_fault = true;
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if ((uart != NULL) && (uart->Instance == UART4)) {
        tjc_rx_fault = true;
        if (uart->RxState == HAL_UART_STATE_READY) {
            if (HAL_UART_Receive_IT(&huart4, &tjc_rx_irq_byte, 1U) != HAL_OK) {
                tjc_rx_fault = true;
            }
        }
    }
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
