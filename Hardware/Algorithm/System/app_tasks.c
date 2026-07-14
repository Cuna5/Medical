#include "app_tasks.h"

#include <string.h>

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include "app_config.h"
#include "app_protocol.h"
#include "app_state_machine.h"
#include "bsp_bindings.h"
#include "dm542.h"
#include "icm42605.h"
#include "max30100.h"
#include "ms5837.h"
#include "signal_quality.h"

#define FRAME_QUEUE_LENGTH 8U
#define PPG_BATCH_CAPACITY 4U

#define FAULT_MS5837_CUN  (UINT32_C(1) << 0)
#define FAULT_MS5837_GUAN (UINT32_C(1) << 1)
#define FAULT_MS5837_CHI  (UINT32_C(1) << 2)
#define FAULT_MAX_CUN     (UINT32_C(1) << 3)
#define FAULT_MAX_GUAN    (UINT32_C(1) << 4)
#define FAULT_MAX_CHI     (UINT32_C(1) << 5)
#define FAULT_IMU         (UINT32_C(1) << 6)
#define FAULT_RTOS        (UINT32_C(1) << 30)

static app_config_t app_config;
static app_state_machine_t state_machine;
static ms5837_t pressure_sensor[HEAD_COUNT];
static max30100_t ppg_sensor[HEAD_COUNT];
static icm42605_t imu_sensor;
static dm542_axis_t axes[HEAD_COUNT];

static volatile uint32_t fault_bits;
static volatile uint32_t acquisition_heartbeat;
static volatile uint32_t motion_heartbeat;
static volatile uint32_t system_heartbeat;
static volatile bool sensor_init_complete;

static TaskHandle_t acquisition_task_handle;

static StaticQueue_t signal_queue_control;
static StaticQueue_t communication_queue_control;
static uint8_t signal_queue_storage[FRAME_QUEUE_LENGTH * sizeof(acquisition_frame_t)];
static uint8_t communication_queue_storage[FRAME_QUEUE_LENGTH * sizeof(acquisition_frame_t)];
static QueueHandle_t signal_queue;
static QueueHandle_t communication_queue;

static StaticTask_t safety_task_control;
static StaticTask_t acquisition_task_control;
static StaticTask_t motion_task_control;
static StaticTask_t system_task_control;
static StaticTask_t signal_task_control;
static StaticTask_t communication_task_control;

static StackType_t safety_stack[768];
static StackType_t acquisition_stack[1536];
static StackType_t motion_stack[1024];
static StackType_t system_stack[1024];
static StackType_t signal_stack[1536];
static StackType_t communication_stack[1024];

static uint32_t sensor_fault_bit(head_id_t head, bool pressure)
{
    return UINT32_C(1) << ((pressure ? 0U : 3U) + (uint32_t)head);
}

static int32_t timestamp_offset(uint64_t timestamp_us, uint64_t base_us)
{
    int64_t offset = (int64_t)(timestamp_us - base_us);
    if (offset > INT32_MAX) return INT32_MAX;
    if (offset < INT32_MIN) return INT32_MIN;
    return (int32_t)offset;
}

static void initialize_sensors(void)
{
    head_id_t head;

    for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
        app_status_t status;
        status = ms5837_init(&pressure_sensor[head], bsp_head_i2c(head),
                             app_config.head[head].ms5837_osr_code);
        if (status != APP_OK) fault_bits |= sensor_fault_bit(head, true);

        status = max30100_init(&ppg_sensor[head], bsp_head_i2c(head),
                               app_config.head[head].max30100_spo2_config,
                               app_config.head[head].max30100_led_config);
        if (status != APP_OK) fault_bits |= sensor_fault_bit(head, false);
    }
    if (icm42605_init(&imu_sensor, bsp_imu_spi()) != APP_OK) {
        fault_bits |= FAULT_IMU;
    }
    sensor_init_complete = true;
}

static void begin_initial_pressure_conversions(uint64_t now_us)
{
    head_id_t head;
    for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
        if (pressure_sensor[head].initialized &&
            (ms5837_start(&pressure_sensor[head], MS5837_CONVERSION_TEMPERATURE,
                          now_us) != APP_OK)) {
            fault_bits |= sensor_fault_bit(head, true);
        }
    }
}

static void acquire_pressure(head_id_t head, acquisition_frame_t *frame)
{
    ms5837_t *device = &pressure_sensor[head];
    const ms5837_sample_t *sample;
    ms5837_conversion_t completed;
    uint64_t read_time;
    app_status_t status;
    ms5837_conversion_t next;
    uint16_t temperature_period = app_config.head[head].ms5837_temperature_period_ticks;

    if (!device->initialized) {
        frame->head[head].quality_flags |= APP_SAMPLE_SENSOR_ERROR;
        return;
    }
    read_time = bsp_time_us();
    status = ms5837_read_ready(device, read_time, &completed);
    sample = ms5837_sample(device);
    if ((status == APP_OK) && (completed == MS5837_CONVERSION_PRESSURE) &&
        (sample != NULL) && sample->valid) {
        frame->head[head].pressure_raw = sample->pressure_raw;
        frame->head[head].pressure_pa = sample->pressure_pa;
        frame->head[head].temperature_centi_c = sample->temperature_centi_c;
        frame->head[head].pressure_offset_us =
            timestamp_offset(read_time, frame->timestamp_us);
        frame->head[head].quality_flags |= APP_SAMPLE_PRESSURE_VALID;
    } else if ((status != APP_OK) && (status != APP_EBUSY) &&
               (status != APP_ENOTREADY)) {
        frame->head[head].quality_flags |= APP_SAMPLE_SENSOR_ERROR;
        fault_bits |= sensor_fault_bit(head, true);
    }

    if ((sample == NULL) || (sample->temperature_raw == 0U)) {
        next = MS5837_CONVERSION_TEMPERATURE;
    } else if ((temperature_period != 0U) && (frame->sequence != 0U) &&
               ((frame->sequence % temperature_period) == 0U)) {
        next = MS5837_CONVERSION_TEMPERATURE;
    } else {
        next = MS5837_CONVERSION_PRESSURE;
    }
    if (ms5837_start(device, next, bsp_time_us()) != APP_OK) {
        frame->head[head].quality_flags |= APP_SAMPLE_SENSOR_ERROR;
    }
}

static void acquire_ppg(head_id_t head, acquisition_frame_t *frame)
{
    max30100_sample_t samples[PPG_BATCH_CAPACITY];
    size_t sample_count = 0U;
    uint64_t read_time;
    app_status_t status;

    if (!ppg_sensor[head].initialized) {
        frame->head[head].quality_flags |= APP_SAMPLE_SENSOR_ERROR;
        return;
    }
    status = max30100_read_fifo(&ppg_sensor[head], samples,
                                PPG_BATCH_CAPACITY, &sample_count);
    read_time = bsp_time_us();
    if ((status == APP_OK) && (sample_count != 0U)) {
        const max30100_sample_t *latest = &samples[sample_count - 1U];
        frame->head[head].ppg_red_raw = latest->red_raw;
        frame->head[head].ppg_ir_raw = latest->ir_raw;
        frame->head[head].ppg_sequence = latest->sequence;
        frame->head[head].ppg_offset_us =
            timestamp_offset(read_time, frame->timestamp_us);
        frame->head[head].quality_flags |= APP_SAMPLE_PPG_VALID;
        if (ppg_sensor[head].fifo_overflows != 0U) {
            frame->head[head].quality_flags |= APP_SAMPLE_PPG_OVERFLOW;
        }
    } else if (status != APP_OK) {
        frame->head[head].quality_flags |= APP_SAMPLE_SENSOR_ERROR;
        fault_bits |= sensor_fault_bit(head, false);
    }
}

static void acquire_imu(acquisition_frame_t *frame)
{
    icm42605_sample_t sample;
    uint64_t read_time;

    if (!imu_sensor.initialized || ((frame->sequence & 1U) != 0U)) return;
    read_time = bsp_time_us();
    if (icm42605_read(&imu_sensor, read_time, &sample) == APP_OK) {
        frame->imu.temperature_raw = sample.temperature_raw;
        frame->imu.ax = sample.ax;
        frame->imu.ay = sample.ay;
        frame->imu.az = sample.az;
        frame->imu.gx = sample.gx;
        frame->imu.gy = sample.gy;
        frame->imu.gz = sample.gz;
        frame->imu.offset_us = timestamp_offset(sample.read_timestamp_us,
                                                frame->timestamp_us);
        frame->frame_flags |= APP_FRAME_IMU_VALID;
    } else {
        fault_bits |= FAULT_IMU;
    }
}

static void safety_task(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t last_acquisition = 0U;
    uint32_t last_motion = 0U;
    uint32_t last_system = 0U;
    uint32_t window_ticks = 0U;
    bool healthy = true;
    (void)argument;

    bsp_axis_stop_all();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10U));
        if (++window_ticks >= 10U) {
            healthy = (acquisition_heartbeat != last_acquisition) &&
                      (motion_heartbeat != last_motion) &&
                      (system_heartbeat != last_system) &&
                      ((fault_bits & FAULT_RTOS) == 0U);
            last_acquisition = acquisition_heartbeat;
            last_motion = motion_heartbeat;
            last_system = system_heartbeat;
            window_ticks = 0U;
        }
        if (healthy) bsp_watchdog_refresh();
    }
}

static void acquisition_task(void *argument)
{
    uint32_t sequence = 0U;
    (void)argument;

    initialize_sensors();
    if (bsp_runtime_start() != APP_OK) {
        fault_bits |= FAULT_RTOS;
        app_fatal_hook();
    }
    begin_initial_pressure_conversions(bsp_time_us());

    for (;;) {
        uint32_t pending_ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        acquisition_frame_t frame;
        head_id_t head;

        (void)memset(&frame, 0, sizeof(frame));
        frame.timestamp_us = bsp_time_us();
        frame.sequence = sequence++;
        if (pending_ticks > 1U) frame.frame_flags |= APP_FRAME_DEADLINE_MISS;

        for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
            acquire_pressure(head, &frame);
            acquire_ppg(head, &frame);
            frame.theta_steps[head] = axes[head].position_steps;
        }
        acquire_imu(&frame);
        taskENTER_CRITICAL();
        frame.system_state = (uint32_t)state_machine.state;
        frame.fault_bits = fault_bits;
        taskEXIT_CRITICAL();

        if (xQueueSendToBack(signal_queue, &frame, 0U) != pdPASS) {
            frame.frame_flags |= APP_FRAME_QUEUE_DROP;
        }
        ++acquisition_heartbeat;
    }
}

static void motion_task(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();
    head_id_t head;
    (void)argument;

    for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
        (void)dm542_init(&axes[head], head, &app_config.axis[head]);
    }
    bsp_axis_stop_all();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5U));
        ++motion_heartbeat;
    }
}

static void system_task(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();
    (void)argument;

    taskENTER_CRITICAL();
    (void)app_state_transition(&state_machine, APP_STATE_SELF_TEST, bsp_time_us());
    taskEXIT_CRITICAL();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20U));
        if (sensor_init_complete && (state_machine.state == APP_STATE_SELF_TEST)) {
            taskENTER_CRITICAL();
            if ((fault_bits & (FAULT_MS5837_CUN | FAULT_MS5837_GUAN |
                               FAULT_MS5837_CHI | FAULT_MAX_CUN |
                               FAULT_MAX_GUAN | FAULT_MAX_CHI | FAULT_IMU)) == 0U) {
                (void)app_state_transition(&state_machine, APP_STATE_IDLE, bsp_time_us());
            } else {
                (void)app_state_transition(&state_machine, APP_STATE_FAULT, bsp_time_us());
            }
            taskEXIT_CRITICAL();
        }
        ++system_heartbeat;
    }
}

static void signal_task(void *argument)
{
    acquisition_frame_t frame;
    signal_quality_t quality;
    (void)argument;

    signal_quality_init(&quality);
    for (;;) {
        if (xQueueReceive(signal_queue, &frame, portMAX_DELAY) == pdPASS) {
            signal_quality_process(&quality, &frame, &app_config);
            if (xQueueSendToBack(communication_queue, &frame, 0U) != pdPASS) {
                /* Acquisition remains non-blocking; the next frame reports live state. */
            }
        }
    }
}

static void communication_task(void *argument)
{
    acquisition_frame_t frame;
    uint8_t encoded[APP_PROTOCOL_MAX_FRAME];
    size_t encoded_length;
    (void)argument;

    for (;;) {
        if (xQueueReceive(communication_queue, &frame, portMAX_DELAY) == pdPASS) {
            if ((frame.sequence % APP_UART_DECIMATION) != 0U) continue;
            if (app_protocol_encode_acquisition(&frame, 0U, encoded,
                                                sizeof(encoded),
                                                &encoded_length) == APP_OK) {
                (void)bsp_uart_write(encoded, encoded_length, 20U);
            }
        }
    }
}

app_status_t app_tasks_init(void)
{
    app_config_load_safe_defaults(&app_config);
    if (!app_config_is_valid(&app_config)) return APP_ECRC;
    bsp_bindings_init();
    app_state_machine_init(&state_machine, 0U);

    signal_queue = xQueueCreateStatic(FRAME_QUEUE_LENGTH, sizeof(acquisition_frame_t),
                                      signal_queue_storage, &signal_queue_control);
    communication_queue = xQueueCreateStatic(FRAME_QUEUE_LENGTH,
                                              sizeof(acquisition_frame_t),
                                              communication_queue_storage,
                                              &communication_queue_control);
    if ((signal_queue == NULL) || (communication_queue == NULL)) return APP_EIO;

    if (xTaskCreateStatic(safety_task, "SafetyTask", 768U, NULL, 7U,
                          safety_stack, &safety_task_control) == NULL) return APP_EIO;
    acquisition_task_handle = xTaskCreateStatic(acquisition_task, "AcquisitionTask",
                                                 1536U, NULL, 6U,
                                                 acquisition_stack,
                                                 &acquisition_task_control);
    if (acquisition_task_handle == NULL) return APP_EIO;
    if (xTaskCreateStatic(motion_task, "MotionTask", 1024U, NULL, 5U,
                          motion_stack, &motion_task_control) == NULL) return APP_EIO;
    if (xTaskCreateStatic(system_task, "SystemManagerTask", 1024U, NULL, 4U,
                          system_stack, &system_task_control) == NULL) return APP_EIO;
    if (xTaskCreateStatic(signal_task, "SignalQualityTask", 1536U, NULL, 2U,
                          signal_stack, &signal_task_control) == NULL) return APP_EIO;
    if (xTaskCreateStatic(communication_task, "CommunicationTask", 1024U, NULL, 2U,
                          communication_stack,
                          &communication_task_control) == NULL) return APP_EIO;
    return APP_OK;
}

void app_acquisition_tick_from_isr(void)
{
    BaseType_t higher_priority_task_woken = pdFALSE;
    if (acquisition_task_handle != NULL) {
        vTaskNotifyGiveFromISR(acquisition_task_handle, &higher_priority_task_woken);
        portYIELD_FROM_ISR(higher_priority_task_woken);
    }
}

void app_fatal_hook(void)
{
    fault_bits |= FAULT_RTOS;
    bsp_axis_stop_all();
    taskDISABLE_INTERRUPTS();
    for (;;) {
        /* IWDG is deliberately not refreshed; it provides the final reset path. */
    }
}
