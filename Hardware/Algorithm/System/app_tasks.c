#include "app_tasks.h"

#include <stdio.h>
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
#include "ppg_vitals.h"
#include "signal_quality.h"
#include "tjc.h"

#define FRAME_QUEUE_LENGTH 8U
#define PPG_BATCH_CAPACITY 4U

#define FAULT_MS5837_CUN  (UINT32_C(1) << 0)
#define FAULT_MS5837_GUAN (UINT32_C(1) << 1)
#define FAULT_MS5837_CHI  (UINT32_C(1) << 2)
#define FAULT_MAX_CUN     (UINT32_C(1) << 3)
#define FAULT_MAX_GUAN    (UINT32_C(1) << 4)
#define FAULT_MAX_CHI     (UINT32_C(1) << 5)
#define FAULT_IMU         (UINT32_C(1) << 6)
#define FAULT_MOTION      (UINT32_C(1) << 7)
#define FAULT_RTOS        (UINT32_C(1) << 30)

static app_config_t app_config;
static app_state_machine_t state_machine;
static ms5837_t pressure_sensor[HEAD_COUNT];
static max30100_t ppg_sensor[HEAD_COUNT];
static icm42605_t imu_sensor;
static dm542_axis_t axes[HEAD_COUNT];
static ppg_vitals_state_t ppg_vitals;

static volatile uint32_t fault_bits;
static volatile uint32_t acquisition_heartbeat;
static volatile uint32_t motion_heartbeat;
static volatile uint32_t system_heartbeat;
static volatile bool sensor_init_complete;

volatile app_debug_head_t debug_cun;
volatile app_debug_head_t debug_guan;
volatile app_debug_head_t debug_chi;
volatile app_debug_imu_t debug_imu;
volatile app_debug_system_t debug_system;

static TaskHandle_t acquisition_task_handle;

static StaticQueue_t signal_queue_control;
static StaticQueue_t communication_queue_control;
static uint8_t signal_queue_storage[FRAME_QUEUE_LENGTH * sizeof(acquisition_frame_t)];
static uint8_t communication_queue_storage[FRAME_QUEUE_LENGTH * sizeof(acquisition_frame_t)];
static QueueHandle_t signal_queue;
static QueueHandle_t communication_queue;
static StaticQueue_t ui_queue_control;
static uint8_t ui_queue_storage[sizeof(acquisition_frame_t)];
static QueueHandle_t ui_queue;

static StaticTask_t safety_task_control;
static StaticTask_t acquisition_task_control;
static StaticTask_t motion_task_control;
static StaticTask_t system_task_control;
static StaticTask_t signal_task_control;
static StaticTask_t communication_task_control;
static StaticTask_t ui_task_control;

static StackType_t safety_stack[768];
static StackType_t acquisition_stack[1536];
static StackType_t motion_stack[1024];
static StackType_t system_stack[1024];
static StackType_t signal_stack[1536];
static StackType_t communication_stack[1024];
static StackType_t ui_stack[1024];

static tjc_t tjc_display;

static volatile app_debug_head_t *const debug_head[HEAD_COUNT] = {
    &debug_cun, &debug_guan, &debug_chi
};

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

static void debug_publish_frame(const acquisition_frame_t *frame)
{
    head_id_t head;
    uint8_t prom_index;

    if (frame == NULL) {
        return;
    }
    for (head = HEAD_CUN; head < HEAD_COUNT;
         head = (head_id_t)(head + 1)) {
        volatile app_debug_head_t *debug = debug_head[head];
        const head_sample_t *sample = &frame->head[head];

        debug->ms5837_initialized = pressure_sensor[head].initialized ? 1U : 0U;
        debug->max30100_initialized = ppg_sensor[head].initialized ? 1U : 0U;
        debug->quality_flags = sample->quality_flags;
        debug->ms5837_init_status = pressure_sensor[head].init_status;
        debug->ms5837_prom0 = pressure_sensor[head].prom[0];
        for (prom_index = 0U; prom_index < MS5837_PROM_WORD_COUNT; ++prom_index) {
            debug->ms5837_prom[prom_index] = pressure_sensor[head].prom[prom_index];
        }
        debug->ms5837_init_prom_index = pressure_sensor[head].init_prom_index;
        debug->ms5837_init_command = pressure_sensor[head].init_command;
        debug->max30100_init_status = ppg_sensor[head].init_status;
        debug->max30100_part_id = ppg_sensor[head].part_id;
        debug->pressure_raw = sample->pressure_raw;
        debug->pressure_pa = sample->pressure_pa;
        debug->temperature_centi_c = sample->temperature_centi_c;
        debug->ppg_red_raw = sample->ppg_red_raw;
        debug->ppg_ir_raw = sample->ppg_ir_raw;
        debug->ppg_sequence = sample->ppg_sequence;
        debug->ms5837_io_errors = pressure_sensor[head].io_errors;
        debug->max30100_io_errors = ppg_sensor[head].io_errors;
        debug->ppg_fifo_overflows = ppg_sensor[head].fifo_overflows;
        debug->ppg_samples_dropped = ppg_sensor[head].samples_dropped;
    }

    debug_imu.initialized = imu_sensor.initialized ? 1U : 0U;
    debug_imu.valid = ((frame->frame_flags & APP_FRAME_IMU_VALID) != 0U) ? 1U : 0U;
    debug_imu.init_status = imu_sensor.init_status;
    debug_imu.who_am_i = imu_sensor.who_am_i;
    debug_imu.temperature_raw = frame->imu.temperature_raw;
    debug_imu.ax = frame->imu.ax;
    debug_imu.ay = frame->imu.ay;
    debug_imu.az = frame->imu.az;
    debug_imu.gx = frame->imu.gx;
    debug_imu.gy = frame->imu.gy;
    debug_imu.gz = frame->imu.gz;
    debug_imu.io_errors = imu_sensor.io_errors;

    debug_system.sensor_init_complete = sensor_init_complete ? 1U : 0U;
    debug_system.state = frame->system_state;
    debug_system.fault_bits = frame->fault_bits;
    debug_system.frame_sequence = frame->sequence;
    debug_system.frame_flags = frame->frame_flags;
}

static void debug_publish_vitals(const acquisition_frame_t *frame)
{
    head_id_t head;

    if (frame == NULL) return;
    for (head = HEAD_CUN; head < HEAD_COUNT;
         head = (head_id_t)(head + 1)) {
        volatile app_debug_head_t *debug = debug_head[head];
        const head_sample_t *sample = &frame->head[head];
        debug->pulse_bpm_x10 = sample->pulse_bpm_x10;
        debug->spo2_percent_x10 = sample->spo2_percent_x10;
        debug->perfusion_q15 = sample->perfusion_q15;
        debug->vital_flags = sample->vital_flags;
        debug->pulse_pressure_pa = sample->pulse_pressure_pa;
        debug->ppg_waveform_u8 = sample->ppg_waveform_u8;
    }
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
    app_status_t start_status;
    ms5837_conversion_t next;
    uint16_t temperature_period = app_config.head[head].ms5837_temperature_period_ticks;

    if (!device->initialized) {
        frame->head[head].quality_flags |=
            APP_SAMPLE_SENSOR_ERROR | APP_SAMPLE_PRESSURE_ERROR;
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
        frame->head[head].quality_flags |=
            APP_SAMPLE_SENSOR_ERROR | APP_SAMPLE_PRESSURE_ERROR;
        fault_bits |= sensor_fault_bit(head, true);
    }

    /*
     * APP_EBUSY means the current conversion is still running.  Preserve it
     * and publish the zero-initialized fields for this frame.
     */
    if (status == APP_EBUSY) {
        return;
    }

    if ((sample == NULL) || (sample->temperature_raw == 0U)) {
        next = MS5837_CONVERSION_TEMPERATURE;
    } else if ((temperature_period != 0U) && (frame->sequence != 0U) &&
               ((frame->sequence % temperature_period) == 0U)) {
        next = MS5837_CONVERSION_TEMPERATURE;
    } else {
        next = MS5837_CONVERSION_PRESSURE;
    }
    start_status = ms5837_start(device, next, bsp_time_us());
    if ((start_status != APP_OK) && (start_status != APP_EBUSY)) {
        frame->head[head].quality_flags |=
            APP_SAMPLE_SENSOR_ERROR | APP_SAMPLE_PRESSURE_ERROR;
        fault_bits |= sensor_fault_bit(head, true);
    }
}

static void acquire_ppg(head_id_t head, acquisition_frame_t *frame)
{
    max30100_sample_t samples[PPG_BATCH_CAPACITY];
    size_t sample_count = 0U;
    uint64_t read_time;
    app_status_t status;

    if (!ppg_sensor[head].initialized) {
        frame->head[head].quality_flags |=
            APP_SAMPLE_SENSOR_ERROR | APP_SAMPLE_PPG_ERROR;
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
        frame->head[head].quality_flags |=
            APP_SAMPLE_SENSOR_ERROR | APP_SAMPLE_PPG_ERROR;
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
        debug_system.fatal_reason = APP_DEBUG_FATAL_RUNTIME_START;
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
        debug_publish_frame(&frame);
        ++acquisition_heartbeat;
    }
}

static void motion_task(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();
    head_id_t head;
    app_status_t status = APP_OK;
    (void)argument;

    for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
        status = dm542_init(&axes[head], head, &app_config.axis[head]);
        if (status != APP_OK) {
            break;
        }
    }
    if (status == APP_OK) {
        for (head = HEAD_CUN; head < HEAD_COUNT;
             head = (head_id_t)(head + 1)) {
            status = dm542_start(&axes[head], true,
                                 APP_FUNCTION_STEP_RATE_HZ);
            if (status != APP_OK) {
                break;
            }
        }
    }
    if (status != APP_OK) {
        fault_bits |= FAULT_MOTION;
        dm542_emergency_stop(axes);
    }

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
            head_id_t head;
            bool pressure_ready = false;
            bool ppg_ready = false;

            for (head = HEAD_CUN; head < HEAD_COUNT;
                 head = (head_id_t)(head + 1)) {
                pressure_ready = pressure_ready ||
                    pressure_sensor[head].initialized;
                ppg_ready = ppg_ready || ppg_sensor[head].initialized;
            }
            taskENTER_CRITICAL();
            if (pressure_ready && ppg_ready &&
                ((fault_bits & (FAULT_IMU | FAULT_MOTION)) == 0U)) {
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
    ppg_vitals_init(&ppg_vitals);
    for (;;) {
        if (xQueueReceive(signal_queue, &frame, portMAX_DELAY) == pdPASS) {
            signal_quality_process(&quality, &frame, &app_config);
            ppg_vitals_process(&ppg_vitals, &frame, &app_config);
            debug_publish_vitals(&frame);
            if (xQueueSendToBack(communication_queue, &frame, 0U) != pdPASS) {
                /* Acquisition remains non-blocking; the next frame reports live state. */
            }
            (void)xQueueOverwrite(ui_queue, &frame);
        }
    }
}

static app_status_t tjc_transport_write(void *context, const uint8_t *data,
                                        size_t length, uint32_t timeout_ms)
{
    (void)context;
    return bsp_tjc_write(data, length, timeout_ms);
}

static app_status_t tjc_render_waveform(const acquisition_frame_t *frame)
{
    head_id_t head;
    uint8_t value = 128U;

    if (frame == NULL) return APP_EINVAL;
    head = tjc_select_ppg_head(frame);
    if (head < HEAD_COUNT) {
        const head_sample_t *sample = &frame->head[head];
        value = ((sample->quality_flags &
            (APP_SAMPLE_PPG_VALID | APP_SAMPLE_ARTIFACT)) ==
            APP_SAMPLE_PPG_VALID) ? sample->ppg_waveform_u8 : 128U;
    }
    return tjc_add_waveform(&tjc_display, APP_TJC_WAVEFORM_ID,
                            APP_TJC_WAVEFORM_CHANNEL, value,
                            APP_TJC_WRITE_TIMEOUT_MS);
}

static app_status_t tjc_render_metrics(const acquisition_frame_t *frame)
{
    head_id_t head;
    head_id_t ppg_head;
    head_id_t pressure_head;
    app_status_t status;
    bool artifact = false;
    int32_t pulse_pressure = 0;
    int32_t spo2 = 0;

    if (frame == NULL) return APP_EINVAL;
    ppg_head = tjc_select_ppg_head(frame);
    pressure_head = tjc_select_pressure_head(frame);

    if (pressure_head < HEAD_COUNT) {
        const head_sample_t *sample = &frame->head[pressure_head];
        if ((sample->vital_flags &
             APP_VITAL_PULSE_PRESSURE_VALID) != 0U) {
            pulse_pressure = sample->pulse_pressure_pa;
        }
    }
    if (ppg_head < HEAD_COUNT) {
        const head_sample_t *sample = &frame->head[ppg_head];
        if ((sample->vital_flags & APP_VITAL_SPO2_VALID) != 0U) {
            spo2 = sample->spo2_percent_x10;
        }
    }

    status = tjc_set_value(&tjc_display,
                           APP_TJC_PULSE_PRESSURE_COMPONENT,
                           pulse_pressure, APP_TJC_WRITE_TIMEOUT_MS);
    if (status != APP_OK) return status;
    status = tjc_set_value(&tjc_display, APP_TJC_SPO2_COMPONENT,
                           spo2, APP_TJC_WRITE_TIMEOUT_MS);
    if (status != APP_OK) return status;

    for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
        const head_sample_t *sample = &frame->head[head];
        artifact = artifact ||
            ((sample->quality_flags & APP_SAMPLE_ARTIFACT) != 0U);
    }

    status = tjc_set_text(&tjc_display, APP_TJC_ARTIFACT_COMPONENT,
                          artifact ? "MOTION" : "STABLE",
                          APP_TJC_WRITE_TIMEOUT_MS);
    if (status != APP_OK) return status;
    return tjc_set_color(&tjc_display, APP_TJC_ARTIFACT_COMPONENT,
                         artifact ? 63488U : 2016U,
                         APP_TJC_WRITE_TIMEOUT_MS);
}

static void ui_task(void *argument)
{
    TickType_t last_wake;
    TickType_t last_metrics;
    acquisition_frame_t frame;
    tjc_transport_t transport;
    bool has_frame = false;
    bool waveform_sent = false;
    uint32_t last_waveform_sequence = 0U;
    char baud_command[32];
    int written;
    (void)argument;

    transport.context = NULL;
    transport.write = tjc_transport_write;
    if (tjc_init(&tjc_display, &transport) != APP_OK) {
        for (;;) vTaskDelay(portMAX_DELAY);
    }
    /* The display boots independently; only this background task waits for it. */
    vTaskDelay(pdMS_TO_TICKS(1000U));
    (void)tjc_clear_boot_noise(&tjc_display, APP_TJC_WRITE_TIMEOUT_MS);
    written = snprintf(baud_command, sizeof(baud_command), "baud=%lu",
                       (unsigned long)APP_TJC_RUNTIME_BAUD);
    if ((written <= 0) || ((size_t)written >= sizeof(baud_command)) ||
        (tjc_send_command(&tjc_display, baud_command,
                          APP_TJC_WRITE_TIMEOUT_MS) != APP_OK)) {
        for (;;) vTaskDelay(portMAX_DELAY);
    }
    vTaskDelay(pdMS_TO_TICKS(20U));
    if (bsp_tjc_set_baudrate(APP_TJC_RUNTIME_BAUD) != APP_OK) {
        for (;;) vTaskDelay(portMAX_DELAY);
    }
    (void)tjc_clear_boot_noise(&tjc_display, APP_TJC_WRITE_TIMEOUT_MS);
    (void)tjc_send_command(&tjc_display, "bkcmd=0", APP_TJC_WRITE_TIMEOUT_MS);
    (void)tjc_show_page(&tjc_display, APP_TJC_PAGE_NAME,
                        APP_TJC_WRITE_TIMEOUT_MS);
    written = snprintf(baud_command, sizeof(baud_command), "cle %u,%u",
                       (unsigned int)APP_TJC_WAVEFORM_ID,
                       (unsigned int)APP_TJC_WAVEFORM_CHANNEL);
    if ((written > 0) && ((size_t)written < sizeof(baud_command))) {
        (void)tjc_send_command(&tjc_display, baud_command,
                               APP_TJC_WRITE_TIMEOUT_MS);
    }

    last_wake = xTaskGetTickCount();
    last_metrics = last_wake;
    for (;;) {
        vTaskDelayUntil(&last_wake,
                        pdMS_TO_TICKS(APP_TJC_WAVEFORM_PERIOD_MS));
        while (xQueueReceive(ui_queue, &frame, 0U) == pdPASS) {
            has_frame = true;
        }
        if (has_frame) {
            if (!waveform_sent || (frame.sequence != last_waveform_sequence)) {
                (void)tjc_render_waveform(&frame);
                last_waveform_sequence = frame.sequence;
                waveform_sent = true;
            }
            if ((last_wake - last_metrics) >=
                pdMS_TO_TICKS(APP_TJC_UPDATE_PERIOD_MS)) {
                (void)tjc_render_metrics(&frame);
                last_metrics = last_wake;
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
    debug_system.startup_stage = APP_DEBUG_STARTUP_CONFIG;
    debug_system.startup_status = APP_OK;
    app_config_load_safe_defaults(&app_config);
    if (!app_config_is_valid(&app_config)) {
        debug_system.startup_status = APP_ECRC;
        return APP_ECRC;
    }

    debug_system.startup_stage = APP_DEBUG_STARTUP_BINDINGS;
    bsp_bindings_init();
    app_state_machine_init(&state_machine, 0U);

    debug_system.startup_stage = APP_DEBUG_STARTUP_QUEUES;
    signal_queue = xQueueCreateStatic(FRAME_QUEUE_LENGTH, sizeof(acquisition_frame_t),
                                      signal_queue_storage, &signal_queue_control);
    communication_queue = xQueueCreateStatic(FRAME_QUEUE_LENGTH,
                                              sizeof(acquisition_frame_t),
                                              communication_queue_storage,
                                              &communication_queue_control);
    ui_queue = xQueueCreateStatic(1U, sizeof(acquisition_frame_t), ui_queue_storage,
                                  &ui_queue_control);
    if ((signal_queue == NULL) || (communication_queue == NULL) ||
        (ui_queue == NULL)) {
        debug_system.startup_status = APP_EIO;
        return APP_EIO;
    }

    debug_system.startup_stage = APP_DEBUG_STARTUP_SAFETY_TASK;
    if (xTaskCreateStatic(safety_task, "SafetyTask", 768U, NULL, 7U,
                          safety_stack, &safety_task_control) == NULL) {
        debug_system.startup_status = APP_EIO;
        return APP_EIO;
    }

    debug_system.startup_stage = APP_DEBUG_STARTUP_ACQUISITION_TASK;
    acquisition_task_handle = xTaskCreateStatic(acquisition_task, "AcquisitionTask",
                                                 1536U, NULL, 6U,
                                                 acquisition_stack,
                                                 &acquisition_task_control);
    if (acquisition_task_handle == NULL) {
        debug_system.startup_status = APP_EIO;
        return APP_EIO;
    }

    debug_system.startup_stage = APP_DEBUG_STARTUP_MOTION_TASK;
    if (xTaskCreateStatic(motion_task, "MotionTask", 1024U, NULL, 5U,
                          motion_stack, &motion_task_control) == NULL) {
        debug_system.startup_status = APP_EIO;
        return APP_EIO;
    }

    debug_system.startup_stage = APP_DEBUG_STARTUP_SYSTEM_TASK;
    if (xTaskCreateStatic(system_task, "SystemManagerTask", 1024U, NULL, 4U,
                          system_stack, &system_task_control) == NULL) {
        debug_system.startup_status = APP_EIO;
        return APP_EIO;
    }

    debug_system.startup_stage = APP_DEBUG_STARTUP_SIGNAL_TASK;
    if (xTaskCreateStatic(signal_task, "SignalQualityTask", 1536U, NULL, 2U,
                          signal_stack, &signal_task_control) == NULL) {
        debug_system.startup_status = APP_EIO;
        return APP_EIO;
    }

    debug_system.startup_stage = APP_DEBUG_STARTUP_COMMUNICATION_TASK;
    if (xTaskCreateStatic(communication_task, "CommunicationTask", 1024U, NULL, 2U,
                          communication_stack,
                          &communication_task_control) == NULL) {
        debug_system.startup_status = APP_EIO;
        return APP_EIO;
    }

    debug_system.startup_stage = APP_DEBUG_STARTUP_UI_TASK;
    if (xTaskCreateStatic(ui_task, "UITask", 1024U, NULL, 1U,
                          ui_stack, &ui_task_control) == NULL) {
        debug_system.startup_status = APP_EIO;
        return APP_EIO;
    }

    debug_system.startup_stage = APP_DEBUG_STARTUP_READY;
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
