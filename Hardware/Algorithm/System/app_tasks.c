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
#define TJC_COMMAND_QUEUE_LENGTH 4U
#define IMU_REINIT_PERIOD_FRAMES (APP_ACQUISITION_HZ * UINT32_C(5))

typedef char app_tick_type_must_be_32_bits[
    (sizeof(TickType_t) == sizeof(uint32_t)) ? 1 : -1];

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
static volatile bool safety_motion_inhibit;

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

typedef struct {
    bool present[HEAD_COUNT];
    tjc_motor_action_t action[HEAD_COUNT];
    bool reset_before_action[HEAD_COUNT];
    uint32_t received_at[HEAD_COUNT];
    bool require_release;
} tjc_motor_command_batch_t;

static StaticQueue_t tjc_command_queue_control;
static uint8_t tjc_command_queue_storage[
    TJC_COMMAND_QUEUE_LENGTH * sizeof(tjc_motor_command_batch_t)];
static QueueHandle_t tjc_command_queue;
static volatile bool tjc_command_queue_overflow;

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
static app_jog_controller_t jog_controller;

static void motor_request_stop_all(bool require_release);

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
    if ((frame->frame_flags & APP_FRAME_IMU_VALID) != 0U) {
        /* Retain the last good sample in Watch instead of publishing zeros on
         * the interleaved 200 Hz frame where the 100 Hz IMU is not read. */
        debug_imu.temperature_raw = frame->imu.temperature_raw;
        debug_imu.ax = frame->imu.ax;
        debug_imu.ay = frame->imu.ay;
        debug_imu.az = frame->imu.az;
        debug_imu.gx = frame->imu.gx;
        debug_imu.gy = frame->imu.gy;
        debug_imu.gz = frame->imu.gz;
    }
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
    max30100_sample_t samples[APP_PPG_BATCH_CAPACITY];
    size_t sample_count = 0U;
    size_t index;
    uint64_t read_time;
    uint32_t overflow_count_before;
    app_status_t status;

    if (!ppg_sensor[head].initialized) {
        frame->head[head].quality_flags |=
            APP_SAMPLE_SENSOR_ERROR | APP_SAMPLE_PPG_ERROR;
        return;
    }
    overflow_count_before = ppg_sensor[head].fifo_overflows;
    status = max30100_read_fifo(&ppg_sensor[head], samples,
                                APP_PPG_BATCH_CAPACITY, &sample_count);
    read_time = bsp_time_us();
    if (ppg_sensor[head].fifo_overflows != overflow_count_before) {
        /* fifo_overflows is a lifetime diagnostic counter.  Only mark the
         * frame in which the counter changed, not every later frame. */
        frame->head[head].quality_flags |= APP_SAMPLE_PPG_OVERFLOW;
    }
    if ((status == APP_OK) && (sample_count != 0U)) {
        const max30100_sample_t *latest = &samples[sample_count - 1U];

        frame->ppg_batch_count[head] = (uint8_t)sample_count;
        for (index = 0U; index < sample_count; ++index) {
            frame->ppg_batch[head][index].red_raw = samples[index].red_raw;
            frame->ppg_batch[head][index].ir_raw = samples[index].ir_raw;
            frame->ppg_batch[head][index].sequence = samples[index].sequence;
        }
        frame->head[head].ppg_red_raw = latest->red_raw;
        frame->head[head].ppg_ir_raw = latest->ir_raw;
        frame->head[head].ppg_sequence = latest->sequence;
        frame->head[head].ppg_offset_us =
            timestamp_offset(read_time, frame->timestamp_us);
        frame->head[head].quality_flags |= APP_SAMPLE_PPG_VALID;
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

    if (!imu_sensor.initialized) {
        if ((frame->sequence % IMU_REINIT_PERIOD_FRAMES) != 0U) return;
        if (icm42605_init(&imu_sensor, bsp_imu_spi()) != APP_OK) {
            fault_bits |= FAULT_IMU;
            return;
        }
    }
    if ((frame->sequence & 1U) != 0U) return;
    read_time = bsp_time_us();
    if (icm42605_read(&imu_sensor, read_time, &sample) == APP_OK) {
        frame->imu.temperature_raw = sample.temperature_raw;
        frame->imu.ax = sample.ax;
        frame->imu.ay = sample.ay;
        frame->imu.az = sample.az;
        frame->imu.gx = sample.gx;
        frame->imu.gy = sample.gy;
        frame->imu.gz = sample.gz;
        frame->imu.flags = APP_IMU_SAMPLE_VALID;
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
    TickType_t startup_started = last_wake;
    uint32_t last_acquisition = 0U;
    uint32_t last_motion = 0U;
    uint32_t last_system = 0U;
    uint32_t window_ticks = 0U;
    bool healthy = true;
    bool monitoring_armed = false;
    (void)argument;

    bsp_axis_stop_all();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10U));
        if (!monitoring_armed) {
            monitoring_armed = (acquisition_heartbeat != 0U) &&
                               (motion_heartbeat != 0U) &&
                               (system_heartbeat != 0U);
            if (monitoring_armed) {
                last_acquisition = acquisition_heartbeat;
                last_motion = motion_heartbeat;
                last_system = system_heartbeat;
                window_ticks = 0U;
            } else if ((last_wake - startup_started) >=
                       pdMS_TO_TICKS(APP_SAFETY_STARTUP_GRACE_MS)) {
                healthy = false;
            }
        } else if (++window_ticks >= 10U) {
            healthy = (acquisition_heartbeat != last_acquisition) &&
                      (motion_heartbeat != last_motion) &&
                      (system_heartbeat != last_system) &&
                      ((fault_bits & FAULT_RTOS) == 0U);
            last_acquisition = acquisition_heartbeat;
            last_motion = motion_heartbeat;
            last_system = system_heartbeat;
            window_ticks = 0U;
        }
        if (healthy) {
            safety_motion_inhibit = false;
            bsp_watchdog_refresh();
        } else {
            taskENTER_CRITICAL();
            safety_motion_inhibit = true;
            fault_bits |= FAULT_RTOS;
            taskEXIT_CRITICAL();
            motor_request_stop_all(true);
            bsp_axis_stop_all();
        }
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

static void motor_request_stop_all(bool require_release)
{
    taskENTER_CRITICAL();
    app_jog_controller_stop_all(&jog_controller, require_release);
    taskEXIT_CRITICAL();
}

static void system_process_tjc_commands(void)
{
    tjc_motor_command_batch_t inputs[TJC_COMMAND_QUEUE_LENGTH];
    size_t input_count = 0U;
    size_t index;
    bool initial_fail_closed;
    uint64_t transition_time_us = bsp_time_us();

    while ((input_count < TJC_COMMAND_QUEUE_LENGTH) &&
           (xQueueReceive(tjc_command_queue, &inputs[input_count], 0U) ==
            pdPASS)) {
        ++input_count;
    }

    taskENTER_CRITICAL();
    initial_fail_closed = tjc_command_queue_overflow ||
                          bsp_tjc_rx_fault_pending();
    tjc_command_queue_overflow = false;
    if (initial_fail_closed) {
        app_jog_controller_stop_all(&jog_controller, true);
    } else {
        for (index = 0U; index < input_count; ++index) {
            (void)app_jog_controller_apply_batch(
                &jog_controller, &state_machine, inputs[index].present,
                inputs[index].action, inputs[index].reset_before_action,
                inputs[index].received_at, inputs[index].require_release,
                transition_time_us);
        }
    }
    taskEXIT_CRITICAL();
}

static app_status_t motor_apply_request(head_id_t head,
                                        tjc_motor_action_t requested,
                                        tjc_motor_action_t *applied,
                                        tjc_motor_action_t *prepared,
                                        uint64_t now_us,
                                        uint64_t *enable_ready_us,
                                        uint64_t *direction_ready_us)
{
    app_status_t status;

    if ((head >= HEAD_COUNT) || (applied == NULL) || (prepared == NULL) ||
        (enable_ready_us == NULL) || (direction_ready_us == NULL) ||
        (requested > TJC_MOTOR_BACKWARD)) {
        return APP_EINVAL;
    }
    if (requested == *applied) return APP_OK;

    if (*applied != TJC_MOTOR_STOP) {
        dm542_stop(&axes[head], false);
        *applied = TJC_MOTOR_STOP;
        *prepared = TJC_MOTOR_STOP;
    }
    if (requested == TJC_MOTOR_STOP) {
        *prepared = TJC_MOTOR_STOP;
        return APP_OK;
    }

    if (!axes[head].output_enabled) {
        status = dm542_prepare_enable(&axes[head]);
        if (status == APP_OK) {
            *enable_ready_us = now_us +
                ((uint64_t)axes[head].config.enable_setup_ms * UINT64_C(1000));
            *prepared = TJC_MOTOR_STOP;
        }
        return status;
    }
    if (now_us < *enable_ready_us) return APP_OK;

    if (*prepared != requested) {
        status = dm542_prepare_direction(
            &axes[head], requested == TJC_MOTOR_FORWARD);
        if (status == APP_OK) {
            *prepared = requested;
            *direction_ready_us = now_us +
                axes[head].config.direction_setup_us;
        }
        return status;
    }
    if (now_us < *direction_ready_us) return APP_OK;

    status = dm542_start(&axes[head], requested == TJC_MOTOR_FORWARD,
                         APP_FUNCTION_STEP_RATE_HZ);
    if (status == APP_OK) {
        *applied = requested;
    }
    return status;
}

static void motion_task(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();
    tjc_motor_action_t applied[HEAD_COUNT] = {
        TJC_MOTOR_STOP, TJC_MOTOR_STOP, TJC_MOTOR_STOP
    };
    tjc_motor_action_t prepared[HEAD_COUNT] = {
        TJC_MOTOR_STOP, TJC_MOTOR_STOP, TJC_MOTOR_STOP
    };
    uint64_t enable_ready_us[HEAD_COUNT] = {0U, 0U, 0U};
    uint64_t direction_ready_us[HEAD_COUNT] = {0U, 0U, 0U};
    head_id_t head;
    app_status_t status = APP_OK;
    bool driver_faulted = false;
    (void)argument;

    for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
        status = dm542_init(&axes[head], head, &app_config.axis[head]);
        if (status != APP_OK) {
            break;
        }
    }
    if (status != APP_OK) {
        taskENTER_CRITICAL();
        fault_bits |= FAULT_MOTION;
        taskEXIT_CRITICAL();
        dm542_emergency_stop(axes);
        driver_faulted = true;
    }

    for (;;) {
        TickType_t now;
        uint64_t now_us;
        tjc_motor_action_t requested[HEAD_COUNT];
        app_system_state_t system_state;
        uint32_t current_faults;
        bool jog_allowed;
        bool safety_inhibited;
        bool tjc_rx_fault;

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5U));
        now = xTaskGetTickCount();
        now_us = bsp_time_us();
        tjc_rx_fault = bsp_tjc_rx_fault_pending();

        taskENTER_CRITICAL();
        system_state = state_machine.state;
        current_faults = fault_bits;
        safety_inhibited = safety_motion_inhibit;
        jog_allowed = app_jog_state_allows(system_state) &&
                      !safety_inhibited && !tjc_rx_fault;
        app_jog_controller_snapshot(
            &jog_controller, (uint32_t)now,
            (uint32_t)pdMS_TO_TICKS(APP_TJC_MOTOR_LEASE_MS),
            (uint32_t)pdMS_TO_TICKS(APP_TJC_MOTOR_MAX_JOG_MS),
            jog_allowed, requested);
        taskEXIT_CRITICAL();

        if (!driver_faulted &&
            ((system_state == APP_STATE_FAULT) ||
             (system_state == APP_STATE_EMERGENCY_STOP) ||
             ((current_faults & (FAULT_MOTION | FAULT_RTOS)) != 0U))) {
            motor_request_stop_all(true);
            dm542_emergency_stop(axes);
            driver_faulted = true;
        }

        if (!driver_faulted) {
            for (head = HEAD_CUN; head < HEAD_COUNT;
                 head = (head_id_t)(head + 1)) {
                status = motor_apply_request(head, requested[head],
                                             &applied[head], &prepared[head],
                                             now_us, &enable_ready_us[head],
                                             &direction_ready_us[head]);
                if (status != APP_OK) break;
            }
            if (status != APP_OK) {
                taskENTER_CRITICAL();
                fault_bits |= FAULT_MOTION;
                taskEXIT_CRITICAL();
                motor_request_stop_all(true);
                dm542_emergency_stop(axes);
                driver_faulted = true;
            }
            if (!driver_faulted && safety_motion_inhibit) {
                for (head = HEAD_CUN; head < HEAD_COUNT;
                     head = (head_id_t)(head + 1)) {
                    dm542_stop(&axes[head], false);
                    applied[head] = TJC_MOTOR_STOP;
                    prepared[head] = TJC_MOTOR_STOP;
                }
            }
        }
        ++motion_heartbeat;
    }
}

static void system_task(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();
    (void)argument;

    taskENTER_CRITICAL();
    (void)app_state_transition(&state_machine, APP_STATE_SELF_TEST, bsp_time_us());
#if (APP_MOTOR_COMMISSIONING_MODE != 0U)
    /* Motor-only bench mode: missing sensors must not block TJC jogging. */
    (void)app_state_transition(&state_machine, APP_STATE_IDLE, bsp_time_us());
#endif
    taskEXIT_CRITICAL();
    for (;;) {
        uint64_t now_us;

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20U));
        now_us = bsp_time_us();
        taskENTER_CRITICAL();
        if ((state_machine.state != APP_STATE_FAULT) &&
            (state_machine.state != APP_STATE_EMERGENCY_STOP) &&
            ((fault_bits & (FAULT_MOTION | FAULT_RTOS)) != 0U)) {
            (void)app_state_transition(&state_machine, APP_STATE_FAULT, now_us);
        }
        taskEXIT_CRITICAL();
        system_process_tjc_commands();
#if (APP_MOTOR_COMMISSIONING_MODE == 0U)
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
                (void)app_state_transition(&state_machine, APP_STATE_IDLE, now_us);
            } else {
                (void)app_state_transition(&state_machine, APP_STATE_FAULT, now_us);
            }
            taskEXIT_CRITICAL();
        }
#endif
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

static bool tjc_frame_has_artifact(const acquisition_frame_t *frame)
{
    head_id_t head;

    if (frame == NULL) return false;
    for (head = HEAD_CUN; head < HEAD_COUNT;
         head = (head_id_t)(head + 1)) {
        if ((frame->head[head].quality_flags & APP_SAMPLE_ARTIFACT) != 0U) {
            return true;
        }
    }
    return false;
}

static app_status_t tjc_render_metrics(const acquisition_frame_t *frame,
                                       bool artifact_latched)
{
    head_id_t ppg_head;
    head_id_t pressure_head;
    app_status_t status;
    bool artifact;
    int32_t pulse_pressure = 0;
    int32_t spo2 = 0;

    if (frame == NULL) return APP_EINVAL;
    artifact = artifact_latched || tjc_frame_has_artifact(frame);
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

    status = tjc_set_text(&tjc_display, APP_TJC_ARTIFACT_COMPONENT,
                          artifact ? "MOTION" : "STABLE",
                          APP_TJC_WRITE_TIMEOUT_MS);
    if (status != APP_OK) return status;
    return tjc_set_color(&tjc_display, APP_TJC_ARTIFACT_COMPONENT,
                         artifact ? 63488U : 2016U,
                         APP_TJC_WRITE_TIMEOUT_MS);
}

static void tjc_process_motor_input(void)
{
    uint8_t rx_data[32];
    uint32_t rx_arrival_ms[32];
    size_t length;
    tjc_motor_command_batch_t batch;
    bool has_event = false;

    (void)memset(&batch, 0, sizeof(batch));

    do {
        size_t index;
        tjc_motor_event_t event;

        length = bsp_tjc_read(rx_data, rx_arrival_ms, sizeof(rx_data));
        for (index = 0U; index < length; ++index) {
            if (tjc_feed_motor_rx_byte(&tjc_display, rx_data[index], &event)) {
                uint32_t age_ms = bsp_time_ms() - rx_arrival_ms[index];

                batch.present[event.axis] = true;
                batch.action[event.axis] = event.action;
                if (event.action == TJC_MOTOR_STOP) {
                    batch.reset_before_action[event.axis] = true;
                }
                batch.received_at[event.axis] = xTaskGetTickCount() -
                    pdMS_TO_TICKS(age_ms);
                has_event = true;
            }
        }
    } while (length == sizeof(rx_data));

    /* A UART overrun/error may have discarded STOP, so failure wins the batch. */
    if (bsp_tjc_rx_faulted()) {
        (void)memset(&batch, 0, sizeof(batch));
        batch.require_release = true;
        has_event = true;
        tjc_reset_motor_rx(&tjc_display);
    }
    if (has_event &&
        (xQueueSendToBack(tjc_command_queue, &batch, 0U) != pdPASS)) {
        taskENTER_CRITICAL();
        tjc_command_queue_overflow = true;
        taskEXIT_CRITICAL();
    }
}

static void ui_task(void *argument)
{
    TickType_t last_wake;
    TickType_t last_metrics;
    acquisition_frame_t frame;
    tjc_transport_t transport;
    bool has_frame = false;
    bool waveform_sent = false;
    bool artifact_display_latched = false;
    uint32_t last_waveform_sequence = 0U;
    TickType_t artifact_last_seen = 0U;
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
    if (bsp_tjc_rx_start() != APP_OK) {
        for (;;) vTaskDelay(portMAX_DELAY);
    }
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
        tjc_process_motor_input();
        while (xQueueReceive(ui_queue, &frame, 0U) == pdPASS) {
            has_frame = true;
            if (tjc_frame_has_artifact(&frame)) {
                artifact_display_latched = true;
                artifact_last_seen = xTaskGetTickCount();
            }
        }
        if (has_frame) {
            if (artifact_display_latched &&
                ((xTaskGetTickCount() - artifact_last_seen) >=
                 pdMS_TO_TICKS(APP_TJC_ARTIFACT_DISPLAY_MS))) {
                artifact_display_latched = false;
            }
            if (!waveform_sent || (frame.sequence != last_waveform_sequence)) {
                (void)tjc_render_waveform(&frame);
                last_waveform_sequence = frame.sequence;
                waveform_sent = true;
            }
            if ((last_wake - last_metrics) >=
                pdMS_TO_TICKS(APP_TJC_UPDATE_PERIOD_MS)) {
                (void)tjc_render_metrics(&frame, artifact_display_latched);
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
    /*
     * In the motor-only commissioning build the first valid button frame must
     * be usable even if page0's boot-time STOP frames were sent before UART4
     * receive was armed.  The normal product build remains fail-closed and
     * requires a STOP/release before accepting motion.
     */
    app_jog_controller_init(
        &jog_controller, APP_MOTOR_COMMISSIONING_MODE == 0U);
    tjc_command_queue_overflow = false;

    debug_system.startup_stage = APP_DEBUG_STARTUP_QUEUES;
    signal_queue = xQueueCreateStatic(FRAME_QUEUE_LENGTH, sizeof(acquisition_frame_t),
                                      signal_queue_storage, &signal_queue_control);
    communication_queue = xQueueCreateStatic(FRAME_QUEUE_LENGTH,
                                              sizeof(acquisition_frame_t),
                                              communication_queue_storage,
                                              &communication_queue_control);
    ui_queue = xQueueCreateStatic(1U, sizeof(acquisition_frame_t), ui_queue_storage,
                                  &ui_queue_control);
    tjc_command_queue = xQueueCreateStatic(
        TJC_COMMAND_QUEUE_LENGTH, sizeof(tjc_motor_command_batch_t),
        tjc_command_queue_storage, &tjc_command_queue_control);
    if ((signal_queue == NULL) || (communication_queue == NULL) ||
        (ui_queue == NULL) || (tjc_command_queue == NULL)) {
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
