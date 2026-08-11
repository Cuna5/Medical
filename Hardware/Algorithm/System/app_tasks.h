#ifndef APP_TASKS_H
#define APP_TASKS_H

#include "app_types.h"
#include "ms5837.h"

/* Live snapshots intended for debugger Watch windows. */
typedef struct {
    uint8_t ms5837_initialized;
    uint8_t max30100_initialized;
    uint16_t quality_flags;
    int32_t ms5837_init_status;
    uint16_t ms5837_prom0;
    uint16_t ms5837_prom[MS5837_PROM_WORD_COUNT];
    uint8_t ms5837_init_prom_index;
    uint8_t ms5837_init_command;
    int32_t max30100_init_status;
    uint8_t max30100_part_id;
    uint32_t pressure_raw;
    int32_t pressure_pa;
    int32_t temperature_centi_c;
    uint16_t ppg_red_raw;
    uint16_t ppg_ir_raw;
    uint32_t ppg_sequence;
    uint16_t pulse_bpm_x10;
    uint16_t spo2_percent_x10;
    uint16_t perfusion_q15;
    uint16_t vital_flags;
    uint16_t pulse_pressure_pa;
    uint8_t ppg_waveform_u8;
    uint32_t ms5837_io_errors;
    uint32_t max30100_io_errors;
    uint32_t ppg_fifo_overflows;
    uint32_t ppg_samples_dropped;
} app_debug_head_t;

typedef struct {
    uint8_t initialized;
    uint8_t valid;
    int32_t init_status;
    uint8_t who_am_i;
    int16_t temperature_raw;
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
    uint32_t io_errors;
} app_debug_imu_t;

typedef struct {
    uint8_t sensor_init_complete;
    uint32_t state;
    uint32_t fault_bits;
    uint32_t frame_sequence;
    uint32_t frame_flags;
    uint32_t startup_stage;
    int32_t startup_status;
    uint32_t fatal_reason;
} app_debug_system_t;

enum {
    APP_DEBUG_STARTUP_NONE = 0U,
    APP_DEBUG_STARTUP_CONFIG,
    APP_DEBUG_STARTUP_BINDINGS,
    APP_DEBUG_STARTUP_QUEUES,
    APP_DEBUG_STARTUP_SAFETY_TASK,
    APP_DEBUG_STARTUP_ACQUISITION_TASK,
    APP_DEBUG_STARTUP_MOTION_TASK,
    APP_DEBUG_STARTUP_SYSTEM_TASK,
    APP_DEBUG_STARTUP_SIGNAL_TASK,
    APP_DEBUG_STARTUP_COMMUNICATION_TASK,
    APP_DEBUG_STARTUP_UI_TASK,
    APP_DEBUG_STARTUP_READY
};

enum {
    APP_DEBUG_FATAL_NONE = 0U,
    APP_DEBUG_FATAL_APP_TASKS_INIT,
    APP_DEBUG_FATAL_STACK_OVERFLOW,
    APP_DEBUG_FATAL_MALLOC_FAILED,
    APP_DEBUG_FATAL_RUNTIME_START
};

extern volatile app_debug_head_t debug_cun;
extern volatile app_debug_head_t debug_guan;
extern volatile app_debug_head_t debug_chi;
extern volatile app_debug_imu_t debug_imu;
extern volatile app_debug_system_t debug_system;

app_status_t app_tasks_init(void);
void app_acquisition_tick_from_isr(void);
void app_fatal_hook(void);

#endif
