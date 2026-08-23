#ifndef APP_TYPES_H
#define APP_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define APP_PPG_BATCH_CAPACITY 4U

typedef enum {
    APP_OK = 0,
    APP_EINVAL,
    APP_EBUSY,
    APP_ETIMEOUT,
    APP_EIO,
    APP_ECRC,
    APP_ENOTREADY,
    APP_EOVERFLOW,
    APP_ESTATE,
    APP_ESAFETY
} app_status_t;

typedef enum {
    HEAD_CUN = 0,
    HEAD_GUAN = 1,
    HEAD_CHI = 2,
    HEAD_COUNT = 3
} head_id_t;

typedef enum {
    APP_MOTOR_STOP = 0,
    APP_MOTOR_FORWARD = 1,
    APP_MOTOR_BACKWARD = 2
} app_motor_action_t;

enum {
    APP_SAMPLE_PRESSURE_VALID = (1U << 0),
    APP_SAMPLE_PPG_VALID      = (1U << 1),
    APP_SAMPLE_PPG_OVERFLOW   = (1U << 2),
    APP_SAMPLE_SENSOR_ERROR   = (1U << 3),
    APP_SAMPLE_ARTIFACT       = (1U << 4),
    APP_SAMPLE_PRESSURE_ERROR = (1U << 5),
    APP_SAMPLE_PPG_ERROR      = (1U << 6)
};

enum {
    APP_VITAL_PULSE_VALID     = (1U << 0),
    APP_VITAL_SPO2_VALID      = (1U << 1),
    APP_VITAL_SPO2_CALIBRATED = (1U << 2),
    APP_VITAL_SIGNAL_STABLE   = (1U << 3),
    APP_VITAL_PULSE_PRESSURE_VALID = (1U << 4)
};

enum {
    APP_FRAME_DEADLINE_MISS = (1U << 0),
    APP_FRAME_IMU_VALID     = (1U << 1),
    APP_FRAME_QUEUE_DROP    = (1U << 2)
};

enum {
    APP_IMU_SAMPLE_VALID = (1U << 0)
};

typedef struct {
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
    int32_t pressure_offset_us;
    int32_t ppg_offset_us;
    uint16_t quality_flags;
} head_sample_t;

typedef struct {
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
    int16_t temperature_raw;
    int32_t offset_us;
    uint16_t flags;
} imu_sample_t;

typedef struct {
    uint16_t red_raw;
    uint16_t ir_raw;
    uint32_t sequence;
} app_ppg_fifo_sample_t;

typedef struct {
    uint64_t timestamp_us;
    uint32_t sequence;
    head_sample_t head[HEAD_COUNT];
    app_ppg_fifo_sample_t ppg_batch[HEAD_COUNT][APP_PPG_BATCH_CAPACITY];
    uint8_t ppg_batch_count[HEAD_COUNT];
    imu_sample_t imu;
    int32_t theta_steps[HEAD_COUNT];
    uint32_t system_state;
    uint32_t fault_bits;
    uint16_t sqi[HEAD_COUNT];
    uint16_t frame_flags;
} acquisition_frame_t;

#endif
