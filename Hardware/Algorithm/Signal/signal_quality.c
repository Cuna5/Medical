#include "signal_quality.h"

#include <string.h>

#define ICM42605_ONE_G_RAW 2048U
#define ARTIFACT_HOLD_SAMPLES (APP_ACQUISITION_HZ / 5U)
#define PRESSURE_DC_DIVISOR 64
#define PRESSURE_WINDOW_SAMPLES (APP_ACQUISITION_HZ * 2U)

static bool pressure_sensor_error(uint16_t quality_flags)
{
    bool legacy_error =
        ((quality_flags & APP_SAMPLE_SENSOR_ERROR) != 0U) &&
        ((quality_flags &
          (APP_SAMPLE_PRESSURE_ERROR | APP_SAMPLE_PPG_ERROR)) == 0U);

    return legacy_error ||
        ((quality_flags & APP_SAMPLE_PRESSURE_ERROR) != 0U);
}

static bool ppg_sensor_error(uint16_t quality_flags)
{
    bool legacy_error =
        ((quality_flags & APP_SAMPLE_SENSOR_ERROR) != 0U) &&
        ((quality_flags &
          (APP_SAMPLE_PRESSURE_ERROR | APP_SAMPLE_PPG_ERROR)) == 0U);

    return legacy_error ||
        ((quality_flags & APP_SAMPLE_PPG_ERROR) != 0U);
}

static void pressure_window_reset(head_quality_state_t *quality)
{
    quality->pressure_dc_q8 = 0;
    quality->pressure_min_ac_pa = 0;
    quality->pressure_max_ac_pa = 0;
    quality->pressure_window_samples = 0U;
    quality->pulse_pressure_pa = 0U;
    quality->pressure_initialized = false;
}

static void pressure_window_process(head_quality_state_t *quality,
                                    head_sample_t *sample, bool artifact)
{
    int64_t target_q8;
    int32_t ac_pa;
    int64_t range;

    if (artifact || pressure_sensor_error(sample->quality_flags) ||
        ((sample->quality_flags & APP_SAMPLE_PRESSURE_VALID) == 0U)) {
        if (artifact || pressure_sensor_error(sample->quality_flags)) {
            pressure_window_reset(quality);
        }
        return;
    }

    target_q8 = (int64_t)sample->pressure_pa * 256;
    if (!quality->pressure_initialized) {
        quality->pressure_dc_q8 = target_q8;
        quality->pressure_initialized = true;
        ac_pa = 0;
        quality->pressure_min_ac_pa = 0;
        quality->pressure_max_ac_pa = 0;
    } else {
        quality->pressure_dc_q8 +=
            (target_q8 - quality->pressure_dc_q8) / PRESSURE_DC_DIVISOR;
        ac_pa = (int32_t)((target_q8 - quality->pressure_dc_q8) / 256);
        if (ac_pa < quality->pressure_min_ac_pa) {
            quality->pressure_min_ac_pa = ac_pa;
        }
        if (ac_pa > quality->pressure_max_ac_pa) {
            quality->pressure_max_ac_pa = ac_pa;
        }
    }

    if (quality->pressure_window_samples != UINT16_MAX) {
        ++quality->pressure_window_samples;
    }
    if (quality->pressure_window_samples >= PRESSURE_WINDOW_SAMPLES) {
        range = (int64_t)quality->pressure_max_ac_pa -
                quality->pressure_min_ac_pa;
        if (range < 0) range = 0;
        if (range > UINT16_MAX) range = UINT16_MAX;
        quality->pulse_pressure_pa = (uint16_t)range;
        quality->pressure_min_ac_pa = ac_pa;
        quality->pressure_max_ac_pa = ac_pa;
        quality->pressure_window_samples = 0U;
    }
}

static uint32_t integer_sqrt_u64(uint64_t value)
{
    uint64_t bit = UINT64_C(1) << 62;
    uint64_t result = 0U;

    while (bit > value) bit >>= 2;
    while (bit != 0U) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1) + bit;
        } else {
            result >>= 1;
        }
        bit >>= 2;
    }
    return (result > UINT32_MAX) ? UINT32_MAX : (uint32_t)result;
}

static uint32_t vector_norm(int16_t x, int16_t y, int16_t z)
{
    int64_t sx = x;
    int64_t sy = y;
    int64_t sz = z;
    uint64_t sum = (uint64_t)(sx * sx) + (uint64_t)(sy * sy) + (uint64_t)(sz * sz);
    return integer_sqrt_u64(sum);
}

void signal_quality_init(signal_quality_t *state)
{
    if (state != NULL) {
        (void)memset(state, 0, sizeof(*state));
    }
}

void signal_quality_process(signal_quality_t *state, acquisition_frame_t *frame,
                            const app_config_t *config)
{
    head_id_t head;
    uint32_t accel_norm;
    uint32_t gyro_norm;
    uint32_t accel_delta;

    if ((state == NULL) || (frame == NULL) || (config == NULL)) {
        return;
    }
    if ((frame->frame_flags & APP_FRAME_IMU_VALID) != 0U) {
        accel_norm = vector_norm(frame->imu.ax, frame->imu.ay, frame->imu.az);
        gyro_norm = vector_norm(frame->imu.gx, frame->imu.gy, frame->imu.gz);
        accel_delta = (accel_norm > ICM42605_ONE_G_RAW)
            ? (accel_norm - ICM42605_ONE_G_RAW)
            : (ICM42605_ONE_G_RAW - accel_norm);
        if ((accel_delta > config->imu_accel_artifact_threshold_raw) ||
            (gyro_norm > config->imu_gyro_artifact_threshold_raw)) {
            state->artifact_hold_samples = ARTIFACT_HOLD_SAMPLES;
        }
    }
    state->artifact = state->artifact_hold_samples != 0U;
    if (state->artifact_hold_samples != 0U) {
        --state->artifact_hold_samples;
    }

    for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
        head_quality_state_t *quality = &state->head[head];
        head_sample_t *sample = &frame->head[head];
        uint32_t ir = sample->ppg_ir_raw;
        uint32_t deviation;
        uint32_t score;

        if ((sample->quality_flags & APP_SAMPLE_PPG_VALID) != 0U) {
            if (quality->valid_samples == 0U) {
                quality->ir_dc = ir;
            } else {
                quality->ir_dc = ((quality->ir_dc * 31U) + ir) / 32U;
            }
            deviation = (ir > quality->ir_dc) ? (ir - quality->ir_dc)
                                               : (quality->ir_dc - ir);
            quality->ir_ac = ((quality->ir_ac * 7U) + deviation) / 8U;
            if (quality->valid_samples != UINT32_MAX) ++quality->valid_samples;
            quality->pi_q15 = (quality->ir_dc == 0U) ? 0U
                : (uint16_t)(((uint64_t)quality->ir_ac << 15) / quality->ir_dc);
        }

        pressure_window_process(quality, sample, state->artifact);
        sample->pulse_pressure_pa = quality->pulse_pressure_pa;
        if (quality->pressure_initialized &&
            (quality->pulse_pressure_pa != 0U) && !state->artifact) {
            sample->vital_flags |= APP_VITAL_PULSE_PRESSURE_VALID;
        }

        score = (quality->valid_samples < 20U) ? (quality->valid_samples * 4U) : 80U;
        if ((sample->quality_flags & APP_SAMPLE_PRESSURE_VALID) != 0U) score += 20U;
        if (ppg_sensor_error(sample->quality_flags) ||
            ((sample->quality_flags & APP_SAMPLE_PPG_OVERFLOW) != 0U)) {
            score = (score > 40U) ? (score - 40U) : 0U;
        }
        if (state->artifact) {
            sample->quality_flags |= APP_SAMPLE_ARTIFACT;
            score = 0U;
        }
        quality->sqi = (uint16_t)((score > 100U) ? 100U : score);
        frame->sqi[head] = quality->sqi;
    }
}
