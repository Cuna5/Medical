#include "signal_quality.h"

#include <string.h>

#define ICM42605_ONE_G_RAW 2048U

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
    state->artifact = false;
    if ((frame->frame_flags & APP_FRAME_IMU_VALID) != 0U) {
        accel_norm = vector_norm(frame->imu.ax, frame->imu.ay, frame->imu.az);
        gyro_norm = vector_norm(frame->imu.gx, frame->imu.gy, frame->imu.gz);
        accel_delta = (accel_norm > ICM42605_ONE_G_RAW)
            ? (accel_norm - ICM42605_ONE_G_RAW)
            : (ICM42605_ONE_G_RAW - accel_norm);
        state->artifact = (accel_delta > config->imu_accel_artifact_threshold_raw) ||
                          (gyro_norm > config->imu_gyro_artifact_threshold_raw);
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

        score = (quality->valid_samples < 20U) ? (quality->valid_samples * 4U) : 80U;
        if ((sample->quality_flags & APP_SAMPLE_PRESSURE_VALID) != 0U) score += 20U;
        if ((sample->quality_flags & (APP_SAMPLE_SENSOR_ERROR | APP_SAMPLE_PPG_OVERFLOW)) != 0U) {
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
