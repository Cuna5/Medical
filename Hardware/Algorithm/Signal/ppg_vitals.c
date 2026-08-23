#include "ppg_vitals.h"

#include <string.h>

#define PPG_WINDOW_SECONDS          4U
#define PPG_WINDOW_SAMPLES          (APP_ACQUISITION_HZ * PPG_WINDOW_SECONDS)
#define PPG_FILTER_DC_SHIFT         6U
#define PPG_FILTER_LOW_PASS_SHIFT   2U
#define PPG_ENVELOPE_SHIFT          5U
#define PPG_FILTER_WARMUP_SAMPLES   APP_ACQUISITION_HZ
#define PPG_MIN_BPM                 35U
#define PPG_MAX_BPM                 180U
#define PPG_MIN_INTERVAL_SAMPLES    ((APP_ACQUISITION_HZ * 60U) / PPG_MAX_BPM)
#define PPG_MAX_INTERVAL_SAMPLES    ((APP_ACQUISITION_HZ * 60U) / PPG_MIN_BPM)
#define PPG_MIN_PEAK_AMPLITUDE      12U
#define PPG_MIN_RMS_AMPLITUDE       8U
#define PPG_MIN_DC_LEVEL            1000U
#define PPG_MIN_PERFUSION_Q15       16U
#define PPG_MAX_PERFUSION_Q15       8192U
#define PPG_MIN_RATIO_Q15           8192U
#define PPG_MAX_RATIO_Q15           65536U
#define PPG_MAX_CLIPPED_SAMPLES     (PPG_WINDOW_SAMPLES / 100U)
#define PPG_MAX_MISSING_FRAMES      (APP_ACQUISITION_HZ / 5U)

static bool ppg_sensor_error(uint16_t quality_flags)
{
    bool legacy_error =
        ((quality_flags & APP_SAMPLE_SENSOR_ERROR) != 0U) &&
        ((quality_flags &
          (APP_SAMPLE_PRESSURE_ERROR | APP_SAMPLE_PPG_ERROR)) == 0U);

    return legacy_error ||
        ((quality_flags & APP_SAMPLE_PPG_ERROR) != 0U);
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

static uint32_t absolute_i32(int32_t value)
{
    if (value >= 0) return (uint32_t)value;
    if (value == INT32_MIN) return (uint32_t)INT32_MAX + 1U;
    return (uint32_t)(-value);
}

static void reset_head(ppg_vitals_head_state_t *head)
{
    (void)memset(head, 0, sizeof(*head));
    head->waveform_u8 = 128U;
}

static uint16_t median_interval(const ppg_vitals_head_state_t *head)
{
    uint16_t sorted[PPG_VITALS_INTERVAL_HISTORY];
    uint8_t count = head->interval_count;
    uint8_t index;

    for (index = 0U; index < count; ++index) {
        uint8_t insert = index;
        sorted[index] = head->intervals[index];
        while ((insert != 0U) && (sorted[insert] < sorted[insert - 1U])) {
            uint16_t temporary = sorted[insert - 1U];
            sorted[insert - 1U] = sorted[insert];
            sorted[insert] = temporary;
            --insert;
        }
    }
    return sorted[count / 2U];
}

static bool interval_consistent(const ppg_vitals_head_state_t *head,
                                uint32_t interval)
{
    uint32_t median;

    if (head->interval_count == 0U) return true;
    median = median_interval(head);
    return (interval * 5U >= median * 3U) &&
           (interval * 5U <= median * 8U);
}

static void record_interval(ppg_vitals_head_state_t *head, uint16_t interval)
{
    uint16_t median;

    head->intervals[head->interval_next] = interval;
    head->interval_next =
        (uint8_t)((head->interval_next + 1U) % PPG_VITALS_INTERVAL_HISTORY);
    if (head->interval_count < PPG_VITALS_INTERVAL_HISTORY) {
        ++head->interval_count;
    }
    if (head->interval_count < 2U) return;

    median = median_interval(head);
    if (median != 0U) {
        uint32_t bpm_x10 =
            ((APP_ACQUISITION_HZ * 600U) + (median / 2U)) / median;
        head->pulse_bpm_x10 =
            (bpm_x10 > UINT16_MAX) ? UINT16_MAX : (uint16_t)bpm_x10;
        head->result_flags |= APP_VITAL_PULSE_VALID;
    }
}

static void consider_peak(ppg_vitals_head_state_t *head,
                          uint32_t peak_sequence)
{
    uint32_t interval;

    if (!head->peak_valid) {
        head->last_peak_sequence = peak_sequence;
        head->peak_valid = true;
        return;
    }

    interval = peak_sequence - head->last_peak_sequence;
    if (interval > PPG_MAX_INTERVAL_SAMPLES) {
        head->last_peak_sequence = peak_sequence;
        head->interval_count = 0U;
        head->interval_next = 0U;
        head->result_flags &=
            (uint16_t)~(APP_VITAL_PULSE_VALID | APP_VITAL_SPO2_VALID |
                        APP_VITAL_SPO2_CALIBRATED | APP_VITAL_SIGNAL_STABLE);
        return;
    }
    if ((interval < PPG_MIN_INTERVAL_SAMPLES) ||
        !interval_consistent(head, interval)) {
        return;
    }

    head->last_peak_sequence = peak_sequence;
    record_interval(head, (uint16_t)interval);
}

static bool spo2_from_ratio(const app_head_config_t *config,
                            uint32_t ratio_q15, uint16_t *spo2_x10)
{
    int64_t ratio_q12;
    int64_t result_q12;
    int64_t result_x10;
    const int64_t q12_scale = INT64_C(1) << APP_SPO2_COEFFICIENT_Q;
    const int64_t q24_scale =
        INT64_C(1) << (APP_SPO2_COEFFICIENT_Q * 2);

    if ((config == NULL) || (spo2_x10 == NULL)) return false;
    ratio_q12 = ((int64_t)ratio_q15 + 4) / 8;
    result_q12 =
        ((int64_t)config->spo2_cal_a_q12 * ratio_q12 * ratio_q12) /
            q24_scale +
        ((int64_t)config->spo2_cal_b_q12 * ratio_q12) / q12_scale +
        config->spo2_cal_c_q12;
    result_x10 = (result_q12 * 10 + (q12_scale / 2)) / q12_scale;
    if ((result_x10 < 600) || (result_x10 > 1050)) return false;
    if (result_x10 < 700) result_x10 = 700;
    if (result_x10 > 1000) result_x10 = 1000;
    *spo2_x10 = (uint16_t)result_x10;
    return true;
}

static void reset_window(ppg_vitals_head_state_t *head)
{
    head->red_sum = 0U;
    head->ir_sum = 0U;
    head->red_square_sum = 0U;
    head->ir_square_sum = 0U;
    head->window_samples = 0U;
    head->clipped_samples = 0U;
}

static void finish_window(ppg_vitals_head_state_t *head,
                          const app_head_config_t *config, uint16_t sqi)
{
    uint64_t red_variance_numerator;
    uint64_t ir_variance_numerator;
    uint32_t red_mean;
    uint32_t ir_mean;
    uint32_t red_rms;
    uint32_t ir_rms;
    uint64_t numerator;
    uint64_t denominator;
    uint32_t ratio_q15;
    uint16_t spo2_x10;
    bool stable;

    red_mean = (uint32_t)(head->red_sum / PPG_WINDOW_SAMPLES);
    ir_mean = (uint32_t)(head->ir_sum / PPG_WINDOW_SAMPLES);
    red_variance_numerator =
        (uint64_t)PPG_WINDOW_SAMPLES * head->red_square_sum -
        head->red_sum * head->red_sum;
    ir_variance_numerator =
        (uint64_t)PPG_WINDOW_SAMPLES * head->ir_square_sum -
        head->ir_sum * head->ir_sum;
    red_rms = integer_sqrt_u64(red_variance_numerator) / PPG_WINDOW_SAMPLES;
    ir_rms = integer_sqrt_u64(ir_variance_numerator) / PPG_WINDOW_SAMPLES;
    head->perfusion_q15 = (ir_mean == 0U) ? 0U :
        (uint16_t)((((uint64_t)ir_rms << 15) / ir_mean > UINT16_MAX)
            ? UINT16_MAX : ((uint64_t)ir_rms << 15) / ir_mean);

    stable = (red_mean >= PPG_MIN_DC_LEVEL) &&
             (ir_mean >= PPG_MIN_DC_LEVEL) &&
             (red_rms >= PPG_MIN_RMS_AMPLITUDE) &&
             (ir_rms >= PPG_MIN_RMS_AMPLITUDE) &&
             (head->perfusion_q15 >= PPG_MIN_PERFUSION_Q15) &&
             (head->perfusion_q15 <= PPG_MAX_PERFUSION_Q15) &&
             (head->clipped_samples <= PPG_MAX_CLIPPED_SAMPLES) &&
             (sqi >= 60U) &&
             ((head->result_flags & APP_VITAL_PULSE_VALID) != 0U);
    if (!stable) {
        head->result_flags &=
            (uint16_t)~(APP_VITAL_SPO2_VALID |
                        APP_VITAL_SPO2_CALIBRATED |
                        APP_VITAL_SIGNAL_STABLE);
        reset_window(head);
        return;
    }

    numerator = (uint64_t)red_rms * ir_mean;
    denominator = (uint64_t)red_mean * ir_rms;
    ratio_q15 = (denominator == 0U) ? 0U :
        (uint32_t)((numerator << 15) / denominator);
    if ((ratio_q15 < PPG_MIN_RATIO_Q15) ||
        (ratio_q15 > PPG_MAX_RATIO_Q15) ||
        !spo2_from_ratio(config, ratio_q15, &spo2_x10)) {
        head->result_flags &=
            (uint16_t)~(APP_VITAL_SPO2_VALID |
                        APP_VITAL_SPO2_CALIBRATED |
                        APP_VITAL_SIGNAL_STABLE);
        reset_window(head);
        return;
    }

    head->spo2_percent_x10 = spo2_x10;
    head->result_flags |= APP_VITAL_SPO2_VALID | APP_VITAL_SIGNAL_STABLE;
    if (config->spo2_calibrated) {
        head->result_flags |= APP_VITAL_SPO2_CALIBRATED;
    } else {
        head->result_flags &= (uint16_t)~APP_VITAL_SPO2_CALIBRATED;
    }
    reset_window(head);
}

static void process_sample(ppg_vitals_head_state_t *head,
                           head_sample_t *sample,
                           const app_head_config_t *config, uint16_t sqi)
{
    int64_t target_dc_q8;
    int32_t high_pass_q8;
    int32_t filtered;
    uint32_t magnitude;
    uint32_t threshold;
    int32_t waveform_offset;

    if (head->sequence_valid &&
        (sample->ppg_sequence != head->last_sequence + 1U)) {
        reset_head(head);
    }
    head->last_sequence = sample->ppg_sequence;
    head->sequence_valid = true;
    head->missing_frames = 0U;

    target_dc_q8 = (int64_t)sample->ppg_ir_raw << 8;
    if (head->warmup_samples == 0U) {
        head->ir_dc_q8 = target_dc_q8;
    } else {
        head->ir_dc_q8 +=
            (target_dc_q8 - head->ir_dc_q8) /
            (INT64_C(1) << PPG_FILTER_DC_SHIFT);
    }
    high_pass_q8 = (int32_t)(target_dc_q8 - head->ir_dc_q8);
    head->ir_filtered_q8 +=
        (high_pass_q8 - head->ir_filtered_q8) /
        (INT32_C(1) << PPG_FILTER_LOW_PASS_SHIFT);
    filtered = head->ir_filtered_q8 / 256;
    magnitude = absolute_i32(filtered);
    if (head->warmup_samples == 0U) {
        head->envelope = magnitude;
    } else if (magnitude >= head->envelope) {
        head->envelope +=
            (magnitude - head->envelope) / (1U << PPG_ENVELOPE_SHIFT);
    } else {
        head->envelope -=
            (head->envelope - magnitude) / (1U << PPG_ENVELOPE_SHIFT);
    }

    if (head->warmup_samples < UINT32_MAX) ++head->warmup_samples;
    threshold = head->envelope + (head->envelope / 4U);
    if (head->envelope >= PPG_MIN_PEAK_AMPLITUDE) {
        waveform_offset =
            (int32_t)(((int64_t)filtered * 64) / head->envelope);
        if (waveform_offset < -110) waveform_offset = -110;
        if (waveform_offset > 110) waveform_offset = 110;
        head->waveform_u8 = (uint8_t)(128 + waveform_offset);
    } else {
        head->waveform_u8 = 128U;
    }
    if ((head->warmup_samples >= PPG_FILTER_WARMUP_SAMPLES) &&
        (head->previous_filtered[1] > head->previous_filtered[0]) &&
        (head->previous_filtered[1] >= filtered) &&
        (head->previous_filtered[1] > (int32_t)threshold) &&
        (head->previous_filtered[1] >= (int32_t)PPG_MIN_PEAK_AMPLITUDE)) {
        consider_peak(head, sample->ppg_sequence - 1U);
    }
    head->previous_filtered[0] = head->previous_filtered[1];
    head->previous_filtered[1] = filtered;

    if (head->peak_valid &&
        ((sample->ppg_sequence - head->last_peak_sequence) >
         (PPG_MAX_INTERVAL_SAMPLES * 2U))) {
        head->peak_valid = false;
        head->interval_count = 0U;
        head->interval_next = 0U;
        head->result_flags &=
            (uint16_t)~(APP_VITAL_PULSE_VALID | APP_VITAL_SPO2_VALID |
                        APP_VITAL_SPO2_CALIBRATED | APP_VITAL_SIGNAL_STABLE);
    }

    head->red_sum += sample->ppg_red_raw;
    head->ir_sum += sample->ppg_ir_raw;
    head->red_square_sum +=
        (uint64_t)sample->ppg_red_raw * sample->ppg_red_raw;
    head->ir_square_sum +=
        (uint64_t)sample->ppg_ir_raw * sample->ppg_ir_raw;
    if ((sample->ppg_red_raw <= 100U) || (sample->ppg_red_raw >= 65400U) ||
        (sample->ppg_ir_raw <= 100U) || (sample->ppg_ir_raw >= 65400U)) {
        if (head->clipped_samples != UINT16_MAX) ++head->clipped_samples;
    }
    ++head->window_samples;
    if (head->window_samples >= PPG_WINDOW_SAMPLES) {
        finish_window(head, config, sqi);
    }
}

static void publish_result(const ppg_vitals_head_state_t *head,
                           head_sample_t *sample)
{
    sample->pulse_bpm_x10 = head->pulse_bpm_x10;
    sample->spo2_percent_x10 = head->spo2_percent_x10;
    sample->perfusion_q15 = head->perfusion_q15;
    sample->vital_flags =
        (uint16_t)((sample->vital_flags & APP_VITAL_PULSE_PRESSURE_VALID) |
                   head->result_flags);
    sample->ppg_waveform_u8 = head->waveform_u8;
}

void ppg_vitals_init(ppg_vitals_state_t *state)
{
    if (state != NULL) {
        head_id_t head;
        for (head = HEAD_CUN; head < HEAD_COUNT;
             head = (head_id_t)(head + 1)) {
            reset_head(&state->head[head]);
        }
    }
}

void ppg_vitals_process(ppg_vitals_state_t *state, acquisition_frame_t *frame,
                        const app_config_t *config)
{
    head_id_t head_id;

    if ((state == NULL) || (frame == NULL) || (config == NULL)) return;
    for (head_id = HEAD_CUN; head_id < HEAD_COUNT;
         head_id = (head_id_t)(head_id + 1)) {
        ppg_vitals_head_state_t *head = &state->head[head_id];
        head_sample_t *sample = &frame->head[head_id];
        bool invalid =
            ((sample->quality_flags &
              (APP_SAMPLE_PPG_OVERFLOW | APP_SAMPLE_ARTIFACT)) != 0U) ||
            ppg_sensor_error(sample->quality_flags);

        if (invalid) {
            reset_head(head);
        } else if ((sample->quality_flags & APP_SAMPLE_PPG_VALID) != 0U) {
            uint8_t batch_count = frame->ppg_batch_count[head_id];

            if (batch_count > APP_PPG_BATCH_CAPACITY) {
                reset_head(head);
            } else if (batch_count != 0U) {
                uint8_t batch_index;

                /* Preserve every FIFO sample in sequence order.  The public
                 * head sample remains the newest value for UI/protocol use. */
                for (batch_index = 0U; batch_index < batch_count;
                     ++batch_index) {
                    const app_ppg_fifo_sample_t *fifo_sample =
                        &frame->ppg_batch[head_id][batch_index];
                    head_sample_t algorithm_sample;

                    (void)memset(&algorithm_sample, 0,
                                 sizeof(algorithm_sample));
                    algorithm_sample.ppg_red_raw = fifo_sample->red_raw;
                    algorithm_sample.ppg_ir_raw = fifo_sample->ir_raw;
                    algorithm_sample.ppg_sequence = fifo_sample->sequence;
                    process_sample(head, &algorithm_sample,
                                   &config->head[head_id],
                                   frame->sqi[head_id]);
                }
            } else {
                /* Compatibility path for callers that publish one sample. */
                process_sample(head, sample, &config->head[head_id],
                               frame->sqi[head_id]);
            }
        } else if (++head->missing_frames > PPG_MAX_MISSING_FRAMES) {
            reset_head(head);
        }
        publish_result(head, sample);
    }
}
