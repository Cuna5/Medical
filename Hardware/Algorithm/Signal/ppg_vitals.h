#ifndef PPG_VITALS_H
#define PPG_VITALS_H

#include "app_config.h"

#define PPG_VITALS_INTERVAL_HISTORY 5U

typedef struct {
    uint64_t red_sum;
    uint64_t ir_sum;
    uint64_t red_square_sum;
    uint64_t ir_square_sum;
    int64_t ir_dc_q8;
    int32_t ir_filtered_q8;
    int32_t previous_filtered[2];
    uint32_t envelope;
    uint32_t window_samples;
    uint32_t warmup_samples;
    uint32_t last_sequence;
    uint32_t last_peak_sequence;
    uint16_t intervals[PPG_VITALS_INTERVAL_HISTORY];
    uint16_t pulse_bpm_x10;
    uint16_t spo2_percent_x10;
    uint16_t perfusion_q15;
    uint16_t result_flags;
    uint8_t waveform_u8;
    uint16_t clipped_samples;
    uint16_t missing_frames;
    uint8_t interval_count;
    uint8_t interval_next;
    bool sequence_valid;
    bool peak_valid;
} ppg_vitals_head_state_t;

typedef struct {
    ppg_vitals_head_state_t head[HEAD_COUNT];
} ppg_vitals_state_t;

void ppg_vitals_init(ppg_vitals_state_t *state);
void ppg_vitals_process(ppg_vitals_state_t *state, acquisition_frame_t *frame,
                        const app_config_t *config);

#endif
