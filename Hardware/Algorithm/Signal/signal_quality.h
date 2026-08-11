#ifndef SIGNAL_QUALITY_H
#define SIGNAL_QUALITY_H

#include "app_config.h"

typedef struct {
    uint32_t ir_dc;
    uint32_t ir_ac;
    uint32_t valid_samples;
    int64_t pressure_dc_q8;
    int32_t pressure_min_ac_pa;
    int32_t pressure_max_ac_pa;
    uint16_t pressure_window_samples;
    uint16_t pulse_pressure_pa;
    uint16_t pi_q15;
    uint16_t sqi;
    bool pressure_initialized;
} head_quality_state_t;

typedef struct {
    head_quality_state_t head[HEAD_COUNT];
    uint16_t artifact_hold_samples;
    bool artifact;
} signal_quality_t;

void signal_quality_init(signal_quality_t *state);
void signal_quality_process(signal_quality_t *state, acquisition_frame_t *frame,
                            const app_config_t *config);

#endif
