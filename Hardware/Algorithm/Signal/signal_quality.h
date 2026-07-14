#ifndef SIGNAL_QUALITY_H
#define SIGNAL_QUALITY_H

#include "app_config.h"

typedef struct {
    uint32_t ir_dc;
    uint32_t ir_ac;
    uint32_t valid_samples;
    uint16_t pi_q15;
    uint16_t sqi;
} head_quality_state_t;

typedef struct {
    head_quality_state_t head[HEAD_COUNT];
    bool artifact;
} signal_quality_t;

void signal_quality_init(signal_quality_t *state);
void signal_quality_process(signal_quality_t *state, acquisition_frame_t *frame,
                            const app_config_t *config);

#endif
