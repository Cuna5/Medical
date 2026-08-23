#ifndef DM542_H
#define DM542_H

#include "app_config.h"
#include "bsp_bindings.h"

typedef enum {
    DM542_UNINITIALIZED = 0,
    DM542_DISABLED,
    DM542_READY,
    DM542_RUNNING,
    DM542_STOPPED,
    DM542_FAULT
} dm542_state_t;

typedef struct {
    head_id_t axis;
    app_axis_config_t config;
    dm542_state_t state;
    int32_t position_steps;
    bool output_enabled;
    bool direction_prepared;
    bool prepared_positive_direction;
} dm542_axis_t;

app_status_t dm542_init(dm542_axis_t *axis, head_id_t id,
                        const app_axis_config_t *config);
app_status_t dm542_prepare_enable(dm542_axis_t *axis);
app_status_t dm542_prepare_direction(dm542_axis_t *axis,
                                     bool positive_direction);
app_status_t dm542_start(dm542_axis_t *axis, bool positive_direction,
                         uint32_t step_rate_hz);
void dm542_stop(dm542_axis_t *axis, bool disable_output);
void dm542_emergency_stop(dm542_axis_t axis[HEAD_COUNT]);

#endif
