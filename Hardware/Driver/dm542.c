#include "dm542.h"

#include <string.h>

static app_status_t set_enabled(dm542_axis_t *axis, bool enabled)
{
    bool pin_high = enabled ? !axis->config.enable_active_low
                            : axis->config.enable_active_low;
    return bsp_axis_write_enable(axis->axis, pin_high);
}

app_status_t dm542_init(dm542_axis_t *axis, head_id_t id,
                        const app_axis_config_t *config)
{
    if ((axis == NULL) || (config == NULL) || (id >= HEAD_COUNT)) {
        return APP_EINVAL;
    }
    (void)memset(axis, 0, sizeof(*axis));
    axis->axis = id;
    axis->config = *config;
    bsp_axis_stop_pwm(id);

    if (!config->parameters_valid) {
        axis->state = DM542_DISABLED;
        return APP_ENOTREADY;
    }
    if (set_enabled(axis, false) != APP_OK) {
        axis->state = DM542_FAULT;
        return APP_EIO;
    }
    if ((config->step_high_us == 0U) || (config->step_period_us < 2U) ||
        (config->step_high_us >= config->step_period_us) ||
        (config->max_step_rate_hz == 0U) ||
        (config->direction_setup_us < 5U) ||
        (config->enable_setup_ms == 0U)) {
        axis->state = DM542_FAULT;
        return APP_EINVAL;
    }
    axis->state = DM542_READY;
    return APP_OK;
}

app_status_t dm542_prepare_enable(dm542_axis_t *axis)
{
    app_status_t status;

    if ((axis == NULL) || !axis->config.parameters_valid) {
        return APP_ESAFETY;
    }
    if ((axis->state != DM542_READY) && (axis->state != DM542_STOPPED)) {
        return APP_ESTATE;
    }
    if (axis->output_enabled) return APP_OK;

    status = set_enabled(axis, true);
    if (status != APP_OK) {
        bsp_axis_stop_pwm(axis->axis);
        axis->state = DM542_FAULT;
        return status;
    }
    axis->output_enabled = true;
    axis->direction_prepared = false;
    return APP_OK;
}

app_status_t dm542_prepare_direction(dm542_axis_t *axis,
                                     bool positive_direction)
{
    bool direction_pin;
    app_status_t status;

    if ((axis == NULL) || !axis->config.parameters_valid) {
        return APP_ESAFETY;
    }
    if ((axis->state != DM542_READY) && (axis->state != DM542_STOPPED)) {
        return APP_ESTATE;
    }
    if (!axis->output_enabled) return APP_ENOTREADY;

    direction_pin = positive_direction ^ axis->config.direction_inverted;
    status = bsp_axis_write_direction(axis->axis, direction_pin);
    if (status != APP_OK) {
        (void)set_enabled(axis, false);
        bsp_axis_stop_pwm(axis->axis);
        axis->output_enabled = false;
        axis->direction_prepared = false;
        axis->state = DM542_FAULT;
        return status;
    }
    axis->direction_prepared = true;
    axis->prepared_positive_direction = positive_direction;
    return APP_OK;
}

app_status_t dm542_start(dm542_axis_t *axis, bool positive_direction,
                         uint32_t step_rate_hz)
{
    uint32_t period_us;
    app_status_t status;

    if ((axis == NULL) || !axis->config.parameters_valid) {
        return APP_ESAFETY;
    }
    if ((axis->state != DM542_READY) && (axis->state != DM542_STOPPED)) {
        return APP_ESTATE;
    }
    if (!axis->output_enabled || !axis->direction_prepared ||
        (axis->prepared_positive_direction != positive_direction)) {
        return APP_ENOTREADY;
    }
    if ((step_rate_hz == 0U) || (step_rate_hz > axis->config.max_step_rate_hz)) {
        return APP_EINVAL;
    }
    period_us = 1000000U / step_rate_hz;
    if ((period_us < 2U) || (axis->config.step_high_us >= period_us)) {
        return APP_EINVAL;
    }

    status = bsp_axis_start_pwm(axis->axis, period_us,
                                axis->config.step_high_us);
    if (status != APP_OK) {
        (void)set_enabled(axis, false);
        bsp_axis_stop_pwm(axis->axis);
        axis->output_enabled = false;
        axis->direction_prepared = false;
        axis->state = DM542_FAULT;
        return status;
    }
    axis->state = DM542_RUNNING;
    return APP_OK;
}

void dm542_stop(dm542_axis_t *axis, bool disable_output)
{
    if (axis == NULL) {
        return;
    }
    if (axis->config.parameters_valid && disable_output) {
        (void)set_enabled(axis, false);
        bsp_axis_stop_pwm(axis->axis);
        axis->output_enabled = false;
        axis->direction_prepared = false;
        axis->state = DM542_DISABLED;
    } else {
        bsp_axis_stop_pwm(axis->axis);
        if (axis->state == DM542_FAULT) {
            return;
        }
        axis->state = DM542_STOPPED;
    }
}

void dm542_emergency_stop(dm542_axis_t axis[HEAD_COUNT])
{
    head_id_t id;
    if (axis == NULL) {
        bsp_axis_stop_all();
        return;
    }
    for (id = HEAD_CUN; id < HEAD_COUNT; id = (head_id_t)(id + 1)) {
        if (axis[id].config.parameters_valid) {
            (void)set_enabled(&axis[id], false);
        }
        axis[id].output_enabled = false;
        axis[id].direction_prepared = false;
        axis[id].state = DM542_FAULT;
    }
    bsp_axis_stop_all();
}
