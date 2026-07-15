#include "battery_adc.h"

#include <string.h>

static bool deadline_elapsed(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static battery_level_t classify_initial(const app_battery_config_t *config,
                                        uint32_t battery_mv)
{
    if (battery_mv <= config->undervoltage_mv) {
        return BATTERY_LEVEL_UNDERVOLTAGE;
    }
    if (battery_mv <= config->low_voltage_mv) {
        return BATTERY_LEVEL_LOW;
    }
    return BATTERY_LEVEL_NORMAL;
}

static battery_level_t classify_with_hysteresis(const app_battery_config_t *config,
                                                battery_level_t previous,
                                                uint32_t battery_mv)
{
    uint32_t low_release = (uint32_t)config->low_voltage_mv + config->hysteresis_mv;
    uint32_t under_release = (uint32_t)config->undervoltage_mv + config->hysteresis_mv;

    switch (previous) {
    case BATTERY_LEVEL_UNDERVOLTAGE:
        if (battery_mv < under_release) return BATTERY_LEVEL_UNDERVOLTAGE;
        return (battery_mv <= config->low_voltage_mv)
            ? BATTERY_LEVEL_LOW : BATTERY_LEVEL_NORMAL;
    case BATTERY_LEVEL_LOW:
        if (battery_mv <= config->undervoltage_mv) return BATTERY_LEVEL_UNDERVOLTAGE;
        return (battery_mv >= low_release) ? BATTERY_LEVEL_NORMAL : BATTERY_LEVEL_LOW;
    case BATTERY_LEVEL_NORMAL:
        if (battery_mv <= config->undervoltage_mv) return BATTERY_LEVEL_UNDERVOLTAGE;
        return (battery_mv <= config->low_voltage_mv)
            ? BATTERY_LEVEL_LOW : BATTERY_LEVEL_NORMAL;
    default:
        return classify_initial(config, battery_mv);
    }
}

bool battery_adc_config_valid(const app_battery_config_t *config)
{
    uint64_t divider_total;

    if ((config == NULL) || !config->parameters_valid ||
        (config->adc_reference_mv < 1800U) ||
        (config->adc_reference_mv > 3600U) ||
        (config->divider_top_ohm == 0U) ||
        (config->divider_bottom_ohm == 0U) ||
        (config->undervoltage_mv == 0U) ||
        (config->low_voltage_mv <= config->undervoltage_mv)) {
        return false;
    }
    divider_total = (uint64_t)config->divider_top_ohm + config->divider_bottom_ohm;
    return divider_total <= UINT32_MAX;
}

app_status_t battery_adc_convert_raw(const app_battery_config_t *config,
                                     uint32_t raw, uint32_t *adc_pin_mv,
                                     uint32_t *battery_mv)
{
    uint64_t pin_mv;
    uint64_t divided_mv;
    uint64_t divider_total;

    if (!battery_adc_config_valid(config) || (raw > BATTERY_ADC_FULL_SCALE) ||
        (adc_pin_mv == NULL) || (battery_mv == NULL)) {
        return APP_EINVAL;
    }
    pin_mv = ((uint64_t)raw * config->adc_reference_mv +
              (BATTERY_ADC_FULL_SCALE / 2U)) / BATTERY_ADC_FULL_SCALE;
    divider_total = (uint64_t)config->divider_top_ohm + config->divider_bottom_ohm;
    divided_mv = (pin_mv * divider_total + (config->divider_bottom_ohm / 2U)) /
                 config->divider_bottom_ohm;
    if ((pin_mv > UINT32_MAX) || (divided_mv > UINT32_MAX)) {
        return APP_EOVERFLOW;
    }
    *adc_pin_mv = (uint32_t)pin_mv;
    *battery_mv = (uint32_t)divided_mv;
    return APP_OK;
}

app_status_t battery_adc_init(battery_adc_t *device,
                              const app_adc_channel_t *channel,
                              const app_battery_config_t *config)
{
    app_status_t status;

    if ((device == NULL) || (channel == NULL) || (config == NULL) ||
        (channel->calibrate == NULL) || (channel->start == NULL) ||
        (channel->read_ready == NULL) || (channel->stop == NULL) ||
        (channel->tick_ms == NULL)) {
        return APP_EINVAL;
    }
    (void)memset(device, 0, sizeof(*device));
    device->channel = channel;
    device->config = *config;
    if (!battery_adc_config_valid(config)) {
        return APP_ENOTREADY;
    }
    status = channel->calibrate(channel->context);
    if (status != APP_OK) {
        device->state = BATTERY_ADC_ERROR;
        return status;
    }
    device->state = BATTERY_ADC_READY;
    return APP_OK;
}

app_status_t battery_adc_start(battery_adc_t *device)
{
    app_status_t status;

    if (device == NULL) return APP_EINVAL;
    if (device->state != BATTERY_ADC_READY) {
        return (device->state == BATTERY_ADC_CONVERTING) ? APP_EBUSY : APP_ENOTREADY;
    }
    device->sample.valid = false;
    status = device->channel->start(device->channel->context);
    if (status != APP_OK) {
        ++device->conversion_errors;
        device->state = BATTERY_ADC_ERROR;
        return status;
    }
    device->conversion_deadline_ms =
        device->channel->tick_ms(device->channel->context) +
        BATTERY_ADC_CONVERSION_TIMEOUT_MS;
    device->state = BATTERY_ADC_CONVERTING;
    return APP_OK;
}

app_status_t battery_adc_poll(battery_adc_t *device)
{
    uint32_t raw;
    uint32_t pin_mv;
    uint32_t battery_mv;
    app_status_t status;

    if (device == NULL) return APP_EINVAL;
    if (device->state != BATTERY_ADC_CONVERTING) return APP_ESTATE;
    status = device->channel->read_ready(device->channel->context, &raw);
    if (status == APP_EBUSY) {
        if (!deadline_elapsed(device->channel->tick_ms(device->channel->context),
                              device->conversion_deadline_ms)) {
            return APP_EBUSY;
        }
        device->channel->stop(device->channel->context);
        ++device->conversion_errors;
        device->sample.valid = false;
        device->state = BATTERY_ADC_ERROR;
        return APP_ETIMEOUT;
    }
    device->channel->stop(device->channel->context);
    if (status != APP_OK) {
        ++device->conversion_errors;
        device->sample.valid = false;
        device->state = BATTERY_ADC_ERROR;
        return status;
    }
    status = battery_adc_convert_raw(&device->config, raw, &pin_mv, &battery_mv);
    if (status != APP_OK) {
        ++device->conversion_errors;
        device->sample.valid = false;
        device->state = BATTERY_ADC_ERROR;
        return status;
    }

    device->sample.raw = raw;
    device->sample.adc_pin_mv = pin_mv;
    device->sample.battery_mv = battery_mv;
    device->sample.level = classify_with_hysteresis(&device->config,
                                                    device->sample.level,
                                                    battery_mv);
    ++device->sample.sequence;
    device->sample.valid = true;
    device->state = BATTERY_ADC_READY;
    return APP_OK;
}

const battery_adc_sample_t *battery_adc_sample(const battery_adc_t *device)
{
    return (device != NULL) ? &device->sample : NULL;
}
