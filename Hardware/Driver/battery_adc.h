#ifndef BATTERY_ADC_H
#define BATTERY_ADC_H

#include "app_config.h"
#include "bsp_bindings.h"

#define BATTERY_ADC_FULL_SCALE            65535U
#define BATTERY_ADC_CONVERSION_TIMEOUT_MS 10U

typedef enum {
    BATTERY_LEVEL_UNKNOWN = 0,
    BATTERY_LEVEL_NORMAL,
    BATTERY_LEVEL_LOW,
    BATTERY_LEVEL_UNDERVOLTAGE
} battery_level_t;

typedef enum {
    BATTERY_ADC_UNINITIALIZED = 0,
    BATTERY_ADC_READY,
    BATTERY_ADC_CONVERTING,
    BATTERY_ADC_ERROR
} battery_adc_state_t;

typedef struct {
    uint32_t raw;
    uint32_t adc_pin_mv;
    uint32_t battery_mv;
    uint32_t sequence;
    battery_level_t level;
    bool valid;
} battery_adc_sample_t;

typedef struct {
    const app_adc_channel_t *channel;
    app_battery_config_t config;
    battery_adc_sample_t sample;
    battery_adc_state_t state;
    uint32_t conversion_deadline_ms;
    uint32_t conversion_errors;
} battery_adc_t;

bool battery_adc_config_valid(const app_battery_config_t *config);
app_status_t battery_adc_convert_raw(const app_battery_config_t *config,
                                     uint32_t raw, uint32_t *adc_pin_mv,
                                     uint32_t *battery_mv);
app_status_t battery_adc_init(battery_adc_t *device,
                              const app_adc_channel_t *channel,
                              const app_battery_config_t *config);
app_status_t battery_adc_start(battery_adc_t *device);
app_status_t battery_adc_poll(battery_adc_t *device);
const battery_adc_sample_t *battery_adc_sample(const battery_adc_t *device);

#endif
