#include "app_config.h"

#include <stddef.h>
#include <string.h>

#include "app_crc.h"

static uint16_t config_crc(const app_config_t *config)
{
    return app_crc16_ccitt_false((const uint8_t *)config,
                                 offsetof(app_config_t, crc16));
}

void app_config_load_safe_defaults(app_config_t *config)
{
    size_t index;

    if (config == NULL) {
        return;
    }

    (void)memset(config, 0, sizeof(*config));
    config->magic = APP_CONFIG_MAGIC;
    config->version = APP_CONFIG_VERSION;
    config->length = (uint16_t)sizeof(*config);

    for (index = 0U; index < HEAD_COUNT; ++index) {
        /* MS5837 OSR 2048 command suffix; one temperature conversion per second. */
        config->head[index].ms5837_osr_code = 0x06U;
        config->head[index].ms5837_temperature_period_ticks = 200U;
        /* 200 Hz, 1600 us LED pulse, high-resolution mode; conservative LED current. */
        config->head[index].max30100_spo2_config = 0x4FU;
        config->head[index].max30100_led_config = 0x33U;

        /* Mechanical/electrical parameters are not confirmed: motion stays disabled. */
        config->axis[index].parameters_valid = false;
    }

    /* Divider, VDDA and protection thresholds must come from board validation. */
    config->battery.parameters_valid = false;

    /* Raw-domain starting thresholds; board tests must tune these values. */
    config->imu_accel_artifact_threshold_raw = 4096U;
    config->imu_gyro_artifact_threshold_raw = 2048U;
    config->crc16 = config_crc(config);
}

bool app_config_is_valid(const app_config_t *config)
{
    uint64_t divider_total;

    if (config == NULL) {
        return false;
    }
    if ((config->magic != APP_CONFIG_MAGIC) ||
        (config->version != APP_CONFIG_VERSION) ||
        (config->length != sizeof(*config))) {
        return false;
    }
    if (config->battery.parameters_valid) {
        divider_total = (uint64_t)config->battery.divider_top_ohm +
                        config->battery.divider_bottom_ohm;
        if ((config->battery.adc_reference_mv < 1800U) ||
            (config->battery.adc_reference_mv > 3600U) ||
            (config->battery.divider_top_ohm == 0U) ||
            (config->battery.divider_bottom_ohm == 0U) ||
            (divider_total > UINT32_MAX) ||
            (config->battery.undervoltage_mv == 0U) ||
            (config->battery.low_voltage_mv <=
             config->battery.undervoltage_mv)) {
            return false;
        }
    }
    return config->crc16 == config_crc(config);
}
