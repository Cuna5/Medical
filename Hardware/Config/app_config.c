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
        /*
         * Generic ratio-of-ratios starting curve.  It produces an explicitly
         * uncalibrated estimate until each finished optical head is validated
         * against a reference pulse oximeter and spo2_calibrated is set.
         */
        config->head[index].spo2_calibrated = false;
        config->head[index].spo2_cal_a_q12 = APP_SPO2_DEFAULT_A_Q12;
        config->head[index].spo2_cal_b_q12 = APP_SPO2_DEFAULT_B_Q12;
        config->head[index].spo2_cal_c_q12 = APP_SPO2_DEFAULT_C_Q12;

        /*
         * Manual jog uses 500 Hz with a 50 percent duty cycle.  The ENA
         * polarity below assumes the designed inverting ULN/open-collector
         * interface: MCU low releases ENA for motion and MCU high asserts the
         * driver's offline input.  A direct GPIO-to-ENA connection has the
         * opposite electrical behavior and is not supported by this default.
         * The setup delays must be checked against the fitted driver.
         */
        config->axis[index].parameters_valid = true;
        config->axis[index].enable_active_low = true;
        /* Bench calibration: only the CUN axis is mechanically reversed. */
        config->axis[index].direction_inverted = (index != HEAD_CUN);
        config->axis[index].step_high_us = APP_FUNCTION_PWM_HIGH_US;
        config->axis[index].step_period_us = APP_FUNCTION_PWM_PERIOD_US;
        config->axis[index].max_step_rate_hz = APP_FUNCTION_STEP_RATE_HZ;
        config->axis[index].direction_setup_us =
            APP_DM542_DIRECTION_SETUP_US;
        config->axis[index].enable_setup_ms = APP_DM542_ENABLE_SETUP_MS;
    }

    /* Divider, VDDA and protection thresholds must come from board validation. */
    config->battery.parameters_valid = false;

    /*
     * Raw-domain bench starting thresholds for ±16 g and ±2000 dps:
     * 1024 counts is about 0.5 g of norm deviation and 512 counts is about
     * 31 dps.  Finished hardware still requires motion/static data tuning.
     */
    config->imu_accel_artifact_threshold_raw = 1024U;
    config->imu_gyro_artifact_threshold_raw = 512U;
    config->crc16 = config_crc(config);
}

bool app_config_is_valid(const app_config_t *config)
{
    uint64_t divider_total;
    size_t index;

    if (config == NULL) {
        return false;
    }
    if ((config->magic != APP_CONFIG_MAGIC) ||
        (config->version != APP_CONFIG_VERSION) ||
        (config->length != sizeof(*config))) {
        return false;
    }
    for (index = 0U; index < HEAD_COUNT; ++index) {
        const app_head_config_t *head = &config->head[index];
        const app_axis_config_t *axis = &config->axis[index];
        if ((head->spo2_cal_a_q12 < -(INT32_C(150) << APP_SPO2_COEFFICIENT_Q)) ||
            (head->spo2_cal_a_q12 > (INT32_C(150) << APP_SPO2_COEFFICIENT_Q)) ||
            (head->spo2_cal_b_q12 < -(INT32_C(250) << APP_SPO2_COEFFICIENT_Q)) ||
            (head->spo2_cal_b_q12 > (INT32_C(250) << APP_SPO2_COEFFICIENT_Q)) ||
            (head->spo2_cal_c_q12 < 0) ||
            (head->spo2_cal_c_q12 > (INT32_C(150) << APP_SPO2_COEFFICIENT_Q))) {
            return false;
        }
        if (axis->parameters_valid &&
            ((axis->step_period_us < 2U) ||
             (axis->step_period_us > 65536U) ||
             (axis->step_high_us == 0U) ||
             (axis->step_high_us >= axis->step_period_us) ||
             (axis->max_step_rate_hz == 0U) ||
             (axis->direction_setup_us < 5U) ||
             (axis->direction_setup_us > UINT32_C(1000000)) ||
             (axis->enable_setup_ms == 0U) ||
             (axis->enable_setup_ms > UINT32_C(10000)) ||
             (axis->max_step_rate_hz >
              (UINT32_C(1000000) / (axis->step_high_us + 1U))))) {
            return false;
        }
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
