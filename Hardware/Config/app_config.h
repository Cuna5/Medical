#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "app_types.h"

#define APP_CONFIG_MAGIC        UINT32_C(0x4D454431)
#define APP_CONFIG_VERSION      UINT16_C(0x0101)
#define APP_ACQUISITION_HZ      UINT32_C(200)
#define APP_IMU_HZ              UINT32_C(100)
#define APP_UART_DECIMATION     UINT32_C(10)

typedef struct {
    uint8_t ms5837_osr_code;
    uint16_t ms5837_temperature_period_ticks;
    uint8_t max30100_spo2_config;
    uint8_t max30100_led_config;
} app_head_config_t;

typedef struct {
    bool parameters_valid;
    bool enable_active_low;
    bool direction_inverted;
    uint32_t step_high_us;
    uint32_t step_period_us;
    uint32_t max_step_rate_hz;
} app_axis_config_t;

typedef struct {
    bool parameters_valid;
    uint16_t adc_reference_mv;
    uint32_t divider_top_ohm;
    uint32_t divider_bottom_ohm;
    uint16_t low_voltage_mv;
    uint16_t undervoltage_mv;
    uint16_t hysteresis_mv;
} app_battery_config_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t length;
    app_head_config_t head[HEAD_COUNT];
    app_axis_config_t axis[HEAD_COUNT];
    app_battery_config_t battery;
    uint32_t imu_accel_artifact_threshold_raw;
    uint32_t imu_gyro_artifact_threshold_raw;
    uint16_t crc16;
} app_config_t;

void app_config_load_safe_defaults(app_config_t *config);
bool app_config_is_valid(const app_config_t *config);

#endif
