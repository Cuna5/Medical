#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "app_types.h"

#define APP_CONFIG_MAGIC        UINT32_C(0x4D454431)
#define APP_CONFIG_VERSION      UINT16_C(0x0102)
#define APP_ACQUISITION_HZ      UINT32_C(200)
#define APP_IMU_HZ              UINT32_C(100)
#define APP_UART_DECIMATION     UINT32_C(10)
#define APP_TJC_WAVEFORM_PERIOD_MS UINT32_C(20)
#define APP_TJC_UPDATE_PERIOD_MS UINT32_C(200)
#define APP_TJC_WRITE_TIMEOUT_MS UINT32_C(200)
#define APP_TJC_BOOT_BAUD        UINT32_C(9600)
#define APP_TJC_RUNTIME_BAUD     UINT32_C(115200)
#define APP_TJC_PAGE_NAME        "page0"
#define APP_TJC_WAVEFORM_ID      1U
#define APP_TJC_WAVEFORM_CHANNEL 0U
#define APP_TJC_SPO2_COMPONENT   "page0.x0"
#define APP_TJC_PULSE_PRESSURE_COMPONENT "page0.n0"
#define APP_TJC_ARTIFACT_COMPONENT "page0.t_art"
#define APP_SPO2_COEFFICIENT_Q   12
#define APP_SPO2_DEFAULT_A_Q12   (-INT32_C(184566))
#define APP_SPO2_DEFAULT_B_Q12   INT32_C(124330)
#define APP_SPO2_DEFAULT_C_Q12   INT32_C(388485)
#define APP_FUNCTION_PWM_PERIOD_US UINT32_C(2000)
#define APP_FUNCTION_PWM_HIGH_US   (APP_FUNCTION_PWM_PERIOD_US / UINT32_C(2))
#define APP_FUNCTION_STEP_RATE_HZ  \
    (UINT32_C(1000000) / APP_FUNCTION_PWM_PERIOD_US)

typedef struct {
    uint8_t ms5837_osr_code;
    uint16_t ms5837_temperature_period_ticks;
    uint8_t max30100_spo2_config;
    uint8_t max30100_led_config;
    bool spo2_calibrated;
    int32_t spo2_cal_a_q12;
    int32_t spo2_cal_b_q12;
    int32_t spo2_cal_c_q12;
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
