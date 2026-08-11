#ifndef BOARD_FUNCTION_TEST_H
#define BOARD_FUNCTION_TEST_H

#include "battery_adc.h"
#include "dm542.h"
#include "icm42605.h"
#include "max30100.h"
#include "ms5837.h"
#include "w25q32.h"

#define BOARD_BATTERY_TEST_MAX_SAMPLES 1024U
#define BOARD_SENSOR_TEST_MAX_SAMPLES  1024U
#define BOARD_SENSOR_TEST_MAX_TIMEOUT_MS 60000U
#define BOARD_IMU_TEST_INTERVAL_US     UINT64_C(10000)

typedef enum {
    BOARD_TEST_IDLE = 0,
    BOARD_TEST_RUNNING,
    BOARD_TEST_COMPLETE,
    BOARD_TEST_ABORTED,
    BOARD_TEST_ERROR
} board_test_state_t;

typedef enum {
    BOARD_FLASH_UNKNOWN = 0,
    BOARD_FLASH_W25Q32
} board_flash_model_t;

typedef struct {
    board_flash_model_t model;
    uint32_t jedec_id;
    uint32_t capacity_bytes;
    uint32_t io_errors;
    app_status_t status;
    bool current_driver_supported;
} board_flash_probe_report_t;

typedef struct {
    board_test_state_t state;
    app_status_t status;
    uint32_t raw;
    uint32_t started_ms;
    uint32_t finished_ms;
    bool valid;
} board_adc_raw_report_t;

typedef struct {
    const app_adc_channel_t *channel;
    uint32_t deadline_ms;
    board_adc_raw_report_t report;
} board_adc_raw_test_t;

typedef struct {
    board_test_state_t state;
    app_status_t status;
    uint32_t target_samples;
    uint32_t samples_ok;
    uint32_t saturation_count;
    uint32_t level_transitions;
    uint32_t raw_min;
    uint32_t raw_max;
    uint32_t raw_average;
    uint32_t battery_mv_min;
    uint32_t battery_mv_max;
    uint32_t battery_mv_average;
    uint32_t started_ms;
    uint32_t finished_ms;
    battery_adc_sample_t latest;
} board_battery_report_t;

typedef struct {
    battery_adc_t device;
    uint64_t raw_sum;
    uint64_t battery_mv_sum;
    board_battery_report_t report;
} board_battery_test_t;

typedef struct {
    board_test_state_t state;
    app_status_t status;
    head_id_t head;
    uint32_t target_samples;
    uint32_t samples_ok;
    uint32_t pressure_raw_min;
    uint32_t pressure_raw_max;
    uint32_t pressure_raw_average;
    int32_t pressure_pa_min;
    int32_t pressure_pa_max;
    int32_t pressure_pa_average;
    int32_t temperature_centi_c_min;
    int32_t temperature_centi_c_max;
    int32_t temperature_centi_c_average;
    uint32_t io_errors;
    uint64_t started_us;
    uint64_t finished_us;
    bool prom_crc_valid;
    ms5837_sample_t latest;
} board_pressure_report_t;

typedef struct {
    ms5837_t device;
    uint64_t deadline_us;
    uint64_t pressure_raw_sum;
    int64_t pressure_pa_sum;
    int64_t temperature_sum;
    board_pressure_report_t report;
} board_pressure_test_t;

typedef struct {
    board_test_state_t state;
    app_status_t status;
    head_id_t head;
    uint32_t target_samples;
    uint32_t samples_ok;
    uint32_t zero_sample_count;
    uint32_t saturation_count;
    uint16_t red_min;
    uint16_t red_max;
    uint32_t red_average;
    uint16_t ir_min;
    uint16_t ir_max;
    uint32_t ir_average;
    uint32_t fifo_overflows;
    uint32_t samples_dropped;
    uint32_t io_errors;
    uint64_t started_us;
    uint64_t finished_us;
    max30100_sample_t latest;
} board_ppg_report_t;

typedef struct {
    max30100_t device;
    uint64_t deadline_us;
    uint64_t red_sum;
    uint64_t ir_sum;
    board_ppg_report_t report;
} board_ppg_test_t;

typedef struct {
    board_test_state_t state;
    app_status_t status;
    uint32_t target_samples;
    uint32_t samples_ok;
    uint32_t all_zero_count;
    uint32_t saturation_count;
    int16_t accel_min[3];
    int16_t accel_max[3];
    int32_t accel_average[3];
    int16_t gyro_min[3];
    int16_t gyro_max[3];
    int32_t gyro_average[3];
    uint32_t io_errors;
    uint64_t started_us;
    uint64_t finished_us;
    icm42605_sample_t latest;
} board_imu_report_t;

typedef struct {
    icm42605_t device;
    uint64_t deadline_us;
    uint64_t next_read_us;
    int64_t accel_sum[3];
    int64_t gyro_sum[3];
    board_imu_report_t report;
} board_imu_test_t;

typedef struct {
    board_test_state_t state;
    app_status_t status;
    head_id_t axis;
    bool configuration_valid;
    bool step_output_stopped;
    bool direction_written;
    bool driver_output_disabled;
} board_motor_report_t;

typedef struct {
    dm542_axis_t device;
    board_motor_report_t report;
} board_motor_test_t;

/* Read-only JEDEC probe. Does not reset, erase or program the Flash. */
app_status_t board_flash_probe(const app_qspi_bus_t *bus,
                               board_flash_probe_report_t *report);

/*
 * Manual, non-ISR ADC test. Call begin once, then poll from a low-priority
 * task until it returns APP_OK or an error. The ADC must have no other owner.
 */
app_status_t board_adc_raw_test_begin(board_adc_raw_test_t *test,
                                      const app_adc_channel_t *channel);
app_status_t board_adc_raw_test_poll(board_adc_raw_test_t *test);

/*
 * Uses confirmed divider/VDDA/threshold configuration and gathers 1..1024
 * samples without blocking between conversions. Invalid safe defaults return
 * APP_ENOTREADY without touching ADC hardware.
 */
app_status_t board_battery_test_begin(board_battery_test_t *test,
                                      const app_adc_channel_t *channel,
                                      const app_battery_config_t *config,
                                      uint32_t target_samples);
app_status_t board_battery_test_poll(board_battery_test_t *test);

/*
 * Sensor begin functions perform the driver's short blocking reset/configure
 * sequence. Run them only before normal tasks start or in an exclusive board
 * diagnostic mode after bsp_runtime_start(). The poll phase is non-blocking;
 * never run these tests concurrently with AcquisitionTask.
 *
 * Contact-pressure test for one of the three MS5837 sensors. It performs one
 * temperature conversion, then gathers pressure samples.
 */
app_status_t board_pressure_test_begin(board_pressure_test_t *test,
                                       head_id_t head,
                                       const app_i2c_bus_t *bus,
                                       uint8_t osr_code,
                                       uint32_t target_samples,
                                       uint32_t timeout_ms);
app_status_t board_pressure_test_poll(board_pressure_test_t *test);

/*
 * MAX30100 optical PPG test (red + infrared). This is not an ECG test.
 * The caller must give the test exclusive ownership of the selected head I2C.
 */
app_status_t board_ppg_test_begin(board_ppg_test_t *test,
                                  head_id_t head,
                                  const app_i2c_bus_t *bus,
                                  uint8_t spo2_config,
                                  uint8_t led_config,
                                  uint32_t target_samples,
                                  uint32_t timeout_ms);
app_status_t board_ppg_test_poll(board_ppg_test_t *test);

/* Single-ICM42605 sample statistics; poll no faster than the internal 100 Hz gate. */
app_status_t board_imu_test_begin(board_imu_test_t *test,
                                  const app_spi_device_t *spi,
                                  uint32_t target_samples,
                                  uint32_t timeout_ms);
app_status_t board_imu_test_poll(board_imu_test_t *test);

/*
 * Safe DM542 interface check: validates one confirmed axis configuration,
 * stops STEP and drives EN to the disabled state. It never starts PWM or
 * claims that physical motion/direction/position has been verified. Run it
 * only in board diagnostic mode while MotionTask is stopped; it forcibly
 * stops the selected axis before checking DIR and EN.
 */
app_status_t board_motor_interface_test(board_motor_test_t *test,
                                        head_id_t axis,
                                        const app_axis_config_t *config,
                                        bool positive_direction);
void board_motor_test_abort(board_motor_test_t *test);

#endif
