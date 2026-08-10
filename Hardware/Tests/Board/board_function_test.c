#include "board_function_test.h"

#include <string.h>

static bool deadline_elapsed(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

static void flash_report_decode(board_flash_probe_report_t *report)
{
    report->model = BOARD_FLASH_UNKNOWN;
    report->capacity_bytes = 0U;
    if (w25q32_jedec_id_supported(report->jedec_id)) {
        report->model = BOARD_FLASH_W25Q32;
        report->capacity_bytes = W25Q32_CAPACITY_BYTES;
    }
    report->current_driver_supported =
        w25q32_jedec_id_supported(report->jedec_id);
}

app_status_t board_flash_probe(const app_qspi_bus_t *bus,
                               board_flash_probe_report_t *report)
{
    w25q32_t device;
    app_status_t status;

    if ((bus == NULL) || (report == NULL) || (bus->command == NULL) ||
        (bus->receive == NULL)) {
        return APP_EINVAL;
    }
    (void)memset(report, 0, sizeof(*report));
    (void)memset(&device, 0, sizeof(device));
    device.bus = bus;
    status = w25q32_read_jedec_id(&device, &report->jedec_id);
    report->io_errors = device.io_errors;
    if ((status == APP_OK) &&
        ((report->jedec_id == 0U) ||
         (report->jedec_id == UINT32_C(0x00FFFFFF)))) {
        status = APP_EIO;
    }
    if (status == APP_OK) {
        flash_report_decode(report);
    }
    report->status = status;
    return status;
}

app_status_t board_adc_raw_test_begin(board_adc_raw_test_t *test,
                                      const app_adc_channel_t *channel)
{
    app_status_t status;

    if ((test == NULL) || (channel == NULL) ||
        (channel->calibrate == NULL) || (channel->start == NULL) ||
        (channel->read_ready == NULL) || (channel->stop == NULL) ||
        (channel->tick_ms == NULL)) {
        return APP_EINVAL;
    }
    (void)memset(test, 0, sizeof(*test));
    test->channel = channel;
    test->report.status = APP_ENOTREADY;
    status = channel->calibrate(channel->context);
    if (status == APP_OK) {
        status = channel->start(channel->context);
    }
    if (status != APP_OK) {
        test->report.state = BOARD_TEST_ERROR;
        test->report.status = status;
        return status;
    }
    test->report.started_ms = channel->tick_ms(channel->context);
    test->deadline_ms = test->report.started_ms +
                        BATTERY_ADC_CONVERSION_TIMEOUT_MS;
    test->report.state = BOARD_TEST_RUNNING;
    test->report.status = APP_EBUSY;
    return APP_OK;
}

app_status_t board_adc_raw_test_poll(board_adc_raw_test_t *test)
{
    uint32_t raw;
    app_status_t status;

    if ((test == NULL) || (test->channel == NULL)) {
        return APP_EINVAL;
    }
    if (test->report.state == BOARD_TEST_COMPLETE) {
        return APP_OK;
    }
    if (test->report.state != BOARD_TEST_RUNNING) {
        return APP_ESTATE;
    }
    status = test->channel->read_ready(test->channel->context, &raw);
    if (status == APP_EBUSY) {
        if (!deadline_elapsed(test->channel->tick_ms(test->channel->context),
                              test->deadline_ms)) {
            return APP_EBUSY;
        }
        status = APP_ETIMEOUT;
    }
    if ((status == APP_OK) && (raw > BATTERY_ADC_FULL_SCALE)) {
        status = APP_EIO;
    }
    if (status != APP_OK) {
        test->channel->stop(test->channel->context);
        test->report.state = BOARD_TEST_ERROR;
        test->report.status = status;
        test->report.valid = false;
        return status;
    }
    test->channel->stop(test->channel->context);
    test->report.raw = raw;
    test->report.finished_ms =
        test->channel->tick_ms(test->channel->context);
    test->report.valid = true;
    test->report.state = BOARD_TEST_COMPLETE;
    test->report.status = APP_OK;
    return APP_OK;
}

static void battery_report_add_sample(board_battery_test_t *test,
                                      const battery_adc_sample_t *sample)
{
    board_battery_report_t *report = &test->report;

    if (report->samples_ok == 0U) {
        report->raw_min = sample->raw;
        report->raw_max = sample->raw;
        report->battery_mv_min = sample->battery_mv;
        report->battery_mv_max = sample->battery_mv;
    } else {
        if (sample->raw < report->raw_min) report->raw_min = sample->raw;
        if (sample->raw > report->raw_max) report->raw_max = sample->raw;
        if (sample->battery_mv < report->battery_mv_min) {
            report->battery_mv_min = sample->battery_mv;
        }
        if (sample->battery_mv > report->battery_mv_max) {
            report->battery_mv_max = sample->battery_mv;
        }
        if (sample->level != report->latest.level) {
            ++report->level_transitions;
        }
    }
    if ((sample->raw == 0U) || (sample->raw == BATTERY_ADC_FULL_SCALE)) {
        ++report->saturation_count;
    }
    test->raw_sum += sample->raw;
    test->battery_mv_sum += sample->battery_mv;
    report->latest = *sample;
    ++report->samples_ok;
}

app_status_t board_battery_test_begin(board_battery_test_t *test,
                                      const app_adc_channel_t *channel,
                                      const app_battery_config_t *config,
                                      uint32_t target_samples)
{
    app_status_t status;

    if ((test == NULL) || (channel == NULL) || (config == NULL) ||
        (target_samples == 0U) ||
        (target_samples > BOARD_BATTERY_TEST_MAX_SAMPLES)) {
        return APP_EINVAL;
    }
    (void)memset(test, 0, sizeof(*test));
    test->report.target_samples = target_samples;
    test->report.status = APP_ENOTREADY;
    status = battery_adc_init(&test->device, channel, config);
    if (status == APP_OK) {
        status = battery_adc_start(&test->device);
    }
    if (status != APP_OK) {
        test->report.state = BOARD_TEST_ERROR;
        test->report.status = status;
        return status;
    }
    test->report.started_ms = channel->tick_ms(channel->context);
    test->report.state = BOARD_TEST_RUNNING;
    test->report.status = APP_EBUSY;
    return APP_OK;
}

app_status_t board_battery_test_poll(board_battery_test_t *test)
{
    const battery_adc_sample_t *sample;
    app_status_t status;

    if (test == NULL) {
        return APP_EINVAL;
    }
    if (test->report.state == BOARD_TEST_COMPLETE) {
        return APP_OK;
    }
    if (test->report.state != BOARD_TEST_RUNNING) {
        return APP_ESTATE;
    }
    status = battery_adc_poll(&test->device);
    if (status == APP_EBUSY) {
        return APP_EBUSY;
    }
    if (status != APP_OK) {
        test->report.state = BOARD_TEST_ERROR;
        test->report.status = status;
        return status;
    }
    sample = battery_adc_sample(&test->device);
    if ((sample == NULL) || !sample->valid) {
        test->report.state = BOARD_TEST_ERROR;
        test->report.status = APP_EIO;
        return APP_EIO;
    }
    battery_report_add_sample(test, sample);
    if (test->report.samples_ok < test->report.target_samples) {
        status = battery_adc_start(&test->device);
        if (status == APP_OK) {
            return APP_EBUSY;
        }
        test->report.state = BOARD_TEST_ERROR;
        test->report.status = status;
        return status;
    }
    test->report.raw_average =
        (uint32_t)(test->raw_sum / test->report.samples_ok);
    test->report.battery_mv_average =
        (uint32_t)(test->battery_mv_sum / test->report.samples_ok);
    test->report.finished_ms =
        test->device.channel->tick_ms(test->device.channel->context);
    test->report.state = BOARD_TEST_COMPLETE;
    test->report.status = APP_OK;
    return APP_OK;
}

static bool valid_head(head_id_t head)
{
    return (uint32_t)head < (uint32_t)HEAD_COUNT;
}

static bool valid_sensor_test_limits(uint32_t target_samples,
                                     uint32_t timeout_ms)
{
    return (target_samples != 0U) &&
           (target_samples <= BOARD_SENSOR_TEST_MAX_SAMPLES) &&
           (timeout_ms != 0U) &&
           (timeout_ms <= BOARD_SENSOR_TEST_MAX_TIMEOUT_MS);
}

static bool deadline_elapsed_us(uint64_t now_us, uint64_t deadline_us)
{
    return now_us >= deadline_us;
}

static app_status_t pressure_test_fail(board_pressure_test_t *test,
                                       app_status_t status,
                                       uint64_t now_us)
{
    test->report.io_errors = test->device.io_errors;
    test->report.finished_us = now_us;
    test->report.state = BOARD_TEST_ERROR;
    test->report.status = status;
    return status;
}

static void pressure_report_add_sample(board_pressure_test_t *test,
                                       const ms5837_sample_t *sample)
{
    board_pressure_report_t *report = &test->report;

    if (report->samples_ok == 0U) {
        report->pressure_raw_min = sample->pressure_raw;
        report->pressure_raw_max = sample->pressure_raw;
        report->pressure_pa_min = sample->pressure_pa;
        report->pressure_pa_max = sample->pressure_pa;
        report->temperature_centi_c_min = sample->temperature_centi_c;
        report->temperature_centi_c_max = sample->temperature_centi_c;
    } else {
        if (sample->pressure_raw < report->pressure_raw_min) {
            report->pressure_raw_min = sample->pressure_raw;
        }
        if (sample->pressure_raw > report->pressure_raw_max) {
            report->pressure_raw_max = sample->pressure_raw;
        }
        if (sample->pressure_pa < report->pressure_pa_min) {
            report->pressure_pa_min = sample->pressure_pa;
        }
        if (sample->pressure_pa > report->pressure_pa_max) {
            report->pressure_pa_max = sample->pressure_pa;
        }
        if (sample->temperature_centi_c < report->temperature_centi_c_min) {
            report->temperature_centi_c_min = sample->temperature_centi_c;
        }
        if (sample->temperature_centi_c > report->temperature_centi_c_max) {
            report->temperature_centi_c_max = sample->temperature_centi_c;
        }
    }
    test->pressure_raw_sum += sample->pressure_raw;
    test->pressure_pa_sum += sample->pressure_pa;
    test->temperature_sum += sample->temperature_centi_c;
    report->latest = *sample;
    ++report->samples_ok;
}

app_status_t board_pressure_test_begin(board_pressure_test_t *test,
                                       head_id_t head,
                                       const app_i2c_bus_t *bus,
                                       uint8_t osr_code,
                                       uint32_t target_samples,
                                       uint32_t timeout_ms)
{
    uint64_t now_us;
    app_status_t status;

    if ((test == NULL) || (bus == NULL) || !valid_head(head) ||
        !valid_sensor_test_limits(target_samples, timeout_ms)) {
        return APP_EINVAL;
    }
    (void)memset(test, 0, sizeof(*test));
    test->report.head = head;
    test->report.target_samples = target_samples;
    test->report.status = APP_ENOTREADY;
    status = ms5837_init(&test->device, bus, osr_code);
    now_us = bsp_time_us();
    if (status != APP_OK) {
        return pressure_test_fail(test, status, now_us);
    }
    test->report.prom_crc_valid =
        ms5837_crc4(test->device.prom) ==
        (uint8_t)(test->device.prom[0] >> 12);
    if (!test->report.prom_crc_valid) {
        return pressure_test_fail(test, APP_ECRC, now_us);
    }
    test->report.started_us = now_us;
    test->deadline_us = now_us + ((uint64_t)timeout_ms * UINT64_C(1000));
    status = ms5837_start(&test->device,
                          MS5837_CONVERSION_TEMPERATURE, now_us);
    if (status != APP_OK) {
        return pressure_test_fail(test, status, bsp_time_us());
    }
    test->report.state = BOARD_TEST_RUNNING;
    test->report.status = APP_EBUSY;
    return APP_OK;
}

app_status_t board_pressure_test_poll(board_pressure_test_t *test)
{
    const ms5837_sample_t *sample;
    ms5837_conversion_t completed;
    uint64_t now_us;
    app_status_t status;

    if (test == NULL) return APP_EINVAL;
    if (test->report.state == BOARD_TEST_COMPLETE) return APP_OK;
    if (test->report.state != BOARD_TEST_RUNNING) return APP_ESTATE;
    now_us = bsp_time_us();
    if (deadline_elapsed_us(now_us, test->deadline_us)) {
        return pressure_test_fail(test, APP_ETIMEOUT, now_us);
    }
    status = ms5837_read_ready(&test->device, now_us, &completed);
    if (status == APP_EBUSY) return APP_EBUSY;
    if (status != APP_OK) return pressure_test_fail(test, status, now_us);

    if (completed == MS5837_CONVERSION_TEMPERATURE) {
        status = ms5837_start(&test->device,
                              MS5837_CONVERSION_PRESSURE, now_us);
        return (status == APP_OK)
            ? APP_EBUSY
            : pressure_test_fail(test, status, bsp_time_us());
    }
    if (completed != MS5837_CONVERSION_PRESSURE) {
        return pressure_test_fail(test, APP_ESTATE, now_us);
    }
    sample = ms5837_sample(&test->device);
    if ((sample == NULL) || !sample->valid) {
        return pressure_test_fail(test, APP_EIO, now_us);
    }
    pressure_report_add_sample(test, sample);
    test->report.io_errors = test->device.io_errors;
    if (test->report.samples_ok >= test->report.target_samples) {
        test->report.pressure_raw_average =
            (uint32_t)(test->pressure_raw_sum / test->report.samples_ok);
        test->report.pressure_pa_average =
            (int32_t)(test->pressure_pa_sum / test->report.samples_ok);
        test->report.temperature_centi_c_average =
            (int32_t)(test->temperature_sum / test->report.samples_ok);
        test->report.finished_us = now_us;
        test->report.state = BOARD_TEST_COMPLETE;
        test->report.status = APP_OK;
        return APP_OK;
    }
    status = ms5837_start(&test->device,
                          MS5837_CONVERSION_PRESSURE, now_us);
    return (status == APP_OK)
        ? APP_EBUSY
        : pressure_test_fail(test, status, bsp_time_us());
}

static void ppg_report_update_counters(board_ppg_test_t *test)
{
    test->report.fifo_overflows = test->device.fifo_overflows;
    test->report.samples_dropped = test->device.samples_dropped;
    test->report.io_errors = test->device.io_errors;
}

static app_status_t ppg_test_fail(board_ppg_test_t *test,
                                  app_status_t status,
                                  uint64_t now_us)
{
    if (test->device.initialized) {
        (void)max30100_shutdown(&test->device);
    }
    ppg_report_update_counters(test);
    test->report.finished_us = now_us;
    test->report.state = BOARD_TEST_ERROR;
    test->report.status = status;
    return status;
}

static void ppg_report_add_sample(board_ppg_test_t *test,
                                  const max30100_sample_t *sample)
{
    board_ppg_report_t *report = &test->report;

    if (report->samples_ok == 0U) {
        report->red_min = sample->red_raw;
        report->red_max = sample->red_raw;
        report->ir_min = sample->ir_raw;
        report->ir_max = sample->ir_raw;
    } else {
        if (sample->red_raw < report->red_min) report->red_min = sample->red_raw;
        if (sample->red_raw > report->red_max) report->red_max = sample->red_raw;
        if (sample->ir_raw < report->ir_min) report->ir_min = sample->ir_raw;
        if (sample->ir_raw > report->ir_max) report->ir_max = sample->ir_raw;
    }
    if ((sample->red_raw == 0U) || (sample->ir_raw == 0U)) {
        ++report->zero_sample_count;
    }
    if ((sample->red_raw == UINT16_MAX) ||
        (sample->ir_raw == UINT16_MAX)) {
        ++report->saturation_count;
    }
    test->red_sum += sample->red_raw;
    test->ir_sum += sample->ir_raw;
    report->latest = *sample;
    ++report->samples_ok;
}

app_status_t board_ppg_test_begin(board_ppg_test_t *test,
                                  head_id_t head,
                                  const app_i2c_bus_t *bus,
                                  uint8_t spo2_config,
                                  uint8_t led_config,
                                  uint32_t target_samples,
                                  uint32_t timeout_ms)
{
    uint64_t now_us;
    app_status_t status;

    if ((test == NULL) || (bus == NULL) || !valid_head(head) ||
        !valid_sensor_test_limits(target_samples, timeout_ms)) {
        return APP_EINVAL;
    }
    (void)memset(test, 0, sizeof(*test));
    test->report.head = head;
    test->report.target_samples = target_samples;
    test->report.status = APP_ENOTREADY;
    status = max30100_init(&test->device, bus, spo2_config, led_config);
    now_us = bsp_time_us();
    if (status != APP_OK) return ppg_test_fail(test, status, now_us);
    test->report.started_us = now_us;
    test->deadline_us = now_us + ((uint64_t)timeout_ms * UINT64_C(1000));
    test->report.state = BOARD_TEST_RUNNING;
    test->report.status = APP_EBUSY;
    return APP_OK;
}

app_status_t board_ppg_test_poll(board_ppg_test_t *test)
{
    max30100_sample_t samples[MAX30100_FIFO_DEPTH];
    size_t capacity;
    size_t sample_count = 0U;
    size_t index;
    uint64_t now_us;
    app_status_t status;

    if (test == NULL) return APP_EINVAL;
    if (test->report.state == BOARD_TEST_COMPLETE) return APP_OK;
    if (test->report.state != BOARD_TEST_RUNNING) return APP_ESTATE;
    now_us = bsp_time_us();
    if (deadline_elapsed_us(now_us, test->deadline_us)) {
        return ppg_test_fail(test, APP_ETIMEOUT, now_us);
    }
    capacity = test->report.target_samples - test->report.samples_ok;
    if (capacity > MAX30100_FIFO_DEPTH) capacity = MAX30100_FIFO_DEPTH;
    status = max30100_read_fifo(&test->device, samples,
                                capacity, &sample_count);
    if (status != APP_OK) return ppg_test_fail(test, status, now_us);
    if (sample_count == 0U) {
        ppg_report_update_counters(test);
        return APP_EBUSY;
    }
    for (index = 0U; index < sample_count; ++index) {
        ppg_report_add_sample(test, &samples[index]);
    }
    ppg_report_update_counters(test);
    if (test->report.samples_ok < test->report.target_samples) {
        return APP_EBUSY;
    }
    test->report.red_average =
        (uint32_t)(test->red_sum / test->report.samples_ok);
    test->report.ir_average =
        (uint32_t)(test->ir_sum / test->report.samples_ok);
    status = max30100_shutdown(&test->device);
    ppg_report_update_counters(test);
    if (status != APP_OK) {
        test->report.finished_us = now_us;
        test->report.state = BOARD_TEST_ERROR;
        test->report.status = status;
        return status;
    }
    test->report.finished_us = now_us;
    test->report.state = BOARD_TEST_COMPLETE;
    test->report.status = APP_OK;
    return APP_OK;
}

static app_status_t imu_test_fail(board_imu_test_t *test,
                                  app_status_t status,
                                  uint64_t now_us)
{
    test->report.io_errors = test->device.io_errors;
    test->report.finished_us = now_us;
    test->report.state = BOARD_TEST_ERROR;
    test->report.status = status;
    return status;
}

static void imu_report_add_sample(board_imu_test_t *test,
                                  const icm42605_sample_t *sample)
{
    const int16_t accel[3] = {sample->ax, sample->ay, sample->az};
    const int16_t gyro[3] = {sample->gx, sample->gy, sample->gz};
    board_imu_report_t *report = &test->report;
    size_t index;
    bool all_zero = true;
    bool saturated = false;

    for (index = 0U; index < 3U; ++index) {
        if (report->samples_ok == 0U) {
            report->accel_min[index] = accel[index];
            report->accel_max[index] = accel[index];
            report->gyro_min[index] = gyro[index];
            report->gyro_max[index] = gyro[index];
        } else {
            if (accel[index] < report->accel_min[index]) {
                report->accel_min[index] = accel[index];
            }
            if (accel[index] > report->accel_max[index]) {
                report->accel_max[index] = accel[index];
            }
            if (gyro[index] < report->gyro_min[index]) {
                report->gyro_min[index] = gyro[index];
            }
            if (gyro[index] > report->gyro_max[index]) {
                report->gyro_max[index] = gyro[index];
            }
        }
        test->accel_sum[index] += accel[index];
        test->gyro_sum[index] += gyro[index];
        all_zero = all_zero && (accel[index] == 0) && (gyro[index] == 0);
        saturated = saturated || (accel[index] == INT16_MIN) ||
                    (accel[index] == INT16_MAX) ||
                    (gyro[index] == INT16_MIN) ||
                    (gyro[index] == INT16_MAX);
    }
    if (all_zero) ++report->all_zero_count;
    if (saturated) ++report->saturation_count;
    report->latest = *sample;
    ++report->samples_ok;
}

app_status_t board_imu_test_begin(board_imu_test_t *test,
                                  const app_spi_device_t *spi,
                                  uint32_t target_samples,
                                  uint32_t timeout_ms)
{
    uint64_t now_us;
    app_status_t status;

    if ((test == NULL) || (spi == NULL) ||
        !valid_sensor_test_limits(target_samples, timeout_ms)) {
        return APP_EINVAL;
    }
    (void)memset(test, 0, sizeof(*test));
    test->report.target_samples = target_samples;
    test->report.status = APP_ENOTREADY;
    status = icm42605_init(&test->device, spi);
    now_us = bsp_time_us();
    if (status != APP_OK) return imu_test_fail(test, status, now_us);
    test->report.started_us = now_us;
    test->next_read_us = now_us;
    test->deadline_us = now_us + ((uint64_t)timeout_ms * UINT64_C(1000));
    test->report.state = BOARD_TEST_RUNNING;
    test->report.status = APP_EBUSY;
    return APP_OK;
}

app_status_t board_imu_test_poll(board_imu_test_t *test)
{
    icm42605_sample_t sample;
    uint64_t now_us;
    app_status_t status;
    size_t index;

    if (test == NULL) return APP_EINVAL;
    if (test->report.state == BOARD_TEST_COMPLETE) return APP_OK;
    if (test->report.state != BOARD_TEST_RUNNING) return APP_ESTATE;
    now_us = bsp_time_us();
    if (deadline_elapsed_us(now_us, test->deadline_us)) {
        return imu_test_fail(test, APP_ETIMEOUT, now_us);
    }
    if (now_us < test->next_read_us) return APP_EBUSY;
    status = icm42605_read(&test->device, now_us, &sample);
    if (status != APP_OK) return imu_test_fail(test, status, now_us);
    if (!sample.valid) return imu_test_fail(test, APP_EIO, now_us);
    imu_report_add_sample(test, &sample);
    test->report.io_errors = test->device.io_errors;
    if (test->report.samples_ok < test->report.target_samples) {
        test->next_read_us = now_us + BOARD_IMU_TEST_INTERVAL_US;
        return APP_EBUSY;
    }
    for (index = 0U; index < 3U; ++index) {
        test->report.accel_average[index] =
            (int32_t)(test->accel_sum[index] / test->report.samples_ok);
        test->report.gyro_average[index] =
            (int32_t)(test->gyro_sum[index] / test->report.samples_ok);
    }
    test->report.finished_us = now_us;
    test->report.state = BOARD_TEST_COMPLETE;
    test->report.status = APP_OK;
    return APP_OK;
}

app_status_t board_motor_interface_test(board_motor_test_t *test,
                                        head_id_t axis,
                                        const app_axis_config_t *config,
                                        bool positive_direction)
{
    app_status_t status;

    if ((test == NULL) || (config == NULL) || !valid_head(axis)) {
        return APP_EINVAL;
    }
    (void)memset(test, 0, sizeof(*test));
    test->report.axis = axis;
    test->report.configuration_valid = config->parameters_valid;
    status = dm542_init(&test->device, axis, config);
    test->report.step_output_stopped = true;
    if (status != APP_OK) {
        test->report.state = BOARD_TEST_ERROR;
        test->report.status = status;
        return status;
    }
    status = bsp_axis_write_direction(
        axis, positive_direction ^ config->direction_inverted);
    if (status != APP_OK) {
        dm542_stop(&test->device, true);
        test->report.driver_output_disabled = true;
        test->report.state = BOARD_TEST_ERROR;
        test->report.status = status;
        return status;
    }
    test->report.direction_written = true;
    dm542_stop(&test->device, true);
    test->report.driver_output_disabled =
        test->device.state == DM542_DISABLED;
    if (!test->report.driver_output_disabled) {
        test->report.state = BOARD_TEST_ERROR;
        test->report.status = APP_EIO;
        return APP_EIO;
    }
    test->report.state = BOARD_TEST_COMPLETE;
    test->report.status = APP_OK;
    return APP_OK;
}

void board_motor_test_abort(board_motor_test_t *test)
{
    if ((test == NULL) || (test->report.state == BOARD_TEST_IDLE)) return;
    dm542_stop(&test->device, true);
    test->report.step_output_stopped = true;
    test->report.driver_output_disabled =
        test->device.config.parameters_valid &&
        (test->device.state == DM542_DISABLED);
    test->report.state = BOARD_TEST_ABORTED;
    test->report.status = APP_ESAFETY;
}
