#include "board_auto_test.h"

#include <stdarg.h>
#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"

#include "board_function_test.h"
#include "bsp_bindings.h"

/*
 * This test starts all three motor PWM outputs together. The pin level
 * With 5 V common-anode wiring and ULN outputs, an MCU-high level pulls the
 * corresponding DM542 "-" input low.  This DM542 is enabled when ENA is
 * released (MCU low); STEP pulses remain MCU-high active.
 * Do not use this diagnostic while a person is in the mechanism.
 */
#define BOARD_TEST_ENABLE_PIN_HIGH       false
#define BOARD_TEST_DIRECTION_PIN_HIGH    false
#define BOARD_TEST_STEP_PERIOD_US        2000U
#define BOARD_TEST_STEP_HIGH_US          1000U
#define BOARD_TEST_MOTOR_RUN_MS          1000U
#define BOARD_TEST_MOTOR_SETTLE_MS       100U
#define BOARD_TEST_SENSOR_SAMPLES        10U
#define BOARD_TEST_SENSOR_TIMEOUT_MS     3000U
#define BOARD_TEST_TASK_STACK_WORDS      1024U

static StaticTask_t board_test_task_control;
static StackType_t board_test_task_stack[BOARD_TEST_TASK_STACK_WORDS];

static const char *head_name(head_id_t head)
{
    static const char *const names[HEAD_COUNT] = {"CUN", "GUAN", "CHI"};
    return (head < HEAD_COUNT) ? names[head] : "UNKNOWN";
}

static void log_line(const char *format, ...)
{
    char text[192];
    va_list arguments;
    int length;

    va_start(arguments, format);
    length = vsnprintf(text, sizeof(text), format, arguments);
    va_end(arguments);
    if (length > 0) {
        size_t used = ((size_t)length < sizeof(text))
            ? (size_t)length : sizeof(text) - 1U;
        (void)bsp_uart_write((const uint8_t *)text, used, 100U);
    }
}

static void wait_ms(uint32_t delay_ms)
{
    while (delay_ms != 0U) {
        uint32_t slice = (delay_ms > 10U) ? 10U : delay_ms;
        bsp_watchdog_refresh();
        vTaskDelay(pdMS_TO_TICKS(slice));
        delay_ms -= slice;
    }
}

#if !BOARD_AUTO_TEST_MOTORS_ONLY
static void run_pressure_test(head_id_t head)
{
    board_pressure_test_t test;
    app_status_t status;

    status = board_pressure_test_begin(&test, head, bsp_head_i2c(head), 0x06U,
                                       BOARD_TEST_SENSOR_SAMPLES,
                                       BOARD_TEST_SENSOR_TIMEOUT_MS);
    while (status == APP_OK || status == APP_EBUSY) {
        if (status == APP_OK && test.report.state == BOARD_TEST_COMPLETE) break;
        wait_ms(1U);
        status = board_pressure_test_poll(&test);
    }
    if (status == APP_OK && test.report.state == BOARD_TEST_COMPLETE) {
        log_line("MS5837 %s OK raw=%lu pressure=%ldPa temp=%ldcC\r\n",
                 head_name(head), (unsigned long)test.report.pressure_raw_average,
                 (long)test.report.pressure_pa_average,
                 (long)test.report.temperature_centi_c_average);
    } else {
        log_line("MS5837 %s FAIL status=%d io=%lu\r\n", head_name(head),
                 (int)status, (unsigned long)test.report.io_errors);
    }
}

static void run_ppg_test(head_id_t head)
{
    board_ppg_test_t test;
    app_status_t status;

    status = board_ppg_test_begin(&test, head, bsp_head_i2c(head), 0x4FU, 0x33U,
                                  BOARD_TEST_SENSOR_SAMPLES,
                                  BOARD_TEST_SENSOR_TIMEOUT_MS);
    while (status == APP_OK || status == APP_EBUSY) {
        if (status == APP_OK && test.report.state == BOARD_TEST_COMPLETE) break;
        wait_ms(1U);
        status = board_ppg_test_poll(&test);
    }
    if (status == APP_OK && test.report.state == BOARD_TEST_COMPLETE) {
        log_line("MAX30100 %s OK red=%lu ir=%lu ovf=%lu drop=%lu\r\n",
                 head_name(head), (unsigned long)test.report.red_average,
                 (unsigned long)test.report.ir_average,
                 (unsigned long)test.report.fifo_overflows,
                 (unsigned long)test.report.samples_dropped);
    } else {
        log_line("MAX30100 %s FAIL status=%d io=%lu\r\n", head_name(head),
                 (int)status, (unsigned long)test.report.io_errors);
    }
}

static void run_imu_test(void)
{
    board_imu_test_t test;
    app_status_t status;

    status = board_imu_test_begin(&test, bsp_imu_spi(), BOARD_TEST_SENSOR_SAMPLES,
                                  BOARD_TEST_SENSOR_TIMEOUT_MS);
    while (status == APP_OK || status == APP_EBUSY) {
        if (status == APP_OK && test.report.state == BOARD_TEST_COMPLETE) break;
        wait_ms(1U);
        status = board_imu_test_poll(&test);
    }
    if (status == APP_OK && test.report.state == BOARD_TEST_COMPLETE) {
        log_line("ICM42605 OK acc=%ld,%ld,%ld gyro=%ld,%ld,%ld\r\n",
                 (long)test.report.accel_average[0],
                 (long)test.report.accel_average[1],
                 (long)test.report.accel_average[2],
                 (long)test.report.gyro_average[0],
                 (long)test.report.gyro_average[1],
                 (long)test.report.gyro_average[2]);
    } else {
        log_line("ICM42605 FAIL status=%d io=%lu\r\n", (int)status,
                 (unsigned long)test.report.io_errors);
    }
}
#endif

static void disable_motor(head_id_t axis)
{
    bsp_axis_stop_pwm(axis);
    (void)bsp_axis_write_enable(axis, !BOARD_TEST_ENABLE_PIN_HIGH);
}

static void run_all_motors_test(void)
{
    head_id_t axis;
    app_status_t status = APP_OK;

    for (axis = HEAD_CUN; axis < HEAD_COUNT; axis = (head_id_t)(axis + 1)) {
        disable_motor(axis);
    }
    for (axis = HEAD_CUN; axis < HEAD_COUNT; axis = (head_id_t)(axis + 1)) {
        status = bsp_axis_write_direction(axis, BOARD_TEST_DIRECTION_PIN_HIGH);
        if (status != APP_OK) break;
    }
    if (status == APP_OK) {
        wait_ms(BOARD_TEST_MOTOR_SETTLE_MS);
        for (axis = HEAD_CUN; axis < HEAD_COUNT; axis = (head_id_t)(axis + 1)) {
            status = bsp_axis_write_enable(axis, BOARD_TEST_ENABLE_PIN_HIGH);
            if (status != APP_OK) break;
        }
    }
    if (status == APP_OK) {
        wait_ms(BOARD_TEST_MOTOR_SETTLE_MS);
        for (axis = HEAD_CUN; axis < HEAD_COUNT; axis = (head_id_t)(axis + 1)) {
            status = bsp_axis_start_pwm(axis, BOARD_TEST_STEP_PERIOD_US,
                                        BOARD_TEST_STEP_HIGH_US);
            if (status != APP_OK) break;
        }
    }
    if (status == APP_OK) {
        log_line("MOTOR ALL RUN %luHz for 1s (EN=%s)\r\n",
                 (unsigned long)(UINT32_C(1000000) / BOARD_TEST_STEP_PERIOD_US),
                 BOARD_TEST_ENABLE_PIN_HIGH ? "HIGH" : "LOW");
        wait_ms(BOARD_TEST_MOTOR_RUN_MS);
    } else {
        log_line("MOTOR %s FAIL status=%d\r\n", head_name(axis), (int)status);
    }
    bsp_axis_stop_all();
    for (axis = HEAD_CUN; axis < HEAD_COUNT; axis = (head_id_t)(axis + 1)) {
        (void)bsp_axis_write_enable(axis, !BOARD_TEST_ENABLE_PIN_HIGH);
    }
    log_line("MOTOR ALL STOP\r\n");
}

static void board_auto_test_task(void *argument)
{
    head_id_t head;
    app_status_t status;
    (void)argument;

    bsp_bindings_init();
    status = bsp_runtime_start();
    log_line("\r\n=== MEDICAL BOARD AUTO TEST ===\r\n");
    if (status != APP_OK) {
        log_line("TIMER START FAIL status=%d\r\n", (int)status);
    }

#if !BOARD_AUTO_TEST_MOTORS_ONLY
    for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
        run_pressure_test(head);
        run_ppg_test(head);
    }
    run_imu_test();
#endif
    run_all_motors_test();
    bsp_axis_stop_all();
    for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
        (void)bsp_axis_write_enable(head, !BOARD_TEST_ENABLE_PIN_HIGH);
    }
    log_line("=== AUTO TEST COMPLETE: RESET TO RUN AGAIN ===\r\n");

    for (;;) {
        bsp_watchdog_refresh();
        vTaskDelay(pdMS_TO_TICKS(100U));
    }
}

app_status_t board_auto_test_start(void)
{
    TaskHandle_t task = xTaskCreateStatic(board_auto_test_task, "BoardAutoTest",
                                          BOARD_TEST_TASK_STACK_WORDS, NULL, 3U,
                                          board_test_task_stack,
                                          &board_test_task_control);
    return (task == NULL) ? APP_EIO : APP_OK;
}
