#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "app_crc.h"
#include "app_protocol.h"
#include "app_state_machine.h"
#include "ms5837.h"
#include "ppg_vitals.h"
#include "signal_quality.h"

static void test_crc(void)
{
    static const uint8_t vector[] = "123456789";
    assert(app_crc16_ccitt_false(vector, sizeof(vector) - 1U) == 0x29B1U);
}

static void test_config(void)
{
    app_config_t config;
    app_config_load_safe_defaults(&config);
    assert(app_config_is_valid(&config));
    assert(config.axis[HEAD_CUN].parameters_valid);
    assert(config.axis[HEAD_CUN].enable_active_low);
    assert(!config.axis[HEAD_CUN].direction_inverted);
    assert(config.axis[HEAD_GUAN].direction_inverted);
    assert(config.axis[HEAD_CHI].direction_inverted);
    assert(config.axis[HEAD_CUN].step_period_us == 2000U);
    assert(config.axis[HEAD_CUN].step_high_us * 2U ==
           config.axis[HEAD_CUN].step_period_us);
    assert(config.axis[HEAD_CUN].max_step_rate_hz == 500U);
    assert(config.axis[HEAD_CUN].direction_setup_us == 10U);
    assert(config.axis[HEAD_CUN].enable_setup_ms == 200U);
    assert(config.imu_accel_artifact_threshold_raw == 1024U);
    assert(config.imu_gyro_artifact_threshold_raw == 512U);
    config.axis[HEAD_CUN].step_high_us =
        config.axis[HEAD_CUN].step_period_us;
    config.crc16 = app_crc16_ccitt_false(
        (const uint8_t *)&config, offsetof(app_config_t, crc16));
    assert(!app_config_is_valid(&config));
    app_config_load_safe_defaults(&config);
    config.axis[HEAD_CUN].direction_setup_us = 0U;
    config.crc16 = app_crc16_ccitt_false(
        (const uint8_t *)&config, offsetof(app_config_t, crc16));
    assert(!app_config_is_valid(&config));
    app_config_load_safe_defaults(&config);
    config.version++;
    assert(!app_config_is_valid(&config));
}

static void test_ms5837_crc(void)
{
    const uint16_t prom[8] = {
        0x5000U, 0x86A6U, 0x8A44U, 0x4B4BU,
        0x4EFAU, 0x6A08U, 0x6F25U, 0x0000U
    };
    assert(ms5837_crc4(prom) == 5U);
}

static void test_state_machine(void)
{
    app_state_machine_t machine;
    app_state_machine_init(&machine, 10U);
    assert(app_state_transition(&machine, APP_STATE_SELF_TEST, 20U) == APP_OK);
    assert(app_state_transition(&machine, APP_STATE_ACQUIRE, 30U) == APP_ESTATE);
    assert(app_state_transition(&machine, APP_STATE_FAULT, 40U) == APP_OK);
    assert(app_state_transition(&machine, APP_STATE_SELF_TEST, 50U) == APP_OK);
}

static app_status_t apply_jog_with_reset(
    app_jog_controller_t *controller, app_state_machine_t *machine,
    head_id_t head, app_motor_action_t action, uint32_t tick,
    bool reset_before_action, bool fail_closed)
{
    bool present[HEAD_COUNT] = {false, false, false};
    bool reset[HEAD_COUNT] = {false, false, false};
    app_motor_action_t actions[HEAD_COUNT] = {
        APP_MOTOR_STOP, APP_MOTOR_STOP, APP_MOTOR_STOP
    };
    uint32_t received[HEAD_COUNT] = {0U, 0U, 0U};

    if (head < HEAD_COUNT) {
        present[head] = true;
        actions[head] = action;
        reset[head] = reset_before_action;
        received[head] = tick;
    }
    return app_jog_controller_apply_batch(
        controller, machine, present, actions, reset, received,
        fail_closed, tick);
}

static app_status_t apply_jog(app_jog_controller_t *controller,
                              app_state_machine_t *machine, head_id_t head,
                              app_motor_action_t action, uint32_t tick,
                              bool fail_closed)
{
    return apply_jog_with_reset(controller, machine, head, action, tick,
                                false, fail_closed);
}

static void make_idle_machine(app_state_machine_t *machine)
{
    app_state_machine_init(machine, 0U);
    assert(app_state_transition(machine, APP_STATE_SELF_TEST, 1U) == APP_OK);
    assert(app_state_transition(machine, APP_STATE_IDLE, 2U) == APP_OK);
}

static void test_jog_controller(void)
{
    app_jog_controller_t controller;
    app_state_machine_t machine;
    app_motor_action_t output[HEAD_COUNT];
    uint32_t started;

    make_idle_machine(&machine);
    app_jog_controller_init(&controller, true);
    assert(controller.blocked[HEAD_CUN]);
    assert(apply_jog(&controller, &machine, HEAD_CUN, APP_MOTOR_FORWARD,
                     10U, false) == APP_OK);
    assert(controller.request[HEAD_CUN] == APP_MOTOR_STOP);
    assert(machine.state == APP_STATE_IDLE);

    /* A STOP followed by a fresh press in one UI batch must unlock and start. */
    assert(apply_jog_with_reset(
               &controller, &machine, HEAD_CUN, APP_MOTOR_FORWARD,
               11U, true, false) == APP_OK);
    assert(machine.state == APP_STATE_POSITIONING_THETA);
    assert(controller.request[HEAD_CUN] == APP_MOTOR_FORWARD);
    started = controller.started_tick[HEAD_CUN];
    assert(apply_jog(&controller, &machine, HEAD_CUN, APP_MOTOR_FORWARD,
                     100U, false) == APP_OK);
    assert(controller.refresh_tick[HEAD_CUN] == 100U);
    assert(controller.started_tick[HEAD_CUN] == started);
    assert(apply_jog_with_reset(
               &controller, &machine, HEAD_CUN, APP_MOTOR_FORWARD,
               101U, true, false) == APP_OK);
    assert(controller.started_tick[HEAD_CUN] == 101U);

    assert(apply_jog(&controller, &machine, HEAD_CUN, APP_MOTOR_BACKWARD,
                     102U, false) == APP_OK);
    assert(controller.request[HEAD_CUN] == APP_MOTOR_STOP);
    assert(controller.blocked[HEAD_CUN]);
    assert(apply_jog(&controller, &machine, HEAD_CUN, APP_MOTOR_STOP,
                     103U, false) == APP_OK);
    assert(!controller.blocked[HEAD_CUN]);

    assert(apply_jog(&controller, &machine, HEAD_CUN, APP_MOTOR_FORWARD,
                     200U, false) == APP_OK);
    app_jog_controller_snapshot(&controller, 499U, 300U, 10000U, true,
                                output);
    assert(output[HEAD_CUN] == APP_MOTOR_FORWARD);
    app_jog_controller_snapshot(&controller, 500U, 300U, 10000U, true,
                                output);
    assert(output[HEAD_CUN] == APP_MOTOR_STOP);
    assert(controller.blocked[HEAD_CUN]);

    assert(apply_jog(&controller, &machine, HEAD_CUN, APP_MOTOR_STOP,
                     501U, false) == APP_OK);
    assert(apply_jog(&controller, &machine, HEAD_CUN, APP_MOTOR_FORWARD,
                     1000U, false) == APP_OK);
    assert(apply_jog(&controller, &machine, HEAD_CUN, APP_MOTOR_FORWARD,
                     10999U, false) == APP_OK);
    app_jog_controller_snapshot(&controller, 11000U, 300U, 10000U, true,
                                output);
    assert(output[HEAD_CUN] == APP_MOTOR_STOP);

    app_jog_controller_init(&controller, false);
    machine.state = APP_STATE_POSITIONING_THETA;
    assert(apply_jog(&controller, &machine, HEAD_GUAN, APP_MOTOR_FORWARD,
                     UINT32_MAX - 100U, false) == APP_OK);
    app_jog_controller_snapshot(&controller, 50U, 200U, 1000U, true,
                                output);
    assert(output[HEAD_GUAN] == APP_MOTOR_FORWARD);
    app_jog_controller_snapshot(&controller, 100U, 200U, 1000U, true,
                                output);
    assert(output[HEAD_GUAN] == APP_MOTOR_STOP);

    app_jog_controller_init(&controller, false);
    make_idle_machine(&machine);
    assert(apply_jog(&controller, &machine, HEAD_CHI, APP_MOTOR_FORWARD,
                     20U, false) == APP_OK);
    assert(apply_jog(&controller, &machine, HEAD_COUNT, APP_MOTOR_STOP,
                     21U, true) == APP_ESAFETY);
    assert(controller.request[HEAD_CHI] == APP_MOTOR_STOP);
    assert(controller.blocked[HEAD_CHI]);
    assert(apply_jog(&controller, &machine, HEAD_CHI, APP_MOTOR_STOP,
                     22U, false) == APP_OK);
    assert(!controller.blocked[HEAD_CHI]);

    app_jog_controller_init(&controller, false);
    app_state_machine_init(&machine, 0U);
    assert(app_state_transition(&machine, APP_STATE_SELF_TEST, 1U) == APP_OK);
    assert(apply_jog(&controller, &machine, HEAD_CUN, APP_MOTOR_FORWARD,
                     2U, false) == APP_OK);
    assert(controller.request[HEAD_CUN] == APP_MOTOR_STOP);
    assert(controller.blocked[HEAD_CUN]);

    app_jog_controller_init(&controller, false);
    app_jog_controller_snapshot(&controller, 1U, 0U, 100U, true, output);
    assert(output[HEAD_CUN] == APP_MOTOR_STOP);

    app_jog_controller_init(&controller, false);
    make_idle_machine(&machine);
    assert(apply_jog(&controller, &machine, HEAD_CUN,
                     (app_motor_action_t)99, 3U, false) == APP_EINVAL);
    assert(controller.blocked[HEAD_CUN]);
    app_jog_controller_init(NULL, true);
    app_jog_controller_stop_all(NULL, true);
}

static void test_signal_quality(void)
{
    app_config_t config;
    acquisition_frame_t frame;
    signal_quality_t quality;
    uint32_t index;

    app_config_load_safe_defaults(&config);
    (void)memset(&frame, 0, sizeof(frame));
    signal_quality_init(&quality);
    frame.frame_flags = APP_FRAME_IMU_VALID;
    frame.imu.az = 2048;
    frame.imu.gx = 4096;
    frame.head[HEAD_CUN].ppg_ir_raw = 30000U;
    frame.head[HEAD_CUN].quality_flags = APP_SAMPLE_PPG_VALID |
                                         APP_SAMPLE_PRESSURE_VALID;
    signal_quality_process(&quality, &frame, &config);
    assert(quality.artifact);
    assert(frame.sqi[HEAD_CUN] == 0U);
    assert((frame.head[HEAD_CUN].quality_flags & APP_SAMPLE_ARTIFACT) != 0U);

    signal_quality_init(&quality);
    for (index = 0U; index < 400U; ++index) {
        int32_t pulse = (index < 200U)
            ? (int32_t)(index * 5U)
            : (int32_t)((400U - index) * 5U);
        (void)memset(&frame, 0, sizeof(frame));
        frame.sequence = index;
        frame.head[HEAD_CUN].pressure_pa = 100000 + pulse;
        frame.head[HEAD_CUN].quality_flags = APP_SAMPLE_PRESSURE_VALID;
        signal_quality_process(&quality, &frame, &config);
    }
    assert(frame.head[HEAD_CUN].pulse_pressure_pa > 100U);
    assert((frame.head[HEAD_CUN].vital_flags &
            APP_VITAL_PULSE_PRESSURE_VALID) != 0U);

    (void)memset(&frame, 0, sizeof(frame));
    frame.frame_flags = APP_FRAME_IMU_VALID;
    frame.imu.az = 2048;
    frame.imu.gx = 4096;
    frame.head[HEAD_CUN].pressure_pa = 100000;
    frame.head[HEAD_CUN].quality_flags = APP_SAMPLE_PRESSURE_VALID;
    signal_quality_process(&quality, &frame, &config);
    assert(frame.head[HEAD_CUN].pulse_pressure_pa == 0U);
    assert((frame.head[HEAD_CUN].vital_flags &
            APP_VITAL_PULSE_PRESSURE_VALID) == 0U);
}

static void test_protocol(void)
{
    acquisition_frame_t frame;
    uint8_t encoded[APP_PROTOCOL_MAX_FRAME];
    size_t length;
    uint16_t expected_crc;
    uint16_t encoded_crc;

    (void)memset(&frame, 0, sizeof(frame));
    frame.sequence = 42U;
    frame.timestamp_us = UINT64_C(123456789);
    assert(app_protocol_encode_acquisition(&frame, 7U, encoded,
                                           sizeof(encoded), &length) == APP_OK);
    assert(APP_PROTOCOL_VERSION == 2U);
    assert(length == 184U);
    assert(encoded[0] == 0x55U && encoded[1] == 0xAAU);
    expected_crc = app_crc16_ccitt_false(encoded, length - 2U);
    encoded_crc = (uint16_t)encoded[length - 2U] |
                  ((uint16_t)encoded[length - 1U] << 8);
    assert(encoded_crc == expected_crc);
}

static int32_t triangle_sample(uint32_t sequence, uint32_t period,
                               int32_t amplitude)
{
    uint32_t phase = sequence % period;

    if (phase < (period / 2U)) {
        return -amplitude +
            (int32_t)((4U * (uint32_t)amplitude * phase) / period);
    }
    return (3 * amplitude) -
        (int32_t)((4U * (uint32_t)amplitude * phase) / period);
}

static void test_ppg_vitals(void)
{
    app_config_t config;
    acquisition_frame_t frame;
    ppg_vitals_state_t vitals;
    uint32_t sequence;
    uint8_t waveform_min = UINT8_MAX;
    uint8_t waveform_max = 0U;

    app_config_load_safe_defaults(&config);
    ppg_vitals_init(&vitals);
    for (sequence = 0U; sequence < 2400U; ++sequence) {
        int32_t pulse = triangle_sample(sequence, 160U, 1000);
        (void)memset(&frame, 0, sizeof(frame));
        frame.head[HEAD_CUN].ppg_sequence = sequence;
        frame.head[HEAD_CUN].ppg_ir_raw = (uint16_t)(50000 + pulse);
        frame.head[HEAD_CUN].ppg_red_raw = (uint16_t)(45000 + (pulse / 2));
        frame.head[HEAD_CUN].quality_flags = APP_SAMPLE_PPG_VALID;
        frame.sqi[HEAD_CUN] = 100U;
        ppg_vitals_process(&vitals, &frame, &config);
        if (sequence > 400U) {
            if (frame.head[HEAD_CUN].ppg_waveform_u8 < waveform_min) {
                waveform_min = frame.head[HEAD_CUN].ppg_waveform_u8;
            }
            if (frame.head[HEAD_CUN].ppg_waveform_u8 > waveform_max) {
                waveform_max = frame.head[HEAD_CUN].ppg_waveform_u8;
            }
        }
    }
    assert((frame.head[HEAD_CUN].vital_flags & APP_VITAL_PULSE_VALID) != 0U);
    assert(frame.head[HEAD_CUN].pulse_bpm_x10 >= 745U);
    assert(frame.head[HEAD_CUN].pulse_bpm_x10 <= 755U);
    assert((frame.head[HEAD_CUN].vital_flags & APP_VITAL_SPO2_VALID) != 0U);
    assert((frame.head[HEAD_CUN].vital_flags &
            APP_VITAL_SPO2_CALIBRATED) == 0U);
    assert(frame.head[HEAD_CUN].spo2_percent_x10 >= 970U);
    assert(frame.head[HEAD_CUN].spo2_percent_x10 <= 990U);
    assert(frame.head[HEAD_CUN].perfusion_q15 > 100U);
    assert(((uint32_t)waveform_max - (uint32_t)waveform_min) > 100U);

    frame.head[HEAD_CUN].ppg_sequence += 2U;
    ppg_vitals_process(&vitals, &frame, &config);
    assert(frame.head[HEAD_CUN].vital_flags == 0U);

    frame.head[HEAD_CUN].quality_flags =
        APP_SAMPLE_PPG_VALID | APP_SAMPLE_ARTIFACT;
    ppg_vitals_process(&vitals, &frame, &config);
    assert(frame.head[HEAD_CUN].vital_flags == 0U);
    assert(frame.head[HEAD_CUN].pulse_bpm_x10 == 0U);
    assert(frame.head[HEAD_CUN].spo2_percent_x10 == 0U);

    config.head[HEAD_CUN].spo2_calibrated = true;
    ppg_vitals_init(&vitals);
    for (sequence = 0U; sequence < 800U; ++sequence) {
        int32_t pulse = triangle_sample(sequence, 160U, 1000);
        (void)memset(&frame, 0, sizeof(frame));
        frame.head[HEAD_CUN].ppg_sequence = sequence;
        frame.head[HEAD_CUN].ppg_ir_raw = (uint16_t)(50000 + pulse);
        frame.head[HEAD_CUN].ppg_red_raw = (uint16_t)(45000 + (pulse / 2));
        frame.head[HEAD_CUN].quality_flags = APP_SAMPLE_PPG_VALID;
        frame.sqi[HEAD_CUN] = 100U;
        ppg_vitals_process(&vitals, &frame, &config);
    }
    assert((frame.head[HEAD_CUN].vital_flags &
            APP_VITAL_SPO2_CALIBRATED) != 0U);

    ppg_vitals_init(&vitals);
    for (sequence = 0U; sequence < 800U; ++sequence) {
        (void)memset(&frame, 0, sizeof(frame));
        frame.head[HEAD_CUN].ppg_sequence = sequence;
        frame.head[HEAD_CUN].ppg_ir_raw =
            (uint16_t)(50000U + (sequence & 1U));
        frame.head[HEAD_CUN].ppg_red_raw =
            (uint16_t)(45000U + (sequence & 1U));
        frame.head[HEAD_CUN].quality_flags = APP_SAMPLE_PPG_VALID;
        frame.sqi[HEAD_CUN] = 100U;
        ppg_vitals_process(&vitals, &frame, &config);
    }
    assert(frame.head[HEAD_CUN].vital_flags == 0U);
    assert(frame.head[HEAD_CUN].perfusion_q15 <= 1U);
}

static void test_ppg_fifo_batch(void)
{
    app_config_t config;
    acquisition_frame_t frame;
    ppg_vitals_state_t vitals;
    uint8_t index;

    app_config_load_safe_defaults(&config);
    ppg_vitals_init(&vitals);
    (void)memset(&frame, 0, sizeof(frame));
    frame.head[HEAD_CUN].quality_flags = APP_SAMPLE_PPG_VALID;
    frame.sqi[HEAD_CUN] = 100U;
    frame.ppg_batch_count[HEAD_CUN] = APP_PPG_BATCH_CAPACITY;
    for (index = 0U; index < APP_PPG_BATCH_CAPACITY; ++index) {
        frame.ppg_batch[HEAD_CUN][index].sequence = index;
        frame.ppg_batch[HEAD_CUN][index].ir_raw =
            (uint16_t)(50000U + index);
        frame.ppg_batch[HEAD_CUN][index].red_raw =
            (uint16_t)(45000U + index);
    }
    frame.head[HEAD_CUN].ppg_sequence = APP_PPG_BATCH_CAPACITY - 1U;
    frame.head[HEAD_CUN].ppg_ir_raw = 50003U;
    frame.head[HEAD_CUN].ppg_red_raw = 45003U;
    ppg_vitals_process(&vitals, &frame, &config);
    assert(vitals.head[HEAD_CUN].sequence_valid);
    assert(vitals.head[HEAD_CUN].last_sequence == 3U);
    assert(vitals.head[HEAD_CUN].warmup_samples == 4U);

    for (index = 0U; index < APP_PPG_BATCH_CAPACITY; ++index) {
        frame.ppg_batch[HEAD_CUN][index].sequence = 4U + index;
    }
    frame.head[HEAD_CUN].ppg_sequence = 7U;
    ppg_vitals_process(&vitals, &frame, &config);
    assert(vitals.head[HEAD_CUN].last_sequence == 7U);
    assert(vitals.head[HEAD_CUN].warmup_samples == 8U);

    frame.head[HEAD_CUN].quality_flags =
        APP_SAMPLE_PPG_VALID | APP_SAMPLE_PPG_OVERFLOW;
    ppg_vitals_process(&vitals, &frame, &config);
    assert(!vitals.head[HEAD_CUN].sequence_valid);
    assert(vitals.head[HEAD_CUN].warmup_samples == 0U);

    frame.head[HEAD_CUN].quality_flags = APP_SAMPLE_PPG_VALID;
    frame.ppg_batch_count[HEAD_CUN] = 1U;
    frame.ppg_batch[HEAD_CUN][0].sequence = 8U;
    ppg_vitals_process(&vitals, &frame, &config);
    assert(vitals.head[HEAD_CUN].sequence_valid);
    assert(vitals.head[HEAD_CUN].last_sequence == 8U);
    assert(vitals.head[HEAD_CUN].warmup_samples == 1U);
}

int main(void)
{
    test_crc();
    test_config();
    test_ms5837_crc();
    test_state_machine();
    test_jog_controller();
    test_signal_quality();
    test_protocol();
    test_ppg_vitals();
    test_ppg_fifo_batch();
    puts("core tests passed");
    return 0;
}
