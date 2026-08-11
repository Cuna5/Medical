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
    assert(config.axis[HEAD_CUN].direction_inverted);
    assert(config.axis[HEAD_CUN].step_period_us == 2000U);
    assert(config.axis[HEAD_CUN].step_high_us * 2U ==
           config.axis[HEAD_CUN].step_period_us);
    assert(config.axis[HEAD_CUN].max_step_rate_hz == 500U);
    config.axis[HEAD_CUN].step_high_us =
        config.axis[HEAD_CUN].step_period_us;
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

int main(void)
{
    test_crc();
    test_config();
    test_ms5837_crc();
    test_state_machine();
    test_signal_quality();
    test_protocol();
    test_ppg_vitals();
    puts("core tests passed");
    return 0;
}
