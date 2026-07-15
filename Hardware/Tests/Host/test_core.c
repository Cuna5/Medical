#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "app_crc.h"
#include "app_protocol.h"
#include "app_state_machine.h"
#include "ms5837.h"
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
    assert(!config.axis[HEAD_CUN].parameters_valid);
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
    assert(length > 20U);
    assert(encoded[0] == 0x55U && encoded[1] == 0xAAU);
    expected_crc = app_crc16_ccitt_false(encoded, length - 2U);
    encoded_crc = (uint16_t)encoded[length - 2U] |
                  ((uint16_t)encoded[length - 1U] << 8);
    assert(encoded_crc == expected_crc);
}

int main(void)
{
    test_crc();
    test_config();
    test_ms5837_crc();
    test_state_machine();
    test_signal_quality();
    test_protocol();
    puts("core tests passed");
    return 0;
}
