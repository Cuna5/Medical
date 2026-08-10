#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "tjc.h"

typedef struct {
    uint8_t frame[256];
    size_t length;
    uint32_t calls;
    app_status_t status;
} tx_mock_t;

static app_status_t mock_write(void *context, const uint8_t *data,
                               size_t length, uint32_t timeout_ms)
{
    tx_mock_t *mock = (tx_mock_t *)context;

    assert(data != NULL);
    assert(timeout_ms == 20U);
    assert(length <= sizeof(mock->frame));
    (void)memcpy(mock->frame, data, length);
    mock->length = length;
    ++mock->calls;
    return mock->status;
}

static tjc_t make_device(tx_mock_t *mock)
{
    tjc_t device;
    tjc_transport_t transport;

    (void)memset(mock, 0, sizeof(*mock));
    transport.context = mock;
    transport.write = mock_write;
    assert(tjc_init(&device, &transport) == APP_OK);
    return device;
}

static void assert_terminated(const tx_mock_t *mock)
{
    assert(mock->length >= 3U);
    assert(mock->frame[mock->length - 3U] == 0xFFU);
    assert(mock->frame[mock->length - 2U] == 0xFFU);
    assert(mock->frame[mock->length - 1U] == 0xFFU);
}

static void test_commands(void)
{
    tx_mock_t mock;
    tjc_t device = make_device(&mock);

    assert(tjc_send_command(&device, "page page0", 20U) == APP_OK);
    assert(mock.length == 13U);
    assert(memcmp(mock.frame, "page page0", 10U) == 0);
    assert_terminated(&mock);
    assert(device.command_count == 1U);

    assert(tjc_set_text(&device, "page0.t0", "UART OK", 20U) == APP_OK);
    assert(memcmp(mock.frame, "page0.t0.txt=\"UART OK\"", 22U) == 0);
    assert_terminated(&mock);

    assert(tjc_set_value(&device, "page0.n0", -12, 20U) == APP_OK);
    assert(memcmp(mock.frame, "page0.n0.val=-12", 16U) == 0);
    assert_terminated(&mock);

    assert(tjc_set_color(&device, "page0.t_art", 63488U, 20U) == APP_OK);
    assert(memcmp(mock.frame, "page0.t_art.pco=63488", 21U) == 0);
    assert_terminated(&mock);

    assert(tjc_add_waveform(&device, 1U, 2U, 128U, 20U) == APP_OK);
    assert(memcmp(mock.frame, "add 1,2,128", 11U) == 0);
    assert_terminated(&mock);
}

static void test_validation_and_transport_error(void)
{
    tx_mock_t mock;
    tjc_t device = make_device(&mock);

    assert(tjc_set_text(&device, "page0.t0", "bad\"text", 20U) == APP_EINVAL);
    assert(tjc_set_value(&device, "page0.bad-name", 1, 20U) == APP_EINVAL);
    assert(tjc_set_color(&device, "bad-name", 0U, 20U) == APP_EINVAL);
    assert(tjc_add_waveform(&device, 1U, 4U, 0U, 20U) == APP_EINVAL);
    assert(tjc_show_page(&device, "page 0", 20U) == APP_EINVAL);

    mock.status = APP_ETIMEOUT;
    assert(tjc_clear_boot_noise(&device, 20U) == APP_ETIMEOUT);
    assert(mock.length == 4U);
    assert(mock.frame[0] == 0x00U && mock.frame[1] == 0xFFU &&
           mock.frame[2] == 0xFFU && mock.frame[3] == 0xFFU);
    assert(device.transmit_errors == 1U);
}

static void test_data_head_selection(void)
{
    acquisition_frame_t frame;

    (void)memset(&frame, 0, sizeof(frame));
    assert(tjc_select_ppg_head(NULL) == HEAD_COUNT);
    assert(tjc_select_pressure_head(NULL) == HEAD_COUNT);
    assert(tjc_select_ppg_head(&frame) == HEAD_COUNT);
    assert(tjc_select_pressure_head(&frame) == HEAD_COUNT);

    frame.head[HEAD_CHI].quality_flags = APP_SAMPLE_PPG_VALID;
    assert(tjc_select_ppg_head(&frame) == HEAD_CHI);
    frame.head[HEAD_GUAN].vital_flags = APP_VITAL_SPO2_VALID;
    assert(tjc_select_ppg_head(&frame) == HEAD_GUAN);
    frame.head[HEAD_GUAN].quality_flags =
        APP_SAMPLE_SENSOR_ERROR | APP_SAMPLE_PPG_ERROR;
    assert(tjc_select_ppg_head(&frame) == HEAD_CHI);
    frame.head[HEAD_GUAN].quality_flags =
        APP_SAMPLE_SENSOR_ERROR | APP_SAMPLE_PRESSURE_ERROR;
    assert(tjc_select_ppg_head(&frame) == HEAD_GUAN);

    (void)memset(&frame, 0, sizeof(frame));
    frame.head[HEAD_CHI].quality_flags = APP_SAMPLE_PRESSURE_VALID;
    assert(tjc_select_pressure_head(&frame) == HEAD_CHI);
    frame.head[HEAD_GUAN].vital_flags =
        APP_VITAL_PULSE_PRESSURE_VALID;
    assert(tjc_select_pressure_head(&frame) == HEAD_GUAN);
    frame.head[HEAD_GUAN].quality_flags =
        APP_SAMPLE_SENSOR_ERROR | APP_SAMPLE_PRESSURE_ERROR;
    assert(tjc_select_pressure_head(&frame) == HEAD_CHI);
    frame.head[HEAD_GUAN].quality_flags =
        APP_SAMPLE_SENSOR_ERROR | APP_SAMPLE_PPG_ERROR;
    assert(tjc_select_pressure_head(&frame) == HEAD_GUAN);
}

int main(void)
{
    test_commands();
    test_validation_and_transport_error();
    test_data_head_selection();
    puts("tjc tests passed");
    return 0;
}
