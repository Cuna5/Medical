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

static bool feed_motor_bytes(tjc_t *device, const uint8_t *data, size_t length,
                             tjc_motor_event_t *event)
{
    size_t index;
    bool decoded = false;

    for (index = 0U; index < length; ++index) {
        if (tjc_feed_motor_rx_byte(device, data[index], event)) {
            assert(!decoded);
            decoded = true;
        }
    }
    return decoded;
}

static void test_motor_event_parser(void)
{
    static const uint8_t commands[HEAD_COUNT][3U][TJC_MOTOR_FRAME_LENGTH] = {
        {
            {0x55U, 0xAAU, 0x01U, 0x00U, 0x00U,
             0x84U, 0x92U, 0xFFU, 0xFFU, 0xFFU},
            {0x55U, 0xAAU, 0x01U, 0x00U, 0x01U,
             0xA5U, 0x82U, 0xFFU, 0xFFU, 0xFFU},
            {0x55U, 0xAAU, 0x01U, 0x00U, 0x02U,
             0xC6U, 0xB2U, 0xFFU, 0xFFU, 0xFFU}
        },
        {
            {0x55U, 0xAAU, 0x01U, 0x01U, 0x00U,
             0xB5U, 0xA1U, 0xFFU, 0xFFU, 0xFFU},
            {0x55U, 0xAAU, 0x01U, 0x01U, 0x01U,
             0x94U, 0xB1U, 0xFFU, 0xFFU, 0xFFU},
            {0x55U, 0xAAU, 0x01U, 0x01U, 0x02U,
             0xF7U, 0x81U, 0xFFU, 0xFFU, 0xFFU}
        },
        {
            {0x55U, 0xAAU, 0x01U, 0x02U, 0x00U,
             0xE6U, 0xF4U, 0xFFU, 0xFFU, 0xFFU},
            {0x55U, 0xAAU, 0x01U, 0x02U, 0x01U,
             0xC7U, 0xE4U, 0xFFU, 0xFFU, 0xFFU},
            {0x55U, 0xAAU, 0x01U, 0x02U, 0x02U,
             0xA4U, 0xD4U, 0xFFU, 0xFFU, 0xFFU}
        }
    };
    static const uint8_t noise[] = {0x00U, 0x88U, 0xFFU, 0x55U};
    static const uint8_t overlapped[] = {
        0x55U, 0x55U, 0xAAU, 0x01U, 0x02U, 0x01U,
        0xC7U, 0xE4U, 0xFFU, 0xFFU, 0xFFU
    };
    tx_mock_t mock;
    tjc_t device = make_device(&mock);
    tjc_motor_event_t event;
    head_id_t axis;
    uint8_t action;

    assert(!feed_motor_bytes(&device, noise, sizeof(noise), &event));
    /* The trailing 0x55 from the noise is retained as a possible header. */
    assert(device.motor_rx_length == 1U);
    tjc_reset_motor_rx(&device);
    assert(device.motor_rx_length == 0U);
    tjc_reset_motor_rx(NULL);

    for (axis = HEAD_CUN; axis < HEAD_COUNT;
         axis = (head_id_t)(axis + 1)) {
        for (action = 0U; action <= (uint8_t)TJC_MOTOR_BACKWARD; ++action) {
            assert(feed_motor_bytes(&device, commands[axis][action],
                                    TJC_MOTOR_FRAME_LENGTH, &event));
            assert(event.axis == axis);
            assert(event.action == (tjc_motor_action_t)action);
        }
    }

    assert(feed_motor_bytes(&device, overlapped, sizeof(overlapped), &event));
    assert(event.axis == HEAD_CHI);
    assert(event.action == TJC_MOTOR_FORWARD);

    {
        uint8_t invalid[TJC_MOTOR_FRAME_LENGTH];
        (void)memcpy(invalid, commands[HEAD_CUN][TJC_MOTOR_FORWARD],
                     sizeof(invalid));
        invalid[4] = 3U;
        assert(!feed_motor_bytes(&device, invalid, sizeof(invalid), &event));
        (void)memcpy(invalid, commands[HEAD_CUN][TJC_MOTOR_FORWARD],
                     sizeof(invalid));
        invalid[5] ^= 0x01U;
        assert(!feed_motor_bytes(&device, invalid, sizeof(invalid), &event));
        (void)memcpy(invalid, commands[HEAD_CUN][TJC_MOTOR_FORWARD],
                     sizeof(invalid));
        invalid[9] = 0U;
        assert(!feed_motor_bytes(&device, invalid, sizeof(invalid), &event));
    }

    assert(!tjc_feed_motor_rx_byte(NULL, 0x55U, &event));
    assert(!tjc_feed_motor_rx_byte(&device, 0x55U, NULL));
}

int main(void)
{
    test_commands();
    test_validation_and_transport_error();
    test_data_head_selection();
    test_motor_event_parser();
    puts("tjc tests passed");
    return 0;
}
