#include "tjc.h"

#include <ctype.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "app_crc.h"

#define TJC_MOTOR_HEADER_0 0x55U
#define TJC_MOTOR_HEADER_1 0xAAU
#define TJC_MOTOR_VERSION  0x01U
#define TJC_MOTOR_CRC_LENGTH 5U
#define TJC_FRAME_END      0xFFU

static bool sensor_specific_error(uint16_t quality_flags,
                                  uint16_t specific_error)
{
    bool legacy_error =
        ((quality_flags & APP_SAMPLE_SENSOR_ERROR) != 0U) &&
        ((quality_flags &
          (APP_SAMPLE_PRESSURE_ERROR | APP_SAMPLE_PPG_ERROR)) == 0U);

    return legacy_error || ((quality_flags & specific_error) != 0U);
}

static bool identifier_valid(const char *name)
{
    const unsigned char *cursor = (const unsigned char *)name;

    if ((name == NULL) || (*name == '\0')) return false;
    while (*cursor != '\0') {
        if (!(isalnum(*cursor) || (*cursor == '_') || (*cursor == '.'))) {
            return false;
        }
        ++cursor;
    }
    return true;
}

static bool text_valid(const char *text)
{
    const unsigned char *cursor = (const unsigned char *)text;

    if (text == NULL) return false;
    while (*cursor != '\0') {
        if ((*cursor < 0x20U) || (*cursor > 0x7EU) || (*cursor == '"') ||
            (*cursor == '\\')) {
            return false;
        }
        ++cursor;
    }
    return true;
}

app_status_t tjc_init(tjc_t *device, const tjc_transport_t *transport)
{
    if ((device == NULL) || (transport == NULL) || (transport->write == NULL)) {
        return APP_EINVAL;
    }
    (void)memset(device, 0, sizeof(*device));
    device->transport = *transport;
    return APP_OK;
}

app_status_t tjc_send_command(tjc_t *device, const char *command,
                              uint32_t timeout_ms)
{
    uint8_t frame[TJC_COMMAND_MAX_LENGTH];
    size_t command_length;
    app_status_t status;

    if ((device == NULL) || (device->transport.write == NULL) ||
        (command == NULL) || (timeout_ms == 0U)) {
        return APP_EINVAL;
    }
    command_length = strlen(command);
    if ((command_length == 0U) || (command_length > (sizeof(frame) - 3U))) {
        return APP_EOVERFLOW;
    }
    (void)memcpy(frame, command, command_length);
    frame[command_length] = 0xFFU;
    frame[command_length + 1U] = 0xFFU;
    frame[command_length + 2U] = 0xFFU;
    status = device->transport.write(device->transport.context, frame,
                                     command_length + 3U, timeout_ms);
    if (status == APP_OK) {
        ++device->command_count;
    } else {
        ++device->transmit_errors;
    }
    return status;
}

app_status_t tjc_clear_boot_noise(tjc_t *device, uint32_t timeout_ms)
{
    static const uint8_t clear_command[] = { 0x00U, 0xFFU, 0xFFU, 0xFFU };
    app_status_t status;

    if ((device == NULL) || (device->transport.write == NULL) ||
        (timeout_ms == 0U)) {
        return APP_EINVAL;
    }
    status = device->transport.write(device->transport.context, clear_command,
                                     sizeof(clear_command), timeout_ms);
    if (status == APP_OK) {
        ++device->command_count;
    } else {
        ++device->transmit_errors;
    }
    return status;
}

app_status_t tjc_show_page(tjc_t *device, const char *page_name,
                           uint32_t timeout_ms)
{
    char command[TJC_COMMAND_MAX_LENGTH];
    int written;

    if (!identifier_valid(page_name)) return APP_EINVAL;
    written = snprintf(command, sizeof(command), "page %s", page_name);
    if ((written < 0) || ((size_t)written >= sizeof(command))) return APP_EOVERFLOW;
    return tjc_send_command(device, command, timeout_ms);
}

app_status_t tjc_set_text(tjc_t *device, const char *component_name,
                          const char *text, uint32_t timeout_ms)
{
    char command[TJC_COMMAND_MAX_LENGTH];
    int written;

    if (!identifier_valid(component_name) || !text_valid(text)) return APP_EINVAL;
    written = snprintf(command, sizeof(command), "%s.txt=\"%s\"",
                       component_name, text);
    if ((written < 0) || ((size_t)written >= sizeof(command))) return APP_EOVERFLOW;
    return tjc_send_command(device, command, timeout_ms);
}

app_status_t tjc_set_value(tjc_t *device, const char *component_name,
                           int32_t value, uint32_t timeout_ms)
{
    char command[TJC_COMMAND_MAX_LENGTH];
    int written;

    if (!identifier_valid(component_name)) return APP_EINVAL;
    written = snprintf(command, sizeof(command), "%s.val=%" PRId32,
                       component_name, value);
    if ((written < 0) || ((size_t)written >= sizeof(command))) return APP_EOVERFLOW;
    return tjc_send_command(device, command, timeout_ms);
}

app_status_t tjc_set_color(tjc_t *device, const char *component_name,
                           uint16_t rgb565, uint32_t timeout_ms)
{
    char command[TJC_COMMAND_MAX_LENGTH];
    int written;

    if (!identifier_valid(component_name)) return APP_EINVAL;
    written = snprintf(command, sizeof(command), "%s.pco=%u",
                       component_name, (unsigned int)rgb565);
    if ((written < 0) || ((size_t)written >= sizeof(command))) {
        return APP_EOVERFLOW;
    }
    return tjc_send_command(device, command, timeout_ms);
}

app_status_t tjc_add_waveform(tjc_t *device, uint8_t component_id,
                              uint8_t channel, uint8_t value,
                              uint32_t timeout_ms)
{
    char command[TJC_COMMAND_MAX_LENGTH];
    int written;

    if (channel > 3U) return APP_EINVAL;
    written = snprintf(command, sizeof(command), "add %u,%u,%u",
                       (unsigned int)component_id, (unsigned int)channel,
                       (unsigned int)value);
    if ((written < 0) || ((size_t)written >= sizeof(command))) {
        return APP_EOVERFLOW;
    }
    return tjc_send_command(device, command, timeout_ms);
}

static bool motor_frame_valid(const uint8_t frame[TJC_MOTOR_FRAME_LENGTH])
{
    uint16_t received_crc = (uint16_t)frame[5] |
                            ((uint16_t)frame[6] << 8);

    return (frame[0] == TJC_MOTOR_HEADER_0) &&
           (frame[1] == TJC_MOTOR_HEADER_1) &&
           (frame[2] == TJC_MOTOR_VERSION) &&
           (frame[3] < (uint8_t)HEAD_COUNT) &&
           (frame[4] <= (uint8_t)TJC_MOTOR_BACKWARD) &&
           (received_crc == app_crc16_ccitt_false(
               frame, TJC_MOTOR_CRC_LENGTH)) &&
           (frame[7] == TJC_FRAME_END) &&
           (frame[8] == TJC_FRAME_END) &&
           (frame[9] == TJC_FRAME_END);
}

static void retain_possible_motor_header(tjc_t *device)
{
    uint8_t index;

    for (index = 1U; index < TJC_MOTOR_FRAME_LENGTH; ++index) {
        if (device->motor_rx_frame[index] == TJC_MOTOR_HEADER_0) {
            uint8_t remaining = (uint8_t)(TJC_MOTOR_FRAME_LENGTH - index);
            (void)memmove(device->motor_rx_frame,
                          &device->motor_rx_frame[index], remaining);
            device->motor_rx_length = remaining;
            return;
        }
    }
    device->motor_rx_length = 0U;
}

bool tjc_feed_motor_rx_byte(tjc_t *device, uint8_t byte,
                            tjc_motor_event_t *event)
{
    if ((device == NULL) || (event == NULL)) return false;

    if (device->motor_rx_length == 0U) {
        if (byte != TJC_MOTOR_HEADER_0) return false;
        device->motor_rx_frame[0] = byte;
        device->motor_rx_length = 1U;
        return false;
    }

    device->motor_rx_frame[device->motor_rx_length] = byte;
    ++device->motor_rx_length;
    if (device->motor_rx_length < TJC_MOTOR_FRAME_LENGTH) return false;

    if (motor_frame_valid(device->motor_rx_frame)) {
        event->axis = (head_id_t)device->motor_rx_frame[3];
        event->action = (tjc_motor_action_t)device->motor_rx_frame[4];
        device->motor_rx_length = 0U;
        return true;
    }

    retain_possible_motor_header(device);
    return false;
}

void tjc_reset_motor_rx(tjc_t *device)
{
    if (device != NULL) {
        device->motor_rx_length = 0U;
    }
}

head_id_t tjc_select_ppg_head(const acquisition_frame_t *frame)
{
    head_id_t head;

    if (frame == NULL) return HEAD_COUNT;
    for (head = HEAD_CUN; head < HEAD_COUNT;
        head = (head_id_t)(head + 1)) {
        const head_sample_t *sample = &frame->head[head];
        bool sensor_ok = !sensor_specific_error(
            sample->quality_flags, APP_SAMPLE_PPG_ERROR);
        bool has_data =
            ((sample->quality_flags & APP_SAMPLE_PPG_VALID) != 0U) ||
            ((sample->vital_flags &
              (APP_VITAL_PULSE_VALID | APP_VITAL_SPO2_VALID)) != 0U);

        if (sensor_ok && has_data) return head;
    }
    return HEAD_COUNT;
}

head_id_t tjc_select_pressure_head(const acquisition_frame_t *frame)
{
    head_id_t head;

    if (frame == NULL) return HEAD_COUNT;
    for (head = HEAD_CUN; head < HEAD_COUNT;
        head = (head_id_t)(head + 1)) {
        const head_sample_t *sample = &frame->head[head];
        bool sensor_ok = !sensor_specific_error(
            sample->quality_flags, APP_SAMPLE_PRESSURE_ERROR);
        bool has_data =
            ((sample->quality_flags & APP_SAMPLE_PRESSURE_VALID) != 0U) ||
            ((sample->vital_flags &
              APP_VITAL_PULSE_PRESSURE_VALID) != 0U);

        if (sensor_ok && has_data) return head;
    }
    return HEAD_COUNT;
}
