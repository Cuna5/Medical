#ifndef TJC_H
#define TJC_H

#include <stddef.h>
#include <stdint.h>

#include "app_types.h"

#define TJC_COMMAND_MAX_LENGTH 192U
#define TJC_MOTOR_FRAME_LENGTH 10U

typedef app_motor_action_t tjc_motor_action_t;

enum {
    TJC_MOTOR_STOP = APP_MOTOR_STOP,
    TJC_MOTOR_FORWARD = APP_MOTOR_FORWARD,
    TJC_MOTOR_BACKWARD = APP_MOTOR_BACKWARD
};

typedef struct {
    head_id_t axis;
    tjc_motor_action_t action;
} tjc_motor_event_t;

typedef app_status_t (*tjc_write_fn)(void *context, const uint8_t *data,
                                     size_t length, uint32_t timeout_ms);

typedef struct {
    void *context;
    tjc_write_fn write;
} tjc_transport_t;

typedef struct {
    tjc_transport_t transport;
    uint32_t command_count;
    uint32_t transmit_errors;
    uint8_t motor_rx_frame[TJC_MOTOR_FRAME_LENGTH];
    uint8_t motor_rx_length;
} tjc_t;

app_status_t tjc_init(tjc_t *device, const tjc_transport_t *transport);
app_status_t tjc_send_command(tjc_t *device, const char *command,
                              uint32_t timeout_ms);
app_status_t tjc_clear_boot_noise(tjc_t *device, uint32_t timeout_ms);
app_status_t tjc_show_page(tjc_t *device, const char *page_name,
                           uint32_t timeout_ms);
app_status_t tjc_set_text(tjc_t *device, const char *component_name,
                          const char *text, uint32_t timeout_ms);
app_status_t tjc_set_value(tjc_t *device, const char *component_name,
                           int32_t value, uint32_t timeout_ms);
app_status_t tjc_set_color(tjc_t *device, const char *component_name,
                           uint16_t rgb565, uint32_t timeout_ms);
app_status_t tjc_add_waveform(tjc_t *device, uint8_t component_id,
                              uint8_t channel, uint8_t value,
                              uint32_t timeout_ms);
/*
 * Incrementally decodes the TJC button frame:
 *   55 AA 01 <axis:0..2> <action:0..2> <CRC16-LE> FF FF FF
 * CRC-16/CCITT-FALSE covers the first five bytes.
 * Returns true only when a complete, valid motor event is produced.
 */
bool tjc_feed_motor_rx_byte(tjc_t *device, uint8_t byte,
                            tjc_motor_event_t *event);
void tjc_reset_motor_rx(tjc_t *device);
head_id_t tjc_select_ppg_head(const acquisition_frame_t *frame);
head_id_t tjc_select_pressure_head(const acquisition_frame_t *frame);

#endif
