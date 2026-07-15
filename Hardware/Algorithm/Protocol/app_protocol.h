#ifndef APP_PROTOCOL_H
#define APP_PROTOCOL_H

#include "app_types.h"

#define APP_PROTOCOL_SYNC          0xAA55U
#define APP_PROTOCOL_VERSION       1U
#define APP_PROTOCOL_MSG_RAW_FRAME 1U
#define APP_PROTOCOL_MAX_FRAME     192U

app_status_t app_protocol_encode_acquisition(const acquisition_frame_t *frame,
                                              uint32_t device_id,
                                              uint8_t *output, size_t capacity,
                                              size_t *encoded_length);

#endif
