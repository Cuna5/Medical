#include "app_protocol.h"

#include "app_crc.h"

typedef struct {
    uint8_t *data;
    size_t capacity;
    size_t length;
} writer_t;

static bool put_u8(writer_t *writer, uint8_t value)
{
    if (writer->length >= writer->capacity) return false;
    writer->data[writer->length++] = value;
    return true;
}

static bool put_u16(writer_t *writer, uint16_t value)
{
    return put_u8(writer, (uint8_t)value) && put_u8(writer, (uint8_t)(value >> 8));
}

static bool put_u32(writer_t *writer, uint32_t value)
{
    return put_u16(writer, (uint16_t)value) && put_u16(writer, (uint16_t)(value >> 16));
}

static bool put_u64(writer_t *writer, uint64_t value)
{
    return put_u32(writer, (uint32_t)value) && put_u32(writer, (uint32_t)(value >> 32));
}

app_status_t app_protocol_encode_acquisition(const acquisition_frame_t *frame,
                                              uint32_t device_id,
                                              uint8_t *output, size_t capacity,
                                              size_t *encoded_length)
{
    writer_t writer = {output, capacity, 0U};
    head_id_t head;
    size_t payload_length_index;
    size_t payload_start;
    uint16_t payload_length;
    uint16_t crc;

    if ((frame == NULL) || (output == NULL) || (encoded_length == NULL)) {
        return APP_EINVAL;
    }
    *encoded_length = 0U;
    if (!put_u16(&writer, APP_PROTOCOL_SYNC) ||
        !put_u8(&writer, APP_PROTOCOL_VERSION) ||
        !put_u8(&writer, APP_PROTOCOL_MSG_RAW_FRAME)) {
        return APP_EOVERFLOW;
    }
    payload_length_index = writer.length;
    if (!put_u16(&writer, 0U) || !put_u32(&writer, device_id) ||
        !put_u32(&writer, frame->sequence) || !put_u64(&writer, frame->timestamp_us)) {
        return APP_EOVERFLOW;
    }
    payload_start = writer.length;
    for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
        const head_sample_t *sample = &frame->head[head];
        if (!put_u32(&writer, sample->pressure_raw) ||
            !put_u32(&writer, (uint32_t)sample->pressure_pa) ||
            !put_u32(&writer, (uint32_t)sample->temperature_centi_c) ||
            !put_u16(&writer, sample->ppg_red_raw) ||
            !put_u16(&writer, sample->ppg_ir_raw) ||
            !put_u32(&writer, sample->ppg_sequence) ||
            !put_u16(&writer, sample->pulse_bpm_x10) ||
            !put_u16(&writer, sample->spo2_percent_x10) ||
            !put_u16(&writer, sample->perfusion_q15) ||
            !put_u16(&writer, sample->vital_flags) ||
            !put_u32(&writer, (uint32_t)sample->pressure_offset_us) ||
            !put_u32(&writer, (uint32_t)sample->ppg_offset_us) ||
            !put_u16(&writer, sample->quality_flags) ||
            !put_u16(&writer, frame->sqi[head])) {
            return APP_EOVERFLOW;
        }
    }
    if (!put_u16(&writer, (uint16_t)frame->imu.ax) ||
        !put_u16(&writer, (uint16_t)frame->imu.ay) ||
        !put_u16(&writer, (uint16_t)frame->imu.az) ||
        !put_u16(&writer, (uint16_t)frame->imu.gx) ||
        !put_u16(&writer, (uint16_t)frame->imu.gy) ||
        !put_u16(&writer, (uint16_t)frame->imu.gz) ||
        !put_u32(&writer, (uint32_t)frame->imu.offset_us) ||
        !put_u16(&writer, frame->imu.flags) ||
        !put_u32(&writer, frame->system_state) ||
        !put_u32(&writer, frame->fault_bits) ||
        !put_u16(&writer, frame->frame_flags)) {
        return APP_EOVERFLOW;
    }
    for (head = HEAD_CUN; head < HEAD_COUNT; head = (head_id_t)(head + 1)) {
        if (!put_u32(&writer, (uint32_t)frame->theta_steps[head])) {
            return APP_EOVERFLOW;
        }
    }

    if ((writer.length - payload_start) > UINT16_MAX) return APP_EOVERFLOW;
    payload_length = (uint16_t)(writer.length - payload_start);
    output[payload_length_index] = (uint8_t)payload_length;
    output[payload_length_index + 1U] = (uint8_t)(payload_length >> 8);
    crc = app_crc16_ccitt_false(output, writer.length);
    if (!put_u16(&writer, crc)) return APP_EOVERFLOW;
    *encoded_length = writer.length;
    return APP_OK;
}
