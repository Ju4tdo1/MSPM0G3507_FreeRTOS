#include "nudec_uart_protocol.h"

#include <string.h>


static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}


static void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}


static bool command_is_known(uint8_t command)
{
    return command == NUDEC_COMMAND_START
        || command == NUDEC_COMMAND_STOP
        || command == NUDEC_COMMAND_PING;
}


static bool ack_result_is_known(uint8_t result)
{
    return result <= NUDEC_ACK_UNSUPPORTED;
}


uint16_t nudec_crc16_ccitt(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;
    size_t index;
    uint8_t bit;

    for (index = 0; index < length; ++index) {
        crc ^= (uint16_t)data[index] << 8;
        for (bit = 0; bit < 8u; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}


bool nudec_encode_command(
    uint8_t frame[NUDEC_FRAME_SIZE],
    const NudecCommand *command
)
{
    uint16_t crc;

    if (
        frame == NULL
        || command == NULL
        || !command_is_known(command->command)
    ) {
        return false;
    }

    memset(frame, 0, NUDEC_FRAME_SIZE);
    frame[0] = NUDEC_FRAME_HEADER_0;
    frame[1] = NUDEC_FRAME_HEADER_1;
    frame[2] = NUDEC_PROTOCOL_VERSION;
    frame[3] = NUDEC_MESSAGE_COMMAND;
    write_u16_le(&frame[4], command->sequence);
    frame[6] = command->command;
    frame[7] = command->task;
    write_u16_le(&frame[8], command->request_id);
    crc = nudec_crc16_ccitt(frame, NUDEC_FRAME_BODY_SIZE);
    write_u16_le(&frame[12], crc);
    return true;
}


void nudec_parser_init(NudecFrameParser *parser)
{
    memset(parser, 0, sizeof(*parser));
}


static void resync_after_invalid_frame(NudecFrameParser *parser)
{
    uint8_t index;
    uint8_t old_length = parser->length;

    for (index = 1u; index + 1u < old_length; ++index) {
        if (
            parser->buffer[index] == NUDEC_FRAME_HEADER_0
            && parser->buffer[index + 1u] == NUDEC_FRAME_HEADER_1
        ) {
            memmove(
                parser->buffer,
                &parser->buffer[index],
                (size_t)(old_length - index)
            );
            parser->length = (uint8_t)(old_length - index);
            parser->discarded_bytes += index;
            return;
        }
    }

    if (parser->buffer[old_length - 1u] == NUDEC_FRAME_HEADER_0) {
        parser->buffer[0] = NUDEC_FRAME_HEADER_0;
        parser->length = 1u;
        parser->discarded_bytes += (uint32_t)(old_length - 1u);
    } else {
        parser->length = 0u;
        parser->discarded_bytes += old_length;
    }
}


static bool decode_observation(
    const uint8_t *frame,
    NudecRxMessage *message
)
{
    message->kind = NUDEC_RX_OBSERVATION;
    message->data.observation.sequence = read_u16_le(&frame[4]);
    message->data.observation.ball_x_tenth_mm = (
        (int16_t)read_u16_le(&frame[6])
    );
    message->data.observation.control_error_tenth_mm = (
        (int16_t)read_u16_le(&frame[8])
    );
    message->data.observation.status = frame[10];
    message->data.observation.task = frame[11];
    return true;
}


static bool decode_ack(const uint8_t *frame, NudecRxMessage *message)
{
    if (
        !command_is_known(frame[6])
        || !ack_result_is_known(frame[10])
        || (frame[11] & 0x80u) != 0u
    ) {
        return false;
    }
    message->kind = NUDEC_RX_ACK;
    message->data.ack.sequence = read_u16_le(&frame[4]);
    message->data.ack.command = frame[6];
    message->data.ack.task = frame[7];
    message->data.ack.request_id = read_u16_le(&frame[8]);
    message->data.ack.result = frame[10];
    message->data.ack.status = frame[11];
    return true;
}


static bool decode_frame(
    const uint8_t *frame,
    NudecRxMessage *message
)
{
    uint16_t received_crc;

    if (
        frame[0] != NUDEC_FRAME_HEADER_0
        || frame[1] != NUDEC_FRAME_HEADER_1
        || frame[2] != NUDEC_PROTOCOL_VERSION
    ) {
        return false;
    }

    received_crc = read_u16_le(&frame[NUDEC_FRAME_BODY_SIZE]);
    if (
        nudec_crc16_ccitt(frame, NUDEC_FRAME_BODY_SIZE)
        != received_crc
    ) {
        return false;
    }

    if (frame[3] == NUDEC_MESSAGE_OBSERVATION) {
        if ((frame[10] & 0x80u) != 0u) {
            return false;
        }
        return decode_observation(frame, message);
    }
    if (frame[3] == NUDEC_MESSAGE_ACK) {
        return decode_ack(frame, message);
    }
    return false;
}


bool nudec_parser_push(
    NudecFrameParser *parser,
    uint8_t byte,
    NudecRxMessage *message
)
{
    if (parser == NULL || message == NULL) {
        return false;
    }
    message->kind = NUDEC_RX_NONE;

    if (parser->length == 0u) {
        if (byte == NUDEC_FRAME_HEADER_0) {
            parser->buffer[0] = byte;
            parser->length = 1u;
        } else {
            parser->discarded_bytes += 1u;
        }
        return false;
    }

    if (parser->length == 1u && byte != NUDEC_FRAME_HEADER_1) {
        if (byte == NUDEC_FRAME_HEADER_0) {
            parser->discarded_bytes += 1u;
        } else {
            parser->length = 0u;
            parser->discarded_bytes += 2u;
        }
        return false;
    }

    parser->buffer[parser->length] = byte;
    parser->length += 1u;
    if (parser->length < NUDEC_FRAME_SIZE) {
        return false;
    }

    if (decode_frame(parser->buffer, message)) {
        parser->length = 0u;
        return true;
    }

    parser->invalid_frames += 1u;
    resync_after_invalid_frame(parser);
    return false;
}
