#ifndef NUDEC_UART_PROTOCOL_H
#define NUDEC_UART_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NUDEC_FRAME_SIZE 14u
#define NUDEC_FRAME_BODY_SIZE 12u
#define NUDEC_FRAME_HEADER_0 0xA5u
#define NUDEC_FRAME_HEADER_1 0x5Au
#define NUDEC_PROTOCOL_VERSION 2u
#define NUDEC_MESSAGE_OBSERVATION 0x01u
#define NUDEC_MESSAGE_COMMAND 0x10u
#define NUDEC_MESSAGE_ACK 0x11u

#define NUDEC_FLAG_BALL_VALID 0x01u
#define NUDEC_FLAG_SYSTEM_RUNNING 0x02u
#define NUDEC_FLAG_VISION_READY 0x04u
#define NUDEC_FLAG_PI_LINK_ALIVE 0x08u
#define NUDEC_FLAG_PI_ARMED 0x10u
#define NUDEC_FLAG_PI_RECORDING 0x20u
#define NUDEC_FLAG_TASK_DONE 0x40u

#define NUDEC_COMMAND_START 1u
#define NUDEC_COMMAND_STOP 2u
#define NUDEC_COMMAND_PING 3u

#define NUDEC_ACK_OK 0u
#define NUDEC_ACK_TASK_MISMATCH 1u
#define NUDEC_ACK_NOT_READY 2u
#define NUDEC_ACK_STATE_CONFLICT 3u
#define NUDEC_ACK_BAD_REQUEST_ID 4u
#define NUDEC_ACK_UNSUPPORTED 5u

typedef struct {
    uint16_t sequence;
    int16_t ball_x_tenth_mm;
    int16_t control_error_tenth_mm;
    uint8_t status;
    uint8_t task;
} NudecObservation;

typedef struct {
    uint16_t sequence;
    uint8_t command;
    uint8_t task;
    uint16_t request_id;
} NudecCommand;

typedef struct {
    uint16_t sequence;
    uint8_t command;
    uint8_t task;
    uint16_t request_id;
    uint8_t result;
    uint8_t status;
} NudecAck;

typedef enum {
    NUDEC_RX_NONE = 0,
    NUDEC_RX_OBSERVATION,
    NUDEC_RX_ACK
} NudecRxKind;

typedef struct {
    NudecRxKind kind;
    union {
        NudecObservation observation;
        NudecAck ack;
    } data;
} NudecRxMessage;

typedef struct {
    uint8_t buffer[NUDEC_FRAME_SIZE];
    uint8_t length;
    uint32_t discarded_bytes;
    uint32_t invalid_frames;
} NudecFrameParser;

uint16_t nudec_crc16_ccitt(const uint8_t *data, size_t length);
bool nudec_encode_command(
    uint8_t frame[NUDEC_FRAME_SIZE],
    const NudecCommand *command
);
void nudec_parser_init(NudecFrameParser *parser);
bool nudec_parser_push(
    NudecFrameParser *parser,
    uint8_t byte,
    NudecRxMessage *message
);

#endif
