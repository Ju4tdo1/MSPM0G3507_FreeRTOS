#ifndef NUDEC_UART_PROTOCOL_H
#define NUDEC_UART_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* UART v2 固定 14 字节：A5 5A、版本、类型、数据区、CRC16。 */
#define NUDEC_FRAME_SIZE 14u
#define NUDEC_FRAME_BODY_SIZE 12u
#define NUDEC_FRAME_HEADER_0 0xA5u
#define NUDEC_FRAME_HEADER_1 0x5Au
#define NUDEC_PROTOCOL_VERSION 2u
/* 帧方向：观测帧和 ACK 由 CAM 发往 MSPM0；命令帧由 MSPM0 发往 CAM。 */
#define NUDEC_MESSAGE_OBSERVATION 0x01u
#define NUDEC_MESSAGE_COMMAND 0x10u
#define NUDEC_MESSAGE_ACK 0x11u

/* Observation/ACK 状态位；ACK 的 status 表示 CAM 回复时刻的实时状态。 */
#define NUDEC_FLAG_BALL_VALID 0x01u
#define NUDEC_FLAG_SYSTEM_RUNNING 0x02u
#define NUDEC_FLAG_VISION_READY 0x04u
#define NUDEC_FLAG_PI_LINK_ALIVE 0x08u
#define NUDEC_FLAG_PI_ARMED 0x10u
#define NUDEC_FLAG_PI_RECORDING 0x20u
#define NUDEC_FLAG_TASK_DONE 0x40u

/* 命令字节；同一 START/STOP 物理动作重发时必须保留相同 request_id。 */
#define NUDEC_COMMAND_START 1u
#define NUDEC_COMMAND_STOP 2u
#define NUDEC_COMMAND_PING 3u

/* ACK 结果；有效匹配必须同时回显 command、task 和 request_id。 */
#define NUDEC_ACK_OK 0u
#define NUDEC_ACK_TASK_MISMATCH 1u
#define NUDEC_ACK_NOT_READY 2u
#define NUDEC_ACK_STATE_CONFLICT 3u
#define NUDEC_ACK_BAD_REQUEST_ID 4u
#define NUDEC_ACK_UNSUPPORTED 5u

typedef struct {
    /* 协议中所有多字节字段均为小端字节序。 */
    uint16_t sequence;
    /* 带符号钢球位置和 CAM 已计算的控制误差，单位均为 0.1 mm。 */
    int16_t ball_x_tenth_mm;
    int16_t control_error_tenth_mm;
    uint8_t status;
    uint8_t task;
} NudecObservation;

typedef struct {
    /* sequence 为 MSPM0 命令帧序号；request_id 必须非零。 */
    uint16_t sequence;
    uint8_t command;
    uint8_t task;
    uint16_t request_id;
} NudecCommand;

typedef struct {
    /* CAM 回显请求标识，并携带当前状态和处理结果。 */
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
