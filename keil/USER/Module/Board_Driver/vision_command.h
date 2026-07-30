/**
 * @file vision_command.h
 * @brief MaixCAM command/retry/ACK manager.
 *
 * START, STOP and PING share one non-zero request-id allocator.  A command is
 * transmitted at most three times with the same request id, 20 ms apart.
 * START/STOP always take priority over the periodic PING.
 */
#ifndef __VISION_COMMAND_H
#define __VISION_COMMAND_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    VISION_CMD_IDLE = 0,
    VISION_CMD_WAITING,
    VISION_CMD_ACK_OK,
    VISION_CMD_ACK_REJECTED,
    VISION_CMD_TIMEOUT
} VisionCommandResult;

typedef struct {
    uint8_t command;
    uint8_t task;
    uint8_t ack_result;
    uint8_t attempts;
    uint16_t request_id;
    VisionCommandResult result;
    uint32_t completed_ms;
} VisionCommandStatus;

void VisionCommand_Init(void);
void VisionCommand_Process(uint8_t current_task);

/** Queue and immediately transmit START/STOP once. */
bool VisionCommand_Request(uint8_t command, uint8_t task);

void VisionCommand_GetStatus(VisionCommandStatus *status);
bool VisionCommand_PingIsFresh(uint32_t now_ms);

#endif
