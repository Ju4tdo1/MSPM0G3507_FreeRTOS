#include "vision_command.h"

#include "FreeRTOS.h"
#include "task.h"
#include "Uart_CAM.h"
#include "nudec_uart_protocol.h"

#define VISION_COMMAND_ACK_TIMEOUT_MS 200U
#define VISION_COMMAND_PING_FRESH_MS  2000U

typedef struct {
    VisionCommandStatus public_status;
    uint16_t next_request_id;
    uint16_t next_sequence;
    uint32_t first_send_ms;
    uint32_t last_send_ms;
    uint32_t last_ping_request_ms;
    uint32_t seen_ack_count;
    bool active;
} VisionCommandContext;

static VisionCommandContext g_command;

static uint16_t next_nonzero(uint16_t *value)
{
    uint16_t result = *value;
    (*value)++;
    if (*value == 0U)
    {
        *value = 1U;
    }
    return result;
}

static void transmit_pending(uint32_t now_ms)
{
    if (Uart_CAM_SendCommand(g_command.public_status.command,
                             g_command.public_status.task,
                             g_command.public_status.request_id,
                             next_nonzero(&g_command.next_sequence)))
    {
        g_command.public_status.attempts++;
        g_command.last_send_ms = now_ms;
        if (g_command.public_status.attempts == 1U)
        {
            g_command.first_send_ms = now_ms;
        }
    }
}

static bool begin_command(uint8_t command, uint8_t task, uint32_t now_ms)
{
    if (task < 2U || task > 6U)
    {
        return false;
    }
    if (command != NUDEC_COMMAND_START
        && command != NUDEC_COMMAND_STOP
        && command != NUDEC_COMMAND_PING)
    {
        return false;
    }

    g_command.active = true;
    g_command.public_status.command = command;
    g_command.public_status.task = task;
    g_command.public_status.ack_result = NUDEC_ACK_UNSUPPORTED;
    g_command.public_status.attempts = 0U;
    g_command.public_status.request_id =
        next_nonzero(&g_command.next_request_id);
    g_command.public_status.result = VISION_CMD_WAITING;
    g_command.public_status.completed_ms = 0U;
    transmit_pending(now_ms);
    return true;
}

void VisionCommand_Init(void)
{
    g_command.public_status.command = 0U;
    g_command.public_status.task = 0U;
    g_command.public_status.ack_result = NUDEC_ACK_UNSUPPORTED;
    g_command.public_status.attempts = 0U;
    g_command.public_status.request_id = 0U;
    g_command.public_status.result = VISION_CMD_IDLE;
    g_command.public_status.completed_ms = 0U;
    g_command.next_request_id = 1U;
    g_command.next_sequence = 1U;
    g_command.first_send_ms = 0U;
    g_command.last_send_ms = 0U;
    g_command.last_ping_request_ms = 0U;
    g_command.seen_ack_count = 0U;
    g_command.active = false;
}

bool VisionCommand_Request(uint8_t command, uint8_t task)
{
    uint32_t now_ms = Uart_CAM_GetTickMs();

    if (command != NUDEC_COMMAND_START && command != NUDEC_COMMAND_STOP)
    {
        return false;
    }

    /*
     * A local START/STOP action has priority over an outstanding PING.
     * STOP may also replace a still-pending START when a task finishes early.
     */
    if (g_command.active
        && g_command.public_status.command != NUDEC_COMMAND_PING
        && command != NUDEC_COMMAND_STOP)
    {
        return false;
    }
    return begin_command(command, task, now_ms);
}

void VisionCommand_Process(uint8_t current_task)
{
    CamState cam;
    uint32_t now_ms = Uart_CAM_GetTickMs();

    Uart_CAM_GetSnapshot(&cam);

    if (cam.ack_count != g_command.seen_ack_count)
    {
        g_command.seen_ack_count = cam.ack_count;
        if (g_command.active
            && cam.latest_ack.command == g_command.public_status.command
            && cam.latest_ack.task == g_command.public_status.task
            && cam.latest_ack.request_id
               == g_command.public_status.request_id)
        {
            g_command.public_status.ack_result = cam.latest_ack.result;
            g_command.public_status.completed_ms = now_ms;
            g_command.public_status.result =
                (cam.latest_ack.result == NUDEC_ACK_OK)
                ? VISION_CMD_ACK_OK : VISION_CMD_ACK_REJECTED;
            if (cam.latest_ack.result == NUDEC_ACK_OK
                && cam.latest_ack.command == NUDEC_COMMAND_PING)
            {
                Uart_CAM_RecordPingOk(now_ms);
            }
            g_command.active = false;
        }
    }

    if (g_command.active)
    {
        if (g_command.public_status.attempts < UART_CAM_CMD_RETRY_MAX
            && (now_ms - g_command.last_send_ms)
               >= UART_CAM_CMD_RETRY_INTERVAL_MS)
        {
            transmit_pending(now_ms);
        }
        if ((now_ms - g_command.first_send_ms)
            >= VISION_COMMAND_ACK_TIMEOUT_MS)
        {
            g_command.public_status.result = VISION_CMD_TIMEOUT;
            g_command.public_status.completed_ms = now_ms;
            g_command.active = false;
        }
        return;
    }

    if ((now_ms - g_command.last_ping_request_ms)
        >= UART_CAM_PING_INTERVAL_MS)
    {
        g_command.last_ping_request_ms = now_ms;
        if (current_task < 2U || current_task > 6U)
        {
            current_task = 2U;
        }
        (void)begin_command(NUDEC_COMMAND_PING, current_task, now_ms);
    }
}

void VisionCommand_GetStatus(VisionCommandStatus *status)
{
    if (status == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *status = g_command.public_status;
    taskEXIT_CRITICAL();
}

bool VisionCommand_PingIsFresh(uint32_t now_ms)
{
    CamState cam;
    Uart_CAM_GetSnapshot(&cam);
    return cam.ping_ok_count > 0U
        && (now_ms - cam.last_ping_ok_ms) <= VISION_COMMAND_PING_FRESH_MS;
}
