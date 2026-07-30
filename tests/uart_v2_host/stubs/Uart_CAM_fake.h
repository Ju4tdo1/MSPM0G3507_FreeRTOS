#ifndef TEST_UART_CAM_FAKE_H
#define TEST_UART_CAM_FAKE_H
#include <stdbool.h>
#include <stdint.h>
#include "nudec_uart_protocol.h"
#include "uart_cam_ack_fifo.h"
#define UART_CAM_OBS_TIMEOUT_MS 200U
#define UART_CAM_PING_INTERVAL_MS 1000U
#define UART_CAM_CMD_RETRY_INTERVAL_MS 20U
#define UART_CAM_CMD_RETRY_MAX 3U
typedef struct {
    NudecObservation latest_obs;
    NudecAck latest_ack;
    uint32_t last_obs_ms;
    uint32_t last_ball_valid_ms;
    uint32_t last_ack_ms;
    uint32_t last_ping_ok_ms;
    uint16_t last_obs_sequence;
    uint32_t observation_count;
    uint32_t ack_count;
    uint32_t ping_ok_count;
    uint32_t invalid_frame_count;
    uint32_t discarded_byte_count;
    uint32_t rx_overflow_count;
    uint32_t ack_queue_overflow_count;
    bool has_observation;
    bool has_ack;
} CamState;
extern CamState g_cam;
void Uart_CAM_GetSnapshot(CamState *snapshot);
bool Uart_CAM_PopAck(NudecAck *ack);
void Uart_CAM_RecordPingOk(uint32_t now_ms);
bool Uart_CAM_SendCommand(uint8_t cmd, uint8_t task, uint16_t request_id,
                          uint16_t sequence);
uint32_t Uart_CAM_GetTickMs(void);
#endif
