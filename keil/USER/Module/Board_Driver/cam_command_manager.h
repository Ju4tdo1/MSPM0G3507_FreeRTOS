#ifndef CAM_COMMAND_MANAGER_H
#define CAM_COMMAND_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

#include "nudec_uart_protocol.h"

typedef struct {
    uint16_t sequence;
    uint16_t request_id;
    uint8_t command;
    uint8_t task;
    uint8_t attempt_count;
} CamCommandRequest;

typedef struct {
    CamCommandRequest pending;
    uint32_t last_send_ms;
    uint32_t last_ping_ok_ms;
    uint16_t next_sequence;
    uint16_t next_request_id;
    bool pending_valid;
} CamCommandManager;

void CamCommandManager_Init(CamCommandManager *manager);
uint16_t CamCommandManager_AllocateRequestId(CamCommandManager *manager);
void CamCommandManager_Begin(CamCommandManager *manager, uint8_t command,
                             uint8_t task, uint32_t now_ms);
bool CamCommandManager_GetPending(const CamCommandManager *manager,
                                  CamCommandRequest *request);
bool CamCommandManager_ShouldRetry(const CamCommandManager *manager,
                                   uint32_t now_ms);
bool CamCommandManager_Expire(CamCommandManager *manager, uint32_t now_ms);
bool CamCommandManager_CancelPendingPing(CamCommandManager *manager);
bool CamCommandManager_RecordRetry(CamCommandManager *manager, uint32_t now_ms);
bool CamCommandManager_ConsumeAck(CamCommandManager *manager,
                                  const NudecAck *ack, uint32_t now_ms);
bool CamCommandManager_IsPingHealthy(const CamCommandManager *manager,
                                     uint32_t now_ms);

#endif
