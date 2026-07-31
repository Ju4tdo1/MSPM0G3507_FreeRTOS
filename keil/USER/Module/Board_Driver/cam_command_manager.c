#include "cam_command_manager.h"

#define CAM_COMMAND_RETRY_MS 20u
#define CAM_COMMAND_MAX_ATTEMPTS 3u
#define CAM_PING_HEALTH_MS 2000u

void CamCommandManager_Init(CamCommandManager *manager)
{
    *manager = (CamCommandManager){0};
}

uint16_t CamCommandManager_AllocateRequestId(CamCommandManager *manager)
{
    manager->next_request_id++;
    if (manager->next_request_id == 0u) manager->next_request_id++;
    return manager->next_request_id;
}

void CamCommandManager_Begin(CamCommandManager *manager, uint8_t command,
                             uint8_t task, uint32_t now_ms)
{
    manager->next_sequence++;
    manager->pending.sequence = manager->next_sequence;
    manager->pending.request_id = CamCommandManager_AllocateRequestId(manager);
    manager->pending.command = command;
    manager->pending.task = task;
    manager->pending.attempt_count = 1u;
    manager->last_send_ms = now_ms;
    manager->pending_valid = true;
}

bool CamCommandManager_GetPending(const CamCommandManager *manager,
                                  CamCommandRequest *request)
{
    if (!manager->pending_valid) return false;
    *request = manager->pending;
    return true;
}

bool CamCommandManager_ShouldRetry(const CamCommandManager *manager,
                                   uint32_t now_ms)
{
    return manager->pending_valid &&
           manager->pending.command != NUDEC_COMMAND_PING &&
           manager->pending.attempt_count < CAM_COMMAND_MAX_ATTEMPTS &&
           (now_ms - manager->last_send_ms >= CAM_COMMAND_RETRY_MS);
}

bool CamCommandManager_Expire(CamCommandManager *manager, uint32_t now_ms)
{
    if (!manager->pending_valid ||
        manager->pending.attempt_count < CAM_COMMAND_MAX_ATTEMPTS ||
        now_ms - manager->last_send_ms < CAM_COMMAND_RETRY_MS) return false;
    manager->pending_valid = false;
    return true;
}

bool CamCommandManager_CancelPendingPing(CamCommandManager *manager)
{
    if (!manager->pending_valid || manager->pending.command != NUDEC_COMMAND_PING) return false;
    manager->pending_valid = false;
    return true;
}

bool CamCommandManager_RecordRetry(CamCommandManager *manager, uint32_t now_ms)
{
    if (!CamCommandManager_ShouldRetry(manager, now_ms)) return false;
    manager->pending.attempt_count++;
    manager->last_send_ms = now_ms;
    return true;
}

bool CamCommandManager_ConsumeAck(CamCommandManager *manager,
                                  const NudecAck *ack, uint32_t now_ms)
{
    if (!manager->pending_valid || ack->command != manager->pending.command ||
        ack->task != manager->pending.task || ack->request_id != manager->pending.request_id)
        return false;
    if (ack->command == NUDEC_COMMAND_PING && ack->result == NUDEC_ACK_OK)
        manager->last_ping_ok_ms = now_ms;
    manager->pending_valid = false;
    return true;
}

bool CamCommandManager_IsPingHealthy(const CamCommandManager *manager,
                                     uint32_t now_ms)
{
    return manager->last_ping_ok_ms != 0u &&
           now_ms - manager->last_ping_ok_ms <= CAM_PING_HEALTH_MS;
}
