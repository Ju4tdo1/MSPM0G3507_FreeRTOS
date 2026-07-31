#include <assert.h>

#include "cam_command_manager.h"

int main(void)
{
    CamCommandManager manager;
    CamCommandRequest request;
    NudecAck ack = { 17u, NUDEC_COMMAND_PING, 3u, 1u, NUDEC_ACK_OK, 0u };

    CamCommandManager_Init(&manager);
    assert(CamCommandManager_AllocateRequestId(&manager) == 1u);
    assert(CamCommandManager_AllocateRequestId(&manager) == 2u);

    CamCommandManager_Begin(&manager, NUDEC_COMMAND_START, 3u, 1000u);
    assert(CamCommandManager_GetPending(&manager, &request));
    assert(request.request_id == 3u);
    assert(request.sequence == 1u);
    assert(request.attempt_count == 1u);
    assert(!CamCommandManager_ShouldRetry(&manager, 1019u));
    assert(CamCommandManager_ShouldRetry(&manager, 1020u));
    assert(CamCommandManager_RecordRetry(&manager, 1020u));
    assert(request.request_id == 3u);

    ack.command = NUDEC_COMMAND_START;
    ack.request_id = request.request_id;
    assert(CamCommandManager_ConsumeAck(&manager, &ack, 1025u));
    assert(!CamCommandManager_GetPending(&manager, &request));
    CamCommandManager_Begin(&manager, NUDEC_COMMAND_PING, 3u, 1026u);
    assert(CamCommandManager_GetPending(&manager, &request));
    ack.command = NUDEC_COMMAND_PING;
    ack.request_id = request.request_id;
    assert(CamCommandManager_ConsumeAck(&manager, &ack, 1026u));
    assert(CamCommandManager_IsPingHealthy(&manager, 3026u));
    assert(!CamCommandManager_IsPingHealthy(&manager, 3027u));

    CamCommandManager_Begin(&manager, NUDEC_COMMAND_START, 3u, 4000u);
    assert(CamCommandManager_GetPending(&manager, &request));
    ack.command = NUDEC_COMMAND_STOP;
    ack.request_id = request.request_id;
    assert(!CamCommandManager_ConsumeAck(&manager, &ack, 4001u));
    assert(CamCommandManager_GetPending(&manager, &request));

    CamCommandManager_Begin(&manager, NUDEC_COMMAND_STOP, 3u, 5000u);
    assert(CamCommandManager_RecordRetry(&manager, 5020u));
    assert(CamCommandManager_RecordRetry(&manager, 5040u));
    assert(!CamCommandManager_ShouldRetry(&manager, 5060u));
    assert(CamCommandManager_Expire(&manager, 5060u));
    assert(!CamCommandManager_GetPending(&manager, &request));

    CamCommandManager_Begin(&manager, NUDEC_COMMAND_PING, 3u, 6000u);
    assert(CamCommandManager_CancelPendingPing(&manager));
    assert(!CamCommandManager_GetPending(&manager, &request));
    assert(!CamCommandManager_CancelPendingPing(&manager));

    CamCommandManager_Begin(&manager, NUDEC_COMMAND_PING, 3u, 7000u);
    assert(!CamCommandManager_ShouldRetry(&manager, 7020u));
    return 0;
}
