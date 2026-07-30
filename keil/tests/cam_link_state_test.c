#include <assert.h>

#include "cam_link_state.h"

int main(void)
{
    CamLinkState state;
    NudecObservation observation = {
        7u, -12, 34, NUDEC_FLAG_BALL_VALID, 3u
    };
    NudecAck ack = {
        9u, NUDEC_COMMAND_PING, 3u, 4u, NUDEC_ACK_OK, NUDEC_FLAG_PI_ARMED
    };

    CamLinkState_Init(&state);
    CamLinkState_PublishObservation(&state, &observation, 1000u);
    assert(CamLinkState_IsObservationFresh(&state, 1200u));
    assert(!CamLinkState_IsObservationFresh(&state, 1201u));
    assert(state.snapshot.observation_count == 1u);
    assert(state.snapshot.latest_observation.sequence == 7u);

    CamLinkState_AccumulateParserCounters(&state, 2u, 3u);
    CamLinkState_AccumulateParserCounters(&state, 2u, 3u);
    assert(state.snapshot.invalid_frame_count == 2u);
    assert(state.snapshot.discarded_byte_count == 3u);

    CamLinkState_PublishAck(&state, &ack);
    CamLinkState_RecordRxOverflow(&state);
    assert(state.snapshot.ack_count == 1u);
    assert(state.snapshot.rx_overflow_count == 1u);
    assert(state.snapshot.latest_ack.request_id == 4u);
    return 0;
}
