#include "cam_link_state.h"

#include <string.h>

#define CAM_LINK_OBSERVATION_TIMEOUT_MS 200u

static void begin_write(CamLinkState *state)
{
    state->version++;
}

static void end_write(CamLinkState *state)
{
    state->version++;
}

void CamLinkState_Init(CamLinkState *state)
{
    memset(state, 0, sizeof(*state));
}

void CamLinkState_PublishObservation(CamLinkState *state,
                                     const NudecObservation *observation,
                                     uint32_t now_ms)
{
    begin_write(state);
    state->snapshot.latest_observation = *observation;
    state->snapshot.last_observation_ms = now_ms;
    state->snapshot.observation_count++;
    state->snapshot.has_observation = true;
    end_write(state);
}

void CamLinkState_PublishAck(CamLinkState *state, const NudecAck *ack)
{
    begin_write(state);
    state->snapshot.latest_ack = *ack;
    state->snapshot.ack_count++;
    state->snapshot.has_ack = true;
    end_write(state);
}

void CamLinkState_RecordRxOverflow(CamLinkState *state)
{
    begin_write(state);
    state->snapshot.rx_overflow_count++;
    end_write(state);
}

void CamLinkState_AccumulateParserCounters(CamLinkState *state,
                                           uint32_t invalid_frames,
                                           uint32_t discarded_bytes)
{
    begin_write(state);
    state->snapshot.invalid_frame_count +=
        invalid_frames - state->parser_invalid_frames;
    state->snapshot.discarded_byte_count +=
        discarded_bytes - state->parser_discarded_bytes;
    state->parser_invalid_frames = invalid_frames;
    state->parser_discarded_bytes = discarded_bytes;
    end_write(state);
}

bool CamLinkState_IsObservationFresh(const CamLinkState *state, uint32_t now_ms)
{
    return state->snapshot.has_observation &&
           ((now_ms - state->snapshot.last_observation_ms) <=
            CAM_LINK_OBSERVATION_TIMEOUT_MS);
}

bool CamLinkState_ReadSnapshot(const CamLinkState *state,
                               CamLinkSnapshot *snapshot)
{
    uint32_t before;
    uint32_t after;

    do {
        before = state->version;
        if ((before & 1u) != 0u) {
            continue;
        }
        *snapshot = state->snapshot;
        after = state->version;
    } while ((before != after) || ((after & 1u) != 0u));

    return true;
}
