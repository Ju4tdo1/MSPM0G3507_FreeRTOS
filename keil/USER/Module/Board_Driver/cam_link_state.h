#ifndef CAM_LINK_STATE_H
#define CAM_LINK_STATE_H

#include <stdbool.h>
#include <stdint.h>

#include "nudec_uart_protocol.h"

typedef struct {
    NudecObservation latest_observation;
    NudecAck latest_ack;
    uint32_t last_observation_ms;
    uint32_t observation_count;
    uint32_t ack_count;
    uint32_t invalid_frame_count;
    uint32_t discarded_byte_count;
    uint32_t rx_overflow_count;
    bool has_observation;
    bool has_ack;
} CamLinkSnapshot;

typedef struct {
    volatile uint32_t version;
    CamLinkSnapshot snapshot;
    uint32_t parser_invalid_frames;
    uint32_t parser_discarded_bytes;
} CamLinkState;

void CamLinkState_Init(CamLinkState *state);
void CamLinkState_PublishObservation(CamLinkState *state,
                                     const NudecObservation *observation,
                                     uint32_t now_ms);
void CamLinkState_PublishAck(CamLinkState *state, const NudecAck *ack);
void CamLinkState_RecordRxOverflow(CamLinkState *state);
void CamLinkState_AccumulateParserCounters(CamLinkState *state,
                                           uint32_t invalid_frames,
                                           uint32_t discarded_bytes);
bool CamLinkState_IsObservationFresh(const CamLinkState *state, uint32_t now_ms);
bool CamLinkState_ReadSnapshot(const CamLinkState *state,
                               CamLinkSnapshot *snapshot);

#endif
