#include "cam_ready_gate.h"

void CamReadyGate_Init(CamReadyGate *gate) { *gate = (CamReadyGate){0}; }

void CamReadyGate_Update(CamReadyGate *gate, const NudecObservation *obs,
                         bool observation_fresh, bool ping_healthy)
{
    if (gate->has_sequence && gate->last_sequence == obs->sequence) return;
    gate->last_sequence = obs->sequence;
    gate->has_sequence = true;
    bool base = observation_fresh && ping_healthy && obs->task >= 2u && obs->task <= 6u &&
        (obs->status & (NUDEC_FLAG_VISION_READY | NUDEC_FLAG_PI_LINK_ALIVE | NUDEC_FLAG_PI_ARMED)) ==
        (NUDEC_FLAG_VISION_READY | NUDEC_FLAG_PI_LINK_ALIVE | NUDEC_FLAG_PI_ARMED) &&
        (obs->status & NUDEC_FLAG_TASK_DONE) == 0u;
    bool ball = obs->task == 2u || ((obs->status & NUDEC_FLAG_BALL_VALID) != 0u &&
        (obs->task == 6u || (obs->ball_x_tenth_mm >= -50 && obs->ball_x_tenth_mm <= 50)));
    if (!base || !ball) { gate->consecutive = 0u; gate->ready = false; return; }
    if (gate->task == obs->task) gate->consecutive++; else { gate->task = obs->task; gate->consecutive = 1u; }
    gate->ready = gate->consecutive >= 3u;
}

bool CamReadyGate_IsReady(const CamReadyGate *gate) { return gate->ready; }
