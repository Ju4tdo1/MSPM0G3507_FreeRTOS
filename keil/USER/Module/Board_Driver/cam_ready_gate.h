#ifndef CAM_READY_GATE_H
#define CAM_READY_GATE_H

#include <stdbool.h>
#include "nudec_uart_protocol.h"

typedef struct { uint8_t task; uint8_t consecutive; uint16_t last_sequence; bool has_sequence; bool ready; } CamReadyGate;
void CamReadyGate_Init(CamReadyGate *gate);
void CamReadyGate_Update(CamReadyGate *gate, const NudecObservation *obs,
                         bool observation_fresh, bool ping_healthy);
bool CamReadyGate_IsReady(const CamReadyGate *gate);
#endif
