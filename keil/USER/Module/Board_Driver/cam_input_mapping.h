#ifndef CAM_INPUT_MAPPING_H
#define CAM_INPUT_MAPPING_H

#include <stdint.h>
#include "nudec_uart_protocol.h"

typedef struct {
    int16_t task_mode;
    int16_t ball_position_tenth_mm;
} CamInputMapping;

void CamInputMapping_FromObservation(const NudecObservation *observation,
                                     CamInputMapping *mapping);

#endif
