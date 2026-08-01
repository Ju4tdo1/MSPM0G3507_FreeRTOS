#ifndef CAM_INPUT_MAPPING_H
#define CAM_INPUT_MAPPING_H

#include <stdint.h>
#include "nudec_uart_protocol.h"

typedef struct {
    int16_t task_mode;
    int16_t ball_position_tenth_mm;
    /* CAM 不直接发送目标位置；由实时位置加控制误差推导。 */
    int16_t target_position_tenth_mm;
} CamInputMapping;

void CamInputMapping_FromObservation(const NudecObservation *observation,
                                     CamInputMapping *mapping);

/* Convert the CAM target position from 0.1 mm to the Ball_Targat unit (cm). */
float CamInputMapping_TargetPositionCm(const CamInputMapping *mapping);

#endif
