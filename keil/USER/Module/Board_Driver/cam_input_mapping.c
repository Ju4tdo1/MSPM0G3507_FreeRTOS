#include "cam_input_mapping.h"

void CamInputMapping_FromObservation(const NudecObservation *observation,
                                     CamInputMapping *mapping)
{
    mapping->task_mode = (int16_t)observation->task;
    mapping->ball_position_tenth_mm = observation->ball_x_tenth_mm;
    mapping->target_position_tenth_mm = (int16_t)(
        observation->ball_x_tenth_mm + observation->control_error_tenth_mm);
}
