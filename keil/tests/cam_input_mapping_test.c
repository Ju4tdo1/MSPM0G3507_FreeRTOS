#include <assert.h>
#include <math.h>

#include "cam_input_mapping.h"

int main(void)
{
    NudecObservation observation = { 12u, -137, 42, NUDEC_FLAG_BALL_VALID, 6u };
    CamInputMapping mapping;

    CamInputMapping_FromObservation(&observation, &mapping);
    assert(mapping.task_mode == 6);
    assert(mapping.ball_position_tenth_mm == -137);
    assert(mapping.target_position_tenth_mm == -95);
    assert(fabsf(CamInputMapping_TargetPositionCm(&mapping) - (-0.95f)) <
           0.0001f);
    return 0;
}
