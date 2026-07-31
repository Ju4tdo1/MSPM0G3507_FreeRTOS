#include <assert.h>
#include "cam_ready_gate.h"

int main(void)
{
    CamReadyGate gate;
    NudecObservation obs = { 1u, 0, 0, NUDEC_FLAG_VISION_READY | NUDEC_FLAG_PI_LINK_ALIVE | NUDEC_FLAG_PI_ARMED, 2u };
    CamReadyGate_Init(&gate);
    CamReadyGate_Update(&gate, &obs, true, true);
    CamReadyGate_Update(&gate, &obs, true, true);
    CamReadyGate_Update(&gate, &obs, true, true);
    assert(!CamReadyGate_IsReady(&gate));
    obs.sequence = 2u;
    CamReadyGate_Update(&gate, &obs, true, true);
    obs.sequence = 3u;
    CamReadyGate_Update(&gate, &obs, true, true);
    assert(CamReadyGate_IsReady(&gate));
    obs.task = 3u;
    obs.sequence = 4u;
    obs.status |= NUDEC_FLAG_BALL_VALID;
    obs.ball_x_tenth_mm = 51;
    CamReadyGate_Update(&gate, &obs, true, true);
    CamReadyGate_Update(&gate, &obs, true, true);
    CamReadyGate_Update(&gate, &obs, true, true);
    assert(!CamReadyGate_IsReady(&gate));
    return 0;
}
