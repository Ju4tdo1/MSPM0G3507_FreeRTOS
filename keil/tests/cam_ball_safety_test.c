#include <assert.h>
#include "cam_ball_safety.h"
int main(void) {
    CamBallSafety s; CamBallSafety_Init(&s);
    assert(CamBallSafety_Update(&s, true, true, 0u) == CAM_BALL_SAFETY_CLOSED_LOOP);
    assert(CamBallSafety_Update(&s, false, true, 100u) == CAM_BALL_SAFETY_HOLD);
    assert(CamBallSafety_Update(&s, false, true, 101u) == CAM_BALL_SAFETY_NEUTRAL);
    assert(CamBallSafety_Update(&s, true, true, 110u) == CAM_BALL_SAFETY_HOLD);
    assert(CamBallSafety_Update(&s, true, true, 120u) == CAM_BALL_SAFETY_HOLD);
    assert(CamBallSafety_Update(&s, true, true, 130u) == CAM_BALL_SAFETY_CLOSED_LOOP);
    return 0;
}
