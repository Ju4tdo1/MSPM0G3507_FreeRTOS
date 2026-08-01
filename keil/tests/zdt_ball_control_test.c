#include <assert.h>
#include <math.h>

#include "zdt_ball_control.h"

static bool nearly_equal(float left, float right)
{
    return fabsf(left - right) < 0.001f;
}

int main(void)
{
    ZdtBallControl state;
    float angle;

    ZdtBallControl_Init(&state);
    angle = ZdtBallControl_Update(&state, 1u, 0, 0.0f, 0.0f);
    assert(nearly_equal(angle, ZDT_BALL_NEUTRAL_ANGLE_DEG));

    assert(ZdtBallControl_IsNewSequence(&state, 2u));
    angle = ZdtBallControl_Update(&state, 2u, 100, 2.0f, 0.001f);
    assert(nearly_equal(state.velocity_tenth_mm_s, 2000.0f));
    assert(nearly_equal(angle, ZDT_BALL_NEUTRAL_ANGLE_DEG - 4.0f));

    assert(!ZdtBallControl_IsNewSequence(&state, 2u));
    angle = ZdtBallControl_Update(&state, 2u, 300, 30.0f, 1.0f);
    assert(nearly_equal(state.velocity_tenth_mm_s, 2000.0f));
    assert(nearly_equal(angle, ZDT_BALL_NEUTRAL_ANGLE_DEG - 4.0f));

    angle = ZdtBallControl_Update(&state, 3u, 100, -100.0f, 0.0f);
    assert(nearly_equal(angle, 40.0f));
    angle = ZdtBallControl_Update(&state, 4u, 100, 100.0f, 0.0f);
    assert(nearly_equal(angle, 0.0f));

    assert(nearly_equal(ZdtBallControl_SmoothDeadzoneCompensation(0.0f),
                        0.0f));
    assert(ZdtBallControl_SmoothDeadzoneCompensation(1.0f) > 0.0f);
    assert(ZdtBallControl_SmoothDeadzoneCompensation(-1.0f) < 0.0f);
    assert(nearly_equal(ZdtBallControl_SmoothDeadzoneCompensation(0.2f),
                        -ZdtBallControl_SmoothDeadzoneCompensation(-0.2f)));
    return 0;
}
