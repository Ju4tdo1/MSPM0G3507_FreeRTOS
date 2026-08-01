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
    uint32_t frame_index;

    ZdtBallControl_Init(&state);
    angle = ZdtBallControl_Update(&state, 1u, 0, 0.0f, 0.0f);
    assert(nearly_equal(angle, ZDT_BALL_NEUTRAL_ANGLE_DEG));

    /* IMU compensation may change while the camera sequence is unchanged. */
    angle = ZdtBallControl_UpdateCorrection(&state, 1.0f, 0.0f);
    assert(nearly_equal(angle, ZDT_BALL_NEUTRAL_ANGLE_DEG - 1.0f));
    angle = ZdtBallControl_UpdateCorrection(&state, 2.0f, 0.0f);
    assert(nearly_equal(angle, ZDT_BALL_NEUTRAL_ANGLE_DEG - 2.0f));

    /* Feedforward must ignore small cached velocities, but keep larger ones. */
    state.velocity_tenth_mm_s =
        ZDT_BALL_VELOCITY_FEEDFORWARD_DEADBAND * 0.5f;
    angle = ZdtBallControl_UpdateCorrection(&state, 0.0f, 0.01f);
    assert(nearly_equal(angle, ZDT_BALL_NEUTRAL_ANGLE_DEG));
    state.velocity_tenth_mm_s =
        ZDT_BALL_VELOCITY_FEEDFORWARD_DEADBAND * 2.0f;
    angle = ZdtBallControl_UpdateCorrection(&state, 0.0f, 0.01f);
    assert(nearly_equal(
        angle,
        ZDT_BALL_NEUTRAL_ANGLE_DEG -
        ZDT_BALL_VELOCITY_FEEDFORWARD_DEADBAND * 0.02f));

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

    ZdtBallControl_Init(&state);
    assert(!ZdtBallControl_UpdateStaticFrictionWindow(&state, 3.1f));
    for (frame_index = 1U;
         frame_index < ZDT_BALL_STATIC_FRICTION_HOLD_FRAMES;
         frame_index++) {
        assert(!ZdtBallControl_UpdateStaticFrictionWindow(&state,
                                                          2.0f));
    }
    assert(ZdtBallControl_UpdateStaticFrictionWindow(&state, -2.0f));
    assert(!ZdtBallControl_UpdateStaticFrictionWindow(&state, -3.1f));
    assert(!ZdtBallControl_UpdateStaticFrictionWindow(&state, 2.0f));

    assert(nearly_equal(ZdtBallControl_AccelerationCompensation(0.0f),
                        0.0f));
    assert(ZdtBallControl_AccelerationCompensation(9.8f) > 0.0f);
    assert(ZdtBallControl_AccelerationCompensation(-9.8f) < 0.0f);
    assert(nearly_equal(ZdtBallControl_AccelerationCompensation(98.0f),
                        ZdtBallControl_AccelerationCompensation(9.8f)));
    return 0;
}
