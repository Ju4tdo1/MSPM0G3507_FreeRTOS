#include "zdt_ball_control.h"

#include <math.h>

static float ZdtBallControl_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

void ZdtBallControl_Init(ZdtBallControl *state)
{
    *state = (ZdtBallControl){0};
    state->last_angle_deg = ZDT_BALL_NEUTRAL_ANGLE_DEG;
}

bool ZdtBallControl_IsNewSequence(const ZdtBallControl *state,
                                  uint16_t sequence)
{
    return !state->initialized || (state->last_sequence != sequence);
}

float ZdtBallControl_SmoothDeadzoneCompensation(float error)
{
    if (!isfinite(error)) {
        return 0.0f;
    }
    return ZDT_BALL_DEADZONE_COMPENSATION_MAX_DEG *
        tanhf(error / ZDT_BALL_DEADZONE_TRANSITION_ERROR);
}

float ZdtBallControl_Update(ZdtBallControl *state, uint16_t sequence,
                            int16_t position_tenth_mm,
                            float correction_deg,
                            float velocity_feedforward_k)
{
    float velocity;
    float angle;

    if (!ZdtBallControl_IsNewSequence(state, sequence)) {
        return state->last_angle_deg;
    }

    velocity = 0.0f;
    if (state->initialized) {
        velocity = ((float)position_tenth_mm -
                    (float)state->last_position_tenth_mm) /
                   ZDT_BALL_SAMPLE_PERIOD_S;
        if (fabsf(velocity) < ZDT_BALL_VELOCITY_DEADBAND) {
            velocity = 0.0f;
        }
        velocity = ZdtBallControl_Clamp(velocity,
                                        -ZDT_BALL_VELOCITY_MAX,
                                        ZDT_BALL_VELOCITY_MAX);
    }

    angle = ZDT_BALL_NEUTRAL_ANGLE_DEG + ZDT_BALL_POSITION_DIRECTION *
        (correction_deg + velocity_feedforward_k * velocity);
    if (!isfinite(angle)) {
        angle = ZDT_BALL_NEUTRAL_ANGLE_DEG;
    }

    state->initialized = true;
    state->last_sequence = sequence;
    state->last_position_tenth_mm = position_tenth_mm;
    state->velocity_tenth_mm_s = velocity;
    state->last_angle_deg = ZdtBallControl_Clamp(
        angle, ZDT_BALL_MIN_ANGLE_DEG, ZDT_BALL_MAX_ANGLE_DEG);
    return state->last_angle_deg;
}
