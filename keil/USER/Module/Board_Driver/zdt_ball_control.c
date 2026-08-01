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

bool ZdtBallControl_UpdateStaticFrictionWindow(ZdtBallControl *state,
                                               float error_cm)
{
    if (!isfinite(error_cm) ||
        fabsf(error_cm) > ZDT_BALL_STATIC_FRICTION_ACTIVE_ERROR_CM) {
        /* Any out-of-range frame cancels the accumulated hold time. */
        state->static_friction_in_window_frames = 0U;
        return false;
    }

    /* Saturate the counter once the required in-range duration is reached. */
    if (state->static_friction_in_window_frames <
        ZDT_BALL_STATIC_FRICTION_HOLD_FRAMES) {
        state->static_friction_in_window_frames++;
    }
    return state->static_friction_in_window_frames >=
        ZDT_BALL_STATIC_FRICTION_HOLD_FRAMES;
}

float ZdtBallControl_AccelerationCompensation(float acceleration_y)
{
    float normalized_acceleration;

    if (!isfinite(acceleration_y)) {
        return 0.0f;
    }
    normalized_acceleration = ZdtBallControl_Clamp(
        acceleration_y / 9.8f, -1.0f, 1.0f);
    return ZDT_BALL_ACCELERATION_COMPENSATION_K *
        asinf(normalized_acceleration);
}

static float ZdtBallControl_ApplyCorrection(ZdtBallControl *state,
                                            float correction_deg,
                                            float velocity_feedforward_k)
{
    float angle;
    float feedforward_velocity;

    feedforward_velocity = state->velocity_tenth_mm_s;
    if (fabsf(feedforward_velocity) <=
        ZDT_BALL_VELOCITY_FEEDFORWARD_DEADBAND) {
        feedforward_velocity = 0.0f;
    }
    angle = ZDT_BALL_NEUTRAL_ANGLE_DEG + ZDT_BALL_POSITION_DIRECTION *
        (correction_deg + velocity_feedforward_k *
         feedforward_velocity);
    if (!isfinite(angle)) {
        angle = ZDT_BALL_NEUTRAL_ANGLE_DEG;
    }

    state->last_angle_deg = ZdtBallControl_Clamp(
        angle, ZDT_BALL_MIN_ANGLE_DEG, ZDT_BALL_MAX_ANGLE_DEG);
    return state->last_angle_deg;
}

float ZdtBallControl_UpdateCorrection(ZdtBallControl *state,
                                      float correction_deg,
                                      float velocity_feedforward_k)
{
    return ZdtBallControl_ApplyCorrection(state, correction_deg,
                                           velocity_feedforward_k);
}

float ZdtBallControl_Update(ZdtBallControl *state, uint16_t sequence,
                            int16_t position_tenth_mm,
                            float correction_deg,
                            float velocity_feedforward_k)
{
    float velocity;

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

    state->initialized = true;
    state->last_sequence = sequence;
    state->last_position_tenth_mm = position_tenth_mm;
    state->velocity_tenth_mm_s = velocity;
    return ZdtBallControl_ApplyCorrection(state, correction_deg,
                                          velocity_feedforward_k);
}
