#include "cam_ball_safety.h"
void CamBallSafety_Init(CamBallSafety *state) { *state = (CamBallSafety){0}; }
CamBallSafetyAction CamBallSafety_Update(CamBallSafety *state, bool ball_valid, bool observation_fresh, uint32_t now_ms)
{
    if (!observation_fresh || (!ball_valid && now_ms - state->last_valid_ms > 100u)) {
        state->neutral = true; state->recovery_frames = 0u; return CAM_BALL_SAFETY_NEUTRAL;
    }
    if (!ball_valid) return CAM_BALL_SAFETY_HOLD;
    state->last_valid_ms = now_ms;
    if (!state->neutral) return CAM_BALL_SAFETY_CLOSED_LOOP;
    if (++state->recovery_frames < 3u) return CAM_BALL_SAFETY_HOLD;
    state->neutral = false; return CAM_BALL_SAFETY_CLOSED_LOOP;
}
