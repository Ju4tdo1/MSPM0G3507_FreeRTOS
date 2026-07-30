#ifndef CAM_BALL_SAFETY_H
#define CAM_BALL_SAFETY_H
#include <stdbool.h>
#include <stdint.h>
typedef enum { CAM_BALL_SAFETY_HOLD, CAM_BALL_SAFETY_NEUTRAL, CAM_BALL_SAFETY_CLOSED_LOOP } CamBallSafetyAction;
typedef struct { uint32_t last_valid_ms; uint8_t recovery_frames; bool neutral; } CamBallSafety;
void CamBallSafety_Init(CamBallSafety *state);
CamBallSafetyAction CamBallSafety_Update(CamBallSafety *state, bool ball_valid, bool observation_fresh, uint32_t now_ms);
#endif
