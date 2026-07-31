#ifndef ZDT_BALL_CONTROL_H
#define ZDT_BALL_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/* Hardware tuning interface. Positive camera motion lowers angle by default. */
#ifndef ZDT_BALL_NEUTRAL_ANGLE_DEG
#define ZDT_BALL_NEUTRAL_ANGLE_DEG       (15.0f)
#endif
#ifndef ZDT_BALL_MIN_ANGLE_DEG
#define ZDT_BALL_MIN_ANGLE_DEG           (0.0f)
#endif
#ifndef ZDT_BALL_MAX_ANGLE_DEG
#define ZDT_BALL_MAX_ANGLE_DEG           (40.0f)
#endif
#ifndef ZDT_BALL_POSITION_DIRECTION
#define ZDT_BALL_POSITION_DIRECTION      (-1.0f)
#endif
#ifndef ZDT_BALL_SAMPLE_PERIOD_S
#define ZDT_BALL_SAMPLE_PERIOD_S         (0.05f)
#endif
#ifndef ZDT_BALL_VELOCITY_DEADBAND
#define ZDT_BALL_VELOCITY_DEADBAND       (20.0f)
#endif
#ifndef ZDT_BALL_VELOCITY_MAX
#define ZDT_BALL_VELOCITY_MAX            (4000.0f)
#endif
/* Start at zero; increase only after hardware sign and response tests. */
#ifndef ZDT_BALL_VELOCITY_FEEDFORWARD_K
#define ZDT_BALL_VELOCITY_FEEDFORWARD_K  (0.0035f)
#endif

typedef struct {
    bool initialized;
    uint16_t last_sequence;
    int16_t last_position_tenth_mm;
    float velocity_tenth_mm_s;
    float last_angle_deg;
} ZdtBallControl;

void ZdtBallControl_Init(ZdtBallControl *state);
bool ZdtBallControl_IsNewSequence(const ZdtBallControl *state,
                                  uint16_t sequence);
float ZdtBallControl_Update(ZdtBallControl *state, uint16_t sequence,
                            int16_t position_tenth_mm,
                            float correction_deg,
                            float velocity_feedforward_k);

#endif
