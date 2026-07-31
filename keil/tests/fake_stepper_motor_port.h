#ifndef FAKE_STEPPER_MOTOR_PORT_H
#define FAKE_STEPPER_MOTOR_PORT_H

#include <stdbool.h>
#include <stdint.h>

#include "../USER/Module/Board_Device/stepper_motor.h"

typedef struct {
    uint8_t phase_history[256];
    uint32_t phase_count;
    uint32_t timer_period_history[256];
    uint32_t timer_period_count;
    uint32_t timer_start_count;
    uint32_t timer_stop_count;
    uint32_t all_off_count;
    bool timer_running;
    bool forward_limit;
    bool reverse_limit;
} FakeStepperPortState;

void FakeStepperPort_Reset(void);
const FakeStepperPortState *FakeStepperPort_GetState(void);
void FakeStepperPort_SetLimit(
    StepperMotorDirection direction, bool active);

#endif
