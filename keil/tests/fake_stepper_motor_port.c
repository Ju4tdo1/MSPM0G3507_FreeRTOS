#include "fake_stepper_motor_port.h"

#include <string.h>

#include "../USER/Module/Board_Device/stepper_motor_port.h"

#define FAKE_TIMER_CLOCK_HZ (1000000U)

static FakeStepperPortState gFakePort;

void FakeStepperPort_Reset(void)
{
    (void) memset(&gFakePort, 0, sizeof(gFakePort));
}

const FakeStepperPortState *FakeStepperPort_GetState(void)
{
    return &gFakePort;
}

void FakeStepperPort_SetLimit(
    StepperMotorDirection direction, bool active)
{
    if (direction == STEPPER_MOTOR_DIRECTION_FORWARD) {
        gFakePort.forward_limit = active;
    } else {
        gFakePort.reverse_limit = active;
    }
}

uint32_t StepperMotorPort_EnterCritical(void)
{
    return 0U;
}

void StepperMotorPort_ExitCritical(uint32_t key)
{
    (void) key;
}

void StepperMotorPort_Init(void)
{
}

void StepperMotorPort_AllOff(void)
{
    gFakePort.all_off_count++;
}

void StepperMotorPort_ApplyPhase(uint8_t phase)
{
    if (gFakePort.phase_count <
        (sizeof(gFakePort.phase_history) /
            sizeof(gFakePort.phase_history[0]))) {
        gFakePort.phase_history[gFakePort.phase_count] = phase;
    }
    gFakePort.phase_count++;
}

void StepperMotorPort_TimerStart(uint32_t period_ticks)
{
    gFakePort.timer_running = true;
    gFakePort.timer_start_count++;
    StepperMotorPort_TimerSetPeriod(period_ticks);
}

void StepperMotorPort_TimerSetPeriod(uint32_t period_ticks)
{
    if (gFakePort.timer_period_count <
        (sizeof(gFakePort.timer_period_history) /
            sizeof(gFakePort.timer_period_history[0]))) {
        gFakePort.timer_period_history[gFakePort.timer_period_count] =
            period_ticks;
    }
    gFakePort.timer_period_count++;
}

void StepperMotorPort_TimerStop(void)
{
    gFakePort.timer_running = false;
    gFakePort.timer_stop_count++;
}

uint32_t StepperMotorPort_GetTimerClockHz(void)
{
    return FAKE_TIMER_CLOCK_HZ;
}
