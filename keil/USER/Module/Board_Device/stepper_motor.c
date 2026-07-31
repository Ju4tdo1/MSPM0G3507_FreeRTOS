#include "stepper_motor.h"

#include <stddef.h>
#include <string.h>

#include "stepper_motor_config.h"
#include "stepper_motor_port.h"

typedef struct {
    volatile StepperMotorStatus status;
    volatile bool enabled;
    volatile bool stop_requested;
    uint8_t phase;
    StepperMotorLimitCallback limit_callback;
    void *limit_context;
} StepperMotorControl;

static StepperMotorControl gStepper;

static bool StepperMotor_IsDirectionValid(StepperMotorDirection direction)
{
    return (direction == STEPPER_MOTOR_DIRECTION_FORWARD) ||
           (direction == STEPPER_MOTOR_DIRECTION_REVERSE);
}

static bool StepperMotor_IsMotionState(StepperMotorState state)
{
    return (state == STEPPER_MOTOR_STATE_ACCELERATING) ||
           (state == STEPPER_MOTOR_STATE_RUNNING) ||
           (state == STEPPER_MOTOR_STATE_DECELERATING);
}

static uint32_t StepperMotor_SpeedToPeriod(uint32_t speed_sps)
{
    uint32_t timer_hz = StepperMotorPort_GetTimerClockHz();
    uint64_t ticks =
        ((uint64_t) timer_hz + ((uint64_t) speed_sps / 2ULL)) /
        (uint64_t) speed_sps;

    if (ticks > ((uint64_t) UINT32_MAX + 1ULL)) {
        return UINT32_MAX;
    }
    return (ticks > 1ULL) ? (uint32_t) (ticks - 1ULL) : 1U;
}

static StepperMotorDirection StepperMotor_GetPhysicalDirection(
    StepperMotorDirection direction)
{
#if (STEPPER_MOTOR_REVERSE_DIRECTION != 0U)
    return (direction == STEPPER_MOTOR_DIRECTION_FORWARD)
               ? STEPPER_MOTOR_DIRECTION_REVERSE
               : STEPPER_MOTOR_DIRECTION_FORWARD;
#else
    return direction;
#endif
}

static bool StepperMotor_IsLimitActive(StepperMotorDirection direction)
{
    return (gStepper.limit_callback != NULL) &&
           gStepper.limit_callback(direction, gStepper.limit_context);
}

static void StepperMotor_FinishHolding(StepperMotorState state)
{
    StepperMotorPort_TimerStop();
    gStepper.stop_requested = false;
    gStepper.status.state = state;
    gStepper.status.current_speed_sps = 0U;
    gStepper.status.continuous = false;
}

static uint32_t StepperMotor_GetSpeedDelta(uint32_t speed_sps)
{
    uint32_t delta = STEPPER_MOTOR_ACCELERATION_SPS2 / speed_sps;

    return (delta == 0U) ? 1U : delta;
}

static uint32_t StepperMotor_GetBrakingSteps(uint32_t speed_sps)
{
    uint64_t speed_squared;
    uint64_t start_squared;
    uint64_t denominator;

    if (speed_sps <= STEPPER_MOTOR_START_SPEED_SPS) {
        return 0U;
    }

    speed_squared = (uint64_t) speed_sps * (uint64_t) speed_sps;
    start_squared = (uint64_t) STEPPER_MOTOR_START_SPEED_SPS *
                    (uint64_t) STEPPER_MOTOR_START_SPEED_SPS;
    denominator = 2ULL * (uint64_t) STEPPER_MOTOR_ACCELERATION_SPS2;

    return (uint32_t) ((speed_squared - start_squared + denominator - 1ULL) /
                       denominator);
}

static void StepperMotor_Accelerate(void)
{
    uint32_t delta;
    uint32_t new_speed;

    if (gStepper.status.current_speed_sps >=
        gStepper.status.target_speed_sps) {
        gStepper.status.current_speed_sps =
            gStepper.status.target_speed_sps;
        gStepper.status.state = STEPPER_MOTOR_STATE_RUNNING;
        return;
    }

    delta = StepperMotor_GetSpeedDelta(
        gStepper.status.current_speed_sps);
    new_speed = gStepper.status.current_speed_sps + delta;
    if ((new_speed < gStepper.status.current_speed_sps) ||
        (new_speed >= gStepper.status.target_speed_sps)) {
        new_speed = gStepper.status.target_speed_sps;
        gStepper.status.state = STEPPER_MOTOR_STATE_RUNNING;
    } else {
        gStepper.status.state = STEPPER_MOTOR_STATE_ACCELERATING;
    }
    gStepper.status.current_speed_sps = new_speed;
}

static bool StepperMotor_Decelerate(void)
{
    uint32_t delta;

    if (gStepper.status.current_speed_sps <=
        STEPPER_MOTOR_START_SPEED_SPS) {
        gStepper.status.current_speed_sps =
            STEPPER_MOTOR_START_SPEED_SPS;
        return true;
    }

    delta = StepperMotor_GetSpeedDelta(
        gStepper.status.current_speed_sps);
    if (gStepper.status.current_speed_sps <=
        (STEPPER_MOTOR_START_SPEED_SPS + delta)) {
        gStepper.status.current_speed_sps =
            STEPPER_MOTOR_START_SPEED_SPS;
        return true;
    }

    gStepper.status.current_speed_sps -= delta;
    gStepper.status.state = STEPPER_MOTOR_STATE_DECELERATING;
    return false;
}

static void StepperMotor_UpdateSpeed(void)
{
    uint32_t braking_steps;

    if (gStepper.stop_requested) {
        if (StepperMotor_Decelerate()) {
            StepperMotor_FinishHolding(STEPPER_MOTOR_STATE_HOLDING);
        }
        return;
    }

    if (!gStepper.status.continuous) {
        braking_steps = StepperMotor_GetBrakingSteps(
            gStepper.status.current_speed_sps);
        if (gStepper.status.remaining_steps <= braking_steps) {
            (void) StepperMotor_Decelerate();
            return;
        }
    }

    if (gStepper.status.current_speed_sps <
        gStepper.status.target_speed_sps) {
        StepperMotor_Accelerate();
    } else if (gStepper.status.current_speed_sps >
               gStepper.status.target_speed_sps) {
        (void) StepperMotor_Decelerate();
    } else {
        gStepper.status.state = STEPPER_MOTOR_STATE_RUNNING;
    }
}

static StepperMotorResult StepperMotor_StartMove(
    StepperMotorDirection direction, uint32_t steps, uint32_t speed_sps,
    bool continuous)
{
    uint32_t key;

    if (!StepperMotor_IsDirectionValid(direction)) {
        return STEPPER_MOTOR_RESULT_INVALID_ARGUMENT;
    }
    if ((!continuous && (steps == 0U)) ||
        (speed_sps < STEPPER_MOTOR_START_SPEED_SPS) ||
        (speed_sps > STEPPER_MOTOR_MAX_SPEED_SPS)) {
        return STEPPER_MOTOR_RESULT_INVALID_ARGUMENT;
    }

    key = StepperMotorPort_EnterCritical();
    if (!gStepper.enabled) {
        StepperMotorPort_ExitCritical(key);
        return STEPPER_MOTOR_RESULT_DISABLED;
    }
    if (StepperMotor_IsMotionState(gStepper.status.state)) {
        StepperMotorPort_ExitCritical(key);
        return STEPPER_MOTOR_RESULT_BUSY;
    }
    if (StepperMotor_IsLimitActive(direction)) {
        StepperMotorPort_ExitCritical(key);
        return STEPPER_MOTOR_RESULT_LIMIT_ACTIVE;
    }

    gStepper.status.direction = direction;
    gStepper.status.target_speed_sps = speed_sps;
    gStepper.status.current_speed_sps = STEPPER_MOTOR_START_SPEED_SPS;
    gStepper.status.remaining_steps = continuous ? 0U : steps;
    gStepper.status.completed_steps = 0U;
    gStepper.status.continuous = continuous;
    gStepper.status.state = (speed_sps > STEPPER_MOTOR_START_SPEED_SPS)
                                ? STEPPER_MOTOR_STATE_ACCELERATING
                                : STEPPER_MOTOR_STATE_RUNNING;
    gStepper.stop_requested = false;

    StepperMotorPort_ApplyPhase(gStepper.phase);
    StepperMotorPort_TimerStart(
        StepperMotor_SpeedToPeriod(gStepper.status.current_speed_sps));
    StepperMotorPort_ExitCritical(key);

    return STEPPER_MOTOR_RESULT_OK;
}

void StepperMotor_Init(void)
{
    uint32_t key = StepperMotorPort_EnterCritical();

    (void) memset(&gStepper, 0, sizeof(gStepper));
    gStepper.status.state = STEPPER_MOTOR_STATE_DISABLED;
    gStepper.status.direction = STEPPER_MOTOR_DIRECTION_FORWARD;
    StepperMotorPort_Init();
    StepperMotorPort_TimerStop();
    StepperMotorPort_AllOff();
    StepperMotorPort_ExitCritical(key);
}

StepperMotorResult StepperMotor_Enable(void)
{
    uint32_t key = StepperMotorPort_EnterCritical();

    gStepper.enabled = true;
    if (gStepper.status.state == STEPPER_MOTOR_STATE_DISABLED) {
        gStepper.status.state = STEPPER_MOTOR_STATE_RELEASED;
    }
    StepperMotorPort_ExitCritical(key);
    return STEPPER_MOTOR_RESULT_OK;
}

void StepperMotor_Disable(void)
{
    uint32_t key = StepperMotorPort_EnterCritical();

    StepperMotorPort_TimerStop();
    StepperMotorPort_AllOff();
    gStepper.enabled = false;
    gStepper.stop_requested = false;
    gStepper.status.state = STEPPER_MOTOR_STATE_DISABLED;
    gStepper.status.current_speed_sps = 0U;
    gStepper.status.remaining_steps = 0U;
    gStepper.status.continuous = false;
    StepperMotorPort_ExitCritical(key);
}

StepperMotorResult StepperMotor_MoveSteps(
    StepperMotorDirection direction, uint32_t steps, uint32_t speed_sps)
{
    return StepperMotor_StartMove(direction, steps, speed_sps, false);
}

StepperMotorResult StepperMotor_RunContinuous(
    StepperMotorDirection direction, uint32_t speed_sps)
{
    return StepperMotor_StartMove(direction, 0U, speed_sps, true);
}

StepperMotorResult StepperMotor_MoveMicrometers(
    int32_t distance_um, uint32_t speed_sps)
{
    uint64_t magnitude_um;
    uint64_t numerator;
    uint64_t steps;
    StepperMotorDirection direction;

    if ((distance_um == 0) ||
        (STEPPER_MOTOR_STEPS_PER_REV == 0U) ||
        (STEPPER_MOTOR_SCREW_LEAD_UM_PER_REV == 0U)) {
        return STEPPER_MOTOR_RESULT_INVALID_ARGUMENT;
    }

    if (distance_um > 0) {
        magnitude_um = (uint64_t) distance_um;
        direction = STEPPER_MOTOR_DIRECTION_FORWARD;
    } else {
        magnitude_um = (uint64_t) (-(int64_t) distance_um);
        direction = STEPPER_MOTOR_DIRECTION_REVERSE;
    }

    numerator = magnitude_um * (uint64_t) STEPPER_MOTOR_STEPS_PER_REV;
    steps = (numerator +
                ((uint64_t) STEPPER_MOTOR_SCREW_LEAD_UM_PER_REV / 2ULL)) /
            (uint64_t) STEPPER_MOTOR_SCREW_LEAD_UM_PER_REV;
    if ((steps == 0ULL) || (steps > UINT32_MAX)) {
        return STEPPER_MOTOR_RESULT_INVALID_ARGUMENT;
    }

    return StepperMotor_MoveSteps(
        direction, (uint32_t) steps, speed_sps);
}

StepperMotorResult StepperMotor_SetSpeed(uint32_t speed_sps)
{
    uint32_t key;

    if ((speed_sps < STEPPER_MOTOR_START_SPEED_SPS) ||
        (speed_sps > STEPPER_MOTOR_MAX_SPEED_SPS)) {
        return STEPPER_MOTOR_RESULT_INVALID_ARGUMENT;
    }

    key = StepperMotorPort_EnterCritical();
    if (!gStepper.enabled) {
        StepperMotorPort_ExitCritical(key);
        return STEPPER_MOTOR_RESULT_DISABLED;
    }
    if (!StepperMotor_IsMotionState(gStepper.status.state)) {
        StepperMotorPort_ExitCritical(key);
        return STEPPER_MOTOR_RESULT_INVALID_ARGUMENT;
    }

    gStepper.status.target_speed_sps = speed_sps;
    if (gStepper.status.current_speed_sps < speed_sps) {
        gStepper.status.state = STEPPER_MOTOR_STATE_ACCELERATING;
    } else if (gStepper.status.current_speed_sps > speed_sps) {
        gStepper.status.state = STEPPER_MOTOR_STATE_DECELERATING;
    } else {
        gStepper.status.state = STEPPER_MOTOR_STATE_RUNNING;
    }
    StepperMotorPort_ExitCritical(key);
    return STEPPER_MOTOR_RESULT_OK;
}

StepperMotorResult StepperMotor_Stop(void)
{
    uint32_t key = StepperMotorPort_EnterCritical();

    if (!gStepper.enabled) {
        StepperMotorPort_ExitCritical(key);
        return STEPPER_MOTOR_RESULT_DISABLED;
    }
    if (!StepperMotor_IsMotionState(gStepper.status.state)) {
        StepperMotorPort_ExitCritical(key);
        return STEPPER_MOTOR_RESULT_OK;
    }

    if (gStepper.status.current_speed_sps <=
        STEPPER_MOTOR_START_SPEED_SPS) {
        StepperMotor_FinishHolding(STEPPER_MOTOR_STATE_HOLDING);
    } else {
        gStepper.stop_requested = true;
        gStepper.status.state = STEPPER_MOTOR_STATE_DECELERATING;
    }
    StepperMotorPort_ExitCritical(key);
    return STEPPER_MOTOR_RESULT_OK;
}

void StepperMotor_Hold(void)
{
    uint32_t key = StepperMotorPort_EnterCritical();

    if (gStepper.enabled) {
        StepperMotorPort_TimerStop();
        StepperMotorPort_ApplyPhase(gStepper.phase);
        gStepper.stop_requested = false;
        gStepper.status.state = STEPPER_MOTOR_STATE_HOLDING;
        gStepper.status.current_speed_sps = 0U;
        gStepper.status.remaining_steps = 0U;
        gStepper.status.continuous = false;
    }
    StepperMotorPort_ExitCritical(key);
}

void StepperMotor_Release(void)
{
    uint32_t key = StepperMotorPort_EnterCritical();

    StepperMotorPort_TimerStop();
    StepperMotorPort_AllOff();
    gStepper.stop_requested = false;
    gStepper.status.current_speed_sps = 0U;
    gStepper.status.remaining_steps = 0U;
    gStepper.status.continuous = false;
    gStepper.status.state = gStepper.enabled
                                ? STEPPER_MOTOR_STATE_RELEASED
                                : STEPPER_MOTOR_STATE_DISABLED;
    StepperMotorPort_ExitCritical(key);
}

void StepperMotor_SetLimitCallback(
    StepperMotorLimitCallback callback, void *context)
{
    uint32_t key = StepperMotorPort_EnterCritical();

    gStepper.limit_callback = callback;
    gStepper.limit_context = context;
    StepperMotorPort_ExitCritical(key);
}

void StepperMotor_OnTimerInterrupt(void)
{
    StepperMotorDirection physical_direction;

    if (!StepperMotor_IsMotionState(gStepper.status.state)) {
        return;
    }
    if (StepperMotor_IsLimitActive(gStepper.status.direction)) {
        StepperMotor_FinishHolding(STEPPER_MOTOR_STATE_LIMIT_STOP);
        return;
    }

    physical_direction =
        StepperMotor_GetPhysicalDirection(gStepper.status.direction);
    if (physical_direction == STEPPER_MOTOR_DIRECTION_FORWARD) {
        gStepper.phase = (uint8_t) ((gStepper.phase + 1U) & 0x03U);
    } else {
        gStepper.phase = (uint8_t) ((gStepper.phase + 3U) & 0x03U);
    }

    if (gStepper.status.direction ==
        STEPPER_MOTOR_DIRECTION_FORWARD) {
        gStepper.status.position_steps++;
    } else {
        gStepper.status.position_steps--;
    }

    StepperMotorPort_ApplyPhase(gStepper.phase);
    gStepper.status.completed_steps++;

    if (!gStepper.status.continuous) {
        gStepper.status.remaining_steps--;
        if (gStepper.status.remaining_steps == 0U) {
            StepperMotorPort_TimerStop();
            gStepper.status.state = STEPPER_MOTOR_STATE_HOLDING;
            gStepper.status.current_speed_sps = 0U;
            return;
        }
    }

    StepperMotor_UpdateSpeed();
    if (!StepperMotor_IsMotionState(gStepper.status.state)) {
        return;
    }
    StepperMotorPort_TimerSetPeriod(
        StepperMotor_SpeedToPeriod(gStepper.status.current_speed_sps));
}

StepperMotorStatus StepperMotor_GetStatus(void)
{
    StepperMotorStatus snapshot;
    uint32_t key = StepperMotorPort_EnterCritical();

    snapshot.state = gStepper.status.state;
    snapshot.direction = gStepper.status.direction;
    snapshot.target_speed_sps = gStepper.status.target_speed_sps;
    snapshot.current_speed_sps = gStepper.status.current_speed_sps;
    snapshot.remaining_steps = gStepper.status.remaining_steps;
    snapshot.completed_steps = gStepper.status.completed_steps;
    snapshot.position_steps = gStepper.status.position_steps;
    snapshot.continuous = gStepper.status.continuous;

    StepperMotorPort_ExitCritical(key);
    return snapshot;
}

void StepperMotor_ResetPositionZero(void)
{
    uint32_t key = StepperMotorPort_EnterCritical();

    gStepper.status.position_steps = 0;
    StepperMotorPort_ExitCritical(key);
}

bool StepperMotor_IsBusy(void)
{
    return StepperMotor_IsMotionState(StepperMotor_GetStatus().state);
}
