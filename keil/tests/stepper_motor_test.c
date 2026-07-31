#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "../USER/Module/Board_Device/stepper_motor.h"
#include "../USER/Module/Board_Device/stepper_motor_config.h"
#include "../USER/Module/Board_Device/stepper_motor_port.h"
#include "fake_stepper_motor_port.h"

static unsigned int gFailures;

#define CHECK_TRUE(expression)                                              \
    do {                                                                    \
        if (!(expression)) {                                                \
            (void) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__,           \
                #expression);                                               \
            gFailures++;                                                    \
        }                                                                   \
    } while (0)

#define CHECK_EQ_U32(expected, actual)                                      \
    do {                                                                    \
        uint32_t expectedValue = (uint32_t) (expected);                      \
        uint32_t actualValue = (uint32_t) (actual);                          \
        if (expectedValue != actualValue) {                                 \
            (void) printf("FAIL %s:%d: expected %lu, got %lu\n",            \
                __FILE__, __LINE__, (unsigned long) expectedValue,           \
                (unsigned long) actualValue);                               \
            gFailures++;                                                    \
        }                                                                   \
    } while (0)

typedef struct {
    bool forward;
    bool reverse;
} LimitState;

static bool test_limit_callback(
    StepperMotorDirection direction, void *context)
{
    const LimitState *limits = (const LimitState *) context;

    return (direction == STEPPER_MOTOR_DIRECTION_FORWARD)
               ? limits->forward
               : limits->reverse;
}

static void run_until_idle(uint32_t maximum_interrupts)
{
    uint32_t count;

    for (count = 0U;
         (count < maximum_interrupts) && StepperMotor_IsBusy(); count++) {
        StepperMotor_OnTimerInterrupt();
    }
    CHECK_TRUE(!StepperMotor_IsBusy());
}

static void test_initialization_and_forward_move(void)
{
    StepperMotorStatus status;
    const FakeStepperPortState *port;
    uint32_t step;

    FakeStepperPort_Reset();
    StepperMotor_Init();
    status = StepperMotor_GetStatus();
    port = FakeStepperPort_GetState();

    CHECK_EQ_U32(STEPPER_MOTOR_STATE_DISABLED, status.state);
    CHECK_EQ_U32(1U, port->all_off_count);
    CHECK_TRUE(!port->timer_running);

    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK, StepperMotor_Enable());
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK,
        StepperMotor_MoveSteps(
            STEPPER_MOTOR_DIRECTION_FORWARD, 4U, 200U));

    CHECK_TRUE(port->timer_running);
    CHECK_EQ_U32(1U, port->phase_count);
    CHECK_EQ_U32(0U, port->phase_history[0]);

    for (step = 0U; step < 4U; step++) {
        StepperMotor_OnTimerInterrupt();
    }

    status = StepperMotor_GetStatus();
    CHECK_EQ_U32(STEPPER_MOTOR_STATE_HOLDING, status.state);
    CHECK_EQ_U32(4U, status.completed_steps);
    CHECK_EQ_U32(0U, status.remaining_steps);
    CHECK_TRUE(!port->timer_running);
    CHECK_EQ_U32(5U, port->phase_count);
    CHECK_EQ_U32(1U, port->phase_history[1]);
    CHECK_EQ_U32(2U, port->phase_history[2]);
    CHECK_EQ_U32(3U, port->phase_history[3]);
    CHECK_EQ_U32(0U, port->phase_history[4]);
}

static void test_reverse_move_and_command_validation(void)
{
    const FakeStepperPortState *port;

    FakeStepperPort_Reset();
    StepperMotor_Init();

    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_DISABLED,
        StepperMotor_MoveSteps(
            STEPPER_MOTOR_DIRECTION_REVERSE, 2U, 200U));
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK, StepperMotor_Enable());
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_INVALID_ARGUMENT,
        StepperMotor_MoveSteps(
            STEPPER_MOTOR_DIRECTION_FORWARD, 0U, 200U));
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_INVALID_ARGUMENT,
        StepperMotor_MoveSteps(
            STEPPER_MOTOR_DIRECTION_FORWARD, 1U,
            STEPPER_MOTOR_START_SPEED_SPS - 1U));
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_INVALID_ARGUMENT,
        StepperMotor_MoveSteps(
            STEPPER_MOTOR_DIRECTION_FORWARD, 1U,
            STEPPER_MOTOR_MAX_SPEED_SPS + 1U));

    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK,
        StepperMotor_MoveSteps(
            STEPPER_MOTOR_DIRECTION_REVERSE, 3U, 200U));
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_BUSY,
        StepperMotor_MoveSteps(
            STEPPER_MOTOR_DIRECTION_FORWARD, 1U, 200U));

    StepperMotor_OnTimerInterrupt();
    StepperMotor_OnTimerInterrupt();
    StepperMotor_OnTimerInterrupt();
    port = FakeStepperPort_GetState();

    CHECK_EQ_U32(4U, port->phase_count);
    CHECK_EQ_U32(0U, port->phase_history[0]);
    CHECK_EQ_U32(3U, port->phase_history[1]);
    CHECK_EQ_U32(2U, port->phase_history[2]);
    CHECK_EQ_U32(1U, port->phase_history[3]);
    CHECK_TRUE(StepperMotor_GetStatus().position_steps == -3);
}

static void test_accepts_slow_diagnostic_start_speed(void)
{
    FakeStepperPort_Reset();
    StepperMotor_Init();
    (void) StepperMotor_Enable();

    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK,
        StepperMotor_MoveSteps(
            STEPPER_MOTOR_DIRECTION_FORWARD, 4U, 5U));
    run_until_idle(8U);
}

static void test_finite_move_accelerates_and_decelerates(void)
{
    const FakeStepperPortState *port;
    uint32_t index;
    uint32_t minimum_period;

    FakeStepperPort_Reset();
    StepperMotor_Init();
    (void) StepperMotor_Enable();
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK,
        StepperMotor_MoveSteps(
            STEPPER_MOTOR_DIRECTION_FORWARD, 80U, 300U));

    run_until_idle(100U);
    port = FakeStepperPort_GetState();
    CHECK_EQ_U32(80U, StepperMotor_GetStatus().completed_steps);
    CHECK_TRUE(port->timer_period_count > 10U);

    minimum_period = port->timer_period_history[0];
    for (index = 1U; index < port->timer_period_count; index++) {
        if (port->timer_period_history[index] < minimum_period) {
            minimum_period = port->timer_period_history[index];
        }
    }

    CHECK_TRUE(minimum_period < port->timer_period_history[0]);
    CHECK_TRUE(port->timer_period_history[port->timer_period_count - 1U] >
               minimum_period);
}

static void test_continuous_speed_change_and_smooth_stop(void)
{
    StepperMotorStatus status;
    const FakeStepperPortState *port;
    uint32_t index;

    FakeStepperPort_Reset();
    StepperMotor_Init();
    CHECK_TRUE(sizeof(status.completed_steps) >= sizeof(uint64_t));
    (void) StepperMotor_Enable();
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK,
        StepperMotor_RunContinuous(
            STEPPER_MOTOR_DIRECTION_FORWARD, 300U));

    for (index = 0U; index < 20U; index++) {
        StepperMotor_OnTimerInterrupt();
    }
    status = StepperMotor_GetStatus();
    CHECK_TRUE(
        status.current_speed_sps > STEPPER_MOTOR_START_SPEED_SPS);
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK, StepperMotor_SetSpeed(150U));
    CHECK_EQ_U32(150U, StepperMotor_GetStatus().target_speed_sps);
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK, StepperMotor_Stop());
    CHECK_EQ_U32(
        STEPPER_MOTOR_STATE_DECELERATING, StepperMotor_GetStatus().state);

    run_until_idle(200U);
    status = StepperMotor_GetStatus();
    port = FakeStepperPort_GetState();
    CHECK_EQ_U32(STEPPER_MOTOR_STATE_HOLDING, status.state);
    CHECK_TRUE(!port->timer_running);
}

static void test_hold_release_and_disable_outputs(void)
{
    const FakeStepperPortState *port;
    uint32_t all_off_before;

    FakeStepperPort_Reset();
    StepperMotor_Init();
    (void) StepperMotor_Enable();
    (void) StepperMotor_RunContinuous(
        STEPPER_MOTOR_DIRECTION_FORWARD, 200U);
    StepperMotor_OnTimerInterrupt();

    StepperMotor_Hold();
    CHECK_EQ_U32(
        STEPPER_MOTOR_STATE_HOLDING, StepperMotor_GetStatus().state);
    CHECK_TRUE(!FakeStepperPort_GetState()->timer_running);

    all_off_before = FakeStepperPort_GetState()->all_off_count;
    StepperMotor_Release();
    port = FakeStepperPort_GetState();
    CHECK_EQ_U32(
        STEPPER_MOTOR_STATE_RELEASED, StepperMotor_GetStatus().state);
    CHECK_EQ_U32(all_off_before + 1U, port->all_off_count);

    StepperMotor_Disable();
    CHECK_EQ_U32(
        STEPPER_MOTOR_STATE_DISABLED, StepperMotor_GetStatus().state);
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_DISABLED,
        StepperMotor_RunContinuous(
            STEPPER_MOTOR_DIRECTION_FORWARD, 200U));
}

static void test_distance_conversion_uses_configured_mechanics(void)
{
    StepperMotorStatus status;

    FakeStepperPort_Reset();
    StepperMotor_Init();
    (void) StepperMotor_Enable();

    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK,
        StepperMotor_MoveMicrometers(8000, 200U));
    status = StepperMotor_GetStatus();
    CHECK_EQ_U32(STEPPER_MOTOR_DIRECTION_FORWARD, status.direction);
    CHECK_EQ_U32(200U, status.remaining_steps);
    StepperMotor_Release();

    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK,
        StepperMotor_MoveMicrometers(-4000, 200U));
    status = StepperMotor_GetStatus();
    CHECK_EQ_U32(STEPPER_MOTOR_DIRECTION_REVERSE, status.direction);
    CHECK_EQ_U32(100U, status.remaining_steps);
    StepperMotor_Release();

    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_INVALID_ARGUMENT,
        StepperMotor_MoveMicrometers(0, 200U));
}

static void test_reset_position_zero_rebases_software_position(void)
{
    StepperMotorStatus status;

    FakeStepperPort_Reset();
    StepperMotor_Init();
    (void) StepperMotor_Enable();
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK,
        StepperMotor_MoveSteps(
            STEPPER_MOTOR_DIRECTION_FORWARD, 5U, 200U));
    run_until_idle(8U);
    CHECK_TRUE(StepperMotor_GetStatus().position_steps == 5);

    StepperMotor_ResetPositionZero();
    status = StepperMotor_GetStatus();
    CHECK_TRUE(status.position_steps == 0);
    CHECK_EQ_U32(STEPPER_MOTOR_STATE_HOLDING, status.state);
}

static void test_limit_stops_only_the_blocked_direction(void)
{
    LimitState limits = {false, false};
    StepperMotorStatus status;
    uint32_t phase_count_before;

    FakeStepperPort_Reset();
    StepperMotor_Init();
    StepperMotor_SetLimitCallback(test_limit_callback, &limits);
    (void) StepperMotor_Enable();
    (void) StepperMotor_RunContinuous(
        STEPPER_MOTOR_DIRECTION_FORWARD, 200U);
    StepperMotor_OnTimerInterrupt();

    limits.forward = true;
    phase_count_before = FakeStepperPort_GetState()->phase_count;
    StepperMotor_OnTimerInterrupt();
    status = StepperMotor_GetStatus();
    CHECK_EQ_U32(STEPPER_MOTOR_STATE_LIMIT_STOP, status.state);
    CHECK_EQ_U32(
        phase_count_before, FakeStepperPort_GetState()->phase_count);
    CHECK_TRUE(!FakeStepperPort_GetState()->timer_running);

    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_LIMIT_ACTIVE,
        StepperMotor_RunContinuous(
            STEPPER_MOTOR_DIRECTION_FORWARD, 200U));
    CHECK_EQ_U32(STEPPER_MOTOR_RESULT_OK,
        StepperMotor_MoveSteps(
            STEPPER_MOTOR_DIRECTION_REVERSE, 2U, 200U));
    StepperMotor_OnTimerInterrupt();
    StepperMotor_OnTimerInterrupt();
    CHECK_EQ_U32(
        STEPPER_MOTOR_STATE_HOLDING, StepperMotor_GetStatus().state);
}

int main(void)
{
    test_initialization_and_forward_move();
    test_reverse_move_and_command_validation();
    test_accepts_slow_diagnostic_start_speed();
    test_finite_move_accelerates_and_decelerates();
    test_continuous_speed_change_and_smooth_stop();
    test_hold_release_and_disable_outputs();
    test_distance_conversion_uses_configured_mechanics();
    test_reset_position_zero_rebases_software_position();
    test_limit_stops_only_the_blocked_direction();

    if (gFailures == 0U) {
        (void) puts("PASS");
        return 0;
    }

    (void) printf("%u test failure(s)\n", gFailures);
    return 1;
}
