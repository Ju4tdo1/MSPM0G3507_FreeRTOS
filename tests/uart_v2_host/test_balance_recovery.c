#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "move_fake.h"

static CamState fake_cam;
static uint32_t fake_now_ms;
static float last_motor_angle;
static unsigned motor_command_count;
void *ZDT_queue = &fake_cam;

void Uart_CAM_GetSnapshot(CamState *snapshot)
{
    *snapshot = fake_cam;
}

uint32_t Uart_CAM_GetTickMs(void)
{
    return fake_now_ms;
}

int xQueueSend(void *queue, const void *item, uint32_t timeout)
{
    const ZDT_Control_define *command = item;
    (void)queue;
    (void)timeout;
    last_motor_angle = command->angle;
    motor_command_count++;
    return 1;
}

void vTaskDelay(uint32_t ticks)
{
    (void)ticks;
}

void Emm_V5_Vel_Control(int first, ...)
{
    (void)first;
}

void Emm_V5_Pos_Control(int first, ...)
{
    (void)first;
}

void Emm_V5_Synchronous_motion(int first, ...)
{
    (void)first;
}

static void set_valid_observation(uint16_t sequence, int16_t error)
{
    fake_cam.has_observation = true;
    fake_cam.latest_obs.sequence = sequence;
    fake_cam.latest_obs.task = 4U;
    fake_cam.latest_obs.status = NUDEC_FLAG_BALL_VALID;
    fake_cam.latest_obs.control_error_tenth_mm = error;
}

static void reset_fixture(void)
{
    memset(&fake_cam, 0, sizeof(fake_cam));
    fake_now_ms = 0U;
    last_motor_angle = -22.0f;
    motor_command_count = 0U;
    BalanceVision_Init();
    BalanceVision_SetActive(true, 4U);
    Balance_Angle_pid_param.kp = 0.005f;
    Balance_Angle_pid_param.ki = 0.0001f;
    Balance_Angle_pid_param.kd = 0.0f;
}

static void drive_to_positive_limit(uint16_t *sequence)
{
    unsigned i;

    for (i = 0U; i < 120U; ++i)
    {
        set_valid_observation((*sequence)++, 200);
        BalanceVision_Process();
    }
    assert(last_motor_angle > -16.0f);
    Balance_Angle_pid_obj.integral = 1500.0f;
}

static void test_loss_holds_100_ms_then_slews_to_neutral(void)
{
    uint16_t sequence = 1U;
    float held_angle;
    unsigned held_count;

    reset_fixture();
    drive_to_positive_limit(&sequence);
    held_angle = last_motor_angle;
    held_count = motor_command_count;

    fake_now_ms = 100U;
    BalanceVision_Process();
    assert(motor_command_count == held_count);
    assert(last_motor_angle == held_angle);

    fake_now_ms = 101U;
    BalanceVision_Process();
    assert(motor_command_count == held_count + 1U);
    assert(last_motor_angle < held_angle);
    assert((held_angle - last_motor_angle) < 0.12f);
}

static void test_third_recovery_frame_resets_pid_and_limits_output_step(void)
{
    uint16_t sequence = 1U;
    float centered_angle;
    unsigned before_recovery;
    unsigned i;

    reset_fixture();
    drive_to_positive_limit(&sequence);

    fake_now_ms = 101U;
    for (i = 0U; i < 120U; ++i)
    {
        BalanceVision_Process();
    }
    assert(fabsf(last_motor_angle - (-22.0f)) < 0.01f);
    centered_angle = last_motor_angle;
    before_recovery = motor_command_count;

    set_valid_observation(sequence++, 200);
    BalanceVision_Process();
    set_valid_observation(sequence++, 200);
    BalanceVision_Process();
    assert(motor_command_count == before_recovery);

    set_valid_observation(sequence, 200);
    BalanceVision_Process();
    assert(motor_command_count == before_recovery + 1U);
    assert((last_motor_angle - centered_angle) > 0.0f);
    assert((last_motor_angle - centered_angle) < 0.12f);
    assert(Balance_Angle_pid_obj.integral <= 200.1f);
}

int main(void)
{
    test_loss_holds_100_ms_then_slews_to_neutral();
    test_third_recovery_frame_resets_pid_and_limits_output_step();
    puts("balance_recovery_host: PASS");
    return 0;
}
