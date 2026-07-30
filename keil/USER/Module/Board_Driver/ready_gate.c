#include "ready_gate.h"

#include "Uart_CAM.h"
#include "nudec_uart_protocol.h"
#include "vision_command.h"

#define READY_REQUIRED_FRAMES 3U
#define READY_START_ABS_TENTH_MM 50
/* Current calibrated rail is -125.0 .. +125.0 mm. Recheck after final mount. */
#define READY_SAFE_ABS_TENTH_MM 1250

static uint8_t consecutive_ok;
static uint8_t last_task;
static uint16_t last_sequence;
static bool has_sequence;
static ReadyStatus last_reason = READY_CONSECUTIVE_WAIT;

ReadyStatus ready_gate_last_reason(void)
{
    return last_reason;
}

const char *ready_gate_reason_text(ReadyStatus reason)
{
    switch (reason)
    {
        case READY_OK:               return "OK      ";
        case READY_NO_OBSERVATION:   return "NO OBS  ";
        case READY_PING_TIMEOUT:     return "NO PING ";
        case READY_TASK_MISMATCH:    return "TASK ERR";
        case READY_VISION_NOT_READY: return "VISION  ";
        case READY_PI_LINK_DOWN:     return "PI LINK ";
        case READY_PI_NOT_ARMED:     return "PI ARM  ";
        case READY_BALL_INVALID:     return "NO BALL ";
        case READY_BALL_NOT_AT_START:return "BALL POS";
        case READY_OLD_TASK_DONE:    return "OLD DONE";
        case READY_LOCAL_NOT_READY:  return "LOCAL   ";
        case READY_CONSECUTIVE_WAIT: return "WAIT 3  ";
        default:                     return "UNKNOWN ";
    }
}

void ready_gate_reset(void)
{
    consecutive_ok = 0U;
    last_task = 0U;
    last_sequence = 0U;
    has_sequence = false;
    last_reason = READY_CONSECUTIVE_WAIT;
}

static bool frame_conditions(const CamState *cam, uint8_t expected_task,
                             bool local_ready, uint32_t now_ms)
{
    uint8_t status;
    int16_t ball_x;
    uint8_t task;

    if (!cam->has_observation
        || (now_ms - cam->last_obs_ms) > UART_CAM_OBS_TIMEOUT_MS)
    {
        last_reason = READY_NO_OBSERVATION;
        return false;
    }
    if (!VisionCommand_PingIsFresh(now_ms))
    {
        last_reason = READY_PING_TIMEOUT;
        return false;
    }

    task = cam->latest_obs.task;
    status = cam->latest_obs.status;
    ball_x = cam->latest_obs.ball_x_tenth_mm;
    if (task < 2U || task > 6U
        || (expected_task != 0U && task != expected_task))
    {
        last_reason = READY_TASK_MISMATCH;
        return false;
    }
    if (!local_ready)
    {
        last_reason = READY_LOCAL_NOT_READY;
        return false;
    }
    if ((status & NUDEC_FLAG_VISION_READY) == 0U)
    {
        last_reason = READY_VISION_NOT_READY;
        return false;
    }
    if ((status & NUDEC_FLAG_PI_LINK_ALIVE) == 0U)
    {
        last_reason = READY_PI_LINK_DOWN;
        return false;
    }
    if ((status & NUDEC_FLAG_PI_ARMED) == 0U)
    {
        last_reason = READY_PI_NOT_ARMED;
        return false;
    }
    if ((status & NUDEC_FLAG_TASK_DONE) != 0U)
    {
        last_reason = READY_OLD_TASK_DONE;
        return false;
    }

    if (task == 2U)
    {
        return true;
    }
    if ((status & NUDEC_FLAG_BALL_VALID) == 0U)
    {
        last_reason = READY_BALL_INVALID;
        return false;
    }
    if (task <= 5U
        && (ball_x > READY_START_ABS_TENTH_MM
            || ball_x < -READY_START_ABS_TENTH_MM))
    {
        last_reason = READY_BALL_NOT_AT_START;
        return false;
    }
    if (task == 6U
        && (ball_x > READY_SAFE_ABS_TENTH_MM
            || ball_x < -READY_SAFE_ABS_TENTH_MM))
    {
        last_reason = READY_BALL_NOT_AT_START;
        return false;
    }
    return true;
}

bool ready_gate_check(uint8_t expected_task, bool local_ready)
{
    CamState cam;
    uint32_t now_ms = Uart_CAM_GetTickMs();
    bool is_new_sequence;

    Uart_CAM_GetSnapshot(&cam);
    if (!frame_conditions(&cam, expected_task, local_ready, now_ms))
    {
        consecutive_ok = 0U;
        return false;
    }

    is_new_sequence = !has_sequence
        || cam.latest_obs.sequence != last_sequence;
    if (!is_new_sequence)
    {
        if (consecutive_ok < READY_REQUIRED_FRAMES)
        {
            last_reason = READY_CONSECUTIVE_WAIT;
            return false;
        }
        last_reason = READY_OK;
        return true;
    }

    has_sequence = true;
    last_sequence = cam.latest_obs.sequence;
    if (last_task != cam.latest_obs.task)
    {
        last_task = cam.latest_obs.task;
        consecutive_ok = 0U;
    }
    if (consecutive_ok < READY_REQUIRED_FRAMES)
    {
        consecutive_ok++;
    }
    if (consecutive_ok < READY_REQUIRED_FRAMES)
    {
        last_reason = READY_CONSECUTIVE_WAIT;
        return false;
    }
    last_reason = READY_OK;
    return true;
}
