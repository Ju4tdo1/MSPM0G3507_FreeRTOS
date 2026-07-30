#include "competition_control.h"

#include "FreeRTOS.h"
#include "task.h"
#include "Uart_CAM.h"
#include "nudec_uart_protocol.h"
#include "ready_gate.h"
#include "vision_command.h"

#define T3_OFFICIAL_TIMEOUT_MS 5000U

static CompetitionStatus g_status;
static bool g_ready;

static void finish_run(CompetitionRunState final_state)
{
    if (g_status.state != COMPETITION_RUNNING)
    {
        return;
    }
    g_status.state = final_state;
    g_status.stop_ms = Uart_CAM_GetTickMs();
    /*
     * STOP is sent even if START was rejected/lost. MaixCAM STOP is
     * idempotent and will preserve/finalize any active pre-recording.
     */
    (void)VisionCommand_Request(NUDEC_COMMAND_STOP, g_status.task);
}

void Competition_Init(void)
{
    g_status.state = COMPETITION_IDLE;
    g_status.task = 0U;
    g_status.fault_flags = 0U;
    g_status.start_ms = 0U;
    g_status.stop_ms = 0U;
    g_ready = false;
    ready_gate_reset();
    VisionCommand_Init();
}

void Competition_Process(bool local_ready)
{
    CamState cam;
    VisionCommandStatus command;
    uint32_t now_ms = Uart_CAM_GetTickMs();

    Uart_CAM_GetSnapshot(&cam);
    VisionCommand_Process(cam.has_observation ? cam.latest_obs.task : 0U);

    if (g_status.state == COMPETITION_IDLE)
    {
        if (cam.has_observation
            && cam.latest_obs.task >= 2U && cam.latest_obs.task <= 6U)
        {
            if (g_status.task != cam.latest_obs.task)
            {
                g_status.task = cam.latest_obs.task;
                ready_gate_reset();
            }
        }
        g_ready = ready_gate_check(g_status.task, local_ready);
        return;
    }

    g_ready = false;
    if (g_status.state != COMPETITION_RUNNING)
    {
        /*
         * A terminal run is re-armed only after the operator confirms TASK
         * again and Pi reports a fresh pre-record state. FINALIZING is
         * ARMED+RECORDING and therefore cannot trigger this transition.
         */
        if (cam.has_observation
            && cam.latest_obs.task >= 2U && cam.latest_obs.task <= 6U
            && (cam.latest_obs.status & NUDEC_FLAG_SYSTEM_RUNNING) == 0U
            && (cam.latest_obs.status & NUDEC_FLAG_TASK_DONE) == 0U
            && (cam.latest_obs.status & NUDEC_FLAG_PI_ARMED) != 0U
            && (cam.latest_obs.status & NUDEC_FLAG_PI_RECORDING) == 0U)
        {
            g_status.state = COMPETITION_IDLE;
            g_status.task = cam.latest_obs.task;
            g_status.fault_flags = 0U;
            g_status.start_ms = 0U;
            g_status.stop_ms = 0U;
            ready_gate_reset();
        }
        return;
    }

    /* Post-start failures are only latched; vehicle motion is not stopped. */
    if (!cam.has_observation
        || (now_ms - cam.last_obs_ms) > UART_CAM_OBS_TIMEOUT_MS)
    {
        g_status.fault_flags |= COMPETITION_FAULT_UART_LOST;
    }
    if (g_status.task >= 3U
        && (!cam.has_observation
            || (cam.latest_obs.status & NUDEC_FLAG_BALL_VALID) == 0U))
    {
        g_status.fault_flags |= COMPETITION_FAULT_BALL_LOST;
    }
    if (!cam.has_observation
        || (cam.latest_obs.status & NUDEC_FLAG_PI_LINK_ALIVE) == 0U)
    {
        g_status.fault_flags |= COMPETITION_FAULT_PI_LOST;
    }
    VisionCommand_GetStatus(&command);
    if ((command.command == NUDEC_COMMAND_START
         && (command.result == VISION_CMD_ACK_REJECTED
             || command.result == VISION_CMD_TIMEOUT))
        || !VisionCommand_PingIsFresh(now_ms))
    {
        g_status.fault_flags |= COMPETITION_FAULT_CMD;
    }

    if (g_status.task == 3U)
    {
        if (cam.has_observation
            && (cam.latest_obs.status & NUDEC_FLAG_TASK_DONE) != 0U)
        {
            finish_run(COMPETITION_FINISHED);
        }
        else if ((now_ms - g_status.start_ms) >= T3_OFFICIAL_TIMEOUT_MS)
        {
            finish_run(COMPETITION_T3_TIMEOUT);
        }
    }
}

bool Competition_TryStart(bool local_ready)
{
    CamState cam;
    uint32_t now_ms;

    if (g_status.state != COMPETITION_IDLE
        || !ready_gate_check(g_status.task, local_ready))
    {
        return false;
    }
    Uart_CAM_GetSnapshot(&cam);
    if (!cam.has_observation || cam.latest_obs.task != g_status.task)
    {
        return false;
    }

    now_ms = Uart_CAM_GetTickMs();
    g_status.state = COMPETITION_RUNNING;
    g_status.fault_flags = 0U;
    g_status.start_ms = now_ms;
    g_status.stop_ms = 0U;
    g_ready = false;

    /*
     * Called from the same physical-key handler as vehicle route start. The
     * command is transmitted immediately and never gates local motion.
     */
    (void)VisionCommand_Request(NUDEC_COMMAND_START, g_status.task);
    return true;
}

void Competition_NotifyRouteDone(void)
{
    if (g_status.task != 3U)
    {
        finish_run(COMPETITION_FINISHED);
    }
}

void Competition_EmergencyStop(void)
{
    finish_run(COMPETITION_ABORTED);
}

bool Competition_IsReady(void)
{
    return g_ready;
}

void Competition_GetStatus(CompetitionStatus *status)
{
    if (status == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *status = g_status;
    taskEXIT_CRITICAL();
}

uint32_t Competition_ElapsedMs(void)
{
    uint32_t end_ms;
    if (g_status.state == COMPETITION_IDLE)
    {
        return 0U;
    }
    end_ms = (g_status.state == COMPETITION_RUNNING)
        ? Uart_CAM_GetTickMs() : g_status.stop_ms;
    return end_ms - g_status.start_ms;
}
