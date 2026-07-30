/**
 * @file    ready_gate.c
 * @brief   NUEDC 启动前 READY 门控实现
 *
 * 检查逻辑（需连续 3 帧全部满足）：
 *   - 观测新鲜 ≤ 200ms
 *   - PING 最近 2s 内成功
 *   - obs.task 一致且在 2..6
 *   - VISION_READY=1, PI_LINK_ALIVE=1, PI_ARMED=1
 *   - TASK_DONE=0
 *   - 分题球条件
 */

#include "ready_gate.h"
#include "Uart_CAM.h"
#include "nudec_uart_protocol.h"

/*===========================================================================
 * 内部状态
 *===========================================================================*/
static uint8_t       consecutive_ok = 0U;
static uint8_t       last_task      = 0U;
static ReadyStatus   last_reason    = READY_CONSECUTIVE_WAIT;

/*===========================================================================
 * 获取最后一次失败原因
 *===========================================================================*/
ReadyStatus ready_gate_last_reason(void)
{
    return last_reason;
}

/*===========================================================================
 * 重置连续帧计数
 *===========================================================================*/
void ready_gate_reset(void)
{
    consecutive_ok = 0U;
    last_task      = 0U;
    last_reason    = READY_CONSECUTIVE_WAIT;
}

/*===========================================================================
 * 单帧检查：返回 true 表示本帧满足所有条件
 *===========================================================================*/
static bool check_one_frame(void)
{
    uint32_t now = Uart_CAM_GetTickMs();
    uint8_t task;
    uint8_t status;
    int16_t ball_x;

    /* ---- 观测新鲜度 ---- */
    if (!g_cam.has_observation)
    {
        last_reason = READY_NO_OBSERVATION;
        return false;
    }
    if ((now - g_cam.last_obs_ms) > UART_CAM_OBS_TIMEOUT_MS)
    {
        last_reason = READY_NO_OBSERVATION;
        return false;
    }

    task   = g_cam.latest_obs.task;
    status = g_cam.latest_obs.status;
    ball_x = g_cam.latest_obs.ball_x_tenth_mm;

    /* ---- 题号 ---- */
    if (task < 2U || task > 6U)
    {
        last_reason = READY_TASK_MISMATCH;
        return false;
    }

    /* ---- 状态位 ---- */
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

    /* ---- PING: 最近 2s 内成功 ---- */
    if ((now - g_cam.last_ping_sent_ms) > 2000U)
    {
        last_reason = READY_PING_TIMEOUT;
        return false;
    }

    /* ---- 分题球条件 ---- */
    switch (task)
    {
        case 2U:  /* T2: 不检查球 */
            break;

        case 3U:
        case 4U:
        case 5U:  /* T3/T4/T5: BALL_VALID 且 |ball_x| ≤ 5.0mm (= 50 * 0.1mm) */
            if ((status & NUDEC_FLAG_BALL_VALID) == 0U)
            {
                last_reason = READY_BALL_INVALID;
                return false;
            }
            if (ball_x > 50 || ball_x < -50)
            {
                last_reason = READY_BALL_NOT_AT_START;
                return false;
            }
            break;

        case 6U:  /* T6: BALL_VALID 且球在安全范围（±80mm ≈ ±800 * 0.1mm） */
            if ((status & NUDEC_FLAG_BALL_VALID) == 0U)
            {
                last_reason = READY_BALL_INVALID;
                return false;
            }
            if (ball_x > 800 || ball_x < -800)
            {
                last_reason = READY_BALL_NOT_AT_START;
                return false;
            }
            break;

        default:
            break;
    }

    last_reason = READY_OK;
    return true;
}

/*===========================================================================
 * 主检查函数
 *===========================================================================*/
bool ready_gate_check(void)
{
    uint8_t current_task;

    if (!check_one_frame())
    {
        consecutive_ok = 0U;
        return false;
    }

    current_task = g_cam.latest_obs.task;

    /* 题号变了 → 重新计数 */
    if (current_task != last_task)
    {
        last_task      = current_task;
        consecutive_ok = 0U;
    }

    consecutive_ok++;

    if (consecutive_ok < 3U)
    {
        last_reason = READY_CONSECUTIVE_WAIT;
        return false;
    }

    last_reason = READY_OK;
    return true;
}
