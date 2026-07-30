/**
 * @file    ready_gate.h
 * @brief   NUEDC 启动前 READY 门控检查
 *
 * 物理启动键生效前，需连续 3 帧满足所有条件。
 * 未就绪时返回具体失败原因，供 LCD 显示。
 */

#ifndef __READY_GATE_H
#define __READY_GATE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    READY_OK = 0,
    READY_NO_OBSERVATION,       /* 200ms 内无有效观测 */
    READY_PING_TIMEOUT,         /* 2s 内无 PING ACK */
    READY_TASK_MISMATCH,        /* 题号不一致 */
    READY_VISION_NOT_READY,     /* VISION_READY=0 */
    READY_PI_LINK_DOWN,         /* PI_LINK_ALIVE=0 */
    READY_PI_NOT_ARMED,         /* PI_ARMED=0 */
    READY_BALL_INVALID,         /* 球无效 */
    READY_BALL_NOT_AT_START,    /* 球不在起始位置 */
    READY_OLD_TASK_DONE,        /* T3 已完成未清零 */
    READY_LOCAL_NOT_READY,      /* 本地条件不满足 */
    READY_CONSECUTIVE_WAIT,     /* 连续帧未凑齐 */
} ReadyStatus;

/** 获取最后一次检查的具体原因（供 LCD 显示） */
ReadyStatus ready_gate_last_reason(void);

/**
 * 检查是否就绪。
 * 调用方需周期性调用（例如每收到一帧观测后调用一次）。
 * @return true 表示连续 3 帧满足所有条件，可以启动
 */
bool ready_gate_check(void);

/** 重置连续帧计数（选题切换时调用） */
void ready_gate_reset(void);

#ifdef __cplusplus
}
#endif

#endif /* __READY_GATE_H */
