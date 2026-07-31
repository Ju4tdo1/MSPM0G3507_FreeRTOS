/**
 * @file    Uart_CAM.h
 * @brief   NUEDC MaixCAM UART v2 协议接口
 *
 * 硬件：MSPM0G3507 UART2
 *       RX = PA22 (PINCM47),  TX = PA21 (PINCM46)
 *       115200 baud, 8N1, 40MHz BUSCLK
 */

#ifndef __UART_CAM_H
#define __UART_CAM_H

#include "nudec_uart_protocol.h"
#include "cam_link_state.h"
#include "cam_command_manager.h"
#include "cam_ready_gate.h"
#include "cam_input_mapping.h"
#include "../../../ti_msp_dl_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Rec_usart.h"

#ifdef __cplusplus
extern "C" {
#endif

/*===========================================================================
 * 硬件定义 — UART2
 *===========================================================================*/
/* MaixCAM UART1 TX(A19)->PA22，RX(A18)<-PA21；两端使用 3.3 V TTL 并共地。 */
#define UART_CAM_INST                       UART2
#define UART_CAM_INST_INT_IRQN              UART2_INT_IRQn
#define UART_CAM_INST_IRQHandler            UART2_IRQHandler
#define UART_CAM_INST_FREQUENCY             40000000U

#define GPIO_UART_CAM_RX_PORT               GPIOA
#define GPIO_UART_CAM_RX_PIN                DL_GPIO_PIN_22
#define GPIO_UART_CAM_TX_PORT               GPIOA
#define GPIO_UART_CAM_TX_PIN                DL_GPIO_PIN_21
#define GPIO_UART_CAM_IOMUX_RX              (IOMUX_PINCM47)
#define GPIO_UART_CAM_IOMUX_TX              (IOMUX_PINCM46)
#define GPIO_UART_CAM_IOMUX_RX_FUNC         IOMUX_PINCM47_PF_UART2_RX
#define GPIO_UART_CAM_IOMUX_TX_FUNC         IOMUX_PINCM46_PF_UART2_TX

#define UART_CAM_BAUD_RATE                  115200U
#define UART_CAM_IBRD                       21U
#define UART_CAM_FBRD                       45U

/*===========================================================================
 * 环形缓冲区
 *===========================================================================*/
#define UART_CAM_RX_BUF_SIZE                256U

/*===========================================================================
 * 超时与定时 (ms)
 *===========================================================================*/
/* 观测超过 200 ms 即失效，不能用于 READY 判断和钢球安全保护。 */
#define UART_CAM_OBS_TIMEOUT_MS             200U
#define UART_CAM_PING_INTERVAL_MS           1000U
#define UART_CAM_CMD_RETRY_INTERVAL_MS      20U
#define UART_CAM_CMD_RETRY_MAX              3U

/*===========================================================================
 * 共享状态
 *===========================================================================*/
typedef struct {
    NudecObservation latest_obs;
    NudecAck         latest_ack;
    uint32_t         last_obs_ms;
    uint32_t         last_ball_valid_ms;
    uint32_t         last_ping_sent_ms;
    uint16_t         last_obs_sequence;
    uint32_t         valid_frame_count;
    uint32_t         invalid_frame_count;
    uint32_t         rx_overflow_count;
    bool             has_observation;
    bool             has_ack;
} CamState;

extern CamState g_cam;

/*===========================================================================
 * 函数声明
 *===========================================================================*/

/** 初始化 UART2、环形缓冲和协议解析器 */
void Uart_CAM_Init(void);

/**
 * 主循环中周期性调用。
 * 从环形缓冲区取字节送入解析器，更新 g_cam。
 */
void Uart_CAM_Process(void);
void Uart_CAM_Service(void);

bool Uart_CAM_ReadSnapshot(CamLinkSnapshot *snapshot);

/**
 * 发送一条命令帧（START / STOP / PING）。
 * @param cmd        命令码，参见 NUDEC_COMMAND_*
 * @param task       题号 2..6
 * @param request_id 非零请求 ID（同一物理动作复用相同 ID）
 * @return 帧编码成功且已送入 UART TX
 */
bool Uart_CAM_SendCommand(uint8_t cmd, uint8_t task, uint16_t request_id);

/** 最近一次有效观测是否在 200 ms 以内 */
bool Uart_CAM_IsObservationFresh(void);
bool Uart_CAM_IsReady(void);
uint8_t Uart_CAM_GetTask(void);
extern volatile bool cam_start_accepted;
extern volatile uint32_t cam_official_start_ms;
/* 创建一次 START/STOP 事务：立即发送，未收到匹配 ACK 时最多重发三次。 */
bool Uart_CAM_RequestStart(uint8_t task);
bool Uart_CAM_RequestStop(uint8_t task);
bool Uart_CAM_IsTaskDone(void);

/** 获得当前系统毫秒时间戳（供上层使用） */
uint32_t Uart_CAM_GetTickMs(void);

#ifdef __cplusplus
}
#endif

#endif /* __UART_CAM_H */
