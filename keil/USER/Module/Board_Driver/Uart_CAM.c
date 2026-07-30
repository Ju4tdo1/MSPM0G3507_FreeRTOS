/**
 * @file    Uart_CAM.c
 * @brief   NUEDC MaixCAM UART v2 协议驱动
 *
 * 负责：
 *   1. UART2 (PA22-RX / PA21-TX, 115200-8N1) 的硬件初始化和 ISR
 *   2. 环形缓冲 → nudec_parser_push() → 更新 g_cam
 *   3. nudec_encode_command() → UART2 TX 发送命令帧
 */

#include "Uart_CAM.h"

#include <string.h>

/*===========================================================================
 * 全局状态
 *===========================================================================*/
CamState g_cam;

/*===========================================================================
 * 环形缓冲区（RX）
 *===========================================================================*/
static uint8_t  rx_buf[UART_CAM_RX_BUF_SIZE];
static volatile uint16_t rx_head = 0U;  /* ISR 写入位置 */
static uint16_t rx_tail = 0U;           /* 主循环读出位置 */
static volatile bool rx_overflow = false;

/*===========================================================================
 * 协议解析器
 *===========================================================================*/
static NudecFrameParser parser;

/*===========================================================================
 * 本地毫秒计数器（在主循环中递增）
 *===========================================================================*/
static volatile uint32_t local_ms = 0U;

/*===========================================================================
 * UART2 硬件初始化（不依赖 sysconfig）
 *===========================================================================*/
void Uart_CAM_Init(void)
{
    DL_UART_Main_ClockConfig clk_cfg = {
        .clockSel    = DL_UART_MAIN_CLOCK_BUSCLK,
        .divideRatio = DL_UART_MAIN_CLOCK_DIVIDE_RATIO_1
    };
    DL_UART_Main_Config uart_cfg = {
        .mode        = DL_UART_MAIN_MODE_NORMAL,
        .direction   = DL_UART_MAIN_DIRECTION_TX_RX,
        .flowControl = DL_UART_MAIN_FLOW_CONTROL_NONE,
        .parity      = DL_UART_MAIN_PARITY_NONE,
        .wordLength  = DL_UART_MAIN_WORD_LENGTH_8_BITS,
        .stopBits    = DL_UART_MAIN_STOP_BITS_ONE
    };

    /* ---- 电源与复位 ---- */
    DL_UART_Main_reset(UART_CAM_INST);
    DL_UART_Main_enablePower(UART_CAM_INST);

    /* ---- 引脚 IOMUX ---- */
    DL_GPIO_initPeripheralOutputFunction(
        GPIO_UART_CAM_IOMUX_TX, GPIO_UART_CAM_IOMUX_TX_FUNC);
    DL_GPIO_initPeripheralInputFunction(
        GPIO_UART_CAM_IOMUX_RX, GPIO_UART_CAM_IOMUX_RX_FUNC);

    /* ---- UART 时钟与帧格式 ---- */
    DL_UART_Main_setClockConfig(UART_CAM_INST, &clk_cfg);
    DL_UART_Main_init(UART_CAM_INST, &uart_cfg);
    DL_UART_Main_setOversampling(UART_CAM_INST,
                                 DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_Main_setBaudRateDivisor(UART_CAM_INST,
                                    UART_CAM_IBRD, UART_CAM_FBRD);

    /* ---- 中断 ---- */
    DL_UART_Main_enableInterrupt(UART_CAM_INST,
                                 DL_UART_MAIN_INTERRUPT_OVERRUN_ERROR |
                                 DL_UART_MAIN_INTERRUPT_RX);
    NVIC_SetPriority(UART_CAM_INST_INT_IRQN, 4U);
    NVIC_ClearPendingIRQ(UART_CAM_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_CAM_INST_INT_IRQN);

    /* ---- FIFO ---- */
    DL_UART_Main_enableFIFOs(UART_CAM_INST);
    DL_UART_Main_setRXFIFOThreshold(UART_CAM_INST,
                                    DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setTXFIFOThreshold(UART_CAM_INST,
                                    DL_UART_TX_FIFO_LEVEL_3_4_EMPTY);

    /* ---- 使能 ---- */
    DL_UART_Main_enable(UART_CAM_INST);

    /* ---- 软件状态 ---- */
    rx_head    = 0U;
    rx_tail    = 0U;
    rx_overflow = false;
    memset(&g_cam, 0, sizeof(g_cam));
    nudec_parser_init(&parser);
}

/*===========================================================================
 * UART2 RX ISR
 *===========================================================================*/
void UART_CAM_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_CAM_INST))
    {
        case DL_UART_MAIN_IIDX_RX:
        {
            while (!DL_UART_Main_isRXFIFOEmpty(UART_CAM_INST))
            {
                uint8_t byte =
                    (uint8_t)DL_UART_Main_receiveData(UART_CAM_INST);

                uint16_t next = (rx_head + 1U) % UART_CAM_RX_BUF_SIZE;
                if (next != rx_tail)
                {
                    rx_buf[rx_head] = byte;
                    rx_head = next;
                }
                else
                {
                    rx_overflow = true;
                }
            }
            break;
        }

        case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
        {
            rx_overflow = true;
            while (!DL_UART_Main_isRXFIFOEmpty(UART_CAM_INST))
            {
                (void)DL_UART_Main_receiveData(UART_CAM_INST);
            }
            break;
        }

        default:
            break;
    }
}

/*===========================================================================
 * 从环形缓冲区读出一个字节；没有数据返回 false
 *===========================================================================*/
static bool ringbuf_pop(uint8_t *byte)
{
    if (rx_head == rx_tail)
    {
        return false;
    }
    *byte   = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1U) % UART_CAM_RX_BUF_SIZE;
    return true;
}

/*===========================================================================
 * 发送单个字节，带忙等
 *===========================================================================*/
static void uart_cam_send_byte(uint8_t byte)
{
    while (DL_UART_isBusy(UART_CAM_INST)) { }
    DL_UART_Main_transmitData(UART_CAM_INST, byte);
}

/*===========================================================================
 * 发送一整帧（14 字节）
 *===========================================================================*/
static void uart_cam_send_frame(const uint8_t frame[NUDEC_FRAME_SIZE])
{
    uint8_t i;
    for (i = 0U; i < NUDEC_FRAME_SIZE; ++i)
    {
        uart_cam_send_byte(frame[i]);
    }
}

/*===========================================================================
 * 主循环处理
 *===========================================================================*/
void Uart_CAM_Process(void)
{
    uint8_t byte;
    NudecRxMessage msg;
    static uint32_t last_discarded = 0U;
    static uint32_t last_invalid   = 0U;

    /* 更新本地毫秒时间戳（每次调用按 task delay 10ms 递增，调用方需定期调用） */
    /* 注意：这里用 FreeRTOS tick 直接换算更准确 */
    local_ms = (uint32_t)xTaskGetTickCount();

    /* 处理溢出标记 */
    if (rx_overflow)
    {
        g_cam.rx_overflow_count++;
        rx_overflow = false;
    }

    /* 排空环形缓冲区 */
    while (ringbuf_pop(&byte))
    {
        if (nudec_parser_push(&parser, byte, &msg))
        {
            /* 解析出一帧 */
            if (msg.kind == NUDEC_RX_OBSERVATION)
            {
                g_cam.latest_obs          = msg.data.observation;
                g_cam.last_obs_ms         = local_ms;
                g_cam.last_obs_sequence   = msg.data.observation.sequence;
                g_cam.has_observation     = true;
                g_cam.valid_frame_count++;

                if ((msg.data.observation.status & NUDEC_FLAG_BALL_VALID) != 0U)
                {
                    g_cam.last_ball_valid_ms = local_ms;
                }
            }
            else if (msg.kind == NUDEC_RX_ACK)
            {
                g_cam.latest_ack = msg.data.ack;
                g_cam.has_ack    = true;
                g_cam.valid_frame_count++;
            }
        }
        else
        {
            /* nudec_parser_push 内部已经计数了 invalid_frames */
        }
    }

    /* 同步 parser 统计（只加增量，避免重复累加） */
    g_cam.invalid_frame_count += (parser.invalid_frames - last_invalid);
    last_invalid = parser.invalid_frames;

    g_cam.rx_overflow_count += (parser.discarded_bytes - last_discarded);
    last_discarded = parser.discarded_bytes;
}

/*===========================================================================
 * 发送命令帧
 *===========================================================================*/
bool Uart_CAM_SendCommand(uint8_t cmd, uint8_t task, uint16_t request_id,
                          uint16_t sequence)
{
    uint8_t frame[NUDEC_FRAME_SIZE];
    NudecCommand command;

    command.sequence   = sequence;
    command.command    = cmd;
    command.task       = task;
    command.request_id = request_id;

    if (!nudec_encode_command(frame, &command))
    {
        return false;
    }

    uart_cam_send_frame(frame);
    return true;
}

/*===========================================================================
 * 观测新鲜度检查
 *===========================================================================*/
bool Uart_CAM_IsObservationFresh(void)
{
    uint32_t now = (uint32_t)xTaskGetTickCount();
    return g_cam.has_observation
        && ((now - g_cam.last_obs_ms) <= UART_CAM_OBS_TIMEOUT_MS);
}

/*===========================================================================
 * 毫秒时间戳
 *===========================================================================*/
uint32_t Uart_CAM_GetTickMs(void)
{
    return (uint32_t)xTaskGetTickCount();
}

/*
 * 将协议实现直接编译进本文件，避免修改 syscfg 管理的 Keil 工程文件
 */
#include "nudec_uart_protocol.c"
