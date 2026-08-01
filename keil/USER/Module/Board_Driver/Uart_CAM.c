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
static CamLinkState cam_link_state;
static CamCommandManager command_manager;
static uint32_t last_ping_start_ms;
static uint16_t tx_sequence;
static CamReadyGate ready_gate;
volatile bool cam_start_accepted;
volatile uint32_t cam_official_start_ms;
extern int16_t TASK_Mode;
extern int16_t Ball_Position;
extern float Ball_Targat;
extern volatile uint8_t work_0_mode;

/*===========================================================================
 * 环形缓冲区（RX）
 *===========================================================================*/
static uint8_t  rx_buf[UART_CAM_RX_BUF_SIZE];
static volatile uint16_t rx_head = 0U;  /* ISR 写入位置 */
static volatile uint16_t rx_tail = 0U;  /* 主循环读出位置 */
static volatile uint32_t rx_overflow_events = 0U;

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
    rx_overflow_events = 0U;
    memset(&g_cam, 0, sizeof(g_cam));
    CamLinkState_Init(&cam_link_state);
    CamCommandManager_Init(&command_manager);
    last_ping_start_ms = 0U;
    tx_sequence = 0U;
    CamReadyGate_Init(&ready_gate);
    cam_start_accepted = false;
    cam_official_start_ms = 0U;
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
                    rx_overflow_events++;
                }
            }
            break;
        }

        case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
        {
            rx_overflow_events++;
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

    /* 更新本地毫秒时间戳（每次调用按 task delay 10ms 递增，调用方需定期调用） */
    /* 注意：这里用 FreeRTOS tick 直接换算更准确 */
    local_ms = (uint32_t)xTaskGetTickCount();

    /* 处理溢出标记 */
    while (rx_overflow_events != 0U)
    {
        g_cam.rx_overflow_count++;
        CamLinkState_RecordRxOverflow(&cam_link_state);
        rx_overflow_events--;
    }

    /* 排空环形缓冲区 */
    while (ringbuf_pop(&byte))
    {
        if (nudec_parser_push(&parser, byte, &msg))
        {
            /* 解析出一帧 */
            if (msg.kind == NUDEC_RX_OBSERVATION)
            {
                CamInputMapping input_mapping;

                g_cam.latest_obs          = msg.data.observation;
                g_cam.last_obs_ms         = local_ms;
                g_cam.last_obs_sequence   = msg.data.observation.sequence;
                g_cam.has_observation     = true;
                g_cam.valid_frame_count++;
                CamLinkState_PublishObservation(&cam_link_state,
                                                &msg.data.observation,
                                                local_ms);
                CamInputMapping_FromObservation(&msg.data.observation,
                                                &input_mapping);
                TASK_Mode = input_mapping.task_mode;
                if ((input_mapping.task_mode >= 2) &&
                    (input_mapping.task_mode <= 6))
                {
                    work_0_mode = (uint8_t)input_mapping.task_mode;
                }
                Ball_Position = input_mapping.ball_position_tenth_mm;
                /* Ball_Targat uses cm; CAM target_position_tenth_mm uses 0.1 mm. */
                Ball_Targat = CamInputMapping_TargetPositionCm(&input_mapping);
                CamReadyGate_Update(&ready_gate, &msg.data.observation,
                                    true, CamCommandManager_IsPingHealthy(&command_manager, local_ms));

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
                CamLinkState_PublishAck(&cam_link_state, &msg.data.ack);
                (void)CamCommandManager_ConsumeAck(&command_manager,
                                                    &msg.data.ack, local_ms);
            }
        }
        else
        {
            /* nudec_parser_push 内部已经计数了 invalid_frames */
        }
    }

    /* 同步 parser 统计 */
    g_cam.invalid_frame_count = parser.invalid_frames;
    CamLinkState_AccumulateParserCounters(&cam_link_state,
                                          parser.invalid_frames,
                                          parser.discarded_bytes);
}

void Uart_CAM_Service(void)
{
    CamCommandRequest request;
    uint32_t now = Uart_CAM_GetTickMs();

    if (CamCommandManager_ShouldRetry(&command_manager, now)) {
        (void)CamCommandManager_RecordRetry(&command_manager, now);
        (void)Uart_CAM_SendCommand(command_manager.pending.command,
                                   command_manager.pending.task,
                                   command_manager.pending.request_id);
        return;
    }

    (void)CamCommandManager_Expire(&command_manager, now);

    if (!command_manager.pending_valid && Uart_CAM_IsObservationFresh() &&
        g_cam.latest_obs.task >= 2U && g_cam.latest_obs.task <= 6U &&
        (now - last_ping_start_ms >= UART_CAM_PING_INTERVAL_MS)) {
        CamCommandManager_Begin(&command_manager, NUDEC_COMMAND_PING,
                                g_cam.latest_obs.task, now);
        (void)CamCommandManager_GetPending(&command_manager, &request);
        (void)Uart_CAM_SendCommand(request.command, request.task,
                                   request.request_id);
        last_ping_start_ms = now;
    }
}

bool Uart_CAM_RequestStart(uint8_t task)
{
    CamCommandRequest request;
    uint32_t now = Uart_CAM_GetTickMs();

    (void)CamCommandManager_CancelPendingPing(&command_manager);
    if (command_manager.pending_valid || task < 2U || task > 6U) return false;
    CamCommandManager_Begin(&command_manager, NUDEC_COMMAND_START, task, now);
    (void)CamCommandManager_GetPending(&command_manager, &request);
    return Uart_CAM_SendCommand(request.command, request.task, request.request_id);
}

bool Uart_CAM_RequestStop(uint8_t task)
{
    CamCommandRequest request;
    uint32_t now = Uart_CAM_GetTickMs();
    (void)CamCommandManager_CancelPendingPing(&command_manager);
    if (command_manager.pending_valid || task < 2U || task > 6U) return false;
    CamCommandManager_Begin(&command_manager, NUDEC_COMMAND_STOP, task, now);
    (void)CamCommandManager_GetPending(&command_manager, &request);
    return Uart_CAM_SendCommand(request.command, request.task, request.request_id);
}

bool Uart_CAM_IsTaskDone(void)
{
    return (g_cam.latest_obs.status & NUDEC_FLAG_TASK_DONE) != 0U;
}

bool Uart_CAM_ReadSnapshot(CamLinkSnapshot *snapshot)
{
    return CamLinkState_ReadSnapshot(&cam_link_state, snapshot);
}

/*===========================================================================
 * 发送命令帧
 *===========================================================================*/
bool Uart_CAM_SendCommand(uint8_t cmd, uint8_t task, uint16_t request_id)
{
    uint8_t frame[NUDEC_FRAME_SIZE];
    NudecCommand command;

    if (command_manager.pending_valid &&
        command_manager.pending.command == cmd &&
        command_manager.pending.task == task &&
        command_manager.pending.request_id == request_id) {
        command.sequence = command_manager.pending.sequence;
    } else {
        command.sequence = ++tx_sequence;
    }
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

bool Uart_CAM_IsReady(void) { return CamReadyGate_IsReady(&ready_gate); }
uint8_t Uart_CAM_GetTask(void) { return g_cam.latest_obs.task; }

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
