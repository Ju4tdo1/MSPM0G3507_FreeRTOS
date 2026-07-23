#ifndef __Rec_usart_h__
#define __Rec_usart_h__


#include "FreeRTOS.h"
#include "task.h"
#include "../../../ti_msp_dl_config.h"
#include "motor.h"
#include "pid.h"
#include "turn.h"
#include "math.h"
//#include "usart.h"
#include "string.h"
#include "stdlib.h"
#include "speed_ctrl.h"
#include "turn.h"

//#include "LobotServoController.h"
#define UART_RX_MAX_LEN 128U

extern uint8_t pid_uartRxBuffer[UART_RX_MAX_LEN];

extern volatile uint16_t pid_uartRxLength;
extern volatile bool pid_uartFrameReady;
extern volatile bool pid_uartRxOverflow;

void UART_RX_Init(void);

void UART_DataProcess(const uint8_t *data,uint16_t length);
void Rec_data(void);

#endif
