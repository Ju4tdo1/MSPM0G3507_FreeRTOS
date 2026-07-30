#ifndef __UART_MOTOR_H
#define __UART_MOTOR_H

//#include "stdio.h"
#include "../../../ti_msp_dl_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Rec_usart.h"


extern uint8_t rec_data[20];
extern volatile uint8_t uart_timer;
extern volatile uint8_t uart_flag;
extern int32_t Emm_v5_Step1 ;
extern int32_t Emm_v5_Step2 ;


//串口发送单个字符
void uart_MOTOR_send_char(char ch);
//串口发送字符串
void uart_MOTOR_send_string(char* str);
//串口发送命令
void uart_MOTOR_SendCmd( uint8_t *cmd, uint8_t len);
void uart_Printf_send_char(char ch);

void UART_MOTOR_BeginReceive(void);
void get_usart(void);
void Clear_RecData(void);

#endif
