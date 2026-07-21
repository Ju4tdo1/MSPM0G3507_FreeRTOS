#ifndef __UART1_JY62_H
#define __UART1_JY62_H 


#include "ti_msp_dl_config.h"
#include "stdio.h"
#include "UART0_Debug.h"
#include "empty.h"


/* FreeRTOS 内核核心头文件 */
#include "FreeRTOS.h"
#include "semphr.h"   /* 信号量相关头文件（本示例未直接使用，为通用包含） */
#include "task.h"     /* 任务管理核心 API 头文件 */


typedef struct
{
    char receive_buffer[33];
	  int receive_data_length;

} JY62_package;

extern JY62_package JY62_uart1;

void JY62_uart_init(void);
void uart1_send_char(char ch);
void uart1_send_string(char* str);

#endif
