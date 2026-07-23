#ifndef __UART3_ZIGBEE_H
#define __UART3_ZIGBEE_H 

/* TI includes */
#include "ti_msp_dl_config.h"
/* FreeRTOS 内核核心头文件 */
#include "FreeRTOS.h"
#include "semphr.h"   /* 信号量相关头文件（本示例未直接使用，为通用包含） */
#include "task.h"     /* 任务管理核心 API 头文件 */

#include "empty.h"

#define receive_number 1

typedef struct
{
    char receive_buffer[receive_number];
	  int receive_data_length;

} Zigbee_package;

extern Zigbee_package Zigbee_uart3;

// 初始化调试串口
void Zigbee_uart_init(void);
//串口发送单个字符
void uart3_send_char(char ch);
//串口发送字符串
void uart3_send_string(char* str);


#endif
