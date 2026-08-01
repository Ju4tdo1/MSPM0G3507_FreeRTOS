#ifndef __EMPTY_H
#define __EMPTY_H 

/* FreeRTOS 内核核心头文件 */
#include "FreeRTOS.h"
#include "semphr.h"   /* 信号量相关头文件（本示例未直接使用，为通用包含） */
#include "task.h"     /* 任务管理核心 API 头文件 */

#include <stdio.h>
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"

extern QueueHandle_t JY62_queue;
extern QueueHandle_t ZDT_queue;
extern int16_t TASK_Mode;
extern int16_t Threshold;
extern int16_t Ball_Position;
extern float Ball_Targat;
extern float bais_yaw ;
extern unsigned short While;
extern unsigned short Black;


#endif
