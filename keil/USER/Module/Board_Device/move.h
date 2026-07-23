#ifndef __MOVE_H
#define __MOVE_H


//#include "PID.h"
//#include "mpu6050.h"
//#include "motor.h"
#include "uart_motor.h"
#include <stdlib.h>
//#include "track.h"
#include "Emm_V5.h"
#include "ti_msp_dl_config.h"
#include "stdio.h"
/* FreeRTOS 内核核心头文件 */
#include "FreeRTOS.h"
#include "semphr.h"   /* 信号量相关头文件 */
#include "task.h"     /* 任务管理核心 API 头文件 */


#define Cmd_delay 		vTaskDelay(pdMS_TO_TICKS(3))

void Forward(int16_t Speed);//速度环的前进
void Separate_Forward(int16_t L_Speed,int16_t R_Speed);
void Forward_pos(int32_t step);//位置环的前进
void Stop(void);
void turn_angle(float angle);

#endif
