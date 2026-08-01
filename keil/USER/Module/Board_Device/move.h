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
#include "empty.h"
#include "pid.h"
#include "Uart_CAM.h"
#include "stepper_motor.h"
#include "run_work.h"

typedef struct
{
    int16_t Speed;
		bool stop;
		float angle;

} ZDT_Control_define;

extern ZDT_Control_define ZDT_Control;

extern struct P_pid_obj Balance_pid_obj;
extern struct PID_param Balance_pid_param;

extern struct P_pid_obj Balance_Angle_pid_obj;
extern struct PID_param Balance_Angle_pid_param;
extern struct P_pid_obj Screw_PID_obj;
extern struct PID_param Screw_PID_param;


#define Cmd_delay 		vTaskDelay(pdMS_TO_TICKS(3))

void Balance_Angle(int16_t Ball_Target);
void Balance(int16_t Ball_Position);
void Screw_PID_Init(void);    /* 初始化并使能丝杆步进电机 PID。 */
void Screw_PID_Control(void); /* 根据 CAM 控制误差驱动丝杆步进电机。 */
void Screw_ResetZero(void);   /* 将当前丝杆位置重新定义为软件零点。 */
void ZDT(ZDT_Control_define *ZDT_Control);
void Forward(int16_t Speed);//速度环的前进
void Separate_Forward(int16_t L_Speed,int16_t R_Speed);
void Forward_pos(int32_t step);//位置环的前进
void Stop(void);
void turn_angle(float angle);

#endif
