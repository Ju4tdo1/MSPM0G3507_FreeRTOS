#ifndef __motor_h__
#define __motor_h__

#include "../../../ti_msp_dl_config.h"
#include "stdio.h"
#include "../Math/pid.h"
#include "turn.h"
#include "speed_ctrl.h"

#define MOTOR_PWM_MAX 4999
/****************************************
速度：
PWM（开环）0-->编码器（闭环）
10000 --->200

****************************************/

void motor_set_pwm(uint8_t motor, int32_t pid_out);
void pid_init(void);
void motor_pid_clear(void);
void motor_set_pwm_R0(uint8_t motor,  int32_t pid_out);

#define PI 3.1415926535f

enum PID_Mode {
	is_No = 0,  //关闭所有操作
	is_Free,   //保留切换前的状态
	is_Line,   //循迹
	is_Turn,   //转弯
	is_Gyro,   //自平衡
	is_ALine   //车对齐
};

extern volatile uint8_t PIDMode;
extern uint8_t line_gyro_switch;  


extern	struct PID_param L0_param;
extern	struct PID_param R0_param;

extern struct I_pid_obj motor_L0;
extern struct I_pid_obj motor_L1;
extern struct I_pid_obj motor_R0;
extern struct I_pid_obj motor_R1;


extern struct P_pid_obj line_pid_obj;    //巡线PID
extern struct PID_param line_pid_param;


//// G自平衡  ,T转弯    陀螺仪PID
extern struct P_pid_obj gyroT_pid; 
extern struct P_pid_obj gyroG_pid;
extern struct PID_param gyroT_pid_param, gyroG_pid_param;	


void motor_init(void);
void pid_init(void);
void motor_pid_clear(void);
//void usmart_pid(uint8_t motor,uint16_t aim,int mode);

void pid_mode_switch(uint8_t target_mode);



#endif
