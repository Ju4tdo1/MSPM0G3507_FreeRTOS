#include "motor.h"


struct I_pid_obj motor_L0 = {0,0,0,0,0,0};
struct I_pid_obj motor_R0 = {0,0,0,0,0,0};

volatile struct PID_param L0_param = {0,0,0,0,0,0,0};
volatile struct PID_param R0_param = {0,0,0,0,0,0,0};


struct P_pid_obj line_pid_obj = {0,0,0,0,0,0};
struct PID_param line_pid_param;

struct P_pid_obj gyroT_pid = {0,0,0,0,0,0};
struct P_pid_obj gyroG_pid = {0,0,0,0,0,0};
struct PID_param gyroT_pid_param, gyroG_pid_param;

volatile uint8_t PIDMode =0;
uint8_t line_gyro_switch = 0;  


void motor_set_pwm(uint8_t motor, int32_t pid_out)
{
	int32_t ccr = 0;
	
	if (pid_out >= 0)
	{
		if (pid_out > MOTOR_PWM_MAX)
			ccr = MOTOR_PWM_MAX;
		else
			ccr = pid_out;
		
		switch (motor)
		{	
			case 1: //右轮//引脚名字错了
							DL_GPIO_setPins(motor_Left_1_PORT, motor_Left_1_PIN);	
							DL_GPIO_clearPins(motor_Left_0_PORT, motor_Left_0_PIN);
							DL_TimerA_setCaptureCompareValue(motor_PWM_INST,ccr,GPIO_motor_PWM_C0_IDX);
							break; 
			
			case 0://左轮//引脚名字错了
							DL_GPIO_clearPins(motor_Right_0_PORT, motor_Right_0_PIN);	
							DL_GPIO_setPins(motor_Right_1_PORT, motor_Right_1_PIN);
							DL_TimerA_setCaptureCompareValue(motor_PWM_INST,ccr,GPIO_motor_PWM_C1_IDX);
							break;  

			default: ; //TODO
		}
	}
	
	else if (pid_out < 0)
	{
		if (pid_out < -MOTOR_PWM_MAX)
			ccr = MOTOR_PWM_MAX;
		else
			ccr = -pid_out;
		
		switch (motor)
		{
			case 1: 
							DL_GPIO_clearPins(motor_Left_1_PORT, motor_Left_1_PIN);	
							DL_GPIO_setPins(motor_Left_0_PORT, motor_Left_0_PIN);
							DL_TimerA_setCaptureCompareValue(motor_PWM_INST,ccr,GPIO_motor_PWM_C0_IDX);
							break;  
			
			case 0:
							DL_GPIO_setPins(motor_Right_0_PORT, motor_Right_0_PIN);	
							DL_GPIO_clearPins(motor_Right_1_PORT, motor_Right_1_PIN);
							DL_TimerA_setCaptureCompareValue(motor_PWM_INST,ccr,GPIO_motor_PWM_C1_IDX);
							break; 
			
			default: ; 
		}
	}

}



void pid_init(void){
	
	L0_param.kp = 20;
	L0_param.ki = 3;
	L0_param.kd = 0;
	L0_param.differential_filterK = 0.5f;
	L0_param.outputMax = MOTOR_PWM_MAX + 100;
	L0_param.actualMax = 300;
	
	
	R0_param.kp = 20;
	R0_param.ki = 3;
	R0_param.kd = 0;
	R0_param.differential_filterK = 0.5f;
	R0_param.outputMax = MOTOR_PWM_MAX + 100;
	R0_param.actualMax = 300;
		
	
//speed=15
//	line_pid_param.kp = 6;
//	line_pid_param.ki = 0;
//	line_pid_param.kd = 0.1;
//	line_pid_param.differential_filterK=1;
//	line_pid_param.outputMax = 700;

//speed =20
//	line_pid_param.kp = 7;
//	line_pid_param.ki = 0;
//	line_pid_param.kd = 20;
//	line_pid_param.differential_filterK=1;
//	line_pid_param.outputMax = 100;
//	line_pid_param.outputMin = -100;

	line_pid_param.kp = 2;
	line_pid_param.ki = 0.01;
	line_pid_param.kd = 20;
	line_pid_param.differential_filterK=1;
	line_pid_param.outputMax = 1000;
	line_pid_param.outputMin = -1000;



	gyroG_pid_param.kp=-0.17;
	gyroG_pid_param.ki=0;
	gyroG_pid_param.kd=0;
	gyroG_pid_param.differential_filterK =1;
	gyroG_pid_param.outputMax=2000;
	gyroG_pid_param.outputMin=-2000;	


	gyroT_pid_param.kp = 0.03;
	gyroT_pid_param.ki = 0.006 ;
	gyroT_pid_param.kd = 3;
	gyroT_pid_param.outputMax = 1000;
	gyroT_pid_param.outputMin = -1000;
	gyroT_pid_param.differential_filterK = 1;
	
	
	Balance_pid_param.kp = 0.10;
	Balance_pid_param.ki = 0;
	Balance_pid_param.kd = 0.10;
	Balance_pid_param.differential_filterK = 1;
	Balance_pid_param.outputMax = 15000;
	Balance_pid_param.outputMin = -15000;
	
	
	Balance_Angle_pid_param.kp = 0;
	Balance_Angle_pid_param.ki = 0;
	Balance_Angle_pid_param.kd = 0;
	Balance_Angle_pid_param.differential_filterK = 1;
	Balance_Angle_pid_param.outputMax = 10000;
	Balance_Angle_pid_param.outputMin = -10000;
}

void motor_init(void){
	
		pid_init();
	
}

void motor_pid_clear(void){
	motor_L0 = (struct I_pid_obj){0,0,0,0,0,0};
	motor_R0 = (struct I_pid_obj){0,0,0,0,0,0};
}



void pid_mode_switch(uint8_t target_mode)
{
	switch (target_mode)
	{
		case is_Turn: {				//转弯模式
			gyroT_pid = (struct P_pid_obj){0,0,0,0,0,0,0};
			gyroG_pid = (struct P_pid_obj){0,0,0,0,0,0,0};
			line_pid_obj = (struct P_pid_obj){0,0,0,0,0,0,0};
			TG_speed = (struct Gradual){0,0,0};
			TC_speed = (struct Gradual){0,0,0};
			CAL_speed = (struct Gradual){0,0,0};
			break;
		}
		case is_Line: {
			if (PIDMode == is_Gyro)  //从自平衡切换到循线
			{
				line_gyro_switch = 1;
			}
			else
			{
				gyroT_pid = (struct P_pid_obj){0,0,0,0,0,0,0};
			}
			break;
		}
		
		case is_Gyro: {
			if (PIDMode == is_Line)  //从循线切换到自平衡
			{
				line_gyro_switch = 2;
			}
			else
			{
				gyroT_pid = (struct P_pid_obj){0,0,0,0,0,0,0};
			}
			break;
		}
		
		case is_Free: {
			break;
		}
		
		case is_No: {
			line_pid_obj = (struct P_pid_obj){0,0,0,0,0,0,0};
			gyroT_pid = (struct P_pid_obj){0,0,0,0,0,0,0};
			gyroG_pid = (struct P_pid_obj){0,0,0,0,0,0,0};
			TC_speed = (struct Gradual){0,0,0};
			TG_speed = (struct Gradual){0,0,0};
			CAL_speed = (struct Gradual){0,0,0};
			break;
		}
	}
	PIDMode = target_mode;		//记住当前切换的模式
}
