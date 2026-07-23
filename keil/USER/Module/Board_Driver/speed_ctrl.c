#include "speed_ctrl.h"
//#include "motor_task.h"
#include "../Math/pid.h"
#define need_gradual_cal 0
volatile struct Motors motor_all = {
	.Lspeed = 0,
	.Rspeed = 0,
	.encoder_avg = 0,
	.GyroG_speedMax = 400,
	.GyroT_speedMax = 800,
	
	.Cincrement = 150,	//循迹加速度
	.Gincrement = 150,		//非循迹加速度
	
	
//	.is_UP = false,
//	.is_DOWM = false,
};
//						TC_speed:巡线速度  	TG_speed : 自平衡速度              		CAL_speed:车对齐速度
struct Gradual TC_speed = {0,0,0},TG_speed = {0,0,0},CG_speed = {0,0,0},CAL_speed = {0,0,0};


void CarBrake(void)
{

	pid_mode_switch(is_No);
	motor_all.Lspeed = motor_all.Rspeed =motor_all.Gspeed=0;		
			vTaskDelay(100);
					motor_set_pwm(0,0);
					motor_set_pwm(1,0);


}

//以一次函数缓慢加速或者缓慢停止
//形参 ：速度句柄  目标速度  加速度
void gradual_cal(struct Gradual *gradual, float target, float increment)  
{
	#if need_gradual_cal
	uint8_t direction = 0;
	
	if(target - gradual->Now < 0) 
		direction = 0;			//反向加速 
	else
		direction = 1;			//正向加速
		
	if(gradual->Now != target)	
	{
		if (direction)     
			gradual->Now += increment;
		else							
			gradual->Now -= increment;
	}
	else 
	{	
		return;				//达到目标速度
	}
	
	//超速处理
	if(direction == 1)
	{
		if(gradual->Now > target) 		
		{
			gradual->Now = target;
		}
	}
	else if(direction == 0)			
	{
		if(gradual->Now < target)
		{
			gradual->Now = target;
		}
	}
	#else
		gradual->Now = target;
	#endif
}



float track_line_weight_L =0;
float track_line_weight_R =0;
#define LINE_SPEED_MAX 25
float center_x =50;
void Track_line(float speed)
{

	float Fspeed;				//经过PID运算后的结果
//	float weight;

	line_pid_obj.target = 50;
	line_pid_obj.measure = center_x;
	
	Fspeed = positional_PID(&line_pid_obj,&line_pid_param);
	
	if (Fspeed>=LINE_SPEED_MAX) 
		Fspeed = LINE_SPEED_MAX;
	else if (Fspeed<=-LINE_SPEED_MAX) 
		Fspeed = -LINE_SPEED_MAX;

	
//	Fspeed *= fabsf(speed)/weight;
	Fspeed *= fabsf(speed)/10;


	motor_all.Lspeed = speed-Fspeed;
	motor_all.Rspeed = speed+Fspeed;
		
	if(Fspeed<-25)
	{
		track_line_weight_R = 0.5;
		track_line_weight_L = -0.5;
	}
	else
	{
		track_line_weight_R = 0;
		track_line_weight_L = 0;
	
	}


	motor_all.Lspeed=motor_all.Lspeed  +  motor_all.Lspeed * track_line_weight_L;
	motor_all.Rspeed=motor_all.Rspeed  +  motor_all.Rspeed * track_line_weight_R;
	
	
}




