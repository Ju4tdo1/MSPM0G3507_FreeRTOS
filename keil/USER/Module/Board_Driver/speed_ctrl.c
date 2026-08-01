#include "speed_ctrl.h"
//#include "motor_task.h"
#include "../Math/pid.h"
#include "Line_cal.h"

#define need_gradual_cal 1
volatile struct Motors motor_all = {
	.Lspeed = 0,
	.Rspeed = 0,
	.encoder_avg = 0,
	.GyroG_speedMax = 400,
	.GyroT_speedMax = 800,
	
	.Cincrement = 0.3,	//循迹加速度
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
// float center_x =0;
void Track_line(float speed)
{

	float Fspeed;				//经过PID运算后的结果
//	float weight;

	line_pid_obj.target = 0;
	

	line_pid_obj.measure = Line_cal_get_error();//循迹计算
//		printf("%d\n",(int)Line_cal_get_error());
//	line_pid_obj.measure = 0;//循迹计算
	
	
//	printf("mode:%d bitmap:0x%02X lines:%d pos:%.2f err:%.2f\r\n",
//       Line_cal_get_mode(),
//       Line_cal_get_bitmap(),
//       Line_cal_get_line_count(),
//       Line_cal_get_selected_position(),
//       line_pid_obj.measure);
	
	
	Fspeed = positional_PID(&line_pid_obj,&line_pid_param);
	
	if (Fspeed>=LINE_SPEED_MAX) 
		Fspeed = LINE_SPEED_MAX;
	else if (Fspeed<=-LINE_SPEED_MAX) 
		Fspeed = -LINE_SPEED_MAX;

	// bool sharp_right = (Fspeed <= -LINE_SPEED_MAX);   // -25 意味着 PID 打满了

//	Fspeed *= fabsf(speed)/weight;
	Fspeed *= fabsf(speed)/10;

//	printf("%d\n",(int)Fspeed);
	
float correction_max = 0.8f * fabsf(speed);

if(Fspeed > correction_max)
{
    Fspeed = correction_max;
}
else if(Fspeed < -correction_max)
{
    Fspeed = -correction_max;
}

	
	motor_all.Lspeed = speed+Fspeed;
	motor_all.Rspeed = speed-Fspeed;
		
	// if(sharp_right)
	// {
	// 	track_line_weight_R = 0.1;
	// 	track_line_weight_L = -0.1;
	// }
	// else
	// {
	// 	track_line_weight_R = 0;
	// 	track_line_weight_L = 0;
	
	// }

//	motor_all.Lspeed=motor_all.Lspeed  +  motor_all.Lspeed * track_line_weight_L;
//	motor_all.Rspeed=motor_all.Rspeed  +  motor_all.Rspeed * track_line_weight_R;
	
	
}




