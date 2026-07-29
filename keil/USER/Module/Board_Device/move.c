#include "move.h"


//命令之间要延时

ZDT_Control_define ZDT_Control = {0};
struct P_pid_obj Balance_pid_obj = {0,0,0,0,0,0};
struct PID_param Balance_pid_param;

#define Balance_SPEED_MAX     300

void Balance(float speed , int16_t Ball_Position)
{

	float Fspeed;				//经过PID运算后的结果
//	float weight;

	Balance_pid_obj.target = 0;
	
	Balance_pid_obj.measure = 0;       //通过摄像头返回参数，待定

	
//	printf("mode:%d bitmap:0x%02X lines:%d pos:%.2f err:%.2f\r\n",
//       Line_cal_get_mode(),
//       Line_cal_get_bitmap(),
//       Line_cal_get_line_count(),
//       Line_cal_get_selected_position(),
//       line_pid_obj.measure);
	
	
	Fspeed = positional_PID(&Balance_pid_obj,&Balance_pid_param);
	
	if (Fspeed>=Balance_SPEED_MAX) 
		Fspeed = Balance_SPEED_MAX;
	else if (Fspeed<=-Balance_SPEED_MAX) 
		Fspeed = -Balance_SPEED_MAX;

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
}



void ZDT(ZDT_Control_define *ZDT_Control)
{
		if(ZDT_Control->Speed)   //传入速度控制参数
		{
			Forward(ZDT_Control->Speed);
		}
		else if(ZDT_Control->angle)  //传入角度控制参数
		{
			turn_angle(ZDT_Control->angle);
		}
		else if(ZDT_Control->stop)   //控制停转
		{
			Stop();
		}
		
		//复位
		ZDT_Control->angle = 0;
		ZDT_Control->Speed = 0;
		ZDT_Control->stop = 0;
}


void Forward(int16_t Speed)
{
	if(Speed>=0)
	{
			Emm_V5_Vel_Control(1, 0, abs(Speed), 100, 1);
					Cmd_delay;
			Emm_V5_Vel_Control(2, 1, abs(Speed), 100, 1);
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
					Cmd_delay;
	
	}
	else
	{
			Emm_V5_Vel_Control(1, 1, abs(Speed), 100, 1);
					Cmd_delay;
			Emm_V5_Vel_Control(2, 0, abs(Speed), 100, 1);
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
					Cmd_delay;
		
	}

}


void Separate_Forward(int16_t L_Speed,int16_t R_Speed)
{
	if(R_Speed>=0)
	{
			Emm_V5_Vel_Control(1, 1, abs(L_Speed), 220, 1);
					Cmd_delay;
			Emm_V5_Vel_Control(2, 0, abs(R_Speed), 220, 1);
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
					Cmd_delay;
	}
	else
	{
			Emm_V5_Vel_Control(1, 0, abs(L_Speed), 220, 1);
					Cmd_delay;
			Emm_V5_Vel_Control(2, 1, abs(R_Speed), 220, 1);
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
					Cmd_delay;
	}
}


void Forward_pos(int32_t step)
{
	if(step>=0)
	{
			Emm_V5_Pos_Control(1,01,100,0,abs(step),0,1);
					Cmd_delay;
			Emm_V5_Pos_Control(2,00,100,0,abs(step),0,1);
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
	}
	else
	{
			Emm_V5_Pos_Control(1,00,100,0,abs(step),0,1);
					Cmd_delay;
			Emm_V5_Pos_Control(2,01,100,0,abs(step),0,1);
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
	}
}

void Stop(void)
{
			Cmd_delay;
			Emm_V5_Vel_Control(1, 0, 0, 0, 1);	
					Cmd_delay;
			Emm_V5_Vel_Control(2, 0, 0, 0, 1);		
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
					Cmd_delay;
}

void turn_angle(float angle)
{
	uint32_t Step = (fabs(angle))*(1850.0/90.0);
	if(angle>=0)
	{
			Emm_V5_Pos_Control(1,1,80,200,Step,0,1);
					Cmd_delay;
			Emm_V5_Pos_Control(2,1,80,200,Step,0,1);
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
	}
	else
	{
			Emm_V5_Pos_Control(1,0,80,200,Step,0,1);
					Cmd_delay;
			Emm_V5_Pos_Control(2,0,80,200,Step,0,1);
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
	}
}

