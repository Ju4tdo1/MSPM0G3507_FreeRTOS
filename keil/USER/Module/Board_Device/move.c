#include "move.h"

//命令之间要延时

ZDT_Control_define ZDT_Control = {0};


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

