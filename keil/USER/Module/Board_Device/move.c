#include "move.h"

//命令之间要延时
ZDT_Control_define ZDT_Control = {0};
struct P_pid_obj Balance_pid_obj = {0,0,0,0,0,0};
struct PID_param Balance_pid_param;

struct P_pid_obj Balance_Angle_pid_obj = {0,0,0,0,0,0};
struct PID_param Balance_Angle_pid_param;

#define Balance_SPEED_MAX     30
#define Balance_position     -22

#include <stdint.h>

/* 管道允许的倾角范围，根据实际机构修改 */
#define PIPE_ANGLE_UP_MAX_DEG       2.18f
#define PIPE_ANGLE_DOWN_MAX_DEG     -2.18f

/* 电机绝对角度 */
#define MOTOR_LEVEL_ANGLE_DEG      (-22.0f)
#define MOTOR_UP_LIMIT_DEG         (-10.0f)
#define MOTOR_DOWN_LIMIT_DEG       (-26.5f)

/**
 * @brief 根据管道目标倾角计算电机绝对角度
 *
 * @param pipe_angle_deg 管道目标倾角，单位：度
 *                       0：水平
 *                       正数：管道向上
 *                       负数：管道向下
 *
 * @return 电机目标绝对角度，范围：-26.5° ~ -10°
 */
float pipe_angle_to_motor_angle(float pipe_angle_deg)
{
    float motor_angle_deg;

    /* 限制管道目标倾角 */
    if (pipe_angle_deg > PIPE_ANGLE_UP_MAX_DEG)
    {
        pipe_angle_deg = PIPE_ANGLE_UP_MAX_DEG;
    }
    else if (pipe_angle_deg < -PIPE_ANGLE_DOWN_MAX_DEG)
    {
        pipe_angle_deg = -PIPE_ANGLE_DOWN_MAX_DEG;
    }

    if (pipe_angle_deg >= 0.0f)
    {
        /*
         * 管道向上：
         *
         * pipe = 0°                     -> motor = -22°
         * pipe = PIPE_ANGLE_UP_MAX_DEG  -> motor = -10°
         */
        motor_angle_deg =
            MOTOR_LEVEL_ANGLE_DEG +
            pipe_angle_deg *
            (MOTOR_UP_LIMIT_DEG - MOTOR_LEVEL_ANGLE_DEG) /
            PIPE_ANGLE_UP_MAX_DEG;
    }
    else
    {
        /*
         * 管道向下：
         *
         * pipe = 0°                       -> motor = -22°
         * pipe = -PIPE_ANGLE_DOWN_MAX_DEG -> motor = -26.5°
         */
        motor_angle_deg =
            MOTOR_LEVEL_ANGLE_DEG +
            pipe_angle_deg *
            (MOTOR_LEVEL_ANGLE_DEG - MOTOR_DOWN_LIMIT_DEG) /
            PIPE_ANGLE_DOWN_MAX_DEG;
    }

    /* 再次限制电机角度，防止浮点误差或参数异常 */
    if (motor_angle_deg > MOTOR_UP_LIMIT_DEG)
    {
        motor_angle_deg = MOTOR_UP_LIMIT_DEG;
    }
    else if (motor_angle_deg < MOTOR_DOWN_LIMIT_DEG)
    {
        motor_angle_deg = MOTOR_DOWN_LIMIT_DEG;
    }
		
		ZDT_Control.angle = motor_angle_deg;
		xQueueSend(ZDT_queue,&ZDT_Control,portMAX_DELAY);     //采用队列控制，通过ZDT_Control输入参数，传入队列，task接收队列信息并处

    return motor_angle_deg;
}

////水管角度转化为电机角度   //正数顺时针转  10点钟方向 -10    9点钟方向  -22      极限 8点钟方向  -26.5
//小球位置pid转化为电机角度
void Balance_Angle(int16_t Ball_Position)
{
	float Angle;				//经过PID运算后的结果

	/* 视觉外环直接使用 MaixCAM 发来的控制误差（单位 0.1mm） */
	Balance_Angle_pid_obj.target = 0;
	Balance_Angle_pid_obj.measure = g_cam.latest_obs.control_error_tenth_mm;
	
	
	Angle = Balance_position + positional_PID(&Balance_Angle_pid_obj,&Balance_Angle_pid_param);

	  if (Angle>=-10) 
		Angle = -10;
		else if (Angle<=-26.5) 
		Angle = -26.5;

		ZDT_Control.angle = Angle;
		xQueueSend(ZDT_queue,&ZDT_Control,portMAX_DELAY);     //采用队列控制，通过ZDT_Control输入参数，传入队列，task接收队列信息并处理
}


//小球位置pid转化为电机速度
void Balance(int16_t Ball_Position)
{
		float Speed;				//经过PID运算后的结果
		
		Balance_pid_obj.target = Ball_Position;

		Balance_pid_obj.measure = 0;      //通过摄像头返回参数，待定


		Speed = positional_PID(&Balance_pid_obj,&Balance_pid_param);

		if (Speed>=-Balance_SPEED_MAX)     //参数待调整
		Speed = -Balance_SPEED_MAX;
		else if (Speed<=-Balance_SPEED_MAX) 
		Speed = -Balance_SPEED_MAX;
		
		//还要有角度的读取和限制运动范围
		
		

		ZDT_Control.Speed = Speed;
		xQueueSend(ZDT_queue,&ZDT_Control,portMAX_DELAY);     //采用队列控制，通过ZDT_Control输入参数，传入队列，task接收队列信息并处理
}


//水管角度无法测量，直接输出电机角度吧
////水管角度转化为电机角度   //正数顺时针转  10点钟方向 -10    9点钟方向  -22      极限 8点钟方向  -26.5
//void Balance_Angle(float Fspeed)
//{
//		Balance_Angle_pid_obj.target = Ball_Position;

//		Balance_Angle_pid_obj.measure = 0;      


//		Fspeed = positional_PID(&Balance_Angle_pid_obj,&Balance_Angle_pid_param);

//		if (Fspeed>=-10) 
//		Fspeed = -10;
//		else if (Fspeed<=-26.5) 
//		Fspeed = -26.5;

////	printf("%d\n",(int)Fspeed);

//	ZDT_Control.angle = Fspeed;
//	xQueueSend(ZDT_queue,&ZDT_Control,portMAX_DELAY);     //采用队列控制，通过ZDT_Control输入参数，传入队列，task接收队列信息并处理

////	motor_all.Lspeed = Fspeed;
////	motor_all.Rspeed = Fspeed;
//}

//水管角度无法测量，直接输出电机角度吧
////水管角度转化为速度
//void Balance_Angle(float Fspeed)
//{
//	Balance_pid_obj.target = Ball_Position;
//	
//	Balance_pid_obj.measure = 0;       //通过摄像头返回参数，待定

//	
////	printf("mode:%d bitmap:0x%02X lines:%d pos:%.2f err:%.2f\r\n",
////       Line_cal_get_mode(),
////       Line_cal_get_bitmap(),
////       Line_cal_get_line_count(),
////       Line_cal_get_selected_position(),
////       line_pid_obj.measure);
//	
//	
//	Fspeed = positional_PID(&Balance_Angle_pid_obj,&Balance_Angle_pid_param);
//	
//	if (Fspeed>=Balance_SPEED_MAX) 
//		Fspeed = Balance_SPEED_MAX;
//	else if (Fspeed<=-Balance_SPEED_MAX) 
//		Fspeed = -Balance_SPEED_MAX;

////	printf("%d\n",(int)Fspeed);
//	
//		ZDT_Control.Speed = Fspeed;
//		xQueueSend(ZDT_queue,&ZDT_Control,portMAX_DELAY);     //采用队列控制，通过ZDT_Control输入参数，传入队列，task接收队列信息并处理

////	motor_all.Lspeed = Fspeed;
////	motor_all.Rspeed = Fspeed;
//}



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
//			Emm_V5_Pos_Control(1,1,80,200,Step,0,1);
//					Cmd_delay;
//			Emm_V5_Pos_Control(2,1,80,200,Step,0,1);
//					Cmd_delay;
			Emm_V5_Pos_Control(1,1,80,200,Step,1,1);   //绝对角度
					Cmd_delay;
			Emm_V5_Pos_Control(2,1,80,200,Step,1,1);
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
	}
	else
	{
//			Emm_V5_Pos_Control(1,0,80,200,Step,0,1);
//					Cmd_delay;
//			Emm_V5_Pos_Control(2,0,80,200,Step,0,1);
//					Cmd_delay;
			Emm_V5_Pos_Control(1,0,80,200,Step,1,1);   //绝对角度
					Cmd_delay;
			Emm_V5_Pos_Control(2,0,80,200,Step,1,1);
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
	}
}

