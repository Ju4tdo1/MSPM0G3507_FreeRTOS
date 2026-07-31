#include "move.h"
#include "cam_ball_safety.h"


//命令之间要延时

ZDT_Control_define ZDT_Control = {0};
struct P_pid_obj Balance_pid_obj = {0,0,0,0,0,0};
struct PID_param Balance_pid_param;

struct P_pid_obj Balance_Angle_pid_obj = {0,0,0,0,0,0};
struct PID_param Balance_Angle_pid_param;
static CamBallSafety cam_ball_safety;

#define Balance_SPEED_MAX     30

//小球位置pid转化为电机角度
void Balance_Angle(int16_t Ball_Position)
{
	float Angle;				//经过PID运算后的结果
	CamBallSafetyAction safety_action;

	if (g_cam.latest_obs.task >= 3U && g_cam.latest_obs.task <= 6U)
	{
		safety_action = CamBallSafety_Update(
			&cam_ball_safety,
			(g_cam.latest_obs.status & NUDEC_FLAG_BALL_VALID) != 0U,
			Uart_CAM_IsObservationFresh(),
			Uart_CAM_GetTickMs());
		if (safety_action != CAM_BALL_SAFETY_CLOSED_LOOP)
		{
			return;
		}
	}

	Balance_Angle_pid_obj.target = Ball_Position;
	
	/* CAM 已计算 target - measured；单位为 0.1 mm。 */
	Balance_Angle_pid_obj.measure = g_cam.latest_obs.control_error_tenth_mm;
	
	
	Angle = positional_PID(&Balance_Angle_pid_obj,&Balance_Angle_pid_param);
	
	if (Angle>=Balance_SPEED_MAX) 
		Angle = Balance_SPEED_MAX;
	else if (Angle<=-Balance_SPEED_MAX) 
		Angle = -Balance_SPEED_MAX;


	  if (Angle>=-10) 
		Angle = -10;
		else if (Angle<=-26.5) 
		Angle = -26.5;

//	printf("%d\n",(int)Fspeed);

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

		if (Speed>=-10)     //参数待调整
		Speed = -10;
		else if (Speed<=-26.5) 
		Speed = -26.5;
		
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
			Emm_V5_Pos_Control(1,0,80,200,Step,0,1);   //角度角度
					Cmd_delay;
			Emm_V5_Pos_Control(2,0,80,200,Step,0,1);
					Cmd_delay;
			Emm_V5_Synchronous_motion(0);
	}
}

