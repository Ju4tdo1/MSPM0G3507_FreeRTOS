#include "move.h"
#include "cam_ball_safety.h"
#include "stepper_motor_config.h"
#include "zdt_ball_control.h"

/* 上电清零后的机械中性位置，单位：微米。 */
#define SCREW_NEUTRAL_POSITION_UM         (0)
/* 相对软件零点的最小安全位置，单位：微米，须按机构行程调整。 */
#define SCREW_MIN_SAFE_POSITION_UM        (-10000)
/* 相对软件零点的最大安全位置，单位：微米，须按机构行程调整。 */
#define SCREW_MAX_SAFE_POSITION_UM        (10000)
/* CAM control_error 为正时的运动方向：1 为正向(下)，-1 为反向(下)。 */
#define SCREW_POSITIVE_ERROR_DOWN_SIGN    (1)
/* 单次 PID 命令的最大位移，单位：微米，避免一次控制周期移动过远。 */
#define SCREW_PID_MAX_MOVE_UM             (100)
/* 丝杆步进电机目标速度，单位：步/秒。 */
#define SCREW_PID_SPEED_SPS               (300U)


//命令之间要延时

ZDT_Control_define ZDT_Control = {0};
struct P_pid_obj Balance_pid_obj = {0,0,0,0,0,0};
struct PID_param Balance_pid_param;

struct P_pid_obj Balance_Angle_pid_obj = {0,0,0,0,0,0};
struct PID_param Balance_Angle_pid_param;
struct P_pid_obj Screw_PID_obj = {0,0,0,0,0,0};
struct PID_param Screw_PID_param;
static CamBallSafety cam_ball_safety;
static ZdtBallControl zdt_ball_control;
static float zdt_ball_pid_correction_deg;
static int16_t last_control_error_tenth_mm;
static bool has_last_control_error;

#define Balance_SPEED_MAX     30

/* 将相对零点的位置限制在机械安全范围内。 */
static int32_t Screw_ClampPositionUm(int32_t position_um)
{
	if (position_um > SCREW_MAX_SAFE_POSITION_UM) return SCREW_MAX_SAFE_POSITION_UM;
	if (position_um < SCREW_MIN_SAFE_POSITION_UM) return SCREW_MIN_SAFE_POSITION_UM;
	return position_um;
}

/* 将 stepper_motor 的软件步数换算为相对零点的微米位置。 */
static int32_t Screw_GetPositionUm(void)
{
	StepperMotorStatus status = StepperMotor_GetStatus();
	return (int32_t)((status.position_steps *
		(int64_t)STEPPER_MOTOR_SCREW_LEAD_UM_PER_REV) /
		(int64_t)STEPPER_MOTOR_STEPS_PER_REV);
}

/* 初始化丝杆 PID 参数并使能 stepper_motor；在 pid_init() 后调用。 */
void Screw_PID_Init(void)
{
	Screw_PID_param.kp = 0.02f;
	Screw_PID_param.ki = 0.0f;
	Screw_PID_param.kd = 0.005f;
	Screw_PID_param.differential_filterK = 0.2f;
	Screw_PID_param.outputMin = -30.0f;
	Screw_PID_param.outputMax = 30.0f;
	(void)StepperMotor_Enable();
}

/* 将当前丝杆位置设为软件零点，并清除 PID 历史状态。 */
void Screw_ResetZero(void)
{
	StepperMotor_Hold();
	StepperMotor_ResetPositionZero();
	Screw_PID_obj = (struct P_pid_obj){0,0,0,0,0,0,0};
}

/* 根据 CAM 的 control_error_tenth_mm 计算并下发相对微米移动命令。 */
void Screw_PID_Control(void)
{
	float output;
	int32_t command_um;
	int32_t current_position_um;
	int32_t target_position_um;

	if (StepperMotor_IsBusy()) return;
	Screw_PID_obj.target = 0.0f;
	Screw_PID_obj.measure = (float)g_cam.latest_obs.control_error_tenth_mm;
	output = positional_PID(&Screw_PID_obj, &Screw_PID_param);
	command_um = (int32_t)(-output * SCREW_POSITIVE_ERROR_DOWN_SIGN);
	if (command_um > SCREW_PID_MAX_MOVE_UM) command_um = SCREW_PID_MAX_MOVE_UM;
	if (command_um < -SCREW_PID_MAX_MOVE_UM) command_um = -SCREW_PID_MAX_MOVE_UM;
	if (command_um == 0) return;

	current_position_um = Screw_GetPositionUm();
	target_position_um = Screw_ClampPositionUm(current_position_um + command_um);
	command_um = target_position_um - current_position_um;
	if (command_um != 0) {
		(void)StepperMotor_MoveMicrometers(command_um, SCREW_PID_SPEED_SPS);
	}
}

//小球位置pid转化为电机角度
void Balance_Angle(int16_t Ball_Target)
{
	(void)Ball_Target;
//	CamBallSafetyAction safety_action;
		bool new_camera_sequence;
		float acceleration_compensation;

//	if (g_cam.latest_obs.task >= 3U && g_cam.latest_obs.task <= 6U)
//	{
//		safety_action = CamBallSafety_Update(
//			&cam_ball_safety,
//			(g_cam.latest_obs.status & NUDEC_FLAG_BALL_VALID) != 0U,
//			Uart_CAM_IsObservationFresh(),
//			Uart_CAM_GetTickMs());
//		if (safety_action != CAM_BALL_SAFETY_CLOSED_LOOP)
//		{
//			return;
//		}
//	}

//	(void)Ball_Position;
//	Screw_PID_Control();
	
		float Angle;				//经过PID运算后的结果
	
	
		
		/* Camera PID updates on new frames; IMU compensation updates every cycle. */
		new_camera_sequence = ZdtBallControl_IsNewSequence(&zdt_ball_control,
			g_cam.latest_obs.sequence);
		if (new_camera_sequence) {
			int16_t control_error_tenth_mm =
				g_cam.latest_obs.control_error_tenth_mm;
			struct PID_param zdt_pid_param = Balance_pid_param;

			/* A zero error frame keeps the most recent nonzero command. */
			if (control_error_tenth_mm == 0 && has_last_control_error) {
				control_error_tenth_mm = last_control_error_tenth_mm;
			} else if (control_error_tenth_mm != 0) {
				last_control_error_tenth_mm = control_error_tenth_mm;
				has_last_control_error = true;
			}
			Balance_pid_obj.target = -1.5f + Ball_Targat;

		/* CAM 不直接发送目标位置：target = ball_x + control_error。 */
			/* CAM error unit is 0.1 mm, so keep the fractional millimetres. */
			Balance_pid_obj.measure =
				(float)control_error_tenth_mm / 100.0f;
		
			zdt_pid_param.ki = 0.0f;
			zdt_ball_pid_correction_deg = positional_PID(
				&Balance_pid_obj, &zdt_pid_param);
			/* Static friction bias is allowed only after consecutive in-range CAM frames. */
			if (ZdtBallControl_UpdateStaticFrictionWindow(
				&zdt_ball_control, Balance_pid_obj.bias)) {
				zdt_ball_pid_correction_deg +=
					ZdtBallControl_SmoothDeadzoneCompensation(
						Balance_pid_obj.bias);
			}
		}
		acceleration_compensation =
			ZdtBallControl_AccelerationCompensation(g_imu_accel.ay);

		/* ball_x provides velocity; positive camera motion lowers angle by default. */
		if (new_camera_sequence) {
			Angle = ZdtBallControl_Update(&zdt_ball_control,
				g_cam.latest_obs.sequence, g_cam.latest_obs.ball_x_tenth_mm,
				zdt_ball_pid_correction_deg + acceleration_compensation,
				ZDT_BALL_VELOCITY_FEEDFORWARD_K);
		} else {
			Angle = ZdtBallControl_UpdateCorrection(&zdt_ball_control,
				zdt_ball_pid_correction_deg + acceleration_compensation,
				ZDT_BALL_VELOCITY_FEEDFORWARD_K);
		}

		ZDT_Control.Speed = 0;
		ZDT_Control.stop = 0;
		ZDT_Control.angle = Angle;
		xQueueSend(ZDT_queue,&ZDT_Control,portMAX_DELAY);     //采用队列控制，通过ZDT_Control输入参数，传入队列，task接收队列信息并处理
}


//小球位置pid转化为电机速度
void Balance(int16_t Ball_Position)
{
		float Speed;				//经过PID运算后的结果
		
		Balance_pid_obj.target = Ball_Position;

		/* CAM 不直接发送目标位置：target = ball_x + control_error。 */
		Balance_pid_obj.measure = (float)g_cam.latest_obs.ball_x_tenth_mm +
			(float)g_cam.latest_obs.control_error_tenth_mm;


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
	if(work_0_mode==3)
	{
		#define  ZDT_Speed   10
		#define  ZDT_VVS     150	
	}
	else
	{
		#define  ZDT_Speed   10
		#define  ZDT_VVS     150	
	}

	uint32_t Step = (fabs(angle))*(1850.0/90.0);
	if(angle>=0)
	{
//			Emm_V5_Pos_Control(1,1,80,200,Step,0,1);
//					Cmd_delay;
//			Emm_V5_Pos_Control(2,1,80,200,Step,0,1);
//					Cmd_delay;
//			Emm_V5_Pos_Control(1,1,80,200,Step,1,1);   //绝对角度
//					Cmd_delay;
		Cmd_delay;
			Emm_V5_Pos_Control(2,1,ZDT_Speed,ZDT_VVS,Step,1,0);
//					Cmd_delay;
//			Emm_V5_Synchronous_motion(0);
	}
	else
	{
//			Emm_V5_Pos_Control(1,0,80,200,Step,0,1);
//					Cmd_delay;
//			Emm_V5_Pos_Control(2,0,80,200,Step,0,1);
//					Cmd_delay;
//			Emm_V5_Pos_Control(1,0,80,200,Step,0,1);   
//					Cmd_delay;
		Cmd_delay;
			Emm_V5_Pos_Control(2,0,ZDT_Speed,ZDT_VVS,Step,1,0);  //绝对角度
//					Cmd_delay;
//			Emm_V5_Synchronous_motion(0);
	}
}

