#include "move.h"
#include <math.h>

//命令之间要延时
ZDT_Control_define ZDT_Control = {0};
struct P_pid_obj Balance_pid_obj = {0};
struct PID_param Balance_pid_param;

struct P_pid_obj Balance_Angle_pid_obj = {0};
struct PID_param Balance_Angle_pid_param;

#define Balance_SPEED_MAX     30
#define BALL_LOSS_HOLD_MS      100U
#define BALL_RECOVERY_FRAMES   3U
#define BALL_NEUTRAL_SLEW_DEG  0.02f
#define BALL_RECOVERY_SLEW_DEG 0.02f
#define T3_HOLD_ERROR_TENTH_MM 100

#include <stdint.h>

/* 管道允许的倾角范围，根据实际机构修改 */
#define PIPE_ANGLE_UP_MAX_DEG       2.18f
#define PIPE_ANGLE_DOWN_MAX_DEG     -2.18f

/* 电机绝对角度 */
#define MOTOR_LEVEL_ANGLE_DEG      (-22.0f)
#define MOTOR_UP_LIMIT_DEG         (-10.0f)
#define MOTOR_DOWN_LIMIT_DEG       (-26.5f)

typedef struct {
    float kp;
    float ki;
    float kd;
    float differential_filter;
    float output_min_deg;
    float output_max_deg;
} BalanceProfile;

/*
 * Intentionally safe/untuned.  These zero gains preserve the existing neutral
 * hold until the mechanism is assembled.  Tune on hardware; do not guess gains
 * in protocol-integration work.
 */
static const BalanceProfile balance_profiles[7] = {
    {0, 0, 0, 1, -2.18f, 2.18f},
    {0, 0, 0, 1, -2.18f, 2.18f},
    {0, 0, 0, 1, -2.18f, 2.18f}, /* T2: unused */
    {0, 0, 0, 1, -2.18f, 2.18f}, /* T3 MOVE */
    {0, 0, 0, 1, -2.18f, 2.18f}, /* T4 */
    {0, 0, 0, 1, -2.18f, 2.18f}, /* T5 */
    {0, 0, 0, 1, -2.18f, 2.18f}, /* T6; initially shares T5 behavior */
};
static const BalanceProfile t3_hold_profile =
    {0, 0, 0, 1, -2.18f, 2.18f};

static bool balance_vision_active;
static uint8_t balance_task;
static uint16_t balance_last_sequence;
static bool balance_has_sequence;
static uint8_t balance_recovery_frames;
static uint32_t balance_last_valid_ms;
static float balance_pipe_angle_deg;
static const BalanceProfile *balance_active_profile;
static bool balance_recovering;

static float absolute_float(float value)
{
    return value < 0.0f ? -value : value;
}

static float slew_toward(float current, float target, float step)
{
    if (current < target - step)
    {
        return current + step;
    }
    if (current > target + step)
    {
        return current - step;
    }
    return target;
}

static void reset_balance_pid(void)
{
    Balance_Angle_pid_obj = (struct P_pid_obj){0,0,0,0,0,0,0};
}

static void select_balance_profile(const BalanceProfile *profile)
{
    if (profile == balance_active_profile)
    {
        return;
    }
    balance_active_profile = profile;
    reset_balance_pid();
    Balance_Angle_pid_param.kp = profile->kp;
    Balance_Angle_pid_param.ki = profile->ki;
    Balance_Angle_pid_param.kd = profile->kd;
    Balance_Angle_pid_param.differential_filterK =
        profile->differential_filter;
    Balance_Angle_pid_param.outputMin = profile->output_min_deg;
    Balance_Angle_pid_param.outputMax = profile->output_max_deg;
}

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
    else if (pipe_angle_deg < PIPE_ANGLE_DOWN_MAX_DEG)
    {
        pipe_angle_deg = PIPE_ANGLE_DOWN_MAX_DEG;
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
            (MOTOR_DOWN_LIMIT_DEG - MOTOR_LEVEL_ANGLE_DEG) /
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
		(void)xQueueSend(ZDT_queue, &ZDT_Control, 0U);

    return motor_angle_deg;
}

////水管角度转化为电机角度   //正数顺时针转  10点钟方向 -10    9点钟方向  -22      极限 8点钟方向  -26.5
//小球位置pid转化为电机角度
void Balance_Angle(int16_t control_error_tenth_mm)
{
    Balance_Angle_pid_obj.target = (float)control_error_tenth_mm;
    Balance_Angle_pid_obj.measure = 0.0f;
    balance_pipe_angle_deg =
        positional_PID(&Balance_Angle_pid_obj, &Balance_Angle_pid_param);
    (void)pipe_angle_to_motor_angle(balance_pipe_angle_deg);
}

void BalanceVision_Init(void)
{
    balance_vision_active = false;
    balance_task = 0U;
    balance_last_sequence = 0U;
    balance_has_sequence = false;
    balance_recovery_frames = 0U;
    balance_last_valid_ms = Uart_CAM_GetTickMs();
    balance_pipe_angle_deg = 0.0f;
    balance_active_profile = NULL;
    balance_recovering = true;
    select_balance_profile(&balance_profiles[3]);
}

void BalanceVision_SetActive(bool active, uint8_t task)
{
    if (active && (!balance_vision_active || task != balance_task))
    {
        balance_has_sequence = false;
        balance_recovery_frames = 0U;
        balance_last_valid_ms = Uart_CAM_GetTickMs();
        balance_active_profile = NULL;
        balance_recovering = true;
        if (task >= 3U && task <= 6U)
        {
            select_balance_profile(&balance_profiles[task]);
        }
    }
    balance_vision_active = active && task >= 3U && task <= 6U;
    balance_task = task;
}

void BalanceVision_Process(void)
{
    CamState cam;
    uint32_t now_ms;
    bool new_sequence;
    bool ball_valid;
    const BalanceProfile *wanted_profile;

    if (!balance_vision_active)
    {
        return;
    }

    Uart_CAM_GetSnapshot(&cam);
    now_ms = Uart_CAM_GetTickMs();
    new_sequence = cam.has_observation
        && (!balance_has_sequence
            || cam.latest_obs.sequence != balance_last_sequence);

    if (new_sequence)
    {
        balance_has_sequence = true;
        balance_last_sequence = cam.latest_obs.sequence;
        ball_valid = cam.latest_obs.task == balance_task
            && (cam.latest_obs.status & NUDEC_FLAG_BALL_VALID) != 0U;
        if (ball_valid)
        {
            balance_last_valid_ms = now_ms;
            if (balance_recovering
                && balance_recovery_frames < BALL_RECOVERY_FRAMES)
            {
                balance_recovery_frames++;
            }
            if (!balance_recovering
                || balance_recovery_frames >= BALL_RECOVERY_FRAMES)
            {
                float pid_target;

                wanted_profile = &balance_profiles[balance_task];
                if (balance_task == 3U
                    && absolute_float(
                        (float)cam.latest_obs.control_error_tenth_mm)
                       <= (float)T3_HOLD_ERROR_TENTH_MM)
                {
                    wanted_profile = &t3_hold_profile;
                }
                select_balance_profile(wanted_profile);
                if (!balance_recovering)
                {
                    Balance_Angle(cam.latest_obs.control_error_tenth_mm);
                    return;
                }

                Balance_Angle_pid_obj.target =
                    (float)cam.latest_obs.control_error_tenth_mm;
                Balance_Angle_pid_obj.measure = 0.0f;
                pid_target = positional_PID(&Balance_Angle_pid_obj,
                                            &Balance_Angle_pid_param);
                balance_pipe_angle_deg =
                    slew_toward(balance_pipe_angle_deg, pid_target,
                                BALL_RECOVERY_SLEW_DEG);
                (void)pipe_angle_to_motor_angle(balance_pipe_angle_deg);
                if (balance_pipe_angle_deg == pid_target)
                {
                    balance_recovering = false;
                }
            }
            return;
        }
        balance_recovery_frames = 0U;
        balance_recovering = true;
        reset_balance_pid();
    }

    /* Hold last command for short dropouts, then return smoothly to neutral. */
    if ((now_ms - balance_last_valid_ms) > BALL_LOSS_HOLD_MS)
    {
        float previous = balance_pipe_angle_deg;

        if (!balance_recovering)
        {
            balance_recovering = true;
            balance_recovery_frames = 0U;
            reset_balance_pid();
        }
        balance_pipe_angle_deg =
            slew_toward(balance_pipe_angle_deg, 0.0f,
                        BALL_NEUTRAL_SLEW_DEG);
        if (balance_pipe_angle_deg != previous)
        {
            (void)pipe_angle_to_motor_angle(balance_pipe_angle_deg);
        }
    }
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
