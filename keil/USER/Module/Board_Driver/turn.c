#include "turn.h"
//#include "motor_task.h"

//#include "usart.h"
//#include "speed_ctrl.h"
volatile struct Angle angle = {0, 0,0};
struct Look1 {
float GGspeed;

}look1;



//计算当前角度与目标角度的最小夹角
float need2turn(float nowangle,float targetangle)
{
	float need2Turn;

	need2Turn= targetangle- nowangle;		//实际需要转的角度
	if(need2Turn>180)	need2Turn -= 360;
  else if(need2Turn<-180)	need2Turn += 360;

  return need2Turn;
}

//重点校谁   //转之前     //传感器角度     //参考角度	 得到当前角度和参考角度的差值
void mpuZreset(float sensorangle ,float referangle)
{
	imu.compensateZ=need2turn(sensorangle,referangle);
}

void mpuPreset(float sensorangle ,float referangle)
{
	imu.compensatePitch=need2turn(sensorangle,referangle);
}

//获取Z角度
float getAngleZ(void)
{
	float targetangle;
	targetangle = imu.yaw + imu.compensateZ;


	if(targetangle>180)	targetangle -= 360;
	else if(targetangle<-180)	targetangle += 360;

	return targetangle;
}

float getAngleP(void)
{
	float targetangle;
//targetangle = imu.pitch + imu.compensatePitch;
	targetangle = imu.pitch ;
	if(targetangle>180)	targetangle -= 360;
	else if(targetangle<-180)	targetangle += 360;

	return targetangle;
}

/*****************************************************************************
编写者：罗嘉宇，开始编写日期：7-19
函数功能：设置Z轴转角度，转到某角度
输入：要转的角度 减速度
返回值：无
*****************************************************************************/
void Turn_Angle_Relative(float Angle1)//大于180或者小于-180,速度必须是正数，
{
	float Turn_Angle_Before = 0, Turn_Angle_Targe = 0;

	Turn_Angle_Before = getAngleZ();//获取当前的角度//@@@@@
	Turn_Angle_Targe = Turn_Angle_Before+Angle1;//目标角度设为基准值
	/*******************异常边界状态（目标角度转化为范围内）******180 0 -180*************/
    if(Turn_Angle_Targe>180){
    	Turn_Angle_Targe=Turn_Angle_Targe-360;
    }
    else if(Turn_Angle_Targe<-180){
    	Turn_Angle_Targe=Turn_Angle_Targe+360;
    }

	angle.AngleT = Turn_Angle_Targe;
	pid_mode_switch(is_Turn);  //进入转向
}

/*****************************************************************************
函数功能：设置Z轴通过PID原地转角度
					需要转到的角度(绝对角度)
					使用方法：Target = ?,PIDMode = is_Turn,while(fabs(getAngleZ()-Target)<1);
*****************************************************************************/
uint8_t Turn_Angle(float Angle)
{
	float GTspeed, now_angle, angle_err;

	//临界处理
	if(Angle>180)	Angle -= 360;
	else if(Angle<-180)	Angle += 360;

	now_angle = getAngleZ();
	angle_err = need2turn(now_angle, Angle);

	// PID 始终运行，确保速度自然渐变
	gyroT_pid.measure = angle_err;
	gyroT_pid.target = 0;

	GTspeed = positional_PID(&gyroT_pid, &gyroT_pid_param);

	if(GTspeed >= motor_all.GyroT_speedMax)
		GTspeed = motor_all.GyroT_speedMax;
	else if(GTspeed <= -motor_all.GyroT_speedMax)
		GTspeed = -motor_all.GyroT_speedMax;

	motor_all.Lspeed = -GTspeed;
	motor_all.Rspeed = GTspeed;

	// 角度误差小 且 PID 输出速度也自然降到很低 → 才算真正完成
	if (fabsf(angle_err) < 1 && fabsf(GTspeed) < 15)
	{
		motor_all.Lspeed = motor_all.Rspeed = 0;
		gyroT_pid.integral = 0;
		gyroT_pid.output = 0;
//		printf("finished");
		return 1;
	}

	return 0;
}

/*****************************************************************************
函数功能：设置Z轴的自平衡参数
*****************************************************************************/
uint8_t runWithAngle(float angle_want,float speed)
{
//	float GGspeed, now_angle;
//
//	now_angle = getAngleZ();
//
//	gyroG_pid.measure = need2turn(now_angle, angle_want);
//	gyroG_pid.target = 0;
//
//	GGspeed = positional_PID(&gyroG_pid, &gyroG_pid_param);
//
//	if(GGspeed >= motor_all.GyroG_speedMax)
//		GGspeed = motor_all.GyroG_speedMax;
//	else if(GGspeed <= -motor_all.GyroG_speedMax)
//		GGspeed = -motor_all.GyroG_speedMax;
//
//	motor_all.Lspeed = speed+GGspeed*speed/50;
//	motor_all.Rspeed = speed-GGspeed*speed/50;
//	return 1;


		float now_angle;

	now_angle = getAngleZ();

	gyroG_pid.measure = need2turn(now_angle, angle_want);
	gyroG_pid.target = 0;

	look1.GGspeed = positional_PID(&gyroG_pid, &gyroG_pid_param);


		if(look1.GGspeed >= motor_all.GyroG_speedMax)
		look1.GGspeed =  motor_all.GyroG_speedMax;
	else if(look1.GGspeed <= -motor_all.GyroG_speedMax)
		look1.GGspeed = -motor_all.GyroG_speedMax;

	motor_all.Lspeed = speed-look1.GGspeed*speed/50;
	motor_all.Rspeed = speed+look1.GGspeed*speed/50;
	return 1;
}



uint8_t runWithAngle_Aline(float angle_want,float speed)
{

		float now_angle;

	now_angle = getAngleZ();

	gyroG_pid.measure = need2turn(now_angle, angle_want);
	gyroG_pid.target = 0;

	look1.GGspeed = positional_PID(&gyroG_pid, &gyroG_pid_param);


		if(look1.GGspeed >= motor_all.GyroG_speedMax)
		look1.GGspeed =  motor_all.GyroG_speedMax;
	else if(look1.GGspeed <= -motor_all.GyroG_speedMax)
		look1.GGspeed = -motor_all.GyroG_speedMax;


	motor_all.Lspeed = speed+look1.GGspeed;
	motor_all.Rspeed = speed-look1.GGspeed;
	return 1;
}





/*****************************************************************************
函数功能：用于差速转弯（没有用到陀螺仪pid吧？）
*****************************************************************************/
void AdCircle(float speed, float radius)
{
	motor_all.Lspeed = speed - radius;
	motor_all.Rspeed = speed + radius;
}

float Gyro_cal_line_err(uint8_t Line)
{

    uint8_t temp_Digtal = Line;
    
    // 黑线位图：bit=1 表示黑线
    uint8_t black_map = ~temp_Digtal;
    
    // 加权质心计算
    float weighted_sum = 0.0f;
    float total_weight = 0.0f;
		float err =0;
	
    for (int i = 0; i < 8; i++)
    {
			if(i == 3 || i == 4)
				continue; 
        if (black_map & (1 << i))
        {
            // 权重 = 探头到中心(3.5)的距离 + 0.5（保证中心探头权重不为0）
            // 探头0/7 → 权重3.5+0.5=4.0，探头3/4 → 权重0.5+0.5=1.0
            // 边缘权重是中心的 4 倍
            float weight = fabsf(i - 3.5f) + 0.5f;
            weighted_sum += weight * i;
            total_weight += weight;
        }
    }
    
    float position = (total_weight > 0.0f) 
                     ? (weighted_sum / total_weight) 
                     : 3.5f;
    
    // 归一化到 [-1, 1]：负=偏左需左转，正=偏右需右转
    err = (position - 3.5f) / 3.5f;
    
		return (err);


}

float last_err_1 =0;
float last_err_2 =0;

void Gyro_Straight_cm(float cm, float speed, float bias_cm)//由距离决定方向走直线前要根据速度只用绝对值
{
    float start, left, dir;

    if (cm == 0 || speed == 0) return;


    // 以当前方向为目标角，走直线
    angle.AngleG = getAngleZ();

    // 以编码器平均值为基准的位移闭环
    encoder_clear();
		vTaskDelay(pdMS_TO_TICKS(5));

    pid_mode_switch(is_Gyro);
    dir = (cm > 0) ? 1.0f : -1.0f;

	motor_all.Distance =0;
    // 记录起点
    start = motor_all.Distance;

    // 赋予恒定速度前进
    motor_all.Gspeed = dir * fabsf(speed);

    while (1)
    {
//			if(Turn_Check == 1) {break;}//表示应该转弯了
//			if(Light_key[0].mode ==3){Light_Key_Start =0;break;}
//			if(Digtal!=255)
//			{
//				if(work_2_mode == 2)
//					last_err_1 = Gyro_cal_line_err(Digtal);	
//				if(work_2_mode == 5)
//					last_err_2 = Gyro_cal_line_err(Digtal);	

//				
//				break;
//			}
			
			
//        // 剩余路程（>=0）
        float traveled = fabsf(motor_all.Distance - start);
        if (traveled >= fabsf(cm)) break;
//			printf("%d",(int)motor_all.Distance);

//        left = fabsf(cm) - traveled;

//        // 简单的末端减速：离 bias_cm*2 开始线性减少，防止过冲
//        if (left < (bias_cm * 2.0f))
//        {
//            float slow = (left / (bias_cm * 2.0f)) * fabsf(speed);
//            if (slow < 8.0f) slow = 8.0f;      // 低速下限，防止转矩太小
//            motor_all.Gspeed = dir * slow;
//        }
			
			vTaskDelay(pdMS_TO_TICKS(2));
    }

    CarBrake();        // 停车并清空目标
     vTaskDelay(pdMS_TO_TICKS(50));   // 机械稳定
}


void Gyro_Straight_cm_to_angle(float cm, float speed, float bias_cm,float target_angle)//由距离决定方向，速度只用绝对值
{
    float start, left, dir;

    if (cm == 0 || speed == 0) return;


    // 以target_angle为目标角，走直线
    angle.AngleG = target_angle;

    // 以编码器平均值为基准的位移闭环
    encoder_clear();
		vTaskDelay(pdMS_TO_TICKS(5));

    pid_mode_switch(is_Gyro);
    dir = (cm > 0) ? 1.0f : -1.0f;

	motor_all.Distance =0;
    // 记录起点
    start = motor_all.Distance;

    // 赋予恒定速度前进
    motor_all.Gspeed = dir * fabsf(speed);

    while (1)
    {
//			if(Turn_Check == 1) {break;}//表示应该转弯了
//			if(Light_key[0].mode ==3){Light_Key_Start =0;break;}
			if(Digtal!=255)
			{
				
				break;
			}
			
			
//        // 剩余路程（>=0）
        float traveled = fabsf(motor_all.Distance - start);
        if (traveled >= fabsf(cm)) break;
//			printf("%d",(int)motor_all.Distance);

//        left = fabsf(cm) - traveled;

//        // 简单的末端减速：离 bias_cm*2 开始线性减少，防止过冲
//        if (left < (bias_cm * 2.0f))
//        {
//            float slow = (left / (bias_cm * 2.0f)) * fabsf(speed);
//            if (slow < 8.0f) slow = 8.0f;      // 低速下限，防止转矩太小
//            motor_all.Gspeed = dir * slow;
//        }
			
			vTaskDelay(pdMS_TO_TICKS(2)); 
    }

    CarBrake();        // 停车并清空目标
     vTaskDelay(pdMS_TO_TICKS(50));   // 机械稳定
}







void fast_turn(float target_angle)
{
    CarBrake();
    motor_pid_clear();
    pid_mode_switch(is_Turn);
    float target = target_angle;
    int count = 0;
    while(count < 50)
    {
        count++;
        if(!(Turn_Angle(target)))
        {
            count = 0;
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        else
        {
            // 到达后主动停车，不要等外层 CarBrake
            motor_pid_clear();                       // ★ 每次到达都清零增量PID
            pid_mode_switch(is_No);                  // ★ 切到 is_No，电机任务直接停PWM
            vTaskDelay(pdMS_TO_TICKS(2));
            pid_mode_switch(is_Turn);                // ★ 恢复 is_Turn 以便下轮检查
        }
    }

}