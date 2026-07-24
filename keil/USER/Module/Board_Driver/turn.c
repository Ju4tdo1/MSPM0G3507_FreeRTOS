#include "turn.h"
//#include "motor_task.h"

//#include "usart.h"
//#include "speed_ctrl.h"
volatile struct Angle angle = {0, 0,0};
struct Look1 {
float GGspeed;

}look1;



//输出当前角度与目标角度的最小夹角 
float need2turn(float nowangle,float targetangle)
{			
	float need2Turn;		

	need2Turn=targetangle-nowangle;		//实际所需转的角度
	if(need2Turn>180)	need2Turn -= 360;
  else if(need2Turn<-180)	need2Turn += 360;
	
  return need2Turn;		
}

//陀螺仪软校准   //转弯角     //传感器角度     //参考角度	 得到当前角度和参考角度的差距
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
函数编写人及更新日期：陈梓华，7-19
函数功能：陀螺仪Z轴转角度，转相对角度
输入：要转的角度 ，速度
输出：无
*****************************************************************************/
void Turn_Angle_Relative(float Angle1)//左180到右-180,速度必须是正的，
{
	float Turn_Angle_Before = 0, Turn_Angle_Targe = 0;
	
	Turn_Angle_Before = getAngleZ();//读取当前的角度//@@@@@
	Turn_Angle_Targe = Turn_Angle_Before+Angle1;//目标角度设为绝对坐标
	/*******************如果存在临界状态，把目标角度转化为绝对坐标******180 0 -180*************/
    if(Turn_Angle_Targe>180){				
    	Turn_Angle_Targe=Turn_Angle_Targe-360;
    }
    else if(Turn_Angle_Targe<-180){
    	Turn_Angle_Targe=Turn_Angle_Targe+360;
    }
	
	angle.AngleT = Turn_Angle_Targe;
	pid_mode_switch(is_Turn);  //进入转弯
}

/*****************************************************************************
函+数功能：陀螺仪Z轴结合PID原地转角度
					填要转到的角度(绝对角度)
					用法：Target = ?,PIDMode = is_Turn,while(fabs(getAngleZ()-Target)<1);
*****************************************************************************/
uint8_t Turn_Angle(float Angle)	
{
	float GTspeed, now_angle;
	
	//临界处理
	if(Angle>180)	Angle -= 360;
	else if(Angle<-180)	Angle += 360;
	
	now_angle = getAngleZ();
	if (fabsf(Angle-now_angle) < 1)
	{
		motor_all.Lspeed = motor_all.Rspeed = 0;
		gyroT_pid.integral = 0;
		gyroT_pid.output = 0;
		return 1;
	}
	
	gyroT_pid.measure = need2turn(now_angle, Angle);
	gyroT_pid.target = 0;

	GTspeed = positional_PID(&gyroT_pid, &gyroT_pid_param);
	
	if(GTspeed >= motor_all.GyroT_speedMax) 
		GTspeed = motor_all.GyroT_speedMax;
	else if(GTspeed <= -motor_all.GyroT_speedMax) 
		GTspeed = -motor_all.GyroT_speedMax;

	motor_all.Lspeed = GTspeed; 
	motor_all.Rspeed = -GTspeed;
	return 0;
}

/*****************************************************************************
函数功能：陀螺仪Z轴自平衡行走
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
	
	gyroG_pid.measure = need2turn(now_angle, angle_want);    //输出当前角度和目标角度最小值
	gyroG_pid.target = 0;
	
	look1.GGspeed = positional_PID(&gyroG_pid, &gyroG_pid_param);
	

		if(look1.GGspeed >= motor_all.GyroG_speedMax) 
		look1.GGspeed =  motor_all.GyroG_speedMax;
	else if(look1.GGspeed <= -motor_all.GyroG_speedMax) 
		look1.GGspeed = -motor_all.GyroG_speedMax;
	
	motor_all.Lspeed = speed+look1.GGspeed*speed/50;     //无论车速是快是慢，车体纠正方向的弯曲程度（曲率）完全一致。实现定曲率转向
	motor_all.Rspeed = speed-look1.GGspeed*speed/50;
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
	
	
	motor_all.Lspeed = speed+look1.GGspeed;      //随着车速快/慢，车体纠正方向的弯曲程度（曲率）不一致。
	motor_all.Rspeed = speed-look1.GGspeed;
	return 1;
}




/*****************************************************************************
函数功能：差速转（最好还是用上pid吧）
*****************************************************************************/
void AdCircle(float speed, float radius) 
{
	motor_all.Lspeed = speed - radius;
	motor_all.Rspeed = speed + radius;	
}



void Gyro_Straight_cm(float cm, float speed, float bias_cm)     //距离可正可负，速度只用绝对值
{
    float start, left, dir;

    if (cm == 0 || speed == 0) return;


    // 以当前航向为目标角，模式选择is_Gyro后会读取当前角度，使用pid走直线
    angle.AngleG = getAngleZ();

    // 以编码器里程为基准做位移闭环
    encoder_clear();
    vTaskDelay(5);

    pid_mode_switch(is_Gyro);
    dir = (cm > 0) ? 1.0f : -1.0f;

    // 记录起点
    start = motor_all.Distance;

    // 先以恒速推进
    motor_all.Gspeed = dir * fabsf(speed);

    while (1)
    {
//			if(Turn_Check == 1) {break;}//表示应该转向了
//			if(Light_key[0].mode ==3){Light_Key_Start =0;break;}
			
//        // 剩余路程（>=0）
        float traveled = fabsf(motor_all.Distance - start);
        if (traveled >= fabsf(cm)) break;

//        left = fabsf(cm) - traveled;

//        // 简单的末端收敛：最后 bias_cm*2 区间线性降速，抑制过冲
//        if (left < (bias_cm * 2.0f))
//        {
//            float slow = (left / (bias_cm * 2.0f)) * fabsf(speed);
//            if (slow < 8.0f) slow = 8.0f;      // 给个下限，防止转矩掉太狠
//            motor_all.Gspeed = dir * slow;
//        }

        vTaskDelay(2);
    }

    CarBrake();        // 急停并清零目标
    vTaskDelay(50);    // 机械消振
}






