#include "encoder.h"
#include "stdio.h"

 ENCODER_RES Left_encoder;
 ENCODER_RES Right_encoder;



//20ms一次
void Update_Encoder_Speed(void)
{
		motor_L0.measure=Left_encoder.count;
		motor_R0.measure=Right_encoder.count;
		Left_encoder.count =0;
		Right_encoder.count =0;
}

//编码器初始化
void encoder_init(void)
{
	//编码器引脚外部中断
	NVIC_ClearPendingIRQ(GPIOB_INT_IRQn);
	NVIC_EnableIRQ(GPIOB_INT_IRQn);
	NVIC_ClearPendingIRQ(GPIOA_INT_IRQn);
	NVIC_EnableIRQ(GPIOA_INT_IRQn);
}

//获取编码器的值
int get_encoder_count(ENCODER_RES* motor_encoder)
{
	return motor_encoder->count;
}
//获取编码器的方向
int8_t get_encoder_dir(ENCODER_RES* motor_encoder)
{
	if(motor_encoder->dir == FORWARD)
		return 1;
	else
		return (-1);
}

//编码器数据更新
//请间隔一定时间更新
void encoder_update(void)
{
	Left_encoder.count = Left_encoder.temp_count;

//	if(Enco_Left == 2147483647||Enco_Left == -2147483648||Enco_Right == 2147483647||Enco_Right == -2147483648)
//	{
//		Enco_Left = 0;
//		Enco_Right = 0;
//	}
	
//	if(flag_turn == 0)           //不转向时加
//	Enco_Left += Left_encoder.count;
//	
	
	//确定方向
	Left_encoder.dir = ( Left_encoder.count >= 0 ) ? FORWARD : REVERSAL;

	Left_encoder.temp_count = 0;//编码器计数值清零
	
	
	Right_encoder.count = Right_encoder.temp_count;
	
//	if(flag_turn == 0)           //不转向时加
//	Enco_Right += Right_encoder.count;	
	
	//确定方向
	Right_encoder.dir = ( Right_encoder.count >= 0 ) ? FORWARD : REVERSAL;

	Right_encoder.temp_count = 0;//编码器计数值清零
}

void encoder_clear(void)
{
	Left_encoder = (ENCODER_RES) {0,0,0};
	Right_encoder = (ENCODER_RES) {0,0,0};
}


//外部中断处理函数
void GROUP1_IRQHandler(void)
{

	uint32_t gpio_status;

	//获取中断信号情况
	gpio_status = DL_GPIO_getEnabledInterruptStatus(GPIO_Encoder_L_PORT, GPIO_Encoder_L_Left_A_PIN | GPIO_Encoder_L_Left_B_PIN);
	//编码器A相上升沿触发
	if((gpio_status & GPIO_Encoder_L_Left_A_PIN) == GPIO_Encoder_L_Left_A_PIN)
	{

		//如果在A相上升沿下，B相为低电平
		if(!DL_GPIO_readPins(GPIO_Encoder_L_PORT,GPIO_Encoder_L_Left_B_PIN))
		{
			Left_encoder.temp_count++;
		}
		else
		{
			Left_encoder.temp_count--;
		}
		
	//清除状态
	DL_GPIO_clearInterruptStatus(GPIO_Encoder_L_PORT,GPIO_Encoder_L_Left_A_PIN);

	}//编码器B相上升沿触发
	else if((gpio_status & GPIO_Encoder_L_Left_B_PIN)==GPIO_Encoder_L_Left_B_PIN)
	{
		//如果在B相上升沿下，A相为低电平
		if(!DL_GPIO_readPins(GPIO_Encoder_L_PORT,GPIO_Encoder_L_Left_A_PIN))
		{
			Left_encoder.temp_count--;
		}
		else
		{
			Left_encoder.temp_count++;
		}
		
	//清除状态
	DL_GPIO_clearInterruptStatus(GPIO_Encoder_L_PORT,GPIO_Encoder_L_Left_B_PIN);

	}


	gpio_status = DL_GPIO_getEnabledInterruptStatus(GPIO_Encoder_R_PORT, GPIO_Encoder_R_Right_A_PIN | GPIO_Encoder_R_Right_B_PIN);
	
	//编码器A相上升沿触发
	if((gpio_status & GPIO_Encoder_R_Right_A_PIN) == GPIO_Encoder_R_Right_A_PIN)
	{

		//如果在A相上升沿下，B相为低电平
		if(!DL_GPIO_readPins(GPIO_Encoder_R_PORT,GPIO_Encoder_R_Right_B_PIN))
		{


			Right_encoder.temp_count++;
		}
		else
		{
			Right_encoder.temp_count--;
		}
			DL_GPIO_clearInterruptStatus(GPIO_Encoder_R_PORT,GPIO_Encoder_R_Right_A_PIN);

	}//编码器B相上升沿触发
	else if((gpio_status & GPIO_Encoder_R_Right_B_PIN)==GPIO_Encoder_R_Right_B_PIN)
	{
		//如果在B相上升沿下，A相为低电平
		if(!DL_GPIO_readPins(GPIO_Encoder_R_PORT,GPIO_Encoder_R_Right_A_PIN))
		{
			Right_encoder.temp_count--;
		}
		else
		{
			Right_encoder.temp_count++;
		}
		
			DL_GPIO_clearInterruptStatus(GPIO_Encoder_R_PORT,GPIO_Encoder_R_Right_B_PIN);

	}
	//清除状态
	
}

