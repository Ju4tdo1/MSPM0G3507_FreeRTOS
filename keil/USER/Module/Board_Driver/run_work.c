#include "run_work.h"

volatile	uint8_t work_0_mode =0;
volatile	uint8_t test_0_flag=0;
void work_0(void)
{
		if(work_0_mode == 2)   //从A点顺614时针行驶一圈，总时间<=20s，停车偏差<=2cm
		{
				if(test_0_flag == 0)
				{
										motor_all.Cspeed = -40;
					pid_mode_switch(is_Line);
					//line_pid_param.ki = 0;
					
					motor_all.Cincrement = 100;
					if(fabs(motor_all.Distance)>400 && (Line_cal_get_led_count() >= 4))
					{
							motor_all.Cspeed = 0;
							key[3].mode = 0;
							motor_all.Distance=0;
							motor_all.Cincrement = 100;
						test_0_flag = 1;
					}
				
				}
//				else if(test_0_flag==1 && ((int)motor_all.Distance) == )
//				{
//					work_0_mode=1;
//					printf("mode=1");
////					test_0_flag =0;
////					vTaskDelay(pdMS_TO_TICKS(100));
//				}
		}

		if(work_0_mode == 3)  //小车静止，小球从0运动到+5cm，再运动到-5cm并稳定在此，总时间<=5s，误差<=1cm
		{
			
				ZDT_Control.angle = 8.5;   //正数顺时针转  10点钟方向 -10    9点钟方向  -22      极限 8点钟方向  -26.5
				xQueueSend(ZDT_queue,&ZDT_Control,portMAX_DELAY);     //采用队列控制，通过ZDT_Control输入参数，传入队列，task接收队列信息并处理
			  vTaskDelay(pdMS_TO_TICKS(550));
				ZDT_Control.angle = 16.5;   //正数顺时针转  10点钟方向 -10    9点钟方向  -22      极限 8点钟方向  -26.5
				xQueueSend(ZDT_queue,&ZDT_Control,portMAX_DELAY);     //采用队列控制，通过ZDT_Control输入参数，传入队列，task接收队列信息并处理
			  vTaskDelay(pdMS_TO_TICKS(620));
				ZDT_Control.angle = 13.5;   //正数顺时针转  10点钟方向 -10    9点钟方向  -22      极限 8点钟方向  -26.5
				xQueueSend(ZDT_queue,&ZDT_Control,portMAX_DELAY);     //采用队列控制，通过ZDT_Control输入参数，传入队列，task接收队列信息并处理
			  vTaskDelay(pdMS_TO_TICKS(900));
				ZDT_Control.angle = 14.3;   //正数顺时针转  10点钟方向 -10    9点钟方向  -22      极限 8点钟方向  -26.5
				xQueueSend(ZDT_queue,&ZDT_Control,portMAX_DELAY);     //采用队列控制，通过ZDT_Control输入参数，传入队列，task接收队列信息并处理
			  vTaskDelay(pdMS_TO_TICKS(1000));
				key[3].mode = 0;
		}
		 
			
		if(work_0_mode == 4 || work_0_mode == 5 || work_0_mode == 6)  //小车从A运动到B，小球保持在原点位置，总时间<=8s，误差<=1cm
		{
//			printf("456\r\n");
			motor_all.Cincrement = 0.2;
			vTaskDelay(pdMS_TO_TICKS(100));
					motor_all.Cspeed = -30;
					pid_mode_switch(is_Line);
					line_pid_param.ki = 0;//不用ki
//				if(fabs(motor_all.Distance)>150)
//				{
//						motor_all.Cspeed = 0;
//						motor_all.Distance=0;
//				}
		}
		
//		if(work_0_mode == 3)  //小车从A顺时针运动一圈，小球保持在原点位置，总时间<=30s，误差<=1cm
//		{
//			
//		}
//			
//		if(work_0_mode == 4)  //小车从A顺时针运动一圈，小球保持在指定位置，总时间<=30s，误差<=1cm
//		{
//			
//		}

}

volatile	uint8_t work_1_mode =0;
volatile	uint8_t test_flag=0;

void work_1(void)
{
			if(work_1_mode == 0)
			{
//				vTaskDelay(pdMS_TO_TICKS(500));
				if((Digtal != 255)&& test_flag==0 )  //防止上电就动
				{
					motor_all.Cspeed = -10 ;
					pid_mode_switch(is_Line);
					vTaskDelay(pdMS_TO_TICKS(1500));
					motor_all.Cspeed = -15;
					vTaskDelay(pdMS_TO_TICKS(1000));					
					motor_all.Cspeed = -20;
					test_flag = 1;
					motor_all.Distance =0;
				}
				printf("%d\r\n",(int)motor_all.Distance);
				if(	fabs(motor_all.Distance) >100)
				{
					if(test_flag==1 && Digtal == 255)
					{
						
						work_1_mode=1;
						printf("mode=1");
						test_flag =0;
						vTaskDelay(pdMS_TO_TICKS(100));
					}
				}

			}

		if(work_1_mode == 1)
		{
//				vTaskDelay(pdMS_TO_TICKS(1000));

//			fast_turn(45);

			fast_turn(bais_yaw+180.0f-40);			
//				work_1_mode += 5;
//				CarBrake();


			
//				float Angle =0;
//				pid_mode_switch(is_Gyro);  //进入自平衡模式
//				angle.AngleG=87+getAngleZ();  //要转多少角度
//				motor_all.Gspeed =3;
//				Angle =fabs(need2turn(angle.AngleG,getAngleZ()));  //记录当前角度与所要转角度的差值
//				while(Angle>2)
//				{		
//					 vTaskDelay(pdMS_TO_TICKS(2));	
//					Angle=fabs(need2turn(angle.AngleG,getAngleZ()));//实时更新角度差
////					printf("Angle%d\n",(int)Angle);
//					
//				}	
					work_1_mode += 1;
				CarBrake();
				
			}
		 
			
			if(work_1_mode == 2)
			{
				Gyro_Straight_cm(-175,-20,0);
				fast_turn(bais_yaw+180.0f+5);		
				Gyro_Straight_cm(-40,-20,0);
				work_1_mode += 1;
			}
		
			if(work_1_mode == 3)
			{
				printf("%d\r\n",Digtal);
				if(Digtal != 255 && test_flag==0)
				{
					CarBrake();        // 停车并清空目标
					vTaskDelay(pdMS_TO_TICKS(50));   // 机械稳定
					motor_all.Cspeed = -10 ;
					pid_mode_switch(is_Line);
					vTaskDelay(pdMS_TO_TICKS(1500));
					motor_all.Cspeed = -15;
					vTaskDelay(pdMS_TO_TICKS(1000));					
					motor_all.Cspeed = -20;
					test_flag =1;
				printf("mode=3\r\n");
					motor_all.Distance =0;
				}
				
				if(	fabs (motor_all.Distance) >100)
				{
					if(Digtal == 255 && test_flag)
					{
					printf("mode=4\r\n");
						work_1_mode += 1;
						test_flag =0;
						vTaskDelay(pdMS_TO_TICKS(100));
					}
				}

//				else
//				{
//					Gyro_Straight_cm(-5,20,0);
//					
//				}
			}
			
			if(work_1_mode == 4)
			{
				if(Digtal == 255)
				{
//					fast_turn(47);		
					fast_turn(bais_yaw+39);		
					
					CarBrake();
					work_1_mode += 1;
				}
			}
			
			if(work_1_mode == 5)
			{
				Gyro_Straight_cm(-180,-20,0);
				fast_turn(bais_yaw-5);		
				Gyro_Straight_cm(-15,-20,0);
				work_1_mode += 1;
				work_1_mode = 0;
			}

}


volatile	uint8_t work_2_mode =0;
volatile	uint8_t test_flag_2=0;
void work_2(void)
{
	
			if(work_2_mode == 0)
			{
				printf("bais_yaw:%.2f\r\n",bais_yaw);
//				vTaskDelay(pdMS_TO_TICKS(500));
				if((Digtal != 255)&& test_flag_2==0 )  //防止上电就动
				{
					motor_all.Cspeed = -10 ;
					pid_mode_switch(is_Line);
					vTaskDelay(pdMS_TO_TICKS(1500));
					motor_all.Cspeed = -15;
					vTaskDelay(pdMS_TO_TICKS(1000));					
					motor_all.Cspeed = -20;
					test_flag_2 = 1;
					motor_all.Distance =0;
				}
				printf("%d\r\n",(int)motor_all.Distance);
				if(	fabs(motor_all.Distance) >100)
				{
					if(test_flag_2==1 && Digtal == 255)
					{
						
						work_2_mode=1;
						printf("mode=1");
						test_flag_2 =0;
						vTaskDelay(pdMS_TO_TICKS(500));
					}
				}

			}

		if(work_2_mode == 1)
		{
//				vTaskDelay(pdMS_TO_TICKS(1000));

//			fast_turn(45);

			fast_turn(bais_yaw+180.0f-36.0f+last_err_1*1);
					printf("%.2f\r\n",getAngleZ());
//				work_1_mode += 5;
//				CarBrake();


			
//				float Angle =0;
//				pid_mode_switch(is_Gyro);  //进入自平衡模式
//				angle.AngleG=87+getAngleZ();  //要转多少角度
//				motor_all.Gspeed =3;
//				Angle =fabs(need2turn(angle.AngleG,getAngleZ()));  //记录当前角度与所要转角度的差值
//				while(Angle>2)
//				{		
//					 vTaskDelay(pdMS_TO_TICKS(2));	
//					Angle=fabs(need2turn(angle.AngleG,getAngleZ()));//实时更新角度差
////					printf("Angle%d\n",(int)Angle);
//					
//				}	
					work_2_mode += 1;
				CarBrake();
				
			}
		 
			
			if(work_2_mode == 2)
			{
				Gyro_Straight_cm(-190,-20,0);
//				fast_turn(bais_yaw+180.0f+5);		
//				Gyro_Straight_cm(-40,-20,0);
				if(Digtal==255)
					Gyro_Straight_cm_to_angle(-80,-20,0,bais_yaw+180+130);				
				work_2_mode += 1;
			}
		
			if(work_2_mode == 3)
			{
				printf("%d\r\n",Digtal);
				if(Digtal != 255 && test_flag_2==0)
				{
					CarBrake();        // 停车并清空目标
					vTaskDelay(pdMS_TO_TICKS(50));   // 机械稳定
					motor_all.Cspeed = -10 ;
					pid_mode_switch(is_Line);
					vTaskDelay(pdMS_TO_TICKS(1500));
					motor_all.Cspeed = -15;
					vTaskDelay(pdMS_TO_TICKS(1000));					
					motor_all.Cspeed = -20;
					test_flag_2 =1;
				printf("mode=3\r\n");
					motor_all.Distance =0;
				}
				
				if(	fabs (motor_all.Distance) >100)
				{
					if(Digtal == 255 && test_flag_2)
					{
					printf("mode=4\r\n");
						work_2_mode += 1;
						test_flag_2 =0;
						vTaskDelay(pdMS_TO_TICKS(500));
					}
				}


			}
			
			if(work_2_mode == 4)
			{
				if(Digtal == 255)
				{
//					fast_turn(47);		
					fast_turn(bais_yaw+35.0f+last_err_2*1);		
					printf("%.2f\r\n",getAngleZ());
					CarBrake();
					work_2_mode += 1;
					 return;
				}
			}
			
			if(work_2_mode == 5)
			{
				Gyro_Straight_cm(-185,-20,0);
//				fast_turn(bais_yaw-5);		
//				Gyro_Straight_cm(-15,-20,0);
				if(Digtal==255)
					Gyro_Straight_cm_to_angle(-80,-20,0,bais_yaw-130);
				work_2_mode = 0;
			}

}



volatile	uint8_t work_3_mode =0;
volatile	uint8_t test_flag_3=0;
void work_3(void)
{
	switch(work_3_mode)
	{
		case 0:
			Line_cal_set_mode(LINE_CAL_TRACK_RIGHT);
			motor_all.Cspeed = -20 ;
			pid_mode_switch(is_Line);
			break;
		
		case 1:
			
			break;
	
	}
}
