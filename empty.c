/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
/* Standard includes. */
#include <stdio.h>
#include <math.h>

/* Kernel includes. */
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

/* TI includes */
#include "../../../ti_msp_dl_config.h"

#include "board_led.h"
#include "tim_delay.h"
#include "keil/USER/Module/Board_Driver/turn.h"
#include "keil/USER/Module/Board_Driver/encoder.h"
#include "keil/USER/Module/Board_Driver/motor.h"
#include "keil/USER/Module/Board_Driver/Rec_usart.h"
#include "keil/USER/Module/Board_Device/Key.h"
#include "Jy62.h"
#include "UART1_JY62.h"
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"
#include "keil/USER/Module/Board_Driver/Line_cal.h"
#include "keil/USER/Module/Board_Driver/run_work.h"
#include "lcd.h"
#include "lcd_init.h"
#include "pic.h"
#include "Emm_V5.h"
#include "uart_motor.h"
#include "move.h"
#include "uart_motor.h"
#include "ready_gate.h"
#include "Uart_CAM.h"
#include "competition_control.h"



/* 定义任务栈大小和优先级 */
#define LED_TASK_STACK_SIZE      256
#define PRINT_TASK_STACK_SIZE    512
#define JY62_TASK_STACK_SIZE     256
#define GANV_TASK_STACK_SIZE     256
#define TASK_TASK_STACK_SIZE     256
#define LCD_TASK_STACK_SIZE      256
#define ZDT_TASK_STACK_SIZE      256
#define LED_TASK_PRIORITY        0
#define PRINT_TASK_PRIORITY      3
#define JY62_TASK_PRIORITY       0
#define GANV_TASK_PRIORITY       0
#define TASK_TASK_PRIORITY       3
#define LCD_TASK_PRIORITY        0
#define ZDT_TASK_PRIORITY        2
#define CAM_TASK_STACK_SIZE      512
#define CAM_TASK_PRIORITY        1


/* 静态任务控制块和栈空间 */
static StaticTask_t led_task_tcb;
static StackType_t led_task_stack[LED_TASK_STACK_SIZE];
static StaticTask_t print_task_tcb;
static StackType_t print_task_stack[PRINT_TASK_STACK_SIZE];
static StaticTask_t GANV_task_tcb;
static StackType_t GANV_task_stack[GANV_TASK_STACK_SIZE];
static StaticTask_t TASK_task_tcb;
static StackType_t TASK_task_stack[TASK_TASK_STACK_SIZE];
static StaticTask_t LCD_task_tcb;
static StackType_t LCD_task_stack[LCD_TASK_STACK_SIZE];
static StaticTask_t ZDT_task_tcb;
static StackType_t ZDT_task_stack[ZDT_TASK_STACK_SIZE];
static StaticTask_t CAM_task_tcb;
static StackType_t CAM_task_stack[CAM_TASK_STACK_SIZE];

/* 创建队列 */
QueueHandle_t JY62_queue = NULL;
QueueHandle_t ZDT_queue = NULL;

/* 任务函数原型 */
static void vLedBlinkTask(void *pvParameters);
static void vPrintTask(void *pvParameters);
static void vGANVTask(void *pvParameters);
static void vZDTTask(void *pvParameters);
static void vCAMTask(void *pvParameters);


static void JY62_QueueReceiveTask(void *pvParameters);
static void JY62_QueueSendTask(void *pvParameters);

static void vTASKTask(void *pvParameters);

static void vLCDTask(void *pvParameters);

//变量定义
int16_t TASK_Mode = 0;
int16_t Threshold = 0;
int16_t Ball_Position = 0;


int main(void)
{
    SYSCFG_DL_init();
    JY62_uart_init();
		GANV_Init();
		Line_cal_init();
    Uart_CAM_Init();
		/* 创建队列：指定队列深度 单个元素的字节大小，返回队列句柄 */
		JY62_queue = xQueueCreate(1, sizeof(JY62_package));    //长度设为1，由于后面使用xQueueOverwriteFromISR新数据覆盖旧数据必须如此
		ZDT_queue = xQueueCreate(3, sizeof(ZDT_Control_define));
		Competition_Init();
		BalanceVision_Init();
	
//		vTaskDelay(pdMS_TO_TICKS(1000));
	delay_ms(1000);

	
    /* 创建静态任务 - LED闪烁任务 */
    xTaskCreateStatic(
        vLedBlinkTask,              /* 任务函数 */
        "LedBlink",                 /* 任务名称 */
        LED_TASK_STACK_SIZE,        /* 栈深度 */
        NULL,                       /* 参数 */
        LED_TASK_PRIORITY,          /* 优先级 */
        led_task_stack,             /* 栈内存 */
        &led_task_tcb               /* 任务控制块 */
    );
    
    /* 创建静态任务 - 打印任务 */
    xTaskCreateStatic(
        vPrintTask,                 /* 任务函数 */
        "PrintTask",                /* 任务名称 */
        PRINT_TASK_STACK_SIZE,      /* 栈深度 */
        NULL,                       /* 参数 */
        PRINT_TASK_PRIORITY,        /* 优先级 */
        print_task_stack,           /* 栈内存 */
        &print_task_tcb             /* 任务控制块 */
    );
		
		/* JY62任务 */
		/* UART1
			 TX --- A18
			 RX --- A17*/
    if (JY62_queue != NULL) {
        /* 创建队列接收任务 */
        xTaskCreate(                   //JY62处理来自串口的数据
            JY62_QueueReceiveTask,          /* 任务函数入口：任务实际执行的代码主体 */
            "Rx",                         /* 任务名称：仅用于调试追踪，内核调度不使用*/
            JY62_TASK_STACK_SIZE,     /* 任务栈大小：使用系统配置的最小栈值 */
            NULL, /* 传递给任务函数的入口参数 */
            JY62_TASK_PRIORITY,     /* 任务优先级 */
            NULL                          /* 任务句柄输出：不需要操作任务则传 NULL */
        );
		}

		/* 创建静态任务 - GANV任务 */
		/* GPIO
			 AD0 --- B00
			 AD1 --- B01
			 AD3 --- B02
			 OUT --- A15*/
    xTaskCreateStatic(
        vGANVTask,                 /* 任务函数 */
        "GANVTask",                /* 任务名称 */
        GANV_TASK_STACK_SIZE,      /* 栈深度 */
        NULL,                       /* 参数 */
        GANV_TASK_PRIORITY,        /* 优先级 */
        GANV_task_stack,           /* 栈内存 */
        &GANV_task_tcb             /* 任务控制块 */
    );
		
		/* 创建静态任务 - 总任务 */
    xTaskCreateStatic(
        vTASKTask,                 /* 任务函数 */
        "TASKTask",                /* 任务名称 */
        TASK_TASK_STACK_SIZE,      /* 栈深度 */
        NULL,                       /* 参数 */
        TASK_TASK_PRIORITY,        /* 优先级 */
        TASK_task_stack,           /* 栈内存 */
        &TASK_task_tcb             /* 任务控制块 */
    );
		
		/* 创建静态任务 - 总任务 */
    xTaskCreateStatic(
        vLCDTask,                 /* 任务函数 */
        "LCDTask",                /* 任务名称 */
        LCD_TASK_STACK_SIZE,      /* 栈深度 */
        NULL,                       /* 参数 */
        LCD_TASK_PRIORITY,        /* 优先级 */
        LCD_task_stack,           /* 栈内存 */
        &LCD_task_tcb             /* 任务控制块 */
    );
		
				/* 创建静态任务 - ZDT任务 */
		/* UART2
			 RX --- A22
			 TX --- A21*/
    xTaskCreateStatic(
        vZDTTask,                 /* 任务函数 */
        "ZDTTask",                /* 任务名称 */
        ZDT_TASK_STACK_SIZE,      /* 栈深度 */
        NULL,                       /* 参数 */
        ZDT_TASK_PRIORITY,        /* 优先级 */
        ZDT_task_stack,           /* 栈内存 */
        &ZDT_task_tcb             /* 任务控制块 */
    );
    
		/* 创建静态任务 - CAM 链路任务 */
		/* UART2: RX=PA22 TX=PA21, 115200, MaixCAM 协议 */
    xTaskCreateStatic(
        vCAMTask,                  /* 任务函数 */
        "CAMTask",                 /* 任务名称 */
        CAM_TASK_STACK_SIZE,       /* 栈深度 */
        NULL,                      /* 参数 */
        CAM_TASK_PRIORITY,         /* 优先级 */
        CAM_task_stack,            /* 栈内存 */
        &CAM_task_tcb              /* 任务控制块 */
    );

    /* 启动调度器 */
    vTaskStartScheduler();
}



/* LED闪烁任务实现 */
static void vLedBlinkTask(void *pvParameters)
{
    /* 防止编译器警告 */
    (void) pvParameters;
    encoder_init();
		pid_init();
		UART_RX_Init();
//		vTaskDelay(pdMS_TO_TICKS(1000));
	
//		pipe_angle_to_motor_angle(-5);
//	
		float target = getAngleZ()+30;
	
	
	/* 无限循环 */
    for (;;)
    {
//			get_usart();
//			if (Emm_V5_Parse_Current_Position(rec_data,8,1,&motor_pos))
//			{	
//				  printf("DJmotor_task_dt \n");
//					printf("%d,%d\r\n", (int)motor_pos.position_raw, (int)motor_pos.position_deg);
//					Emm_V5_Read_Sys_Params(2, S_CPOS);
//					Emm_V5_Read_Sys_Params(1, S_CPOS);
//		  }
			
			
				/* CAM 处理已移至 vCAMTask */
			
			
			
				board_led_toggle();
        /* 延时500ms */
        vTaskDelay(pdMS_TO_TICKS(50));
//					printf(
//									"yaw=%.2f err=%.2f cmd=%.2f \r\n LT=%.2f LM=%.2f LO=%.0f \r\n RT=%.2f RM=%.2f RO=%.0f\r\n",
//									getAngleZ(),
//									need2turn(getAngleZ(), target),
//									motor_all.Lspeed,

//									motor_L0.target,
//									motor_L0.measure,
//									motor_L0.output,

//									motor_R0.target,
//									motor_R0.measure,
//									motor_R0.output
//							);	
//        motor_set_pwm(1, 2000);
//			        motor_set_pwm(0,0);
//        vTaskDelay(pdMS_TO_TICKS(1000));			
//				motor_set_pwm(1, 0);
//        vTaskDelay(pdMS_TO_TICKS(1000));
//				motor_set_pwm(1, -2000);
//        vTaskDelay(pdMS_TO_TICKS(1000));
//					printf("%d,%d,%d,%d\n",(int32_t)motor_L0.measure,(int32_t)motor_L0.target,(int32_t)motor_R0.measure,(int32_t)motor_R0.target);
			
//			printf("Left:%d  Right:%d\n",(int32_t)motor_L0.measure,(int32_t)motor_R0.measure);
//			pid_mode_switch(is_Line);
//			motor_all.Cspeed = 0;
//			printf("L_output:%d,R_output:%d\n",(int32_t)motor_L0.output,(int32_t)motor_R0.output);
    }
}

/* 底层驱动任务实现 */
static void vPrintTask(void *pvParameters)
{
    /* 防止编译器警告 */
    (void) pvParameters;
    uint8_t encoder_speed_timer =0;
	  uint8_t encoder_count_timer =0;
    /* 无限循环 */
    for (;;)
    {
			
				Rec_data();
				key_scan();
			
			
        if(encoder_count_timer>=4){
		    encoder_update();
            encoder_count_timer=0;
					motor_all.encoder_avg = (float)((float)(Left_encoder.count*(+1) ) 
																					+ (float)(Right_encoder.count*1 ) ) / 2.0f;
									//轮径4.8cm
					motor_all.Distance += (motor_all.encoder_avg * 8.5f * PI *0.502f) /390.0f;
        }

//        motor_all.encoder_avg = (float)((float)(Left_encoder.count*(+1) ) 
//                                        + (float)(Right_encoder.count*1 ) ) / 2.0f;
//                //轮径4.8cm
//        motor_all.Distance += (motor_all.encoder_avg * 4.8f * PI *0.35f) /520.0f;
				
				
        encoder_speed_timer++;
				encoder_count_timer++;
				key_timer++;

        if(encoder_speed_timer>=4){
		    Update_Encoder_Speed();
            encoder_speed_timer=0;
        }


//		 printf("DJmotor_task_dt \n");



    //			/*  ---------切换模式需要处理   -----------------*/
                //陀螺仪自平衡->循迹
                if (line_gyro_switch == 1)
                {
                    line_pid_obj = gyroG_pid;
                    TC_speed = TG_speed;
                    gyroG_pid = (struct P_pid_obj){0,0,0,0,0,0,0};
                    TG_speed = (struct Gradual){0,0,0};
                    line_gyro_switch = 0;
                }
                //循迹->陀螺仪自平衡
                else if (line_gyro_switch == 2)
                {
                    gyroG_pid = line_pid_obj;
                    TG_speed = TC_speed;
                    line_pid_obj = (struct P_pid_obj){0,0,0,0,0,0,0};
                    TC_speed = (struct Gradual){0,0,0};
                    line_gyro_switch = 0;
                }
                
                //循迹控制
                if (PIDMode == is_Line)
                {						 
                    gradual_cal(&TC_speed, motor_all.Cspeed, motor_all.Cincrement);
//										Line_select_pid_param();//根据循迹速度选择pid参数
                    Track_line(TC_speed.Now);
                }
                else
                    motor_all.Cspeed = 0;
                    
            //自平衡PID控制
							if (PIDMode == is_Gyro)	{ 
                        gradual_cal(&TG_speed, motor_all.Gspeed, motor_all.Gincrement);			
                        runWithAngle(angle.AngleG, TG_speed.Now);
                    }
                else
                        motor_all.Gspeed = 0;

                
            //这是最终驱动电机的地方，其他代码想改变车的模式状态，就改变结构体内的值（target），同时设置PIDMode，设置PIDMode(pid_mode_switch函数)是为了清零其他PID的初始值（误差、积分等）
                if(PIDMode == is_No)
                {
                   motor_set_pwm(0,0);
                   motor_set_pwm(1,0);

                }
                else if(PIDMode != is_Free){
                    motor_L0.target= motor_all.Lspeed;
                    motor_R0.target= motor_all.Rspeed;
                        
                    incremental_PID(&motor_L0, &L0_param);
                    incremental_PID(&motor_R0, &R0_param);
                    
                    motor_set_pwm(0, (int32_t)motor_L0.output);
                    motor_set_pwm(1, (int32_t)motor_R0.output);
                }	
                else{

                        motor_set_pwm(0, (int32_t)motor_L0.output);
                        motor_set_pwm(1, (int32_t)motor_R0.output);
                }
            

					vTaskDelay(pdMS_TO_TICKS(10));

        }

}

/* JY62任务实现 */
static void JY62_QueueReceiveTask(void *pvParameters)
{
		JY62_package JY62_uart1_COPY;
	
	/* 无限循环 */
    for (;;)
    {
				xQueueReceive(JY62_queue, &JY62_uart1_COPY, portMAX_DELAY);
				JY62_deal(&JY62_uart1_COPY, &g_imu_angle, &g_imu_accel);  
//				printf("roll:%.2f pitch:%.2f yaw:%.2f\r\n",imu.roll, imu.pitch,imu.yaw);
//				printf("roll:%.2f pitch:%.2f yaw:%.2f\r\n", g_imu_angle.roll, g_imu_angle.pitch, g_imu_angle.yaw);
//			printf("%.2f,%.2f,%.2f\n", g_imu_angle.roll, g_imu_angle.pitch, g_imu_angle.yaw);  //vofa+格式
				vTaskDelay(pdMS_TO_TICKS(10));     
    }
}


/* GANV任务实现 */
static void vGANVTask(void *pvParameters)
{
	/* 无限循环 */
    for (;;)
    {
				//无时基传感器常规任务，包含模拟量，数字量，归一化量
				No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
				//获取传感器数字量结果(只有当有黑白值传入进去了之后才会有这个值！！)
				Digtal=Get_Digtal_For_User(&sensor);
//				sprintf((char *)rx_buff,"Digtal %d-%d-%d-%d-%d-%d-%d-%d\r\n",(Digtal>>0)&0x01,(Digtal>>1)&0x01,(Digtal>>2)&0x01,(Digtal>>3)&0x01,(Digtal>>4)&0x01,(Digtal>>5)&0x01,(Digtal>>6)&0x01,(Digtal>>7)&0x01);
//				printf("recv: %s\r\n", (char *)rx_buff);
//				memset(rx_buff,0,256);
			
			
//				//获取传感器模拟量结果(有黑白值初始化后返回1 没有返回 0)
//				if(Get_Anolog_Value(&sensor,Anolog)){
//				sprintf((char *)rx_buff,"Anolog %d-%d-%d-%d-%d-%d-%d-%d\r\n",Anolog[0],Anolog[1],Anolog[2],Anolog[3],Anolog[4],Anolog[5],Anolog[6],Anolog[7]);
//				printf("recv: %s\r\n", (char *)rx_buff);
//				memset(rx_buff,0,256);
//				}
//				
//				//获取传感器归一化结果(只有当有黑白值传入进去了之后才会有这个值！！有黑白值初始化后返回1 没有返回 0)
//				if(Get_Normalize_For_User(&sensor,Normal)){
//				sprintf((char *)rx_buff,"Normalize %d-%d-%d-%d-%d-%d-%d-%d\r\n",Normal[0],Normal[1],Normal[2],Normal[3],Normal[4],Normal[5],Normal[6],Normal[7]);
//				printf("recv: %s\r\n", (char *)rx_buff);
//				memset(rx_buff,0,256);
//				}
//        vTaskDelay(pdMS_TO_TICKS(10));    //延时时间不要太长
    }
}

float bais_yaw = 0;
static void vTASKTask(void *pvParameters)
{
	CompetitionStatus competition;
	CompetitionRunState previous_state = COMPETITION_IDLE;
	(void)pvParameters;
	vTaskDelay(pdMS_TO_TICKS(1000));
	bais_yaw = getAngleZ();


    for (;;)
    {
			Competition_GetStatus(&competition);
			TASK_Mode = competition.task;

			/* 题号和 T6 目标均只来自 MaixCAM；本地调节键不再改写。 */
			if(key[0].mode == 1) { key[0].mode = 0; }
			if(key[1].mode == 1) { key[1].mode = 0; }
			if(key[2].mode == 1) { key[2].mode = 0; }

			/* KEY4: READY 时启动；运行中再次按下作为本地紧急停止。 */
			if(key[3].mode == 1)
			{
				key[3].mode = 0;
				if (competition.state == COMPETITION_RUNNING)
				{
					CarBrake();
					Competition_EmergencyStop();
					BalanceVision_SetActive(false, competition.task);
				}
				else if (competition.state == COMPETITION_IDLE
				         && Competition_TryStart(ZDT_queue != NULL))
				{
					/*
					 * START has already been transmitted and the local timer
					 * started. Route code starts in the same key event.
					 */
					work_0_mode = (uint8_t)(TASK_Mode - 2);
					test_0_flag = 0U;
					motor_all.Distance = 0;
					BalanceVision_SetActive(TASK_Mode >= 3, (uint8_t)TASK_Mode);
				}
			}

			Competition_GetStatus(&competition);
			if (competition.state == COMPETITION_RUNNING)
			{
				bool route_done_after_call =
					competition.task == 4U
					&& fabs(motor_all.Distance) > 150.0f;
				/*
				 * Existing route implementation remains owned by the vehicle
				 * team. T2/T4 have partial code; T3/T5/T6 still need routes.
				 */
				work_0();
				if (route_done_after_call)
				{
					Competition_NotifyRouteDone();
				}
			}
			Competition_GetStatus(&competition);
			if (previous_state == COMPETITION_RUNNING
			    && competition.state != COMPETITION_RUNNING)
			{
				CarBrake();
			}
			previous_state = competition.state;
      vTaskDelay(pdMS_TO_TICKS(10));
    }
}


static void vLCDTask(void *pvParameters)
{
		CamState cam;
		CompetitionStatus competition;
		ReadyStatus reason;
		uint32_t elapsed;
		LCD_Task_Init();
			vTaskDelay(pdMS_TO_TICKS(2000));
		for (;;)
			{
				Uart_CAM_GetSnapshot(&cam);
				Competition_GetStatus(&competition);
				reason = ready_gate_last_reason();
				elapsed = Competition_ElapsedMs();

				LCD_ShowString(5,5,(const u8 *)"TASK",RED,WHITE,24,0);
				if (cam.has_observation)
					LCD_ShowIntNum(75,5, cam.latest_obs.task, 1, RED,WHITE,24);
				else
					LCD_ShowString(75,5,(const u8 *)"-",RED,WHITE,24,0);

				LCD_ShowString(5,35,(const u8 *)"STATE",RED,WHITE,24,0);
				if (competition.state == COMPETITION_RUNNING)
					LCD_ShowString(90,35,(const u8 *)"RUN    ",GREEN,WHITE,24,0);
				else if (competition.state == COMPETITION_FINISHED)
					LCD_ShowString(90,35,(const u8 *)"DONE   ",GREEN,WHITE,24,0);
				else if (competition.state == COMPETITION_T3_TIMEOUT)
					LCD_ShowString(90,35,(const u8 *)"TIMEOUT",RED,WHITE,24,0);
				else if (competition.state == COMPETITION_ABORTED)
					LCD_ShowString(90,35,(const u8 *)"ABORT  ",RED,WHITE,24,0);
				else if (Competition_IsReady())
					LCD_ShowString(90,35,(const u8 *)"READY  ",GREEN,WHITE,24,0);
				else
					LCD_ShowString(90,35,(const u8 *)"NOT RDY",RED,WHITE,24,0);

				LCD_ShowString(5,65,(const u8 *)"WHY",RED,WHITE,24,0);
				LCD_ShowString(65,65,
					(const u8 *)ready_gate_reason_text(reason),
					RED,WHITE,16,0);
				LCD_ShowString(210,65,(const u8 *)"F",RED,WHITE,24,0);
				LCD_ShowIntNum(235,65,competition.fault_flags,2,RED,WHITE,24);

				LCD_ShowString(5,95,(const u8 *)"BALL",RED,WHITE,24,0);
				LCD_ShowSignedIntNum(85,95,
					cam.latest_obs.ball_x_tenth_mm,5,RED,WHITE,24);
				LCD_ShowString(180,95,(const u8 *)"ERR",RED,WHITE,24,0);
				LCD_ShowSignedIntNum(235,95,
					cam.latest_obs.control_error_tenth_mm,4,RED,WHITE,24);

				LCD_ShowString(5,125,(const u8 *)"UART",RED,WHITE,24,0);
				if (Uart_CAM_IsObservationFresh())
					LCD_ShowString(85,125,(const u8 *)"OK  ",GREEN,WHITE,24,0);
				else
					LCD_ShowString(85,125,(const u8 *)"LOST",RED,WHITE,24,0);
				LCD_ShowString(165,125,(const u8 *)"RX",RED,WHITE,24,0);
				LCD_ShowIntNum(210,125,
					(uint16_t)cam.observation_count,5,RED,WHITE,24);

				LCD_ShowString(5,155,(const u8 *)"TIME",RED,WHITE,24,0);
				LCD_ShowIntNum(85,155,
					(uint16_t)(elapsed / 10U),5,RED,WHITE,24);
				LCD_ShowString(190,155,(const u8 *)"x10ms",RED,WHITE,16,0);

				vTaskDelay(pdMS_TO_TICKS(100));
			}
	
}

/* CAM 链路任务：UART RX 解析 + PING 发送 */
static void vCAMTask(void *pvParameters)
{
	(void)pvParameters;

	for (;;)
	{
		Uart_CAM_Process();
		Competition_Process(ZDT_queue != NULL);
		BalanceVision_Process();
		vTaskDelay(pdMS_TO_TICKS(10));
	}
}

static void vZDTTask(void *pvParameters)
{
	//将当前角度清零
		Emm_V5_Reset_CurPos_To_Zero(1);
		vTaskDelay(pdMS_TO_TICKS(4)); 
		Emm_V5_Reset_CurPos_To_Zero(2);
		vTaskDelay(pdMS_TO_TICKS(4)); 
	
	
		ZDT_Control_define ZDT_Control_Copy = {0};  //放外面，别一直创建
		
//		ZDT_Control.Speed = 5;
//		ZDT_Control.angle = 25;   //正数顺时针转  10点钟方向 -10    9点钟方向  -22      极限 8点钟方向  -26.5
//		xQueueSend(ZDT_queue,&ZDT_Control,portMAX_DELAY);     //采用队列控制，通过ZDT_Control输入参数，传入队列，task接收队列信息并处理
	/* 无限循环 */
    for (;;)
    {
				xQueueReceive(ZDT_queue, &ZDT_Control_Copy, portMAX_DELAY);  
				ZDT(&ZDT_Control_Copy);
				vTaskDelay(pdMS_TO_TICKS(10));     
    }
}

// 不要修改下面函数


/*-----------------------------------------------------------*/

// 如果启用了静态内存分配功能
#if (configSUPPORT_STATIC_ALLOCATION == 1)
/*
 *  ======== vApplicationGetIdleTaskMemory ========
 *  当启用静态内存分配时，应用程序必须提供此回调函数
 *  供空闲任务使用。
 */
void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
    StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize)
{
    // 静态分配空闲任务的任务控制块
    static StaticTask_t xIdleTaskTCB;
    // 静态分配空闲任务的栈空间，大小由配置决定
    static StackType_t uxIdleTaskStack[configIDLE_TASK_STACK_DEPTH];

    // 返回任务控制块的指针
    *ppxIdleTaskTCBBuffer   = &xIdleTaskTCB;
    // 返回任务栈的指针
    *ppxIdleTaskStackBuffer = uxIdleTaskStack;
    // 返回任务栈的大小
    *pulIdleTaskStackSize   = configIDLE_TASK_STACK_DEPTH;
}

// 如果启用了定时器功能
#if (configUSE_TIMERS == 1)
/*
 *  ======== vApplicationGetTimerTaskMemory ========
 *  当启用静态内存分配并使用定时器时，应用程序必须提供
 *  此回调函数供定时器服务任务使用。
 */
void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
    StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize)
{
    // 静态分配定时器任务的任务控制块
    static StaticTask_t xTimerTaskTCB;
    // 静态分配定时器任务的栈空间，大小由配置决定
    static StackType_t uxTimerTaskStack[configTIMER_TASK_STACK_DEPTH];

    // 返回任务控制块的指针
    *ppxTimerTaskTCBBuffer   = &xTimerTaskTCB;
    // 返回任务栈的指针
    *ppxTimerTaskStackBuffer = uxTimerTaskStack;
    // 返回任务栈的大小
    *pulTimerTaskStackSize   = configTIMER_TASK_STACK_DEPTH;
}
#endif

#endif

// 如果启用了栈溢出检测功能
#if (configCHECK_FOR_STACK_OVERFLOW)
/*
 *  ======== vApplicationStackOverflowHook ========
 *  当启用栈溢出检测时，应用程序必须提供一个栈溢出钩子函数。
 *  此默认钩子函数被声明为弱符号，除非应用程序专门提供自己的
 *  钩子函数，否则将默认使用此函数。
 */
// IAR编译器的弱符号声明方式
#if defined(__IAR_SYSTEMS_ICC__)
__weak void vApplicationStackOverflowHook(
    TaskHandle_t pxTask, char *pcTaskName)
// TI编译器的弱符号声明方式
#elif (defined(__TI_COMPILER_VERSION__))
#pragma WEAK(vApplicationStackOverflowHook)
void vApplicationStackOverflowHook(TaskHandle_t pxTask, char *pcTaskName)
// GCC编译器的弱符号声明方式
#elif (defined(__GNUC__) || defined(__ti_version__))
void __attribute__((weak))
vApplicationStackOverflowHook(TaskHandle_t pxTask, char *pcTaskName)
#endif
{
    // 默认实现：检测到栈溢出时进入无限循环
    while (1) {
    }
}
#endif
