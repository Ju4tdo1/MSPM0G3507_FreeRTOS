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
#include <empty.h>

/* Kernel includes. */
#include "FreeRTOS.h"
#include "task.h"

/* TI includes */
#include "ti_msp_dl_config.h"

/* FreeRTOS 内核核心头文件 */
#include "FreeRTOS.h"
#include "semphr.h"   /* 信号量相关头文件（本示例未直接使用，为通用包含） */
#include "task.h"     /* 任务管理核心 API 头文件 */

#include "board_led.h"
#include "UART0_Debug.h"
#include "tim_delay.h"
#include "Jy62.h"
#include "UART1_JY62.h"
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"
#include "UART3_Zigbee.h"


/* 定义任务栈大小和优先级 */
#define LED_TASK_STACK_SIZE      128
#define PRINT_TASK_STACK_SIZE    256
#define JY62_TASK_STACK_SIZE     256
#define GANV_TASK_STACK_SIZE     256
#define Zigbee_TASK_STACK_SIZE   128
#define LED_TASK_PRIORITY        1
#define PRINT_TASK_PRIORITY      1
#define JY62_TASK_PRIORITY       1
#define GANV_TASK_PRIORITY       1
#define Zigbee_TASK_PRIORITY     1


/* 静态任务控制块和栈空间 */
static StaticTask_t led_task_tcb;
static StackType_t led_task_stack[LED_TASK_STACK_SIZE];
static StaticTask_t print_task_tcb;
static StackType_t print_task_stack[PRINT_TASK_STACK_SIZE];
static StaticTask_t JY62_task_tcb;
static StackType_t JY62_task_stack[GANV_TASK_STACK_SIZE];
static StaticTask_t GANV_task_tcb;
static StackType_t GANV_task_stack[GANV_TASK_STACK_SIZE];
static StaticTask_t Zigbee_task_tcb;
static StackType_t Zigbee_task_stack[Zigbee_TASK_STACK_SIZE];


/* 创建队列 */
QueueHandle_t JY62_queue = NULL;
QueueHandle_t Zigbee_queue = NULL;


/* 任务函数原型 */
static void vLedBlinkTask(void *pvParameters);
static void vPrintTask(void *pvParameters);
static void vJy62Task(void *pvParameters);
static void vGANVTask(void *pvParameters);

static void JY62_QueueReceiveTask(void *pvParameters);
static void JY62_QueueSendTask(void *pvParameters);

static void Zigbee_QueueReceiveTask(void *pvParameters);

int main(void)
{
    SYSCFG_DL_init();
		debug_uart_init();
		JY62_uart_init();
		GANV_Init();
		Zigbee_uart_init();
	
    /* 创建队列：指定队列深度 单个元素的字节大小，返回队列句柄 */
		JY62_queue = xQueueCreate(1, sizeof(JY62_package));    //长度设为1，由于后面使用xQueueOverwriteFromISR新数据覆盖旧数据必须如此
		/* 创建队列：指定队列深度 单个元素的字节大小，返回队列句柄 */
		Zigbee_queue = xQueueCreate(1, sizeof(Zigbee_package));    //长度设为1，由于后面使用xQueueOverwriteFromISR新数据覆盖旧数据必须如此
		
    /* JY62任务 */
		/* UART1
			 TX --- A18
			 RX --- A17*/
    if (JY62_queue != NULL) {
        /* 创建队列接收任务 */
        xTaskCreate(                   //JY62处理来自串口的数据
            JY62_QueueReceiveTask,          /* 任务函数入口：任务实际执行的代码主体 */
            "JY62_Rx",                         /* 任务名称：仅用于调试追踪，内核调度不使用*/
            128,     /* 任务栈大小：使用系统配置的最小栈值 */
            NULL, /* 传递给任务函数的入口参数 */
            5,     /* 任务优先级 */
            NULL                          /* 任务句柄输出：不需要操作任务则传 NULL */
        );

        /* 创建队列发送任务*/
        xTaskCreate(
            JY62_QueueSendTask,       //JY62将处理好的数据发送给需要的地方
            "JY62_TX",
            128,
            NULL,
            5,
            NULL
        );
		}
		
		/* Zigbee任务 */
		/* UART3
			 TX --- A14
			 RX --- A13*/
    if (Zigbee_queue != NULL) {
        /* 创建队列接收任务 */
        xTaskCreate(                   //JY62处理来自串口的数据
            Zigbee_QueueReceiveTask,          /* 任务函数入口：任务实际执行的代码主体 */
            "Zigbee_Rx",                         /* 任务名称：仅用于调试追踪，内核调度不使用*/
            128,     /* 任务栈大小：使用系统配置的最小栈值 */
            NULL, /* 传递给任务函数的入口参数 */
            5,     /* 任务优先级 */
            NULL                          /* 任务句柄输出：不需要操作任务则传 NULL */
        );

        /* 创建队列发送任务*/
        
		}
		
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
    
		/* 创建静态任务 - GANV任务 */
		/* GPIO
			 AD0 --- B00
			 AD1 --- B01
			 AD3 --- B02
			 OUT --- A26*/
    xTaskCreateStatic(
        vGANVTask,                 /* 任务函数 */
        "GANVTask",                /* 任务名称 */
        GANV_TASK_STACK_SIZE,      /* 栈深度 */
        NULL,                       /* 参数 */
        GANV_TASK_PRIORITY,        /* 优先级 */
        GANV_task_stack,           /* 栈内存 */
        &GANV_task_tcb             /* 任务控制块 */
    );
		
		
    /* 启动调度器 */
    vTaskStartScheduler();
}



/* LED闪烁任务实现 */
static void vLedBlinkTask(void *pvParameters)
{
    /* 防止编译器警告 */
    (void) pvParameters;
    
	
    /* 无限循环 */
    for (;;)
    {
        /* 翻转LED状态 */
        board_led_toggle();
        
        /* 延时500ms */
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/* 打印任务实现 */
static void vPrintTask(void *pvParameters)
{
    /* 防止编译器警告 */
    (void) pvParameters;

    /* 无限循环 */
    for (;;)
    {

		 printf("roll:%.2f pitch:%.2f yaw:%.2f\r\n", g_imu_angle.roll, g_imu_angle.pitch, g_imu_angle.yaw);
//		 printf("%.2f,%.2f,%.2f\n", g_imu_angle.roll, g_imu_angle.pitch, g_imu_angle.yaw);  //vofa+格式
		 printf("ax:%.2f ay:%.2f az:%.2f\r\n", g_imu_accel.ax, g_imu_accel.ay, g_imu_accel.az);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

/* JY62任务实现 */
static void JY62_QueueReceiveTask(void *pvParameters)
{
	/* 无限循环 */
    for (;;)
    {
				JY62_package JY62_uart1_COPY;
				xQueueReceive(JY62_queue, &JY62_uart1_COPY, portMAX_DELAY);
				JY62_deal(&JY62_uart1_COPY, &g_imu_angle, &g_imu_accel);    
				vTaskDelay(pdMS_TO_TICKS(50));     
    }
}

static void JY62_QueueSendTask(void *pvParameters)    //感觉好像用不到
{
	
	 /* 无限循环 */
    for (;;)
    {
				
        vTaskDelay(pdMS_TO_TICKS(100));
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
				sprintf((char *)rx_buff,"Digtal %d-%d-%d-%d-%d-%d-%d-%d\r\n",(Digtal>>0)&0x01,(Digtal>>1)&0x01,(Digtal>>2)&0x01,(Digtal>>3)&0x01,(Digtal>>4)&0x01,(Digtal>>5)&0x01,(Digtal>>6)&0x01,(Digtal>>7)&0x01);
				debug_uart_send_string((char *)rx_buff);
				memset(rx_buff,0,256);
			
//				//获取传感器模拟量结果(有黑白值初始化后返回1 没有返回 0)
//				if(Get_Anolog_Value(&sensor,Anolog)){
//				sprintf((char *)rx_buff,"Anolog %d-%d-%d-%d-%d-%d-%d-%d\r\n",Anolog[0],Anolog[1],Anolog[2],Anolog[3],Anolog[4],Anolog[5],Anolog[6],Anolog[7]);
//				debug_uart_send_string((char *)rx_buff);
//				memset(rx_buff,0,256);
//				}
				
				//获取传感器归一化结果(只有当有黑白值传入进去了之后才会有这个值！！有黑白值初始化后返回1 没有返回 0)
				if(Get_Normalize_For_User(&sensor,Normal)){
				sprintf((char *)rx_buff,"Normalize %d-%d-%d-%d-%d-%d-%d-%d\r\n",Normal[0],Normal[1],Normal[2],Normal[3],Normal[4],Normal[5],Normal[6],Normal[7]);
				debug_uart_send_string((char *)rx_buff);
				memset(rx_buff,0,256);
				}
        vTaskDelay(pdMS_TO_TICKS(50));    //延时时间不要太长
    }
}

/* Zigbee任务实现 */
static void Zigbee_QueueReceiveTask(void *pvParameters)
{
	/* 无限循环 */
    for (;;)
    {
				Zigbee_package Zigbee_uart3_COPY;
				xQueueReceive(Zigbee_queue, &Zigbee_uart3_COPY, portMAX_DELAY);
				uart3_send_string("Zigbee receive\r\n");
				vTaskDelay(pdMS_TO_TICKS(50));     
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