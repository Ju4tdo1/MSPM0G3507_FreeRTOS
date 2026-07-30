#include "uart_motor.h"


uint8_t rec_data[20];
uint8_t rec_buf;

volatile uint8_t uart_flag = 0;
uint8_t uart_recConunt = 0;
volatile uint8_t uart_timer = 0;


int32_t Emm_v5_Step1 = 0;
int32_t Emm_v5_Step2 = 0;
uint32_t Step_temp =0;

void UART_MOTOR_BeginReceive(void)
{
    uart_flag = 0U;
    uart_recConunt = 0U;
    uart_timer = 0U;
    Clear_RecData();

    while (!DL_UART_Main_isRXFIFOEmpty(UART_MOTOR_INST))
    {
        (void)DL_UART_Main_receiveData(UART_MOTOR_INST);
    }

    NVIC_ClearPendingIRQ(UART_MOTOR_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_MOTOR_INST_INT_IRQN);
}


//串口的中断服务函数
void UART_MOTOR_INST_IRQHandler(void)
{
    //如果产生了串口中断
    switch( 		 DL_UART_getPendingInterrupt(UART_MOTOR_INST) )
    {
				printf("DJmotor_task_dt \n");
        case DL_UART_IIDX_RX://如果是接收中断
            //接发送过来的数据保存在变量中
            while (!DL_UART_Main_isRXFIFOEmpty(UART_MOTOR_INST))
            {
                rec_buf = (uint8_t)DL_UART_Main_receiveData(UART_MOTOR_INST);

                uart_timer = 0U;
                if (uart_recConunt < sizeof(rec_data))
                {
                    rec_data[uart_recConunt++] = rec_buf;
                    uart_flag = 1U;
                }
                else
                {
                    uart_recConunt = 0U;
                    uart_flag = 0U;
                    uart_timer = 0U;
                    Clear_RecData();
                }
            }
            //将保存的数据再发送出去
//            uart_MOTOR_send_char(rec_buf);
            break;

        default://其他的串口中断
            break;
    }
}

//串口发送单个字符
void uart_MOTOR_send_char(char ch)
{
    //当串口0忙的时候等待，不忙的时候再发送传进来的字符
    while( DL_UART_isBusy(UART_MOTOR_INST) == true )
	{
		  vTaskDelay(pdMS_TO_TICKS(1));
	}
    //发送单个字符
    DL_UART_Main_transmitData(UART_MOTOR_INST, ch);
}

//串口发送单个字符
void uart_Printf_send_char(char ch)
{
    //当串口0忙的时候等待，不忙的时候再发送传进来的字符
    while( DL_UART_isBusy(UART_DEBUG_INST) == true )
	{
		  vTaskDelay(pdMS_TO_TICKS(1));
	}
    //发送单个字符
    DL_UART_Main_transmitData(UART_DEBUG_INST, ch);
}

//串口发送字符串
void uart_MOTOR_send_string(char* str)
{
    //当前字符串地址不在结尾 并且 字符串首地址不为空
    while(*str!=0&&str!=0)
    {
        //发送字符串首地址中的字符，并且在发送完成之后首地址自增
        uart_MOTOR_send_char(*str++);
		 vTaskDelay(pdMS_TO_TICKS(1));
    }
}


//发送命令
void uart_MOTOR_SendCmd( uint8_t *cmd, uint8_t len)
{
	 uint8_t i = 0;
	
	for(i=0; i < len; i++) { uart_MOTOR_send_char(cmd[i]); }
}

//接收数据
void get_usart(void)
{
	if(uart_flag)
	{
	
            if (uart_timer < 255U)
            {
                uart_timer++;
            }

            /* 数据还在接收中（ISR 持续重置 uart_timer），先不处理 */
            if (uart_timer <= 2U)
            {
                return;
            }

            if ((uart_recConunt >= 2U) && (rec_data[1] == 0x36U))
            {
                if (uart_recConunt >= 8U)
                {
                    return;
                }

                if (uart_timer <= 2U)
                {
                    return;
                }

                Clear_RecData();
                uart_recConunt = 0U;
                uart_flag = 0U;
                return;
            }

			if(uart_timer > 2U)
			{
				//接收完数据做逻辑判断
//					data = rec_data[0] - 48;
				
				//左电机
				if(rec_data[0] == 0x01)
				{
					switch(rec_data[1])
					{
						case 0x32:
							Step_temp = (rec_data[3]<<24)|(rec_data[4]<<16)|(rec_data[5]<<8)|(rec_data[6]);
							if(rec_data[2] == 0x01)
										Emm_v5_Step1 = -Step_temp;
							Step_temp =0;
							break;
							
						case 0x35:
							Step_temp = (rec_data[3]<<8)|(rec_data[4]);
							if(rec_data[2] == 0x01)
										Emm_v5_Step1 = -Step_temp;
							Step_temp =0;							
							break;
						
						default:
							break;
					
					
					}
				}

				
				//右电机
				if(rec_data[0] == 0x02)
				{
					switch(rec_data[1])
					{
						case 0x32:
							Step_temp = (rec_data[3]<<24)|(rec_data[4]<<16)|(rec_data[5]<<8)|(rec_data[6]);
							if(rec_data[2] == 0x01)
										Emm_v5_Step2 = -Step_temp;
							Step_temp =0;
							break;
							
						case 0x35:
							Step_temp = (rec_data[3]<<8)|(rec_data[4]);
							if(rec_data[2] == 0x01)
										Emm_v5_Step2 = -Step_temp;
							Step_temp =0;							
							break;
						
						default:
							break;
					}
				}
			}
			Clear_RecData();
			uart_recConunt = 0;
			uart_flag = 0;	
	}
}


void Clear_RecData(void)
{
	for(int i = 0;i<(int)sizeof(rec_data);i++)
	{
		rec_data[i] = 0;
	}
}




