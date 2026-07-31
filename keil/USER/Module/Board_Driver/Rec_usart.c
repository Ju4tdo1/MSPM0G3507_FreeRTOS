#include "Rec_usart.h"


uint8_t pid_uartRxBuffer[UART_RX_MAX_LEN];

volatile uint16_t pid_uartRxLength = 0U;
volatile bool pid_uartFrameReady   = false;
volatile bool pid_uartRxOverflow   = false;

/* ISR 当前写到数组的哪个位置 */
static volatile uint16_t pid_uartWriteIndex = 0U;


void UART_RX_Init(void)
{
    pid_uartWriteIndex = 0U;
    pid_uartRxLength   = 0U;
    pid_uartFrameReady = false;
    pid_uartRxOverflow = false;

    /* 清除可能残留在 FIFO 中的数据 */
    while (!DL_UART_Main_isRXFIFOEmpty(UART_DEBUG_INST))
    {
        (void)DL_UART_Main_receiveData(UART_DEBUG_INST);
    }

    NVIC_ClearPendingIRQ(UART_DEBUG_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_DEBUG_INST_INT_IRQN);
}


void UART_DEBUG_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_DEBUG_INST))
    {
        case DL_UART_MAIN_IIDX_RX:
        {
            /*
             * 一次中断时 FIFO 里可能不止一个字节，
             * 所以必须循环读取到 FIFO 为空。
             */
            while (!DL_UART_Main_isRXFIFOEmpty(UART_DEBUG_INST))
            {
                uint8_t rxData =
                    (uint8_t)DL_UART_Main_receiveData(
                        UART_DEBUG_INST);

                /*
                 * 上一帧还没被任务处理。
                 * 单缓冲方案暂时丢弃后续数据，避免覆盖。
                 */
                if (pid_uartFrameReady)
                {
                    continue;
                }

                if (pid_uartWriteIndex < UART_RX_MAX_LEN)
                {
                    pid_uartRxBuffer[pid_uartWriteIndex++] = rxData;
                }
                else
                {
                    /* 当前帧太长，丢弃 */
                    pid_uartWriteIndex = 0U;
                    pid_uartRxOverflow = true;
                    continue;
                }

                /* ! 表示完整一帧结束 */
                if (rxData == '!')
                {
                    pid_uartRxLength   = pid_uartWriteIndex;
                    pid_uartWriteIndex = 0U;
                    pid_uartFrameReady = true;
                }
            }

            break;
        }

        case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
        {
            /* UART FIFO 已溢出，当前帧不完整 */
            pid_uartWriteIndex = 0U;
            pid_uartRxLength   = 0U;
            pid_uartRxOverflow = true;

            while (!DL_UART_Main_isRXFIFOEmpty(UART_DEBUG_INST))
            {
                (void)DL_UART_Main_receiveData(UART_DEBUG_INST);
            }

            break;
        }

        default:
            break;
    }
}



void UART_DataProcess(const uint8_t *data,uint16_t length)
{
//		printf("receive");
		if((length < 1)||(data == NULL))
		{
			pid_uartRxOverflow = false;
			return;
		}
			
		if (data[length - 1] != '!')
    {
        return;
    }
		/* 解析一帧数据 */
		int startIdx =-1;
		int endIdx =-1;		//定义有效数据的起始索引和结束索引
		char valueStr[128] = {0}; 	//定义有效数据对应的字符串
		float rec_data =0.0f;				//
		
		if(data[length-1] == '!')		//当最后一位为字符'!'(说明下，==进行判断时，两端都必须是数值，也即左侧会解析为数值(uint8_t数组的值)，右侧也会解析为数值(字符'!'对应的ascii值)
		{

			//找到 '=' 的索引
			for(int i=0;i<length;i++)
			{
				if(data[i] == '=')
				{
					startIdx = i + 1;	//找到有效数据起始索引
					break;
				}
			}
			//找到 '!' 的索引
			for (int i = startIdx; i < length; i++)
		 {
				if (data[i] == '!')
				{
					 endIdx = i;		//找到有效数据结束索引
					 break;
				}
			}
			//提取 '='与'!'之间的数值
				if (startIdx > 0 && endIdx > startIdx)
				{
					strncpy(valueStr, (char*)&data[startIdx], endIdx - startIdx);	//将有效数据长度的字符从data源字符串中拷贝到valueStr字符串中
					valueStr[endIdx - startIdx] = '\0';	//将valueStr字符串尾部补上'\0'，作为字符串结束标志
					rec_data = atof(valueStr);		//将字符串转换为浮点数("2.32"-->2.32)
				}
					
					
					// 设置左右电机的PID参数
					if (data[0] == 'P' && data[1] == 'L'&& data[2] == '0')
					{
						L0_param.kp = rec_data;
						printf("L0_KP = %.3f\n", L0_param.kp);
					}
					else if (data[0] == 'I' && data[1] == 'L'&& data[2] == '0')
					{
						L0_param.ki = rec_data;
						printf("L0_KI = %.3f\n", L0_param.ki);
					}

					else if (data[0] == 'P' && data[1] == 'R'&& data[2] == '0')
					{
						R0_param.kp = rec_data;
						printf("R0_Kp = %.3f\n", R0_param.kp);
					}
					else if (data[0] == 'I' && data[1] == 'R'&& data[2] == '0')
					{
						R0_param.ki = rec_data;
						printf("R0_Ki = %.3f\n", R0_param.ki);
					}
					else if (data[0] == 'T' && data[1] == 'A'&& data[2] == 'R')
					{
						motor_all.Cspeed = rec_data;
						printf("Cspeed = %.3f\n", motor_all.Cspeed);
					}
						else if (data[0] == 'P' && data[1] == 'B'&& data[2] == '0')
					{
						Balance_pid_param.kp = rec_data;
						printf("B_KP = %.3f\n", Balance_pid_param.kp);
					}
					else if (data[0] == 'I' && data[1] == 'B'&& data[2] == '0')
					{
						Balance_pid_param.ki = rec_data;
						printf("B_KI = %.3f\n", Balance_pid_param.ki);
					}

					else if (data[0] == 'D' && data[1] == 'B'&& data[2] == '0')
					{
						Balance_pid_param.kd = rec_data;
						printf("B_Kd = %.3f\n", Balance_pid_param.kd);
					}

				
				}
		

}


void Rec_data(void)
{
	if (pid_uartFrameReady)
	{
			uint16_t frameLength = pid_uartRxLength;
			bool overflow = pid_uartRxOverflow;

			/*
			 * 当前帧已经完整，缓冲区不会再被 ISR 修改，
			 * 因为 ISR 看到 frameReady 后会暂时丢弃新字节。
			 */
			if (!overflow)
			{
					UART_DataProcess(
							pid_uartRxBuffer,
							frameLength);
			}

			pid_uartRxOverflow = false;
			pid_uartFrameReady = false;
	}

}



int fputc(int ch, FILE *stream)
{
        while( DL_UART_isBusy(UART_DEBUG_INST) == true );

        DL_UART_Main_transmitData(UART_DEBUG_INST, ch);

        return ch;
}
