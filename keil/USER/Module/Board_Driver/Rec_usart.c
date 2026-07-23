#include "Rec_usart.h"


uint8_t pid_uartRxBuffer[UART_RX_MAX_LEN];

volatile uint16_t pid_uartRxLength = 0;
volatile bool pid_uartFrameReady   = false;
volatile bool pid_uartRxOverflow   = false;


void UART_DMA_Init(void)
{
    NVIC_ClearPendingIRQ(UART_DEBUG_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_DEBUG_INST_INT_IRQN);

    NVIC_ClearPendingIRQ(DMA_INT_IRQn);
    NVIC_EnableIRQ(DMA_INT_IRQn);

    UART_DMA_RxRestart();
}



void UART_DMA_RxRestart(void)
{
    DL_DMA_disableChannel(DMA, DMA_Rec_CHAN_ID);

    /* 清除上一次 DMA 完成标志 */
    DL_DMA_clearInterruptStatus(DMA,DL_DMA_INTERRUPT_CHANNEL0);

    /* UART RXDATA 是固定源地址 */
    DL_DMA_setSrcAddr(DMA,DMA_Rec_CHAN_ID,(uint32_t)&UART_DEBUG_INST->RXDATA);

    /* 每一帧都从数组开头重新写入 */
    DL_DMA_setDestAddr(DMA,DMA_Rec_CHAN_ID,(uint32_t)&pid_uartRxBuffer[0]);

    /* 最多接收 128 字节 */
    DL_DMA_setTransferSize(DMA,DMA_Rec_CHAN_ID,UART_RX_MAX_LEN);

    pid_uartRxLength  = 0;
    pid_uartFrameReady = false;
    pid_uartRxOverflow = false;

    DL_DMA_enableChannel(DMA, DMA_Rec_CHAN_ID);
}


void UART_DEBUG_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_DEBUG_INST))
    {
        case DL_UART_MAIN_IIDX_RX_TIMEOUT_ERROR:
        {
            /* 停止 DMA，固定当前接收结果 */
            DL_DMA_disableChannel(DMA, DMA_Rec_CHAN_ID);

            uint16_t remaining =DL_DMA_getTransferSize(DMA, DMA_Rec_CHAN_ID);

            uint16_t length =UART_RX_MAX_LEN - remaining;

            /*
             * FIFO 阈值是半满。
             * 最后可能还有一个字节没有触发 DMA，
             * 因此超时后手动读完 FIFO。
             */
            while ((!DL_UART_Main_isRXFIFOEmpty(UART_DEBUG_INST)) &&
                   (length < UART_RX_MAX_LEN))
            {
                pid_uartRxBuffer[length++] =(uint8_t)DL_UART_Main_receiveData(UART_DEBUG_INST);
            }

            pid_uartRxLength = length;

            if (length > 0U)
            {
                pid_uartFrameReady = true;
            }

            break;
        }

        case DL_UART_MAIN_IIDX_OVERRUN_ERROR:
        {
            pid_uartRxOverflow = true;

            /* 清空 FIFO */
            while (!DL_UART_Main_isRXFIFOEmpty(UART_DEBUG_INST))
            {
                (void)DL_UART_Main_receiveData(UART_DEBUG_INST);
            }

            DL_DMA_disableChannel(DMA, DMA_Rec_CHAN_ID);
            pid_uartFrameReady = true;
            break;
        }

        default:
            break;
    }
}


void UART_DataProcess(const uint8_t *data,uint16_t length)
{
	if (pid_uartFrameReady)
	{
		printf("receive");
		if((length < 1)||(data == NULL))
		{
			pid_uartRxOverflow = false;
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
				
				}
		
				pid_uartFrameReady = false;
		}
}


void DMA_IRQHandler(void)
{
    switch (DL_DMA_getPendingInterrupt(DMA))
    {
        case DL_DMA_EVENT_IIDX_DMACH0:
        {
            DL_DMA_disableChannel(DMA, DMA_Rec_CHAN_ID);

            pid_uartRxLength   = UART_RX_MAX_LEN;
            pid_uartFrameReady = true;
            break;
        }

        default:
            break;
    }
}

int fputc(int ch, FILE *stream)
{
        while( DL_UART_isBusy(UART_DEBUG_INST) == true );

        DL_UART_Main_transmitData(UART_DEBUG_INST, ch);

        return ch;
}
