#include "UART1_JY62.h"


JY62_package JY62_uart1;


// 初始化调试串口
void JY62_uart_init(void)
{
	//清除串口中断标志
    NVIC_ClearPendingIRQ(UART1_INT_IRQn);
    //使能串口中断
    NVIC_EnableIRQ(UART1_INT_IRQn);
//		DL_UART_Main_enableInterrupt(UART1, DL_UART_INTERRUPT_RX);
//		DL_UART_Main_clearInterruptStatus(UART1,DL_UART_INTERRUPT_RX);
}


//串口发送单个字符
void uart1_send_char(char ch)
{
    //当串口0忙的时候等待，不忙的时候再发送传进来的字符
    while( DL_UART_isBusy(UART1) == true );
    //发送单个字符
    DL_UART_Main_transmitData(UART1, ch);
}


//串口发送字符串
void uart1_send_string(char* str)
{
    //当前字符串地址不在结尾 并且 字符串首地址不为空
    while(*str!=0&&str!=0)
    {
        //发送字符串首地址中的字符，并且在发送完成之后首地址自增
        uart1_send_char(*str++);
    }
}


// 清除调试串口接收到的数据
void clear_JY62_uart_receive_data(void)
{
	int i=0;
	JY62_uart1.receive_data_length = 0;
	for( i = 0; i < 11; i++ )
	{
		JY62_uart1.receive_buffer[i] = 0;
	}
}

// 限制接收长度
static int JY62_uart_receive_limit_length(void)
{
	if( JY62_uart1.receive_data_length >= 11 )
	{
		JY62_uart1.receive_data_length = 0;
		return 0;
	}
	return 1;
}


//串口的中断服务函数
void UART1_IRQHandler(void)
{
    BaseType_t higher_priority_task_woken = pdFALSE;
		//如果产生了串口中断
    switch (DL_UART_getPendingInterrupt(UART1))
    {
        case DL_UART_IIDX_RX://如果是接收中断
        {
            while (!DL_UART_Main_isRXFIFOEmpty(UART1))
            {
                uint8_t rx_byte;

                rx_byte = DL_UART_Main_receiveData(UART1);

                if (JY62_uart1.receive_data_length == 0U)   //判断首字节
                {
                    if (rx_byte != 0x55U)
                    {
                        continue;
                    }
                }

                JY62_uart1.receive_buffer[JY62_uart1.receive_data_length ++] = rx_byte;

                if (JY62_uart1.receive_data_length >= 33)
                {
                    xQueueOverwriteFromISR(JY62_queue, &JY62_uart1, &higher_priority_task_woken);
                    JY62_uart1.receive_data_length = 0U;
                }
            }

            portYIELD_FROM_ISR(higher_priority_task_woken);  //在中断退出之前，检查是否有更高优先级任务被唤醒.如果有，触发一次上下文切换，中断返回后直接运行高优先级任务，而不是回到被打断的任务
            break;
        }

        default:
            break;
    }
}