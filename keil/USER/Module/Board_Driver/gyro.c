#include "gyro.h"

#include "../../../ti_msp_dl_config.h"
#include "string.h"
//#include "usart.h"
//#include "stm32f1xx_it.h"

volatile struct Imu imu = {0,0,0,0,0};

uint8_t imu_rx_buf[BUFFER_SIZE] = {0};
uint8_t imu_rx_len = 0;

//void gyro_init(void)
//{	
//	__HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);
//	HAL_UART_Receive_DMA(&huart2,imu_rx_buf,BUFFER_SIZE);
//}

//陀螺仪接收中断
//void UART2_IRQHandler(){
//	
//	uint32_t flag_idle = __HAL_UART_GET_FLAG(&huart2,UART_FLAG_IDLE); 
//	if((flag_idle != RESET))
//	{ 
//		NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);
//		HAL_UART_DMAStop(&huart2); 
//		uint32_t temp = __HAL_DMA_GET_COUNTER(&hdma_uart2_rx);   
//		imu_rx_len = BUFFER_SIZE - temp; 
//		
//		if(imu_rx_buf[0] == 0x55){
//			uint8_t sum = 0;
//			for (int i=0; i<10; i++)
//				sum += imu_rx_buf[i];
//			if (sum == imu_rx_buf[10]){
//				if (imu_rx_buf[2] == 0X01)
//				{
//					//根据陀螺仪的安装方向确定roll和pitch
//					imu.roll  = 180.0*(short)((imu_rx_buf[5]<<8)|imu_rx_buf[4])/32768.0f;  
//					imu.pitch = -180.0*(short)((imu_rx_buf[7]<<8)|imu_rx_buf[6])/32768.0f;
//					imu.yaw   = 180.0*(short)((imu_rx_buf[9]<<8)|imu_rx_buf[8])/32768.0f;
//					if(imu.yaw>180) imu.yaw -= 360;
//					else if(imu.yaw<-180) imu.yaw += 360;
//				}
//			}
//		}
//		imu_rx_len = 0;
//		memset(imu_rx_buf,0,imu_rx_len);
//	}
//	HAL_UART_Receive_DMA(&huart2,imu_rx_buf,BUFFER_SIZE);
//	HAL_UART_IRQHandler(&huart2); 	
//}
