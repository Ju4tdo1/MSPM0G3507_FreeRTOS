#include "ti_msp_dl_config.h"
extern uint16_t ADC_VALUE[10];   //改这里一定要同步修改ADC.c，Get_Analog_value（）和DMA设置中的传输数据大小三个地方
unsigned int adc_getValue(unsigned int number);//读取ADC的数据

