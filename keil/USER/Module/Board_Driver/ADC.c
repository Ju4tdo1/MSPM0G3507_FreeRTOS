#include "ADC.h"
#include "string.h"
uint16_t ADC_VALUE[10];
//读取ADC的数据
unsigned int adc_getValue(unsigned int number)
{
				unsigned int gAdcResult = 0;
        unsigned char i = 0;

        //采集多次累加
        for( i = 0; i < number; i++ )
        {
                gAdcResult += ADC_VALUE[i];
        }
        //均值滤波
        gAdcResult /= number;

        return gAdcResult;
}
