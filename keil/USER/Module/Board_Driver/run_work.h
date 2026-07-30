#ifndef __RUN_WORK_H
#define __RUN_WORK_H

#include "../../../ti_msp_dl_config.h"

#include "turn.h"
#include "encoder.h"
#include "motor.h"
#include "Rec_usart.h"
#include "Key.h"
#include "Jy62.h"
#include "UART1_JY62.h"
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"
#include "Line_cal.h"
#include "../../../empty.h"

extern volatile	uint8_t test_flag;
extern volatile	uint8_t work_2_mode;
extern volatile	uint8_t work_0_mode;
extern volatile	uint8_t test_0_flag;

void work_0(void);
void work_1(void);
void work_2(void);
void work_3(void);
#endif
