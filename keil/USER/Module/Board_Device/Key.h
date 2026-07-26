#ifndef __KEY_H
#define __KEY_H

#include "../../../ti_msp_dl_config.h"
//#include "stdio.h"
#include "encoder.h"

#define Key_num 3

struct keys 
{
	uint8_t mode;
	uint8_t pin_sta;
	uint8_t single_flag;
	uint8_t long_flag;
	

};

extern uint8_t key_timer;
extern struct keys key[Key_num];
void key_scan(void);


#endif
