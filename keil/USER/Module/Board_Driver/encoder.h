#ifndef __ENCODER_H
#define __ENCODER_H


#include "../../../ti_msp_dl_config.h"
#include "motor.h"

typedef enum {
    FORWARD,  // 正向
    REVERSAL  // 反向
} ENCODER_DIR;

typedef struct {
    volatile long temp_count; //保存实时计数值
    int count;         						 //根据定时器时间更新的计数值
    ENCODER_DIR dir;            	 //旋转方向
//		volatile int32_t Speed; 
} ENCODER_RES;



extern  ENCODER_RES Left_encoder;
extern  ENCODER_RES Right_encoder;


void encoder_init(void);
void Update_Encoder_Speed(void);
int get_encoder_count(ENCODER_RES* motor_encoder);
int8_t get_encoder_dir(ENCODER_RES* motor_encoder);
void encoder_update(void);
void encoder_clear(void);


#endif
