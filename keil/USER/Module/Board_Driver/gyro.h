#ifndef __gyro_h__
#define __gyro_h__
#include "../../../ti_msp_dl_config.h"

struct Imu
{
	float yaw;   //×óÓÒ
	float roll;		//²à·­
	float pitch;  //Ì§Í·

	float compensateZ;           //z²¹³¥
	float compensatePitch;       //¸©Ñö²¹³¥

};

#define BUFFER_SIZE  20


extern uint8_t imu_rx_buf[BUFFER_SIZE];
extern uint8_t imu_rx_len ;

volatile extern struct Imu imu;
//void gyro_init(void);

#endif
