#ifndef __Jy62_H
#define __Jy62_H 


#include "ti_msp_dl_config.h"
#include "stdio.h"
#include "UART0_Debug.h"
#include "UART1_JY62.h"

//角度结构体
typedef struct {
    float roll;
    float pitch;
    float yaw;
} imu_angle_t;

//磁场结构体
typedef struct {
    float x;
    float y;
    float z;
} imu_magnetic_t;

//加速度+温度结构体
typedef struct {
    float ax;
    float ay;
    float az;
    float temperature;
} imu_accel_temp_t;

extern imu_angle_t g_imu_angle ;
extern imu_magnetic_t g_imu_magnetic;
extern imu_accel_temp_t g_imu_accel ;


void imu_parse_angle(const volatile unsigned char *buff);				//角度数据处理
void imu_parse_magnetic(const volatile unsigned char *buff);		//磁场数据处理
void imu_parse_accel_temp(const volatile unsigned char *buff);	//加速度数据处理

void JY62_deal(JY62_package *JY62_uart1, imu_angle_t *g_imu_angle, imu_accel_temp_t *g_imu_accel);

#endif
