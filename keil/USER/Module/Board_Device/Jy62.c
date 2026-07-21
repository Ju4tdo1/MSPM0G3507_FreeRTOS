#include "Jy62.h"

imu_angle_t g_imu_angle = {0};
imu_magnetic_t g_imu_magnetic = {0};
imu_accel_temp_t g_imu_accel = {0};

//角度数据处理
void imu_parse_angle(const volatile unsigned char *buff) {
    short raw_roll  = (short)((short)(buff[3] << 8) | buff[2]);
    short raw_pitch = (short)((short)(buff[5] << 8) | buff[4]);
    short raw_yaw   = (short)((short)(buff[7] << 8) | buff[6]);

    g_imu_angle.roll  = raw_roll / 32768.0f * 180.0f;
    g_imu_angle.pitch = raw_pitch / 32768.0f * 180.0f;
    g_imu_angle.yaw   = raw_yaw / 32768.0f * 180.0f + 180;
}

//磁场数据处理（Jy901s）
void imu_parse_magnetic(const volatile unsigned char *buff) {
    short raw_x = (short)((short)(buff[3] << 8) | buff[2]);
    short raw_y = (short)((short)(buff[5] << 8) | buff[4]);
    short raw_z = (short)((short)(buff[7] << 8) | buff[6]);

    g_imu_magnetic.x = raw_x * 0.3f;
    g_imu_magnetic.y = raw_y * 0.3f;
    g_imu_magnetic.z = raw_z * 0.3f;
}

//加速度数据处理
void imu_parse_accel_temp(const volatile unsigned char *buff) {
    short ax = (short)((short)(buff[3] << 8) | buff[2]);
    short ay = (short)((short)(buff[5] << 8) | buff[4]);
    short az = (short)((short)(buff[7] << 8) | buff[6]);
    short temp = (short)(((short)buff[9] << 8) | buff[8]);

    g_imu_accel.ax = ax / 32768.0f * 16.0f * 9.8f;
    g_imu_accel.ay = ay / 32768.0f * 16.0f * 9.8f;
    g_imu_accel.az = az / 32768.0f * 16.0f * 9.8f;
    g_imu_accel.temperature = temp / 100.0f;
}

//开始处理Jy62数据
void JY62_deal(uart_t *JY62_uart1, imu_angle_t *g_imu_angle, imu_accel_temp_t *g_imu_accel)
{
	 switch (JY62_uart1->receive_buffer[1])
    {
        case 0x51:
				{
            /*
             * 加速度帧。
             * 下面换算范围需要根据你的JY62协议确认。
             */
						short ax = (short)((short)(JY62_uart1->receive_buffer[3] << 8) | JY62_uart1->receive_buffer[2]);
						short ay = (short)((short)(JY62_uart1->receive_buffer[5] << 8) | JY62_uart1->receive_buffer[4]);
						short az = (short)((short)(JY62_uart1->receive_buffer[7] << 8) | JY62_uart1->receive_buffer[6]);
						short temp = (short)(((short)JY62_uart1->receive_buffer[9] << 8) | JY62_uart1->receive_buffer[8]);
				
            g_imu_accel->ax = ax / 32768.0f * 16.0f * 9.8f;
						g_imu_accel->ay = ay / 32768.0f * 16.0f * 9.8f;
						g_imu_accel->az = az / 32768.0f * 16.0f * 9.8f;
						g_imu_accel->temperature = temp / 100.0f;
            break;
				}
        case 0x53:
				{
            /* 角度帧 */
						short raw_roll  = (short)((short)(JY62_uart1->receive_buffer[3] << 8) | JY62_uart1->receive_buffer[2]);
						short raw_pitch = (short)((short)(JY62_uart1->receive_buffer[5] << 8) | JY62_uart1->receive_buffer[4]);
						short raw_yaw   = (short)((short)(JY62_uart1->receive_buffer[7] << 8) | JY62_uart1->receive_buffer[6]);
            g_imu_angle->roll = (float)raw_roll / 32768.0f * 180.0f;
            g_imu_angle->pitch = (float)raw_pitch / 32768.0f * 180.0f;
            g_imu_angle->yaw = (float)raw_yaw / 32768.0f * 180.0f;
            break;
				}
        default:
            false;
    }
		switch (JY62_uart1->receive_buffer[12])
    {
        case 0x51:
				{
            /*
             * 加速度帧。
             * 下面换算范围需要根据你的JY62协议确认。
             */
						short ax = (short)((short)(JY62_uart1->receive_buffer[14] << 8) | JY62_uart1->receive_buffer[13]);
						short ay = (short)((short)(JY62_uart1->receive_buffer[16] << 8) | JY62_uart1->receive_buffer[15]);
						short az = (short)((short)(JY62_uart1->receive_buffer[18] << 8) | JY62_uart1->receive_buffer[17]);
						short temp = (short)(((short)JY62_uart1->receive_buffer[20] << 8) | JY62_uart1->receive_buffer[19]);
				
            g_imu_accel->ax = ax / 32768.0f * 16.0f * 9.8f;
						g_imu_accel->ay = ay / 32768.0f * 16.0f * 9.8f;
						g_imu_accel->az = az / 32768.0f * 16.0f * 9.8f;
						g_imu_accel->temperature = temp / 100.0f;
            break;
				}
        case 0x53:
				{
            /* 角度帧 */
						short raw_roll  = (short)((short)(JY62_uart1->receive_buffer[14] << 8) | JY62_uart1->receive_buffer[13]);
						short raw_pitch = (short)((short)(JY62_uart1->receive_buffer[16] << 8) | JY62_uart1->receive_buffer[15]);
						short raw_yaw   = (short)((short)(JY62_uart1->receive_buffer[18] << 8) | JY62_uart1->receive_buffer[17]);
            g_imu_angle->roll = (float)raw_roll / 32768.0f * 180.0f;
            g_imu_angle->pitch = (float)raw_pitch / 32768.0f * 180.0f;
            g_imu_angle->yaw = (float)raw_yaw / 32768.0f * 180.0f;
            break;
				}
        default:
            false;
    }
				switch (JY62_uart1->receive_buffer[23])
    {
        case 0x51:
				{
            /*
             * 加速度帧。
             * 下面换算范围需要根据你的JY62协议确认。
             */
						short ax = (short)((short)(JY62_uart1->receive_buffer[25] << 8) | JY62_uart1->receive_buffer[24]);
						short ay = (short)((short)(JY62_uart1->receive_buffer[27] << 8) | JY62_uart1->receive_buffer[26]);
						short az = (short)((short)(JY62_uart1->receive_buffer[29] << 8) | JY62_uart1->receive_buffer[28]);
						short temp = (short)(((short)JY62_uart1->receive_buffer[31] << 8) | JY62_uart1->receive_buffer[30]);
				
            g_imu_accel->ax = ax / 32768.0f * 16.0f * 9.8f;
						g_imu_accel->ay = ay / 32768.0f * 16.0f * 9.8f;
						g_imu_accel->az = az / 32768.0f * 16.0f * 9.8f;
						g_imu_accel->temperature = temp / 100.0f;
            break;
				}
        case 0x53:
				{
            /* 角度帧 */
						short raw_roll  = (short)((short)(JY62_uart1->receive_buffer[25] << 8) | JY62_uart1->receive_buffer[24]);
						short raw_pitch = (short)((short)(JY62_uart1->receive_buffer[27] << 8) | JY62_uart1->receive_buffer[26]);
						short raw_yaw   = (short)((short)(JY62_uart1->receive_buffer[29] << 8) | JY62_uart1->receive_buffer[28]);
            g_imu_angle->roll = (float)raw_roll / 32768.0f * 180.0f;
            g_imu_angle->pitch = (float)raw_pitch / 32768.0f * 180.0f;
            g_imu_angle->yaw = (float)raw_yaw / 32768.0f * 180.0f;
            break;
				}
        default:
            false;
    }
}




