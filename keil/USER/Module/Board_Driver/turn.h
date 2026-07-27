#ifndef __Turn_H
#define __Turn_H
#include "sys.h"
#include "gyro.h"
#include "math.h"
#include "../../Math/pid.h"
#include "motor.h"
#include "encoder.h"
#include "run_work.h"


struct Angle {
	float AngleT;
	float AngleG;
	float AngleCG;
};
extern volatile struct Angle angle;
extern float last_err_1 ;
extern float last_err_2 ;


float need2turn(float nowangle,float targetangle);
void mpuZreset(float sensorangle ,float referangle);
void mpuPreset(float sensorangle ,float referangle);
float getAngleZ(void);
float getAngleP(void);
	
uint8_t Turn_Angle(float Angle);
uint8_t Stage_turn_Angle(float Angle);
void Turn_Angle_Relative(float Angle1);
uint8_t runWithAngle(float angle_want,float speed);
void AdCircle(float speed, float radius);
void angle_update(void);

void Gyro_Straight_cm(float cm, float speed, float bias_cm);
void Gyro_Straight_cm_to_angle(float cm, float speed, float bias_cm,float target_angle);


uint8_t runWithAngle_Aline(float angle_want,float speed);

void fast_turn(float target_angle);


static inline float get_pitch(void)
{
	return imu.pitch;
}
#endif