#ifndef TEST_MOVE_FAKE_H
#define TEST_MOVE_FAKE_H

#include <stdbool.h>
#include <stdint.h>

#define NUDEC_FLAG_BALL_VALID 0x01U

typedef struct {
    uint16_t sequence;
    uint8_t task;
    uint8_t status;
    int16_t control_error_tenth_mm;
} NudecObservation;

typedef struct {
    NudecObservation latest_obs;
    bool has_observation;
} CamState;

struct P_pid_obj {
    float output;
    float bias;
    volatile float measure;
    float last_bias;
    float integral;
    float last_differential;
    float target;
};

struct I_pid_obj {
    float output;
    float bias;
    float last_bias;
    float last2_bias;
    float measure;
    volatile float target;
};

struct PID_param {
    float kp;
    float ki;
    float kd;
    float differential_filterK;
    float outputMin;
    float outputMax;
    float actualMax;
};

typedef struct {
    int16_t Speed;
    bool stop;
    float angle;
} ZDT_Control_define;

extern void *ZDT_queue;

#define portMAX_DELAY 0xFFFFFFFFU
#define pdMS_TO_TICKS(ms) (ms)
#define Cmd_delay vTaskDelay(pdMS_TO_TICKS(3U))

float positional_PID(struct P_pid_obj *obj, struct PID_param *pid);
void Uart_CAM_GetSnapshot(CamState *snapshot);
uint32_t Uart_CAM_GetTickMs(void);
int xQueueSend(void *queue, const void *item, uint32_t timeout);
void vTaskDelay(uint32_t ticks);
void Emm_V5_Vel_Control(int first, ...);
void Emm_V5_Pos_Control(int first, ...);
void Emm_V5_Synchronous_motion(int first, ...);

extern struct P_pid_obj Balance_Angle_pid_obj;
extern struct PID_param Balance_Angle_pid_param;

void BalanceVision_Init(void);
void BalanceVision_SetActive(bool active, uint8_t task);
void BalanceVision_Process(void);
void Forward(int16_t speed);
void Stop(void);
void turn_angle(float angle);

#endif
