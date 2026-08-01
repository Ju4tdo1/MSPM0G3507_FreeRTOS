#ifndef ZDT_BALL_CONTROL_H
#define ZDT_BALL_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/* ZDT 外环硬件参数：相机正方向误差默认使执行器角度减小。 */
#ifndef ZDT_BALL_NEUTRAL_ANGLE_DEG
#define ZDT_BALL_NEUTRAL_ANGLE_DEG       (12.3f) /* 机械中位绝对角度，单位：度  17*/ 
#endif
#ifndef ZDT_BALL_MIN_ANGLE_DEG
#define ZDT_BALL_MIN_ANGLE_DEG           (0.0f)  /* 允许下发的最小角度，单位：度 */
#endif
#ifndef ZDT_BALL_MAX_ANGLE_DEG
#define ZDT_BALL_MAX_ANGLE_DEG           (40.0f) /* 允许下发的最大角度，单位：度 */
#endif
#ifndef ZDT_BALL_POSITION_DIRECTION
#define ZDT_BALL_POSITION_DIRECTION      (-1.0f) /* PID 修正量到角度的方向系数 */
#endif
#ifndef ZDT_BALL_SAMPLE_PERIOD_S
#define ZDT_BALL_SAMPLE_PERIOD_S         (0.05f) /* 相机帧/PID 标称周期，单位：秒 */
#endif
#ifndef ZDT_BALL_VELOCITY_DEADBAND
#define ZDT_BALL_VELOCITY_DEADBAND       (20.0f) /* 速度死区，单位：0.1 mm/s */
#endif
#ifndef ZDT_BALL_VELOCITY_MAX
#define ZDT_BALL_VELOCITY_MAX            (4000.0f) /* 速度限幅，单位：0.1 mm/s */
#endif

/* 速度前馈增益；确认方向和响应后再调整。 */#ifndef ZDT_BALL_VELOCITY_FEEDFORWARD_K
#define ZDT_BALL_VELOCITY_FEEDFORWARD_K  (0.002f) /* 速度前馈增益 */
#endif

/* Velocity feedforward deadband, unit: 0.1 mm/s. */
#ifndef ZDT_BALL_VELOCITY_FEEDFORWARD_DEADBAND
#define ZDT_BALL_VELOCITY_FEEDFORWARD_DEADBAND (50.0f)    //速度前馈死区
#endif
/* 静摩擦补偿最大角度；用于克服原点附近的机械死区。 */
#ifndef ZDT_BALL_DEADZONE_COMPENSATION_MAX_DEG
#define ZDT_BALL_DEADZONE_COMPENSATION_MAX_DEG (3.0f)
#endif

/* Static friction compensation activates only when abs(error) is within cm. */
#ifndef ZDT_BALL_STATIC_FRICTION_ACTIVE_ERROR_CM
#define ZDT_BALL_STATIC_FRICTION_ACTIVE_ERROR_CM (4.0f)
#endif
/* 8 consecutive 50 ms CAM frames are required before activation (400 ms). */
#ifndef ZDT_BALL_STATIC_FRICTION_HOLD_FRAMES
#define ZDT_BALL_STATIC_FRICTION_HOLD_FRAMES (8U)
#endif
/* tanh 平滑过渡宽度：当前 PID 使用厘米量纲，5.0 对应 ±5 cm 死区。 */
#ifndef ZDT_BALL_DEADZONE_TRANSITION_ERROR
#define ZDT_BALL_DEADZONE_TRANSITION_ERROR     (5.0f)
#endif
/* IMU Y 轴加速度补偿系数，单位：度/弧度；正负决定补偿方向，绝对值决定大小。 */
#ifndef ZDT_BALL_ACCELERATION_COMPENSATION_K
#define ZDT_BALL_ACCELERATION_COMPENSATION_K    (30.0f)
#endif

typedef struct {
    bool initialized;               /* 是否已经建立位置历史 */
    uint16_t last_sequence;         /* 上一次处理的相机帧序号 */
    int16_t last_position_tenth_mm; /* 上一帧球位置，单位：0.1 mm */
    float velocity_tenth_mm_s;      /* 当前估算球速度，单位：0.1 mm/s */
    float last_angle_deg;            /* 最近一次输出的绝对角度，单位：度 */
    uint16_t static_friction_in_window_frames; /* Consecutive in-range CAM frames. */
} ZdtBallControl;

/* 初始化 ZDT 外环状态，并将最近输出角度设为中位角。 */
void ZdtBallControl_Init(ZdtBallControl *state);

/* 判 断指定相机序号是否为新帧，重复帧不会重复下发命令。 */
bool ZdtBallControl_IsNewSequence(const ZdtBallControl *state,
                                  uint16_t sequence);

/* 将残余误差转换为连续、限幅的静摩擦补偿角度，单位：度。 */
float ZdtBallControl_SmoothDeadzoneCompensation(float error);

/* Returns true only after the error has stayed within range long enough. */
bool ZdtBallControl_UpdateStaticFrictionWindow(ZdtBallControl *state,
                                               float error_cm);

/* 根据 IMU Y 轴加速度计算重力倾角补偿，输入单位：m/s^2，输出单位：度。 */
float ZdtBallControl_AccelerationCompensation(float acceleration_y);

/* Re-apply a changing correction while keeping the cached camera velocity. */
float ZdtBallControl_UpdateCorrection(ZdtBallControl *state,
                                      float correction_deg,
                                      float velocity_feedforward_k);

/* 根据球位置、PID 修正量和速度前馈计算限幅后的绝对角度。 */
float ZdtBallControl_Update(ZdtBallControl *state, uint16_t sequence,
                            /* 当前相机帧序号 */
                            int16_t position_tenth_mm,
                            /* 外环 PID 修正量，单位：度 */
                            float correction_deg,
                            /* 速度前馈增益 */
                            float velocity_feedforward_k);

#endif
