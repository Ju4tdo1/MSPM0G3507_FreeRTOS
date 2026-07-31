#ifndef STEPPER_MOTOR_H
#define STEPPER_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    STEPPER_MOTOR_DIRECTION_FORWARD = 0,
    STEPPER_MOTOR_DIRECTION_REVERSE = 1
} StepperMotorDirection;

typedef enum {
    STEPPER_MOTOR_STATE_DISABLED = 0,
    STEPPER_MOTOR_STATE_RELEASED,
    STEPPER_MOTOR_STATE_ACCELERATING,
    STEPPER_MOTOR_STATE_RUNNING,
    STEPPER_MOTOR_STATE_DECELERATING,
    STEPPER_MOTOR_STATE_HOLDING,
    STEPPER_MOTOR_STATE_LIMIT_STOP
} StepperMotorState;

typedef enum {
    STEPPER_MOTOR_RESULT_OK = 0,
    STEPPER_MOTOR_RESULT_INVALID_ARGUMENT,
    STEPPER_MOTOR_RESULT_DISABLED,
    STEPPER_MOTOR_RESULT_BUSY,
    STEPPER_MOTOR_RESULT_LIMIT_ACTIVE
} StepperMotorResult;

typedef struct {
    StepperMotorState state;
    StepperMotorDirection direction;
    uint32_t target_speed_sps;
    uint32_t current_speed_sps;
    uint32_t remaining_steps;
    uint64_t completed_steps;
    int64_t position_steps;
    bool continuous;
} StepperMotorStatus;

typedef bool (*StepperMotorLimitCallback)(
    StepperMotorDirection direction, void *context);

/**
 * @brief 初始化步进电机控制器。
 *
 * 初始化后定时器保持停止，四个 TB6612 方向输入均为低电平，
 * 电机不会在上电时突然动作。
 */
void StepperMotor_Init(void);

/**
 * @brief 使能软件控制器。
 * @return STEPPER_MOTOR_RESULT_OK。
 *
 * PWMA、PWMB 和 STBY 由硬件固定拉高，本接口仅开放运动命令。
 */
StepperMotorResult StepperMotor_Enable(void);

/**
 * @brief 停止运动并关闭四个方向输入。
 *
 * 当前硬件的 PWMA、PWMB 和 STBY 固定接高电平，因此本接口不能让
 * TB6612 进入 Standby，只能停止定时器并释放两相线圈。
 */
void StepperMotor_Disable(void);

/**
 * @brief 按指定方向、步数和速度运动。
 * @param direction 逻辑运动方向。
 * @param steps 运动步数，必须大于 0。
 * @param speed_sps 目标速度，单位为步/秒。
 * @return 命令执行结果；运动中重复提交返回 STEPPER_MOTOR_RESULT_BUSY。
 */
StepperMotorResult StepperMotor_MoveSteps(
    StepperMotorDirection direction, uint32_t steps, uint32_t speed_sps);

/**
 * @brief 按指定方向连续运动。
 * @param direction 逻辑运动方向。
 * @param speed_sps 目标速度，单位为步/秒。
 * @return 命令执行结果。
 */
StepperMotorResult StepperMotor_RunContinuous(
    StepperMotorDirection direction, uint32_t speed_sps);

/**
 * @brief 按丝杆直线距离运动。
 * @param distance_um 有符号距离，单位为微米；正值为正向，负值为反向。
 * @param speed_sps 目标速度，单位为步/秒。
 * @return 命令执行结果。
 *
 * 距离换算使用 stepper_motor_config.h 中的每圈步数和丝杆导程。
 */
StepperMotorResult StepperMotor_MoveMicrometers(
    int32_t distance_um, uint32_t speed_sps);

/**
 * @brief 修改当前运动的目标速度。
 * @param speed_sps 新目标速度，单位为步/秒。
 * @return 命令执行结果。
 */
StepperMotorResult StepperMotor_SetSpeed(uint32_t speed_sps);

/**
 * @brief 请求平滑停止。
 * @return 命令执行结果。
 *
 * 速度高于起步速度时先减速，停止后保持当前相位。
 */
StepperMotorResult StepperMotor_Stop(void);

/** @brief 停止定时器并保持当前相位通电，用于保持位置。 */
void StepperMotor_Hold(void);

/** @brief 停止定时器并关闭四个方向输入，释放两相线圈。 */
void StepperMotor_Release(void);

/**
 * @brief 注册正反向限位检测回调。
 * @param callback 限位检测函数；传入 NULL 表示取消限位检测。
 * @param context 原样传递给回调的用户上下文。
 *
 * 回调在 TIMG12 中断中执行，必须无阻塞、无动态分配且尽快返回。
 */
void StepperMotor_SetLimitCallback(
    StepperMotorLimitCallback callback, void *context);

/**
 * @brief 获取线程安全的状态快照。
 * @return 当前状态、方向、速度、剩余步数和累计位置。
 */
StepperMotorStatus StepperMotor_GetStatus(void);

/**
 * @brief 将当前位置重新定义为软件零点。
 *
 * 该接口不驱动电机，也不会执行回零动作；仅把当前位置计数清零。
 * 调用方应只在确认机械当前位置可以作为零点时调用。
 */
void StepperMotor_ResetPositionZero(void);

/**
 * @brief 查询电机是否处于加速、匀速或减速状态。
 * @return 正在运动返回 true，否则返回 false。
 */
bool StepperMotor_IsBusy(void);

#endif
