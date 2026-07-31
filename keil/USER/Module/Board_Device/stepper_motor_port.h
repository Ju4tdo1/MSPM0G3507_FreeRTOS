#ifndef STEPPER_MOTOR_PORT_H
#define STEPPER_MOTOR_PORT_H

#include <stdint.h>

/** @brief 关闭全局中断并返回进入临界区前的 PRIMASK。 */
uint32_t StepperMotorPort_EnterCritical(void);

/** @brief 按进入临界区前的 PRIMASK 恢复中断状态。 */
void StepperMotorPort_ExitCritical(uint32_t key);

/** @brief 初始化并使能步进电机定时器中断。 */
void StepperMotorPort_Init(void);

/** @brief 将 AIN1、AIN2、BIN1、BIN2 全部置低。 */
void StepperMotorPort_AllOff(void);

/** @brief 按四拍相位表输出 TB6612 方向信号。 */
void StepperMotorPort_ApplyPhase(uint8_t phase);

/** @brief 设置周期并启动换相定时器。 */
void StepperMotorPort_TimerStart(uint32_t period_ticks);

/** @brief 更新换相定时器的周期。 */
void StepperMotorPort_TimerSetPeriod(uint32_t period_ticks);

/** @brief 停止换相定时器并清除挂起中断。 */
void StepperMotorPort_TimerStop(void);

/** @brief 返回换相定时器输入时钟频率。 */
uint32_t StepperMotorPort_GetTimerClockHz(void);

/** @brief 由 TIMG12 ISR 调用，推进一次电机换相。 */
void StepperMotor_OnTimerInterrupt(void);

#endif
