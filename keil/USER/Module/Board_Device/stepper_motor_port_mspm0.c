#include "stepper_motor_port.h"
#include "stepper_motor_config.h"

#include <ti_msp_dl_config.h>

uint32_t StepperMotorPort_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

void StepperMotorPort_ExitCritical(uint32_t key)
{
    if ((key & 1U) == 0U) {
        __enable_irq();
    }
}

void StepperMotorPort_Init(void)
{
    NVIC_ClearPendingIRQ(STEPPER_TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(STEPPER_TIMER_INST_INT_IRQN);
}

void StepperMotorPort_AllOff(void)
{
    DL_GPIO_clearPins(GPIO_STEPPER_A_PORT,
        GPIO_STEPPER_A_AIN1_PIN | GPIO_STEPPER_A_BIN2_PIN);
    DL_GPIO_clearPins(GPIO_STEPPER_B_PORT,
        GPIO_STEPPER_B_AIN2_PIN | GPIO_STEPPER_B_BIN1_PIN);
}

void StepperMotorPort_ApplyPhase(uint8_t phase)
{
    uint32_t port_a_pins = 0U;
    uint32_t port_b_pins = 0U;

#if (STEPPER_MOTOR_DIAGNOSTIC_WAVE_DRIVE == 1U)
    /*
     * 单相波驱诊断：A+ -> B+ -> A- -> B-。
     * 每拍只接通一个线圈，用于降低供电负载并检查两路 H 桥。
     */
    switch (phase & 0x03U) {
        case 0U:
            port_a_pins = GPIO_STEPPER_A_AIN1_PIN;
            break;
        case 1U:
            port_b_pins = GPIO_STEPPER_B_BIN1_PIN;
            break;
        case 2U:
            port_b_pins = GPIO_STEPPER_B_AIN2_PIN;
            break;
        default:
            port_a_pins = GPIO_STEPPER_A_BIN2_PIN;
            break;
    }
#else
    /*
     * 双相全步四拍：
     * 0=A+ B+，1=A- B+，2=A- B-，3=A+ B-。
     */
    switch (phase & 0x03U) {
        case 0U:
            port_a_pins = GPIO_STEPPER_A_AIN1_PIN;
            port_b_pins = GPIO_STEPPER_B_BIN1_PIN;
            break;
        case 1U:
            port_b_pins =
                GPIO_STEPPER_B_AIN2_PIN | GPIO_STEPPER_B_BIN1_PIN;
            break;
        case 2U:
            port_a_pins = GPIO_STEPPER_A_BIN2_PIN;
            port_b_pins = GPIO_STEPPER_B_AIN2_PIN;
            break;
        default:
            port_a_pins =
                GPIO_STEPPER_A_AIN1_PIN | GPIO_STEPPER_A_BIN2_PIN;
            break;
    }
#endif

    /* 先关闭全部输入，再置位目标相，避免跨 GPIO 端口切换瞬态。 */
    StepperMotorPort_AllOff();
    if (port_a_pins != 0U) {
        DL_GPIO_setPins(GPIO_STEPPER_A_PORT, port_a_pins);
    }
    if (port_b_pins != 0U) {
        DL_GPIO_setPins(GPIO_STEPPER_B_PORT, port_b_pins);
    }
}

void StepperMotorPort_TimerStart(uint32_t period_ticks)
{
    DL_TimerG_stopCounter(STEPPER_TIMER_INST);
    (void) DL_TimerG_getPendingInterrupt(STEPPER_TIMER_INST);
    NVIC_ClearPendingIRQ(STEPPER_TIMER_INST_INT_IRQN);
    DL_TimerG_setLoadValue(STEPPER_TIMER_INST, period_ticks);
    DL_TimerG_setTimerCount(STEPPER_TIMER_INST, period_ticks);
    DL_TimerG_startCounter(STEPPER_TIMER_INST);
}

void StepperMotorPort_TimerSetPeriod(uint32_t period_ticks)
{
    DL_TimerG_setLoadValue(STEPPER_TIMER_INST, period_ticks);
}

void StepperMotorPort_TimerStop(void)
{
    DL_TimerG_stopCounter(STEPPER_TIMER_INST);
    (void) DL_TimerG_getPendingInterrupt(STEPPER_TIMER_INST);
    NVIC_ClearPendingIRQ(STEPPER_TIMER_INST_INT_IRQN);
}

uint32_t StepperMotorPort_GetTimerClockHz(void)
{
    /* SysConfig 将 STEPPER_TIMER 配置为未分频 BUSCLK。 */
    return CPUCLK_FREQ;
}

void STEPPER_TIMER_INST_IRQHandler(void)
{
    switch (DL_TimerG_getPendingInterrupt(STEPPER_TIMER_INST)) {
        case DL_TIMER_IIDX_ZERO:
            StepperMotor_OnTimerInterrupt();
            break;
        default:
            break;
    }
}
