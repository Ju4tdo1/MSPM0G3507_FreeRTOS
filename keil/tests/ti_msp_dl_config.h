#ifndef TEST_TI_MSP_DL_CONFIG_H
#define TEST_TI_MSP_DL_CONFIG_H

#include <stdint.h>

typedef struct {
    uint32_t id;
} GPIO_Regs;

typedef struct {
    uint32_t id;
} GPTIMER_Regs;

typedef enum {
    DL_TIMER_IIDX_NO_INTERRUPT = 0,
    DL_TIMER_IIDX_ZERO = 1
} DL_TIMER_IIDX;

extern GPIO_Regs gTestGPIOA;
extern GPIO_Regs gTestGPIOB;
extern GPTIMER_Regs gTestTimer;

#define GPIOA (&gTestGPIOA)
#define GPIOB (&gTestGPIOB)

#define GPIO_STEPPER_A_PORT             GPIOA
#define GPIO_STEPPER_A_AIN1_PIN         (1UL << 31)
#define GPIO_STEPPER_A_BIN2_PIN         (1UL << 2)

#define GPIO_STEPPER_B_PORT             GPIOB
#define GPIO_STEPPER_B_AIN2_PIN         (1UL << 5)
#define GPIO_STEPPER_B_BIN1_PIN         (1UL << 7)

#define STEPPER_TIMER_INST              (&gTestTimer)
#define STEPPER_TIMER_INST_INT_IRQN     (12)
#define STEPPER_TIMER_INST_IRQHandler   TestTimer_IRQHandler
#define CPUCLK_FREQ                     (80000000U)

void STEPPER_TIMER_INST_IRQHandler(void);

uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __enable_irq(void);
void NVIC_ClearPendingIRQ(int irq);
void NVIC_EnableIRQ(int irq);

void DL_GPIO_clearPins(GPIO_Regs *gpio, uint32_t pins);
void DL_GPIO_setPins(GPIO_Regs *gpio, uint32_t pins);

void DL_TimerG_stopCounter(GPTIMER_Regs *timer);
void DL_TimerG_setLoadValue(GPTIMER_Regs *timer, uint32_t value);
void DL_TimerG_setTimerCount(GPTIMER_Regs *timer, uint32_t value);
void DL_TimerG_startCounter(GPTIMER_Regs *timer);
DL_TIMER_IIDX DL_TimerG_getPendingInterrupt(GPTIMER_Regs *timer);

#endif
