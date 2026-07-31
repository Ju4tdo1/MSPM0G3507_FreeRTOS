#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ti_msp_dl_config.h"
#include "../USER/Module/Board_Device/stepper_motor_port.h"

GPIO_Regs gTestGPIOA = {1U};
GPIO_Regs gTestGPIOB = {2U};
GPTIMER_Regs gTestTimer = {3U};

typedef struct {
    GPIO_Regs *clear_ports[16];
    uint32_t clear_pins[16];
    uint32_t clear_count;
    GPIO_Regs *set_ports[16];
    uint32_t set_pins[16];
    uint32_t set_count;
    uint32_t load;
    uint32_t counter;
    uint32_t start_count;
    uint32_t stop_count;
    uint32_t forwarded_interrupts;
    uint32_t nvic_enable_count;
    uint32_t nvic_clear_count;
    uint32_t pending_read_count;
    DL_TIMER_IIDX pending_interrupt;
} DriverLog;

static DriverLog gLog;
static unsigned int gFailures;

#define CHECK_TRUE(expression)                                              \
    do {                                                                    \
        if (!(expression)) {                                                \
            (void) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__,           \
                #expression);                                               \
            gFailures++;                                                    \
        }                                                                   \
    } while (0)

#define CHECK_EQ_U32(expected, actual)                                      \
    do {                                                                    \
        uint32_t expectedValue = (uint32_t) (expected);                      \
        uint32_t actualValue = (uint32_t) (actual);                          \
        if (expectedValue != actualValue) {                                 \
            (void) printf("FAIL %s:%d: expected %lu, got %lu\n",            \
                __FILE__, __LINE__, (unsigned long) expectedValue,           \
                (unsigned long) actualValue);                               \
            gFailures++;                                                    \
        }                                                                   \
    } while (0)

uint32_t __get_PRIMASK(void)
{
    return 0U;
}

void __disable_irq(void)
{
}

void __enable_irq(void)
{
}

void NVIC_ClearPendingIRQ(int irq)
{
    CHECK_EQ_U32(STEPPER_TIMER_INST_INT_IRQN, irq);
    gLog.nvic_clear_count++;
}

void NVIC_EnableIRQ(int irq)
{
    CHECK_EQ_U32(STEPPER_TIMER_INST_INT_IRQN, irq);
    gLog.nvic_enable_count++;
}

void DL_GPIO_clearPins(GPIO_Regs *gpio, uint32_t pins)
{
    gLog.clear_ports[gLog.clear_count] = gpio;
    gLog.clear_pins[gLog.clear_count] = pins;
    gLog.clear_count++;
}

void DL_GPIO_setPins(GPIO_Regs *gpio, uint32_t pins)
{
    gLog.set_ports[gLog.set_count] = gpio;
    gLog.set_pins[gLog.set_count] = pins;
    gLog.set_count++;
}

void DL_TimerG_stopCounter(GPTIMER_Regs *timer)
{
    CHECK_TRUE(timer == STEPPER_TIMER_INST);
    gLog.stop_count++;
}

void DL_TimerG_setLoadValue(GPTIMER_Regs *timer, uint32_t value)
{
    CHECK_TRUE(timer == STEPPER_TIMER_INST);
    gLog.load = value;
}

void DL_TimerG_setTimerCount(GPTIMER_Regs *timer, uint32_t value)
{
    CHECK_TRUE(timer == STEPPER_TIMER_INST);
    gLog.counter = value;
}

void DL_TimerG_startCounter(GPTIMER_Regs *timer)
{
    CHECK_TRUE(timer == STEPPER_TIMER_INST);
    gLog.start_count++;
}

DL_TIMER_IIDX DL_TimerG_getPendingInterrupt(GPTIMER_Regs *timer)
{
    CHECK_TRUE(timer == STEPPER_TIMER_INST);
    gLog.pending_read_count++;
    return gLog.pending_interrupt;
}

void StepperMotor_OnTimerInterrupt(void)
{
    gLog.forwarded_interrupts++;
}

static void reset_log(void)
{
    (void) memset(&gLog, 0, sizeof(gLog));
}

static void check_last_clear_is_all_off(void)
{
    CHECK_TRUE(gLog.clear_count >= 2U);
    CHECK_TRUE(gLog.clear_ports[gLog.clear_count - 2U] == GPIOA);
    CHECK_EQ_U32(GPIO_STEPPER_A_AIN1_PIN | GPIO_STEPPER_A_BIN2_PIN,
        gLog.clear_pins[gLog.clear_count - 2U]);
    CHECK_TRUE(gLog.clear_ports[gLog.clear_count - 1U] == GPIOB);
    CHECK_EQ_U32(GPIO_STEPPER_B_AIN2_PIN | GPIO_STEPPER_B_BIN1_PIN,
        gLog.clear_pins[gLog.clear_count - 1U]);
}

static void test_wave_phase_mapping_uses_break_before_make(void)
{
    static const uint32_t expected_a[] = {
        GPIO_STEPPER_A_AIN1_PIN,
        0U,
        0U,
        GPIO_STEPPER_A_BIN2_PIN,
    };
    static const uint32_t expected_b[] = {
        0U,
        GPIO_STEPPER_B_BIN1_PIN,
        GPIO_STEPPER_B_AIN2_PIN,
        0U,
    };
    uint32_t phase;

    for (phase = 0U; phase < 4U; phase++) {
        reset_log();
        StepperMotorPort_ApplyPhase((uint8_t) phase);
        check_last_clear_is_all_off();
        CHECK_EQ_U32((expected_a[phase] != 0U) +
                         (expected_b[phase] != 0U),
            gLog.set_count);
        if (expected_a[phase] != 0U) {
            CHECK_TRUE(gLog.set_ports[0] == GPIOA);
            CHECK_EQ_U32(expected_a[phase], gLog.set_pins[0]);
        }
        if (expected_b[phase] != 0U) {
            uint32_t index = (expected_a[phase] != 0U) ? 1U : 0U;
            CHECK_TRUE(gLog.set_ports[index] == GPIOB);
            CHECK_EQ_U32(expected_b[phase], gLog.set_pins[index]);
        }
    }
}

static void test_timer_and_interrupt_forwarding(void)
{
    reset_log();
    StepperMotorPort_Init();
    CHECK_EQ_U32(1U, gLog.nvic_clear_count);
    CHECK_EQ_U32(1U, gLog.nvic_enable_count);

    StepperMotorPort_TimerStart(1234U);
    CHECK_EQ_U32(1234U, gLog.load);
    CHECK_EQ_U32(1234U, gLog.counter);
    CHECK_EQ_U32(1U, gLog.start_count);
    CHECK_EQ_U32(1U, gLog.pending_read_count);
    CHECK_EQ_U32(2U, gLog.nvic_clear_count);
    CHECK_EQ_U32(80000000U, StepperMotorPort_GetTimerClockHz());

    StepperMotorPort_TimerSetPeriod(5678U);
    CHECK_EQ_U32(5678U, gLog.load);
    StepperMotorPort_TimerStop();
    CHECK_EQ_U32(2U, gLog.stop_count);
    CHECK_EQ_U32(2U, gLog.pending_read_count);
    CHECK_EQ_U32(3U, gLog.nvic_clear_count);

    gLog.pending_interrupt = DL_TIMER_IIDX_ZERO;
    TestTimer_IRQHandler();
    CHECK_EQ_U32(1U, gLog.forwarded_interrupts);
    CHECK_EQ_U32(3U, gLog.pending_read_count);
    gLog.pending_interrupt = DL_TIMER_IIDX_NO_INTERRUPT;
    TestTimer_IRQHandler();
    CHECK_EQ_U32(1U, gLog.forwarded_interrupts);
}

int main(void)
{
    test_wave_phase_mapping_uses_break_before_make();
    test_timer_and_interrupt_forwarding();

    if (gFailures == 0U) {
        (void) puts("PASS");
        return 0;
    }

    (void) printf("%u test failure(s)\n", gFailures);
    return 1;
}
