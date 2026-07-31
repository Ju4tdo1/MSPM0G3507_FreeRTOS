/*
 * Copyright (c) 2023, Texas Instruments Incorporated - http://www.ti.com
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 *  ============ ti_msp_dl_config.h =============
 *  Configured MSPM0 DriverLib module declarations
 *
 *  DO NOT EDIT - This file is generated for the MSPM0G350X
 *  by the SysConfig tool.
 */
#ifndef ti_msp_dl_config_h
#define ti_msp_dl_config_h

#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

#if defined(__ti_version__) || defined(__TI_COMPILER_VERSION__)
#define SYSCONFIG_WEAK __attribute__((weak))
#elif defined(__IAR_SYSTEMS_ICC__)
#define SYSCONFIG_WEAK __weak
#elif defined(__GNUC__)
#define SYSCONFIG_WEAK __attribute__((weak))
#endif

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 *  ======== SYSCFG_DL_init ========
 *  Perform all required MSP DL initialization
 *
 *  This function should be called once at a point before any use of
 *  MSP DL.
 */


/* clang-format off */

#define POWER_STARTUP_DELAY                                                (16)


#define GPIO_HFXT_PORT                                                     GPIOA
#define GPIO_HFXIN_PIN                                             DL_GPIO_PIN_5
#define GPIO_HFXIN_IOMUX                                         (IOMUX_PINCM10)
#define GPIO_HFXOUT_PIN                                            DL_GPIO_PIN_6
#define GPIO_HFXOUT_IOMUX                                        (IOMUX_PINCM11)
#define CPUCLK_FREQ                                                     80000000



/* Defines for motor_PWM */
#define motor_PWM_INST                                                     TIMA0
#define motor_PWM_INST_IRQHandler                               TIMA0_IRQHandler
#define motor_PWM_INST_INT_IRQN                                 (TIMA0_INT_IRQn)
#define motor_PWM_INST_CLK_FREQ                                         10000000
/* GPIO defines for channel 0 */
#define GPIO_motor_PWM_C0_PORT                                             GPIOA
#define GPIO_motor_PWM_C0_PIN                                      DL_GPIO_PIN_8
#define GPIO_motor_PWM_C0_IOMUX                                  (IOMUX_PINCM19)
#define GPIO_motor_PWM_C0_IOMUX_FUNC                 IOMUX_PINCM19_PF_TIMA0_CCP0
#define GPIO_motor_PWM_C0_IDX                                DL_TIMER_CC_0_INDEX
/* GPIO defines for channel 1 */
#define GPIO_motor_PWM_C1_PORT                                             GPIOB
#define GPIO_motor_PWM_C1_PIN                                     DL_GPIO_PIN_12
#define GPIO_motor_PWM_C1_IOMUX                                  (IOMUX_PINCM29)
#define GPIO_motor_PWM_C1_IOMUX_FUNC                 IOMUX_PINCM29_PF_TIMA0_CCP1
#define GPIO_motor_PWM_C1_IDX                                DL_TIMER_CC_1_INDEX



/* Defines for TIM_delay_us */
#define TIM_delay_us_INST                                                (TIMA1)
#define TIM_delay_us_INST_IRQHandler                            TIMA1_IRQHandler
#define TIM_delay_us_INST_INT_IRQN                              (TIMA1_INT_IRQn)
#define TIM_delay_us_INST_LOAD_VALUE                                        (0U)
/* Defines for TIM_delay_ms */
#define TIM_delay_ms_INST                                                (TIMG0)
#define TIM_delay_ms_INST_IRQHandler                            TIMG0_IRQHandler
#define TIM_delay_ms_INST_INT_IRQN                              (TIMG0_INT_IRQn)
#define TIM_delay_ms_INST_LOAD_VALUE                                        (1U)
/* Defines for STEPPER_TIMER */
#define STEPPER_TIMER_INST                                              (TIMG12)
#define STEPPER_TIMER_INST_IRQHandler                          TIMG12_IRQHandler
#define STEPPER_TIMER_INST_INT_IRQN                            (TIMG12_INT_IRQn)
#define STEPPER_TIMER_INST_LOAD_VALUE                                 (1599999U)



/* Defines for UART_DEBUG */
#define UART_DEBUG_INST                                                    UART0
#define UART_DEBUG_INST_FREQUENCY                                       10000000
#define UART_DEBUG_INST_IRQHandler                              UART0_IRQHandler
#define UART_DEBUG_INST_INT_IRQN                                  UART0_INT_IRQn
#define GPIO_UART_DEBUG_RX_PORT                                            GPIOA
#define GPIO_UART_DEBUG_TX_PORT                                            GPIOA
#define GPIO_UART_DEBUG_RX_PIN                                    DL_GPIO_PIN_11
#define GPIO_UART_DEBUG_TX_PIN                                    DL_GPIO_PIN_10
#define GPIO_UART_DEBUG_IOMUX_RX                                 (IOMUX_PINCM22)
#define GPIO_UART_DEBUG_IOMUX_TX                                 (IOMUX_PINCM21)
#define GPIO_UART_DEBUG_IOMUX_RX_FUNC                  IOMUX_PINCM22_PF_UART0_RX
#define GPIO_UART_DEBUG_IOMUX_TX_FUNC                  IOMUX_PINCM21_PF_UART0_TX
#define UART_DEBUG_BAUD_RATE                                            (115200)
#define UART_DEBUG_IBRD_10_MHZ_115200_BAUD                                   (5)
#define UART_DEBUG_FBRD_10_MHZ_115200_BAUD                                  (27)
/* Defines for UART_JYIMU */
#define UART_JYIMU_INST                                                    UART1
#define UART_JYIMU_INST_FREQUENCY                                       40000000
#define UART_JYIMU_INST_IRQHandler                              UART1_IRQHandler
#define UART_JYIMU_INST_INT_IRQN                                  UART1_INT_IRQn
#define GPIO_UART_JYIMU_RX_PORT                                            GPIOA
#define GPIO_UART_JYIMU_TX_PORT                                            GPIOA
#define GPIO_UART_JYIMU_RX_PIN                                    DL_GPIO_PIN_18
#define GPIO_UART_JYIMU_TX_PIN                                    DL_GPIO_PIN_17
#define GPIO_UART_JYIMU_IOMUX_RX                                 (IOMUX_PINCM40)
#define GPIO_UART_JYIMU_IOMUX_TX                                 (IOMUX_PINCM39)
#define GPIO_UART_JYIMU_IOMUX_RX_FUNC                  IOMUX_PINCM40_PF_UART1_RX
#define GPIO_UART_JYIMU_IOMUX_TX_FUNC                  IOMUX_PINCM39_PF_UART1_TX
#define UART_JYIMU_BAUD_RATE                                            (115200)
#define UART_JYIMU_IBRD_40_MHZ_115200_BAUD                                  (21)
#define UART_JYIMU_FBRD_40_MHZ_115200_BAUD                                  (45)
/* Defines for UART_MOTOR */
#define UART_MOTOR_INST                                                    UART3
#define UART_MOTOR_INST_FREQUENCY                                       80000000
#define UART_MOTOR_INST_IRQHandler                              UART3_IRQHandler
#define UART_MOTOR_INST_INT_IRQN                                  UART3_INT_IRQn
#define GPIO_UART_MOTOR_RX_PORT                                            GPIOA
#define GPIO_UART_MOTOR_TX_PORT                                            GPIOA
#define GPIO_UART_MOTOR_RX_PIN                                    DL_GPIO_PIN_13
#define GPIO_UART_MOTOR_TX_PIN                                    DL_GPIO_PIN_26
#define GPIO_UART_MOTOR_IOMUX_RX                                 (IOMUX_PINCM35)
#define GPIO_UART_MOTOR_IOMUX_TX                                 (IOMUX_PINCM59)
#define GPIO_UART_MOTOR_IOMUX_RX_FUNC                  IOMUX_PINCM35_PF_UART3_RX
#define GPIO_UART_MOTOR_IOMUX_TX_FUNC                  IOMUX_PINCM59_PF_UART3_TX
#define UART_MOTOR_BAUD_RATE                                              (9600)
#define UART_MOTOR_IBRD_80_MHZ_9600_BAUD                                   (520)
#define UART_MOTOR_FBRD_80_MHZ_9600_BAUD                                    (53)




/* Defines for SPI_LCD */
#define SPI_LCD_INST                                                       SPI1
#define SPI_LCD_INST_IRQHandler                                 SPI1_IRQHandler
#define SPI_LCD_INST_INT_IRQN                                     SPI1_INT_IRQn
#define GPIO_SPI_LCD_PICO_PORT                                            GPIOB
#define GPIO_SPI_LCD_PICO_PIN                                     DL_GPIO_PIN_8
#define GPIO_SPI_LCD_IOMUX_PICO                                 (IOMUX_PINCM25)
#define GPIO_SPI_LCD_IOMUX_PICO_FUNC                 IOMUX_PINCM25_PF_SPI1_PICO
/* GPIO configuration for SPI_LCD */
#define GPIO_SPI_LCD_SCLK_PORT                                            GPIOB
#define GPIO_SPI_LCD_SCLK_PIN                                     DL_GPIO_PIN_9
#define GPIO_SPI_LCD_IOMUX_SCLK                                 (IOMUX_PINCM26)
#define GPIO_SPI_LCD_IOMUX_SCLK_FUNC                 IOMUX_PINCM26_PF_SPI1_SCLK



/* Defines for ADC_VOLTAGE */
#define ADC_VOLTAGE_INST                                                    ADC1
#define ADC_VOLTAGE_INST_IRQHandler                              ADC1_IRQHandler
#define ADC_VOLTAGE_INST_INT_IRQN                                (ADC1_INT_IRQn)
#define ADC_VOLTAGE_ADCMEM_ADC_CH0                            DL_ADC12_MEM_IDX_0
#define ADC_VOLTAGE_ADCMEM_ADC_CH0_REF           DL_ADC12_REFERENCE_VOLTAGE_VDDA
#define ADC_VOLTAGE_ADCMEM_ADC_CH0_REF_VOLTAGE_V                                     3.3
#define GPIO_ADC_VOLTAGE_C0_PORT                                           GPIOA
#define GPIO_ADC_VOLTAGE_C0_PIN                                   DL_GPIO_PIN_15



/* Defines for DMA_CH0 */
#define DMA_CH0_CHAN_ID                                                      (0)
#define ADC_VOLTAGE_INST_DMA_TRIGGER                  (DMA_ADC1_EVT_GEN_BD_TRIG)


/* Port definition for Pin Group LED */
#define LED_PORT                                                         (GPIOB)

/* Defines for B22: GPIOB.22 with pinCMx 50 on package pin 21 */
#define LED_B22_PIN                                             (DL_GPIO_PIN_22)
#define LED_B22_IOMUX                                            (IOMUX_PINCM50)
/* Defines for KEY3: GPIOB.23 with pinCMx 51 on package pin 22 */
#define KEY_KEY3_PORT                                                    (GPIOB)
#define KEY_KEY3_PIN                                            (DL_GPIO_PIN_23)
#define KEY_KEY3_IOMUX                                           (IOMUX_PINCM51)
/* Defines for KEY2: GPIOA.29 with pinCMx 4 on package pin 36 */
#define KEY_KEY2_PORT                                                    (GPIOA)
#define KEY_KEY2_PIN                                            (DL_GPIO_PIN_29)
#define KEY_KEY2_IOMUX                                            (IOMUX_PINCM4)
/* Defines for KEY4: GPIOA.7 with pinCMx 14 on package pin 49 */
#define KEY_KEY4_PORT                                                    (GPIOA)
#define KEY_KEY4_PIN                                             (DL_GPIO_PIN_7)
#define KEY_KEY4_IOMUX                                           (IOMUX_PINCM14)
/* Defines for KEY1: GPIOA.30 with pinCMx 5 on package pin 37 */
#define KEY_KEY1_PORT                                                    (GPIOA)
#define KEY_KEY1_PIN                                            (DL_GPIO_PIN_30)
#define KEY_KEY1_IOMUX                                            (IOMUX_PINCM5)
/* Defines for Left_0: GPIOB.19 with pinCMx 45 on package pin 16 */
#define motor_Left_0_PORT                                                (GPIOB)
#define motor_Left_0_PIN                                        (DL_GPIO_PIN_19)
#define motor_Left_0_IOMUX                                       (IOMUX_PINCM45)
/* Defines for Left_1: GPIOB.17 with pinCMx 43 on package pin 14 */
#define motor_Left_1_PORT                                                (GPIOB)
#define motor_Left_1_PIN                                        (DL_GPIO_PIN_17)
#define motor_Left_1_IOMUX                                       (IOMUX_PINCM43)
/* Defines for Right_0: GPIOA.27 with pinCMx 60 on package pin 31 */
#define motor_Right_0_PORT                                               (GPIOA)
#define motor_Right_0_PIN                                       (DL_GPIO_PIN_27)
#define motor_Right_0_IOMUX                                      (IOMUX_PINCM60)
/* Defines for Right_1: GPIOA.25 with pinCMx 55 on package pin 26 */
#define motor_Right_1_PORT                                               (GPIOA)
#define motor_Right_1_PIN                                       (DL_GPIO_PIN_25)
#define motor_Right_1_IOMUX                                      (IOMUX_PINCM55)
/* Port definition for Pin Group GPIO_Encoder_L */
#define GPIO_Encoder_L_PORT                                              (GPIOB)

/* Defines for Left_A: GPIOB.25 with pinCMx 56 on package pin 27 */
// pins affected by this interrupt request:["Left_A","Left_B"]
#define GPIO_Encoder_L_INT_IRQN                                 (GPIOB_INT_IRQn)
#define GPIO_Encoder_L_INT_IIDX                 (DL_INTERRUPT_GROUP1_IIDX_GPIOB)
#define GPIO_Encoder_L_Left_A_IIDX                          (DL_GPIO_IIDX_DIO25)
#define GPIO_Encoder_L_Left_A_PIN                               (DL_GPIO_PIN_25)
#define GPIO_Encoder_L_Left_A_IOMUX                              (IOMUX_PINCM56)
/* Defines for Left_B: GPIOB.20 with pinCMx 48 on package pin 19 */
#define GPIO_Encoder_L_Left_B_IIDX                          (DL_GPIO_IIDX_DIO20)
#define GPIO_Encoder_L_Left_B_PIN                               (DL_GPIO_PIN_20)
#define GPIO_Encoder_L_Left_B_IOMUX                              (IOMUX_PINCM48)
/* Port definition for Pin Group GPIO_Encoder_R */
#define GPIO_Encoder_R_PORT                                              (GPIOA)

/* Defines for Right_A: GPIOA.16 with pinCMx 38 on package pin 9 */
// pins affected by this interrupt request:["Right_A","Right_B"]
#define GPIO_Encoder_R_INT_IRQN                                 (GPIOA_INT_IRQn)
#define GPIO_Encoder_R_INT_IIDX                 (DL_INTERRUPT_GROUP1_IIDX_GPIOA)
#define GPIO_Encoder_R_Right_A_IIDX                         (DL_GPIO_IIDX_DIO16)
#define GPIO_Encoder_R_Right_A_PIN                              (DL_GPIO_PIN_16)
#define GPIO_Encoder_R_Right_A_IOMUX                             (IOMUX_PINCM38)
/* Defines for Right_B: GPIOA.14 with pinCMx 36 on package pin 7 */
#define GPIO_Encoder_R_Right_B_IIDX                         (DL_GPIO_IIDX_DIO14)
#define GPIO_Encoder_R_Right_B_PIN                              (DL_GPIO_PIN_14)
#define GPIO_Encoder_R_Right_B_IOMUX                             (IOMUX_PINCM36)
/* Port definition for Pin Group Gray_Address */
#define Gray_Address_PORT                                                (GPIOB)

/* Defines for PIN_0: GPIOB.0 with pinCMx 12 on package pin 47 */
#define Gray_Address_PIN_0_PIN                                   (DL_GPIO_PIN_0)
#define Gray_Address_PIN_0_IOMUX                                 (IOMUX_PINCM12)
/* Defines for PIN_1: GPIOB.1 with pinCMx 13 on package pin 48 */
#define Gray_Address_PIN_1_PIN                                   (DL_GPIO_PIN_1)
#define Gray_Address_PIN_1_IOMUX                                 (IOMUX_PINCM13)
/* Defines for PIN_2: GPIOB.2 with pinCMx 15 on package pin 50 */
#define Gray_Address_PIN_2_PIN                                   (DL_GPIO_PIN_2)
#define Gray_Address_PIN_2_IOMUX                                 (IOMUX_PINCM15)
/* Port definition for Pin Group LCD */
#define LCD_PORT                                                         (GPIOB)

/* Defines for RES: GPIOB.10 with pinCMx 27 on package pin 62 */
#define LCD_RES_PIN                                             (DL_GPIO_PIN_10)
#define LCD_RES_IOMUX                                            (IOMUX_PINCM27)
/* Defines for DC: GPIOB.11 with pinCMx 28 on package pin 63 */
#define LCD_DC_PIN                                              (DL_GPIO_PIN_11)
#define LCD_DC_IOMUX                                             (IOMUX_PINCM28)
/* Defines for CS: GPIOB.14 with pinCMx 31 on package pin 2 */
#define LCD_CS_PIN                                              (DL_GPIO_PIN_14)
#define LCD_CS_IOMUX                                             (IOMUX_PINCM31)
/* Defines for BLK: GPIOB.26 with pinCMx 57 on package pin 28 */
#define LCD_BLK_PIN                                             (DL_GPIO_PIN_26)
#define LCD_BLK_IOMUX                                            (IOMUX_PINCM57)
/* Port definition for Pin Group GPIO_STEPPER_A */
#define GPIO_STEPPER_A_PORT                                              (GPIOA)

/* Defines for AIN1: GPIOA.31 with pinCMx 6 on package pin 39 */
#define GPIO_STEPPER_A_AIN1_PIN                                 (DL_GPIO_PIN_31)
#define GPIO_STEPPER_A_AIN1_IOMUX                                 (IOMUX_PINCM6)
/* Defines for BIN2: GPIOA.2 with pinCMx 7 on package pin 42 */
#define GPIO_STEPPER_A_BIN2_PIN                                  (DL_GPIO_PIN_2)
#define GPIO_STEPPER_A_BIN2_IOMUX                                 (IOMUX_PINCM7)
/* Port definition for Pin Group GPIO_STEPPER_B */
#define GPIO_STEPPER_B_PORT                                              (GPIOB)

/* Defines for AIN2: GPIOB.5 with pinCMx 18 on package pin 53 */
#define GPIO_STEPPER_B_AIN2_PIN                                  (DL_GPIO_PIN_5)
#define GPIO_STEPPER_B_AIN2_IOMUX                                (IOMUX_PINCM18)
/* Defines for BIN1: GPIOB.7 with pinCMx 24 on package pin 59 */
#define GPIO_STEPPER_B_BIN1_PIN                                  (DL_GPIO_PIN_7)
#define GPIO_STEPPER_B_BIN1_IOMUX                                (IOMUX_PINCM24)

/* clang-format on */

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);
void SYSCFG_DL_motor_PWM_init(void);
void SYSCFG_DL_TIM_delay_us_init(void);
void SYSCFG_DL_TIM_delay_ms_init(void);
void SYSCFG_DL_STEPPER_TIMER_init(void);
void SYSCFG_DL_UART_DEBUG_init(void);
void SYSCFG_DL_UART_JYIMU_init(void);
void SYSCFG_DL_UART_MOTOR_init(void);
void SYSCFG_DL_SPI_LCD_init(void);
void SYSCFG_DL_ADC_VOLTAGE_init(void);
void SYSCFG_DL_DMA_init(void);


bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
