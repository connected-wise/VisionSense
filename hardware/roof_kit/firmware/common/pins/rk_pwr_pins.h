/* SPDX-License-Identifier: Apache-2.0 */
/* Written by common/gen_pins.py from rk-pwr.kicad_pcb and its DESIGN.md. Do not edit. */
#ifndef RK_PWR_PINS_H
#define RK_PWR_PINS_H

#define RK_BOARD_ID                      2u /* board number in the protocol */
#define RK_HSE_HZ                        24000000u /* crystal */

/* Pins. RK_x_PORT and RK_x_PIN are for registers. RK_x_AF numbers are from memory: check them in the datasheet. */
/* PC13, package pin 2. EXTI. Expander interrupt, active low */
#define RK_EXP_INT_PORT                  GPIOC
#define RK_EXP_INT_PIN                   13u
/* PC14, package pin 3. GPIO input. LTC4364 fault, active low */
#define RK_FE_FLT_PORT                   GPIOC
#define RK_FE_FLT_PIN                    14u
/* PC15, package pin 4. GPIO input. High while the 24.7 V cut acts */
#define RK_OVP_PORT                      GPIOC
#define RK_OVP_PIN                       15u
/* PF0, package pin 5. HSE. 24 MHz */
#define RK_XTAL_I_PORT                   GPIOF
#define RK_XTAL_I_PIN                    0u
/* PF1, package pin 6. HSE. 24 MHz */
#define RK_XTAL_O_PORT                   GPIOF
#define RK_XTAL_O_PIN                    1u
/* PG10, package pin 7. SWD. J13 */
#define RK_NRST_PORT                     GPIOG
#define RK_NRST_PIN                      10u
/* PA0, package pin 8. ADC. Current monitors, multiplexer U31 */
#define RK_MUX_A_PORT                    GPIOA
#define RK_MUX_A_PIN                     0u
#define RK_MUX_A_ADC1_CH                 1u
#define RK_MUX_A_ADC2_CH                 1u
/* PA1, package pin 9. ADC. Current monitors, multiplexer U32 */
#define RK_MUX_B_PORT                    GPIOA
#define RK_MUX_B_PIN                     1u
#define RK_MUX_B_ADC1_CH                 2u
#define RK_MUX_B_ADC2_CH                 2u
/* PA2, package pin 10. ADC. Battery, x 31 */
#define RK_V_BAT_PORT                    GPIOA
#define RK_V_BAT_PIN                     2u
#define RK_V_BAT_ADC1_CH                 3u
/* PA3, package pin 11. ADC. Protected battery, x 16 */
#define RK_V_PROT_PORT                   GPIOA
#define RK_V_PROT_PIN                    3u
#define RK_V_PROT_ADC1_CH                4u
/* PA4, package pin 12. ADC. Main bus, x 11 */
#define RK_V_23_PORT                     GPIOA
#define RK_V_23_PIN                      4u
#define RK_V_23_ADC2_CH                  17u
/* PA5, package pin 13. ADC. Camera bus, x 5.7 */
#define RK_V_12_PORT                     GPIOA
#define RK_V_12_PIN                      5u
#define RK_V_12_ADC2_CH                  13u
/* PA6, package pin 14. ADC. Thermistors, 10k at 25 deg C, B 3435, 10k to +3V3S */
#define RK_T_A_PORT                      GPIOA
#define RK_T_A_PIN                       6u
#define RK_T_A_ADC2_CH                   3u
/* PA7, package pin 15. ADC. Thermistors, 10k at 25 deg C, B 3435, 10k to +3V3S */
#define RK_T_B_PORT                      GPIOA
#define RK_T_B_PIN                       7u
#define RK_T_B_ADC2_CH                   4u
/* PB0, package pin 16. ADC. Thermistors, 10k at 25 deg C, B 3435, 10k to +3V3S */
#define RK_T_FE_PORT                     GPIOB
#define RK_T_FE_PIN                      0u
#define RK_T_FE_ADC1_CH                  15u
#define RK_T_FE_ADC3_CH                  12u
/* PB1, package pin 17. ADC. Stop loop, sections 3.9 and 3.10 */
#define RK_STOP_STATE_PORT               GPIOB
#define RK_STOP_STATE_PIN                1u
#define RK_STOP_STATE_ADC1_CH            12u
#define RK_STOP_STATE_ADC3_CH            1u
/* PB2, package pin 18. ADC. Ignition. 0.05 V per volt through RK-CAB, 0.25 V per volt direct */
#define RK_IGN_ADC_PORT                  GPIOB
#define RK_IGN_ADC_PIN                   2u
#define RK_IGN_ADC_ADC2_CH               12u
/* PB10, package pin 22. TIM2_CH3. Fan tachometers */
#define RK_TACH1_PORT                    GPIOB
#define RK_TACH1_PIN                     10u
#define RK_TACH1_AF                      1u /* TIM2_CH3 */
/* PB11, package pin 25. GPIO. High allows "motion permitted" */
#define RK_SUP_OK_PORT                   GPIOB
#define RK_SUP_OK_PIN                    11u
/* PB12, package pin 26. GPIO. Multiplexer channel */
#define RK_MUX_S0_PORT                   GPIOB
#define RK_MUX_S0_PIN                    12u
/* PB13, package pin 27, net SYNC_BD at the pin. TIM1_CH1N. 260 kHz, 50 % duty, complementary */
#define RK_SYNC_B_PORT                   GPIOB
#define RK_SYNC_B_PIN                    13u
#define RK_SYNC_B_AF                     6u /* TIM1_CH1N */
/* PB14, package pin 28. GPIO. Multiplexer channel */
#define RK_MUX_S1_PORT                   GPIOB
#define RK_MUX_S1_PIN                    14u
/* PB15, package pin 29. GPIO. Multiplexer channel */
#define RK_MUX_S2_PORT                   GPIOB
#define RK_MUX_S2_PIN                    15u
/* PA8, package pin 30, net SYNC_AD at the pin. TIM1_CH1. 260 kHz, 50 % duty, complementary */
#define RK_SYNC_A_PORT                   GPIOA
#define RK_SYNC_A_PIN                    8u
#define RK_SYNC_A_AF                     6u /* TIM1_CH1 */
/* PA9, package pin 31. USART1. Service UART to the module */
#define RK_UART_TX_PORT                  GPIOA
#define RK_UART_TX_PIN                   9u
#define RK_UART_TX_AF                    7u /* USART1_TX */
/* PA10, package pin 32. USART1. Service UART to the module */
#define RK_UART_RX_PORT                  GPIOA
#define RK_UART_RX_PIN                   10u
#define RK_UART_RX_AF                    7u /* USART1_RX */
/* PA11, package pin 33. FDCAN1. Service CAN FD */
#define RK_CAN_RX_PORT                   GPIOA
#define RK_CAN_RX_PIN                    11u
#define RK_CAN_RX_AF                     9u /* FDCAN1_RX */
/* PA12, package pin 34. FDCAN1. Service CAN FD */
#define RK_CAN_TX_PORT                   GPIOA
#define RK_CAN_TX_PIN                    12u
#define RK_CAN_TX_AF                     9u /* FDCAN1_TX */
/* PA13, package pin 37. SWD. J13 */
#define RK_SWDIO_PORT                    GPIOA
#define RK_SWDIO_PIN                     13u
/* PA14, package pin 38. SWD. J13 */
#define RK_SWCLK_PORT                    GPIOA
#define RK_SWCLK_PIN                     14u
/* PA15, package pin 39. I2C1. Expanders, 400 kHz */
#define RK_SCL_PORT                      GPIOA
#define RK_SCL_PIN                       15u
#define RK_SCL_AF                        4u /* I2C1_SCL */
/* PB3, package pin 40. TIM2_CH2. Fan tachometers */
#define RK_TACH0_PORT                    GPIOB
#define RK_TACH0_PIN                     3u
#define RK_TACH0_AF                      1u /* TIM2_CH2 */
/* PB4, package pin 41. TIM3_CH1. Fan PWM, inverted by Q21 and Q22 */
#define RK_PWM0_PORT                     GPIOB
#define RK_PWM0_PIN                      4u
#define RK_PWM0_AF                       2u /* TIM3_CH1 */
/* PB5, package pin 42. TIM3_CH2. Fan PWM, inverted by Q21 and Q22 */
#define RK_PWM1_PORT                     GPIOB
#define RK_PWM1_PIN                      5u
#define RK_PWM1_AF                       2u /* TIM3_CH2 */
/* PB6, package pin 43. GPIO. High runs the converters. Held 1 s after it goes low */
#define RK_EN_MAIN_PORT                  GPIOB
#define RK_EN_MAIN_PIN                   6u
/* PB7, package pin 44. I2C1. Expanders, 400 kHz */
#define RK_SDA_PORT                      GPIOB
#define RK_SDA_PIN                       7u
#define RK_SDA_AF                        4u /* I2C1_SDA */
/* PB8, package pin 45. -. 10k to ground */
#define RK_BOOT0_PORT                    GPIOB
#define RK_BOOT0_PIN                     8u
/* PB9, package pin 46. GPIO input. Power request, wake-up source. High when J11 pin 7 is open and JP4 is closed */
#define RK_PWR_EN_PORT                   GPIOB
#define RK_PWR_EN_PIN                    9u

/* X(name, port letter, bit, package pin, start mode, start level, run mode, alternate function).
   Modes: IN, OUT, OD, AF, AFOD, AN, SYS (left as after reset). Unused pins are analogue. */
#define RK_PWR_PIN_TABLE(X) \
    X(EXP_INT, C, 13, 2, IN, 0, IN, 0) \
    X(FE_FLT, C, 14, 3, IN, 0, IN, 0) \
    X(OVP, C, 15, 4, IN, 0, IN, 0) \
    X(XTAL_I, F, 0, 5, SYS, 0, SYS, 0) \
    X(XTAL_O, F, 1, 6, SYS, 0, SYS, 0) \
    X(NRST, G, 10, 7, SYS, 0, SYS, 0) \
    X(MUX_A, A, 0, 8, AN, 0, AN, 0) \
    X(MUX_B, A, 1, 9, AN, 0, AN, 0) \
    X(V_BAT, A, 2, 10, AN, 0, AN, 0) \
    X(V_PROT, A, 3, 11, AN, 0, AN, 0) \
    X(V_23, A, 4, 12, AN, 0, AN, 0) \
    X(V_12, A, 5, 13, AN, 0, AN, 0) \
    X(T_A, A, 6, 14, AN, 0, AN, 0) \
    X(T_B, A, 7, 15, AN, 0, AN, 0) \
    X(T_FE, B, 0, 16, AN, 0, AN, 0) \
    X(STOP_STATE, B, 1, 17, AN, 0, AN, 0) \
    X(IGN_ADC, B, 2, 18, AN, 0, AN, 0) \
    X(TACH1, B, 10, 22, IN, 0, AF, 1) \
    X(SUP_OK, B, 11, 25, OUT, 0, OUT, 0) \
    X(MUX_S0, B, 12, 26, OUT, 0, OUT, 0) \
    X(SYNC_B, B, 13, 27, OUT, 0, AF, 6) \
    X(MUX_S1, B, 14, 28, OUT, 0, OUT, 0) \
    X(MUX_S2, B, 15, 29, OUT, 0, OUT, 0) \
    X(SYNC_A, A, 8, 30, OUT, 0, AF, 6) \
    X(UART_TX, A, 9, 31, IN, 0, AF, 7) \
    X(UART_RX, A, 10, 32, IN, 0, AF, 7) \
    X(CAN_RX, A, 11, 33, IN, 0, AF, 9) \
    X(CAN_TX, A, 12, 34, IN, 0, AF, 9) \
    X(SWDIO, A, 13, 37, SYS, 0, SYS, 0) \
    X(SWCLK, A, 14, 38, SYS, 0, SYS, 0) \
    X(SCL, A, 15, 39, IN, 0, AFOD, 4) \
    X(TACH0, B, 3, 40, IN, 0, AF, 1) \
    X(PWM0, B, 4, 41, OUT, 0, AF, 2) \
    X(PWM1, B, 5, 42, OUT, 0, AF, 2) \
    X(EN_MAIN, B, 6, 43, OUT, 0, OUT, 0) \
    X(SDA, B, 7, 44, IN, 0, AFOD, 4) \
    X(BOOT0, B, 8, 45, SYS, 0, SYS, 0) \
    X(PWR_EN, B, 9, 46, IN, 0, IN, 0)
#define RK_PWR_PIN_COUNT                 38u

/* I2C1, 400 kHz, 7 bit addresses. Bit n of the 16 bit parts: 0 to 7 is P0.0 to P0.7, 8 to 15 is P1.0 to P1.7. */
#define RK_OUTEXP_ADDR                   0x20u /* U28, PCAL6416A, enables */
#define RK_INEXP_ADDR                    0x21u /* U29, PCAL6416A, fault flags */
#define RK_SYSEXP_ADDR                   0x22u /* U30, TCA9534, system signals */
/* U28, PCAL6416A, enables */
#define RK_OUTEXP_EN_LID0                (1u << 0) /* P0.0 */
#define RK_OUTEXP_EN_LID1                (1u << 1) /* P0.1 */
#define RK_OUTEXP_EN_LID2                (1u << 2) /* P0.2 */
#define RK_OUTEXP_EN_RAD0                (1u << 3) /* P0.3 */
#define RK_OUTEXP_EN_RAD1                (1u << 4) /* P0.4 */
#define RK_OUTEXP_EN_RAD2                (1u << 5) /* P0.5 */
#define RK_OUTEXP_EN_RAD3                (1u << 6) /* P0.6 */
#define RK_OUTEXP_EN_RAD4                (1u << 7) /* P0.7 */
#define RK_OUTEXP_EN_CAM0                (1u << 8) /* P1.0 */
#define RK_OUTEXP_EN_CAM1                (1u << 9) /* P1.1 */
#define RK_OUTEXP_EN_FAN0                (1u << 10) /* P1.2 */
#define RK_OUTEXP_EN_FAN1                (1u << 11) /* P1.3 */
#define RK_OUTEXP_CAR_OFF                (1u << 12) /* P1.4, low turns the carrier on */
#define RK_OUTEXP_LED_RUN                (1u << 13) /* P1.5, low is on */
#define RK_OUTEXP_LED_ERR                (1u << 14) /* P1.6, low is on */
/* U29, PCAL6416A, fault flags */
#define RK_INEXP_FLT_LID0                (1u << 0) /* P0.0, active low */
#define RK_INEXP_FLT_LID1                (1u << 1) /* P0.1, active low */
#define RK_INEXP_FLT_LID2                (1u << 2) /* P0.2, active low */
#define RK_INEXP_FLT_RAD0                (1u << 3) /* P0.3, active low */
#define RK_INEXP_FLT_RAD1                (1u << 4) /* P0.4, active low */
#define RK_INEXP_FLT_RAD2                (1u << 5) /* P0.5, active low */
#define RK_INEXP_FLT_RAD3                (1u << 6) /* P0.6, active low */
#define RK_INEXP_FLT_RAD4                (1u << 7) /* P0.7, active low */
#define RK_INEXP_FLT_CAM0                (1u << 8) /* P1.0, active low */
#define RK_INEXP_FLT_CAM1                (1u << 9) /* P1.1, active low */
#define RK_INEXP_FLT_FAN0                (1u << 10) /* P1.2, active low */
#define RK_INEXP_FLT_FAN1                (1u << 11) /* P1.3, active low */
#define RK_INEXP_VST_FLT                 (1u << 12) /* P1.4, active low */
#define RK_INEXP_CAR_PG                  (1u << 13) /* P1.5 */
#define RK_INEXP_PG_12V                  (1u << 14) /* P1.6 */
/* U30, TCA9534, system signals */
#define RK_SYSEXP_FE_PG                  (1u << 0) /* P0, input */
#define RK_SYSEXP_VST_EN                 (1u << 1) /* P1, output, low turns the cabin supply off */
#define RK_SYSEXP_CAN_STB                (1u << 2) /* P2, output, low for normal mode */
#define RK_SYSEXP_LOOP_DRV               (1u << 3) /* P3, output, high feeds the stop loop */
#define RK_SYSEXP_OFF_12V                (1u << 4) /* P4, output, high turns the 12 V bus off */
#define RK_SYSEXP_PG_A                   (1u << 5) /* P5, input */
#define RK_SYSEXP_PG_B                   (1u << 6) /* P6, inputs */
#define RK_SYSEXP_STOP_DROP              (1u << 7) /* P7, leave as input unless JP3 is open */
#define RK_OUTEXP_ALL_OFF                (RK_OUTEXP_CAR_OFF | RK_OUTEXP_LED_RUN | RK_OUTEXP_LED_ERR) /* every output off, carrier off, LEDs off */
#define RK_INEXP_PULLUPS                 0x1fffu /* inputs that need the internal pull-up: P0.0 to P1.4 */
#define RK_SYSEXP_OUTPUTS                (RK_SYSEXP_VST_EN | RK_SYSEXP_CAN_STB | RK_SYSEXP_LOOP_DRV | RK_SYSEXP_OFF_12V) /* STOP_DROP stays an input unless JP3 is open */

/* Current monitors behind the TMUX1208 multiplexers. Scale in microvolt per milliampere, from the fitted resistors. */
/* X(name, multiplexer 0 = MUX_A 1 = MUX_B, channel, microvolt per milliampere) */
#define RK_PWR_MUX_TABLE(X) \
    X(IMON_LID0, 0, 0, 1174.2f) \
    X(IMON_LID1, 0, 1, 1174.2f) \
    X(IMON_LID2, 0, 2, 1174.2f) \
    X(IMON_RAD0, 0, 3, 2356.2f) \
    X(IMON_RAD1, 0, 4, 2356.2f) \
    X(IMON_RAD2, 0, 5, 2356.2f) \
    X(IMON_RAD3, 0, 6, 2356.2f) \
    X(IMON_RAD4, 0, 7, 2356.2f) \
    X(IMON_CAM0, 1, 0, 926.3f) \
    X(IMON_CAM1, 1, 1, 926.3f) \
    X(IMON_FAN0, 1, 2, 2356.2f) \
    X(IMON_FAN1, 1, 3, 2356.2f) \
    X(IMON_CAR, 1, 4, 100.0f) \
    X(IMON_A, 1, 5, 300.0f) \
    X(IMON_B, 1, 6, 300.0f) \
    X(IMON_BAT, 1, 7, 37.5f)

/* Dividers: voltage at the source = voltage at the pin x ratio. */
#define RK_V_BAT_RATIO                   31.0000f /* VBAT_RAW */
#define RK_V_PROT_RATIO                  16.0000f /* VPROT */
#define RK_V_23_RATIO                    11.0000f /* +23V5 */
#define RK_V_12_RATIO                    5.7000f /* +12V */
#define RK_STOP_STATE_RATIO              5.5455f /* ESTOP_RET, J11 pin 6 */
#define RK_IGN_ADC_RATIO                 4.0000f /* IGN_SENSE at J11 pin 8, wired directly */
#define RK_NTC_R25                       10000.0f /* ohm at 25 deg C, TH1 to TH3 */
#define RK_NTC_B                         3435.0f
#define RK_NTC_PULLUP                    10000.0f /* ohm to +3V3S */
#define RK_HW_REV                        'B' /* revision of the board, INFO.hw_rev */
#define RK_FLASH_BYTES                   (512u * 1024u) /* STM32G474CET6: E means 512 KB */

#endif /* RK_PWR_PINS_H */
