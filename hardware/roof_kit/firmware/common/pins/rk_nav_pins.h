/* SPDX-License-Identifier: Apache-2.0 */
/* Written by common/gen_pins.py from rk-nav.kicad_pcb and its DESIGN.md. Do not edit. */
#ifndef RK_NAV_PINS_H
#define RK_NAV_PINS_H

#define RK_BOARD_ID                      1u /* board number in the protocol */
#define RK_HSE_HZ                        16000000u /* crystal */

/* Pins. RK_x_PORT and RK_x_PIN are for registers. RK_x_AF numbers are from memory: check them in the datasheet. */
/* PF0, package pin 5. 16 MHz crystal.  */
#define RK_HSE_IN_PORT                   GPIOF
#define RK_HSE_IN_PIN                    0u
/* PF1, package pin 6. 16 MHz crystal.  */
#define RK_HSE_OUT_PORT                  GPIOF
#define RK_HSE_OUT_PIN                   1u
/* PG10, package pin 7. reset.  */
#define RK_NRST_PORT                     GPIOG
#define RK_NRST_PIN                      10u
/* PA0, package pin 8. TIM2_CH1. input */
#define RK_GNSS_PPS_PORT                 GPIOA
#define RK_GNSS_PPS_PIN                  0u
#define RK_GNSS_PPS_AF                   1u /* TIM2_CH1 */
/* PA1, package pin 9. TIM2_CH2. input */
#define RK_IMU_INT1_PORT                 GPIOA
#define RK_IMU_INT1_PIN                  1u
#define RK_IMU_INT1_AF                   1u /* TIM2_CH2 */
/* PA2, package pin 10. TIM2_CH3. low, 10k pull-down */
#define RK_FSYNC_MCU_PORT                GPIOA
#define RK_FSYNC_MCU_PIN                 2u
#define RK_FSYNC_MCU_AF                  1u /* TIM2_CH3 */
/* PA3, package pin 11. TIM2_CH4. low, 10k pull-down */
#define RK_PPS_SYN_PORT                  GPIOA
#define RK_PPS_SYN_PIN                   3u
#define RK_PPS_SYN_AF                    1u /* TIM2_CH4 */
/* PA4, package pin 12. GPIO. input until 3V3A_PG is high */
#define RK_IMU_NCS_PORT                  GPIOA
#define RK_IMU_NCS_PIN                   4u
/* PA5, package pin 13. SPI1_SCK. same */
#define RK_SPI_SCK_MCU_PORT              GPIOA
#define RK_SPI_SCK_MCU_PIN               5u
#define RK_SPI_SCK_MCU_AF                5u /* SPI1_SCK */
/* PA6, package pin 14. SPI1_MISO. input */
#define RK_IMU_MISO_PORT                 GPIOA
#define RK_IMU_MISO_PIN                  6u
#define RK_IMU_MISO_AF                   5u /* SPI1_MISO */
/* PA7, package pin 15. SPI1_MOSI. input until 3V3A_PG is high */
#define RK_SPI_MOSI_MCU_PORT             GPIOA
#define RK_SPI_MOSI_MCU_PIN              7u
#define RK_SPI_MOSI_MCU_AF               5u /* SPI1_MOSI */
/* PB0, package pin 16. ADC1_IN15 or ADC3_IN12. analog */
#define RK_VIN_SENSE_PORT                GPIOB
#define RK_VIN_SENSE_PIN                 0u
#define RK_VIN_SENSE_ADC1_CH             15u
#define RK_VIN_SENSE_ADC3_CH             12u
/* PB1, package pin 17. GPIO. input */
#define RK_3V3A_PG_PORT                  GPIOB
#define RK_3V3A_PG_PIN                   1u
/* PB2, package pin 18. TIM5_CH1. input */
#define RK_IMU_INT2_MCU_PORT             GPIOB
#define RK_IMU_INT2_MCU_PIN              2u
#define RK_IMU_INT2_MCU_AF               2u /* TIM5_CH1 */
/* PB10, package pin 22. to receiver COM1. input until 3V3A_PG is high */
#define RK_USART3_TX_PORT                GPIOB
#define RK_USART3_TX_PIN                 10u
#define RK_USART3_TX_AF                  7u /* USART3_TX */
/* PB11, package pin 25. from receiver COM1. input */
#define RK_USART3_RX_PORT                GPIOB
#define RK_USART3_RX_PIN                 11u
#define RK_USART3_RX_AF                  7u /* USART3_RX */
/* PB12, package pin 26. GPIO. high */
#define RK_3V3A_EN_PORT                  GPIOB
#define RK_3V3A_EN_PIN                   12u
/* PB13, package pin 27. GPIO. high is off */
#define RK_LED_SYNC_PORT                 GPIOB
#define RK_LED_SYNC_PIN                  13u
/* PB14, package pin 28. GPIO. high is off */
#define RK_LED_FAULT_PORT                GPIOB
#define RK_LED_FAULT_PIN                 14u
/* PA9, package pin 31. USART1_TX. high */
#define RK_LINK_TX_PORT                  GPIOA
#define RK_LINK_TX_PIN                   9u
#define RK_LINK_TX_AF                    7u /* USART1_TX */
/* PA10, package pin 32. USART1_RX. input */
#define RK_LINK_RX_PORT                  GPIOA
#define RK_LINK_RX_PIN                   10u
#define RK_LINK_RX_AF                    7u /* USART1_RX */
/* PA13, package pin 37. debug.  */
#define RK_SWDIO_PORT                    GPIOA
#define RK_SWDIO_PIN                     13u
/* PA14, package pin 38. debug.  */
#define RK_SWCLK_PORT                    GPIOA
#define RK_SWCLK_PIN                     14u
/* PA15, package pin 39. I2C1_SCL. open drain */
#define RK_I2C_SCL_PORT                  GPIOA
#define RK_I2C_SCL_PIN                   15u
#define RK_I2C_SCL_AF                    4u /* I2C1_SCL */
/* PB3, package pin 40. to receiver COM2. input until 3V3A_PG is high */
#define RK_USART2_TX_PORT                GPIOB
#define RK_USART2_TX_PIN                 3u
#define RK_USART2_TX_AF                  7u /* USART2_TX */
/* PB4, package pin 41. from receiver COM2. input */
#define RK_USART2_RX_PORT                GPIOB
#define RK_USART2_RX_PIN                 4u
#define RK_USART2_RX_AF                  7u /* USART2_RX */
/* PB5, package pin 42. GPIO. open drain, released */
#define RK_GNSS_NRST_PORT                GPIOB
#define RK_GNSS_NRST_PIN                 5u
/* PB7, package pin 44. I2C1_SDA. open drain */
#define RK_I2C_SDA_PORT                  GPIOB
#define RK_I2C_SDA_PIN                   7u
#define RK_I2C_SDA_AF                    4u /* I2C1_SDA */
/* PB8, package pin 45. -. low */
#define RK_BOOT0_PORT                    GPIOB
#define RK_BOOT0_PIN                     8u
/* PB9, package pin 46. GPIO. low selects the GNSS PPS */
#define RK_PPS_SEL_PORT                  GPIOB
#define RK_PPS_SEL_PIN                   9u

/* X(name, port letter, bit, package pin, start mode, start level, run mode, alternate function).
   Modes: IN, OUT, OD, AF, AFOD, AN, SYS (left as after reset). Unused pins are analogue. */
#define RK_NAV_PIN_TABLE(X) \
    X(NC_PC13, C, 13, 2, AN, 0, AN, 0) \
    X(NC_PC14, C, 14, 3, AN, 0, AN, 0) \
    X(NC_PC15, C, 15, 4, AN, 0, AN, 0) \
    X(HSE_IN, F, 0, 5, SYS, 0, SYS, 0) \
    X(HSE_OUT, F, 1, 6, SYS, 0, SYS, 0) \
    X(NRST, G, 10, 7, SYS, 0, SYS, 0) \
    X(GNSS_PPS, A, 0, 8, IN, 0, AF, 1) \
    X(IMU_INT1, A, 1, 9, IN, 0, AF, 1) \
    X(FSYNC_MCU, A, 2, 10, OUT, 0, AF, 1) \
    X(PPS_SYN, A, 3, 11, OUT, 0, AF, 1) \
    X(IMU_NCS, A, 4, 12, IN, 1, OUT, 0) \
    X(SPI_SCK_MCU, A, 5, 13, IN, 0, AF, 5) \
    X(IMU_MISO, A, 6, 14, IN, 0, AF, 5) \
    X(SPI_MOSI_MCU, A, 7, 15, IN, 0, AF, 5) \
    X(VIN_SENSE, B, 0, 16, AN, 0, AN, 0) \
    X(3V3A_PG, B, 1, 17, IN, 0, IN, 0) \
    X(IMU_INT2_MCU, B, 2, 18, IN, 0, AF, 2) \
    X(USART3_TX, B, 10, 22, IN, 0, AF, 7) \
    X(USART3_RX, B, 11, 25, IN, 0, AF, 7) \
    X(3V3A_EN, B, 12, 26, OUT, 1, OUT, 0) \
    X(LED_SYNC, B, 13, 27, OUT, 1, OUT, 0) \
    X(LED_FAULT, B, 14, 28, OUT, 1, OUT, 0) \
    X(NC_PB15, B, 15, 29, AN, 0, AN, 0) \
    X(NC_PA8, A, 8, 30, AN, 0, AN, 0) \
    X(LINK_TX, A, 9, 31, OUT, 1, AF, 7) \
    X(LINK_RX, A, 10, 32, IN, 0, AF, 7) \
    X(NC_PA11, A, 11, 33, AN, 0, AN, 0) \
    X(NC_PA12, A, 12, 34, AN, 0, AN, 0) \
    X(SWDIO, A, 13, 37, SYS, 0, SYS, 0) \
    X(SWCLK, A, 14, 38, SYS, 0, SYS, 0) \
    X(I2C_SCL, A, 15, 39, IN, 0, AFOD, 4) \
    X(USART2_TX, B, 3, 40, IN, 0, AF, 7) \
    X(USART2_RX, B, 4, 41, IN, 0, AF, 7) \
    X(GNSS_NRST, B, 5, 42, OD, 1, OD, 0) \
    X(NC_PB6, B, 6, 43, AN, 0, AN, 0) \
    X(I2C_SDA, B, 7, 44, IN, 0, AFOD, 4) \
    X(BOOT0, B, 8, 45, SYS, 0, SYS, 0) \
    X(PPS_SEL, B, 9, 46, OUT, 0, OUT, 0)
#define RK_NAV_PIN_COUNT                 38u

/* I2C1, 400 kHz, 7 bit address. SPI1 carries the IIM-42652, at most 24 MHz (from a search excerpt), start with 10 MHz. */
#define RK_TMP102_ADDR                   0x48u /* U8, board temperature */

/* Divider: voltage at the source = voltage at the pin x ratio. VIN_FLT is the input after fuse and diode. */
#define RK_VIN_SENSE_RATIO               7.6667f /* VIN_FLT */
#define RK_HW_REV                        'A' /* revision of the board, INFO.hw_rev */
#define RK_FLASH_BYTES                   (512u * 1024u) /* STM32G474CET3: E means 512 KB */

#endif /* RK_NAV_PINS_H */
