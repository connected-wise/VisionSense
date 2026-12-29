/* SPDX-License-Identifier: Apache-2.0 */
/* Pins of U4 on RF-PWR. tests/test_pins.py compares this list with electronics/rf-pwr/rf-pwr.kicad_pcb.
   X(net, port, bit, package pin, start mode, start level, run mode, alternate function), see rk_port.h. */
#ifndef PINS_H
#define PINS_H
#define RK_HSE_HZ 24000000u
#define BOARD_ID 3u
#define RF_PIN_TABLE(X)             \
    X(FE_FLT, C, 14, 3, IN, 0, IN, 0)    \
    X(FE_PG, C, 15, 4, IN, 0, IN, 0)     \
    X(IMON_F, A, 1, 9, AN, 0, AN, 0)     \
    X(V_BAT, A, 2, 10, AN, 0, AN, 0)     \
    X(V_OUT, A, 3, 11, AN, 0, AN, 0)     \
    X(V_24, A, 4, 12, AN, 0, AN, 0)      \
    X(T_FE, B, 0, 16, AN, 0, AN, 0)      \
    X(IGN, B, 2, 18, AN, 0, AN, 0)       \
    X(LED_RUN, B, 10, 22, OUT, 1, OUT, 0) \
    X(LED_ERR, B, 11, 25, OUT, 1, OUT, 0) \
    X(CAN_STB, A, 8, 30, IN, 0, OUT, 0)  \
    X(CAN_RX, A, 11, 33, IN, 0, AF, 9)   \
    X(CAN_TX, A, 12, 34, IN, 0, AF, 9)   \
    X(OFF, B, 6, 43, IN, 0, OUT, 0)      \
    X(NC_PC13, C, 13, 2, AN, 0, AN, 0)   \
    X(NC_PA0, A, 0, 8, AN, 0, AN, 0)     \
    X(NC_PA5, A, 5, 13, AN, 0, AN, 0)    \
    X(NC_PA6, A, 6, 14, AN, 0, AN, 0)    \
    X(NC_PA7, A, 7, 15, AN, 0, AN, 0)    \
    X(NC_PB1, B, 1, 17, AN, 0, AN, 0)    \
    X(NC_PB12, B, 12, 26, AN, 0, AN, 0)  \
    X(NC_PB13, B, 13, 27, AN, 0, AN, 0)  \
    X(NC_PB14, B, 14, 28, AN, 0, AN, 0)  \
    X(NC_PB15, B, 15, 29, AN, 0, AN, 0)  \
    X(UART_TX, A, 9, 31, AN, 0, AN, 0)   \
    X(UART_RX, A, 10, 32, AN, 0, AN, 0)  \
    X(NC_PA15, A, 15, 39, AN, 0, AN, 0)  \
    X(NC_PB3, B, 3, 40, AN, 0, AN, 0)    \
    X(NC_PB4, B, 4, 41, AN, 0, AN, 0)    \
    X(NC_PB5, B, 5, 42, AN, 0, AN, 0)    \
    X(NC_PB7, B, 7, 44, AN, 0, AN, 0)    \
    X(NC_PB9, B, 9, 46, AN, 0, AN, 0)
/* Converter channels. IGN and V_24 on ADC2, T_FE on ADC3, the rest on ADC1. */
#define CH_IMON_F_ADC1 2u
#define CH_V_BAT_ADC1 3u
#define CH_V_OUT_ADC1 4u
#define CH_V_24_ADC2 17u
#define CH_IGN_ADC2 12u
#define CH_T_FE_ADC3 12u
#endif
