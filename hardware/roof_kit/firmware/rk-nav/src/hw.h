/* SPDX-License-Identifier: Apache-2.0 */
/* Registers of the STM32G474 for RK-NAV. Register and bit names come from the CMSIS device header. Marked with MEM: values from memory
   that no document on the build machine confirms. They must be compared with RM0440 before the first start. */
#ifndef HW_H
#define HW_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu.h"
#include "pulse.h"

/* hw_timer.c: TIM2 runs through 32 bits at 170 MHz. */
void hw_timer_init(void);
uint64_t hw_timer_tick(void); /* 64 bits, 0 at hw_timer_init. Must be called at least every 12 s */
void hw_timer_compare(unsigned channel, pulse_order_t order); /* interrupts off */
void hw_timer_pps_capture(bool on);
void hw_timer_imu_capture(bool on);
/* main.c, called from the interrupt */
void hw_on_pps(uint64_t tick);
void hw_on_imu_edge(uint64_t tick, uint32_t missed);
void hw_on_compare(unsigned channel);

/* hw_spi.c: SPI1 with DMA1 channels 3 and 4 */
void hw_spi_init(void);
bool hw_spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len);
bool hw_spi_burst(uint8_t reg);
void hw_on_burst(const uint8_t *data, bool good); /* main.c */

/* hw_uart.c: port 0 is COM1 of the receiver on USART3, port 1 is COM2 on USART2. DMA1 channels 5 to 8 */
void hw_uart_init(uint32_t baud);
bool hw_uart_send(unsigned port, const uint8_t *data, size_t len);
size_t hw_uart_read(unsigned port, uint8_t *data, size_t cap);
void hw_uart_baud(unsigned port, uint32_t baud);

/* hw_analog.c: ADC1 and the temperature sensor on I2C1 */
bool hw_analog_init(void);
typedef struct {
    uint16_t input, reference, chip; /* 12 bit steps */
    uint16_t cal_reference, cal30, cal130;
} hw_analog_t;
bool hw_analog_read(hw_analog_t *a);
void hw_i2c_init(void);
bool hw_i2c_read_register(uint8_t address, uint8_t reg, uint8_t *data, size_t len);
#endif
