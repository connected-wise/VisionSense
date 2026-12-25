/* SPDX-License-Identifier: Apache-2.0 */
/* Temperature sensor in the STM32G474, for both boards. Addresses and conditions come from stm32g4xx_ll_adc.h in the public HAL driver of
   the maker: TEMPSENSOR_CAL1_TEMP 30, TEMPSENSOR_CAL2_TEMP 130, TEMPSENSOR_CAL_VREFANALOG 3000. */
#ifndef RK_CHIP_TEMP_H
#define RK_CHIP_TEMP_H
#include <stdint.h>

/* 12 bit counts that the maker has written into every chip, all at 3.0 V. */
#define RK_CAL_VREF_ADDR 0x1fff75aau
#define RK_CAL_TEMP30_ADDR 0x1fff75a8u
#define RK_CAL_TEMP130_ADDR 0x1fff75cau
#define RK_CHIP_TEMP_UNKNOWN INT32_MAX

/* 0.01 C from the counts of the sensor and of the internal reference. RK_CHIP_TEMP_UNKNOWN if a value is impossible. */
int32_t rk_chip_temperature(uint32_t raw, uint32_t raw_vref, uint32_t cal_vref, uint32_t cal30, uint32_t cal130);
#endif
