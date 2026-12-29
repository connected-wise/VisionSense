/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_chip_temp.h"

int32_t rk_chip_temperature(uint32_t raw, uint32_t raw_vref, uint32_t cal_vref, uint32_t cal30, uint32_t cal130)
{
    if (raw == 0u || raw_vref == 0u || cal130 <= cal30)
        return RK_CHIP_TEMP_UNKNOWN;
    const float at_3v0 = (float)raw * (float)cal_vref / (float)raw_vref;
    const float t = 30.0f + 100.0f * (at_3v0 - (float)cal30) / (float)(cal130 - cal30);
    return t > -60.0f && t < 160.0f ? (int32_t)(t * 100.0f + (t < 0.0f ? -0.5f : 0.5f)) : RK_CHIP_TEMP_UNKNOWN;
}
