/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_version.h"

#include "rk_fw_info.h"

/* rk_fw_info_t has pointers, so the first words are read one by one: magic, then board, major and minor, then patch. */
static bool version(const rk_flash_t *f, uint32_t program, uint8_t *board, uint32_t *number)
{
    uint32_t w[4];

    if (f->read(f->ctx, program + RK_FW_INFO_OFFSET, w, sizeof w) != 0 || w[0] != RK_FW_MAGIC || w[2] == 0xffffffffu)
        return false; /* the last case is a copy that a loss of power has cut in the middle of the version */
    *board = (uint8_t)w[1];
    *number = (w[1] >> 8 & 0xffu) << 24 | (w[1] >> 16 & 0xffu) << 16 | (w[2] & 0xffffu);
    return true;
}

bool rk_version_older(const rk_flash_t *f, uint32_t image, uint32_t running)
{
    uint8_t board, running_board;
    uint32_t number, running_number;

    return version(f, image, &board, &number) && version(f, running, &running_board, &running_number) && board == running_board && number < running_number;
}
