/* SPDX-License-Identifier: Apache-2.0 */
/* Flash for the boot loader: both banks, everything except the loader itself. common/stm32g474/rk_flash_g4.c only writes bank 2. */
#ifndef BOOT_FLASH_H
#define BOOT_FLASH_H
#include "rk_flash.h"

const rk_flash_t *boot_flash(void);
#endif
