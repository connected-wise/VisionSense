/* SPDX-License-Identifier: Apache-2.0 */
/* Flash for the boot loader: like rk_flash_g4, but it also writes the RUN slot in the first bank. The boot loader itself is out of reach. */
#ifndef BOOT_FLASH_H
#define BOOT_FLASH_H
#include "rk_flash.h"
const rk_flash_t *boot_flash(void);
#endif
