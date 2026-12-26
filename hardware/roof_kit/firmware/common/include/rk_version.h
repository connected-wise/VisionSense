/* SPDX-License-Identifier: Apache-2.0 */
/* Which program is the older one? Both boards and both boot loaders use this one compare, so the rule is the same everywhere: a program with
   a lower version than the one in the run slot is refused, unless service mode was on when its FW_BEGIN came. An equal version is taken.
   The way back after a failed trial and the repair of a damaged run slot never ask this question. */
#ifndef RK_VERSION_H
#define RK_VERSION_H
#include <stdbool.h>

#include "rk_flash.h"

/* image and running are the start addresses of two programs in the flash. True if both have an information block (rk_fw_info.h) for the same
   board and the version of image is lower. Without a readable block at running there is nothing to compare with, that gives false. */
bool rk_version_older(const rk_flash_t *f, uint32_t image, uint32_t running);
#endif
