/* SPDX-License-Identifier: Apache-2.0 */
/* The firmware asks the boot loader to stay with a crash record of kind RK_CRASH_UPDATE and this value in pc. Both images are linked with
   common/stm32g474/rk_stm32g474.ld, so the record lies at the same place directly behind the stack. tests/test_image.py checks it. */
#ifndef HANDOVER_H
#define HANDOVER_H
#define HANDOVER_STAY 0x59415453u /* the bytes S T A Y */
#define HANDOVER_CRASH_MAGIC 0x43524153u /* CRASH_MAGIC in common/stm32g474/rk_port.c */
#endif
