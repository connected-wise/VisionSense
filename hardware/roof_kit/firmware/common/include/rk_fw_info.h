/* SPDX-License-Identifier: Apache-2.0 */
/* Block at offset 0x200 of every image. tools/fw_image.py and a boot loader read it to see for which board an image is. */
#ifndef RK_FW_INFO_H
#define RK_FW_INFO_H
#include <stdint.h>

#define RK_FW_MAGIC 0x57464b52u /* the bytes R K F W */
#define RK_FW_INFO_OFFSET 0x200u

typedef struct {
    uint32_t magic;
    uint8_t board, major, minor, reserved;
    uint16_t patch, reserved2;
    uint32_t build_id;
    uint32_t schema;
    const void *image_size; /* the value of the linker symbol, not an address */
    const void *start;      /* address the image is linked for */
} rk_fw_info_t;

extern const uint8_t _image_size[];
#define RK_FW_INFO(board, major, minor, patch, build_id, schema) \
    __attribute__((section(".fw_info"), used)) const rk_fw_info_t rk_fw_info = {RK_FW_MAGIC, board, major, minor, 0, patch, 0, build_id, schema, _image_size, \
                                                                                 (const void *)RK_APP_START}
#endif
