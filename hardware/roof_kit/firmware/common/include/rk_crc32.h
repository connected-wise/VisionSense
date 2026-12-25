/* SPDX-License-Identifier: Apache-2.0 */
/* CRC-32 as in Ethernet and zlib. Start with crc 0 and pass the last result to continue. "123456789" gives 0xCBF43926. */
#ifndef RK_CRC32_H
#define RK_CRC32_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
uint32_t rk_crc32(uint32_t crc, const void *data, size_t len);
#ifdef __cplusplus
}
#endif
#endif
