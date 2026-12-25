/* SPDX-License-Identifier: Apache-2.0 */
/* Check of an Ed25519 signature, RFC 8032. Works on public data only, so it does not need constant time. */
#ifndef ED25519_H
#define ED25519_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ED25519_MESSAGE_MAX 64u
bool ed25519_verify(const uint8_t key[32], const uint8_t *message, size_t len, const uint8_t signature[64]);
#endif
