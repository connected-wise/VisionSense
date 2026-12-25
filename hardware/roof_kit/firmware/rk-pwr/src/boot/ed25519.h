/* SPDX-License-Identifier: Apache-2.0 */
/* Check of an Ed25519 signature after RFC 8032. Only public data goes in, so the run time may depend on it. */
#ifndef ED25519_H
#define ED25519_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool ed25519_verify(const uint8_t public_key[32], const uint8_t *message, size_t len, const uint8_t signature[64]);
#endif
