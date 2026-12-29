/* SPDX-License-Identifier: Apache-2.0 */
/* Public half of the key that signs new programs, from PUBKEY in the Makefile. */
#ifndef KEY_H
#define KEY_H
#include <stdint.h>

#include "update_key.h"

static const uint8_t update_public_key[] = {UPDATE_KEY};
_Static_assert(sizeof update_public_key == 32u, "PUBKEY must have 64 hex digits");
#endif
