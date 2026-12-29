#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Writes tests/vectors.h: signatures made with the Python package cryptography, to compare boot/ed25519.c and src/sha256.c with it.
The images are made from a simple number sequence, so test_boot.c can build the same ones. Run it only when the test images change."""
import hashlib
import os
import random
import struct
import sys

from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, "..", "tools"))
from sign_image import DEVELOPMENT  # noqa: E402

ORDER = 2**252 + 27742317777372353535851937790883648493


def image(seed, size, board=1, start=0x08008000, version=(0, 0, 0)):
    """Must do the same as make_image() in test_boot.c."""
    x, out = seed, bytearray()
    while len(out) < size:
        x = (x * 1664525 + 1013904223) & 0xFFFFFFFF
        out += struct.pack("<I", x)
    out = out[:size]
    struct.pack_into("<II", out, 0, 0x20002000, start + 0x401)
    struct.pack_into("<IIIIIII", out, 0x200, 0x57464B52, board | version[0] << 8 | version[1] << 16, version[2], 0, 0, size, start)
    return bytes(out)


def c(data):
    return "{" + ", ".join(f"0x{b:02x}" for b in data) + "}"


def main():
    rng = random.Random(1)
    lines = ["/* SPDX-License-Identifier: Apache-2.0 */", "/* Written by tests/make_vectors.py. Do not edit. */", "#ifndef VECTORS_H", "#define VECTORS_H", "#include <stdint.h>", ""]
    lines.append(f"static const uint8_t test_key[32] = {c(DEVELOPMENT.public_key().public_bytes_raw())};")
    lines.append("typedef struct {\n    uint32_t seed, size, board, start, version, patch;\n    uint8_t sha256[32], signature[64];\n} image_vector_t;")
    lines.append("static const image_vector_t images[] = {")
    for seed, size, board, start, version in ((1, 30000, 1, 0x08008000, (0, 0, 0)), (2, 34567, 1, 0x08008000, (0, 0, 0)), (3, 9001, 1, 0x08008000, (0, 0, 0)),
                                              (4, 20480, 2, 0x08008000, (0, 0, 0)), (5, 20480, 1, 0x08000000, (0, 0, 0)), (6, 227328, 1, 0x08008000, (0, 0, 0)),
                                              (7, 5000, 1, 0x08008000, (0, 0, 0)), (8, 12000, 1, 0x08008000, (0, 2, 0)), (9, 17000, 1, 0x08008000, (0, 1, 65535))):
        h = hashlib.sha256(image(seed, size, board, start, version)).digest()
        lines.append(f"    {{{seed}, {size}, {board}, 0x{start:08x}, 0x{version[0] << 8 | version[1] << 16:08x}, {version[2]}, {c(h)}, {c(DEVELOPMENT.sign(h))}}},")
    lines.append("};")
    lines.append("typedef struct {\n    uint8_t good, len;\n    uint8_t key[32], signature[64], message[64], sha256[32];\n} ed_vector_t;")
    lines.append("static const ed_vector_t ed_vectors[] = {")
    for i in range(48):
        key = Ed25519PrivateKey.from_private_bytes(rng.randbytes(32))
        pub = bytearray(key.public_key().public_bytes_raw())
        msg = rng.randbytes(rng.choice([1, 32, 47, 48, 55, 56, 63, 64]))
        digest = hashlib.sha256(msg).digest()
        sig, good = bytearray(key.sign(msg)), 1
        if i % 6 == 1:
            sig[rng.randrange(32)] ^= 1 << rng.randrange(8)
        elif i % 6 == 2:
            sig[32 + rng.randrange(32)] ^= 1 << rng.randrange(8)
        elif i % 6 == 3:
            pub[rng.randrange(32)] ^= 1 << rng.randrange(8)
        elif i % 6 == 4:  # the same signature with s + order must be refused, RFC 8032 5.1.7
            sig[32:] = (int.from_bytes(sig[32:], "little") + ORDER).to_bytes(32, "little")
        good = 1 if i % 6 in (0, 5) else 0
        lines.append(f"    {{{good}, {len(msg)}, {c(pub)}, {c(sig)}, {c(msg)}, {c(digest)}}},")
    lines += ["};", "#endif", ""]
    with open(os.path.join(here, "vectors.h"), "w") as f:
        f.write("\n".join(lines))


main()
