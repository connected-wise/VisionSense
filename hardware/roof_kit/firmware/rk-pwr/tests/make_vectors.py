#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Writes tests/vectors.h: the public half of the development key and signed test programs for test_update.c. make_vectors.py --check only
compares. The programs hold no code, only an information block and pseudo random numbers. image() in test_update.c makes the same bytes."""
import hashlib
import struct
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'tools'))
import image as tool                                                                 # noqa: E402

PROGRAMS = {1: 5000, 2: 6504, 3: 4100}                                               # version: bytes


def program(version, size, start=0x08008000):
    x, out = version, bytearray()
    while len(out) < size:
        x = (x * 1103515245 + 12345) & 0xFFFFFFFF
        out.append(x >> 16 & 255)
    struct.pack_into('<II', out, 0, 0x20002000, start + 0x321)
    struct.pack_into('<IBBBBHHIIII', out, 0x200, 0x57464B52, 2, 0, version, 0, 0, 0, version, 0, size, start)
    return bytes(out[:size])


def array(data):
    return '{' + ', '.join(f'0x{b:02x}' for b in data) + '}'


def main():
    key = tool.development_key()
    text = ['/* SPDX-License-Identifier: Apache-2.0 */', '/* Written by tests/make_vectors.py. */', '#ifndef VECTORS_H', '#define VECTORS_H', '#include <stdint.h>', '',
            f'static const uint8_t test_public_key[32] __attribute__((unused)) = {array(key.public_key().public_bytes_raw())};',
            'static const struct {', '    uint32_t size;', '    uint8_t sha256[32], signature[64];', '} test_program[4] __attribute__((unused)) = {', '    {0},']
    for version, size in PROGRAMS.items():
        p = program(version, size)
        text.append(f'    {{{size}, {array(hashlib.sha256(p).digest())},\n     {array(tool.sign(p, key))}}},')
    p = program(2, 6504, 0x08000000)
    text += ['};', '/* Version 2 again, linked for another address. */',
             f'static const uint8_t test_wrong_sha256[32] __attribute__((unused)) = {array(hashlib.sha256(p).digest())};',
             f'static const uint8_t test_wrong_signature[64] __attribute__((unused)) = {array(tool.sign(p, key))};', '#endif', '']
    out, text = HERE / 'vectors.h', '\n'.join(text)
    if '--check' in sys.argv:
        sys.exit(0 if out.read_text() == text else 'tests/vectors.h is not up to date')
    out.write_text(text)


if __name__ == '__main__':
    main()
