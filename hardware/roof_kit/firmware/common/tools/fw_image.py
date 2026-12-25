#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Checks a firmware image and writes NAME.json with the values that FW_BEGIN and FW_END need: fw_image.py NAME.bin"""
import hashlib
import json
import struct
import sys
import zlib
from pathlib import Path

INFO = '<IBBBBHHIIII'                                                                # rk_fw_info_t of include/rk_fw_info.h
SLOT = 224 * 1024


def read_image(path):
    data = Path(path).read_bytes()
    magic, board, major, minor, _, patch, _, build, schema, size, start = struct.unpack_from(INFO, data, 0x200)
    stack, reset = struct.unpack_from('<II', data)
    if magic != 0x57464B52:
        raise SystemExit(f'{path}: no information block at 0x200')
    if size != len(data) or size > SLOT:
        raise SystemExit(f'{path}: the block says {size} bytes, the file has {len(data)}, the slot takes {SLOT}')
    if not (reset & 1 and start <= reset < start + size and 0x20000000 < stack <= 0x20018000):
        raise SystemExit(f'{path}: bad vector table, stack {stack:#x}, start {reset:#x}')
    return {'board': board, 'version': f'{major}.{minor}.{patch}', 'build_id': f'{build:08x}', 'schema': f'{schema:08x}', 'start': f'{start:#010x}',
            'image_size': size, 'crc32': f'{zlib.crc32(data):08x}', 'sha256': hashlib.sha256(data).hexdigest()}


if __name__ == '__main__':
    info = read_image(sys.argv[1])
    Path(sys.argv[1]).with_suffix('.json').write_text(json.dumps(info, indent=1) + '\n')
    print(' '.join(f'{k}={v}' for k, v in info.items()))
