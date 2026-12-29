#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Signs a program for the update and packs the file for the first programming.

  image.py sign PROGRAM.bin --key KEY.pem                     writes PROGRAM.bin.sig: 64 bytes, Ed25519 over the SHA-256 of the image
  image.py sign PROGRAM.bin --development                     the same with the development key
  image.py factory LOADER.bin PROGRAM.bin OUT.bin --key ...   boot loader, program and its trailer, for address 0x08000000
  image.py new-key KEY.pem                                    makes a key and prints PUBKEY for make
  image.py public KEY.pem                                     prints PUBKEY of a key

A program and a boot loader hold the public key that they accept. sign and factory refuse a file with another key than the one that signs,
because a board with it could not be updated any more, or would take programs that anybody has signed.

Everybody who has this file knows the development key. It is for the desk only: make RELEASE=1 refuses it. The tool for RK-NAV uses the same
key and the same signature file."""
import argparse
import hashlib
import os
import struct
import sys
import zlib
from pathlib import Path

from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

BOARD_PWR = 2
RUN, SLOT, IMAGE_MAX, LOADER_MAX = 0x08008000, 112 * 1024, 110 * 1024, 32 * 1024     # as in src/boot/slots.h
TRAILER = struct.Struct('<4I32s64sI')


def development_key():
    return Ed25519PrivateKey.from_private_bytes(hashlib.sha256(b'roof kit development key, not a secret').digest())


def load_key(path):
    key = serialization.load_pem_private_key(Path(path).read_bytes(), None)
    if not isinstance(key, Ed25519PrivateKey):
        sys.exit('not an Ed25519 key')
    return key


def public(key):
    return key.public_key().public_bytes_raw().hex()


def check(image, board=BOARD_PWR):
    if not 1024 <= len(image) <= IMAGE_MAX:
        sys.exit(f'the program has {len(image)} bytes, 1024 to {IMAGE_MAX} are allowed')
    magic, got, major, minor, _, patch, _, build, _, size, start = struct.unpack_from('<IBBBBHHIIII', image, 0x200)
    if magic != 0x57464B52 or got != board:
        sys.exit('not a program for RK-PWR')
    if start != RUN or size != len(image):
        sys.exit(f'start {start:#x} and size {size} do not fit: build it with APP_OFFSET=0x8000')
    return f'{major}.{minor}.{patch}, build {build:08x}, {size} bytes'


def check_key(data, key, what):
    if key.public_key().public_bytes_raw() not in data:
        sys.exit(f'{what} does not hold the public key of this signature. Build both images with PUBKEY={public(key)}')


def sign(image, key):
    return key.sign(hashlib.sha256(image).digest())


def trailer(image, signature, board=BOARD_PWR):
    body = TRAILER.pack(0x54464B52, board, len(image), zlib.crc32(image), hashlib.sha256(image).digest(), signature, 0)
    return body + struct.pack('<I', zlib.crc32(body))


def factory(loader, image, signature, board=BOARD_PWR):
    if len(loader) > LOADER_MAX:
        sys.exit('the boot loader is too large')
    return loader.ljust(LOADER_MAX, b'\xff') + image.ljust(IMAGE_MAX, b'\xff') + trailer(image, signature, board)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='what', required=True)
    for name in ('sign', 'factory'):
        s = sub.add_parser(name)
        if name == 'factory':
            s.add_argument('loader', type=Path)
        s.add_argument('program', type=Path)
        if name == 'factory':
            s.add_argument('out', type=Path)
        g = s.add_mutually_exclusive_group(required=True)
        g.add_argument('--key')
        g.add_argument('--development', action='store_true')
    sub.add_parser('new-key').add_argument('file')
    sub.add_parser('public').add_argument('file')
    a = p.parse_args()

    if a.what == 'new-key':
        key = Ed25519PrivateKey.generate()
        with os.fdopen(os.open(a.file, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), 'wb') as f:
            f.write(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
        print(public(key))
        return
    if a.what == 'public':
        print(public(load_key(a.file)))
        return
    key = development_key() if a.development else load_key(a.key)
    image = a.program.read_bytes()
    print(check(image))
    check_key(image, key, a.program)
    if a.what == 'sign':
        Path(f'{a.program}.sig').write_bytes(sign(image, key))
    else:
        loader = a.loader.read_bytes()
        check_key(loader, key, a.loader)
        a.out.write_bytes(factory(loader, image, sign(image, key)))


if __name__ == '__main__':
    main()
