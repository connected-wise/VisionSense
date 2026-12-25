#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Signs a firmware image for the update over the link: Ed25519 over the SHA-256 of the image, as FW_BEGIN in protocol.yaml wants it.

  sign_image.py image.bin --key key.pem      writes image.bin.sig with 64 bytes
  sign_image.py image.bin --development      the same with the public development key
  sign_image.py --new-key key.pem            makes a key, prints the PUBKEY value for the boot loader
  sign_image.py --public key.pem             prints the PUBKEY value of a key

The development key is known to everybody who reads this file. It is only for work on the desk: a boot loader built with RELEASE=1 refuses it.
"""
import argparse
import hashlib
import os
import struct
import sys

from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

DEVELOPMENT = Ed25519PrivateKey.from_private_bytes(hashlib.sha256(b"roof kit development key, not a secret").digest())
MAX_IMAGE = 222 * 1024


def load(path):
    with open(path, "rb") as f:
        key = serialization.load_pem_private_key(f.read(), None)
    if not isinstance(key, Ed25519PrivateKey):
        sys.exit("not an Ed25519 key")
    return key


def check(image):
    """The same checks as in boot/boot.c, so a wrong file is found here."""
    if len(image) < 1024 or len(image) > MAX_IMAGE:
        sys.exit(f"the image has {len(image)} bytes, allowed are 1024 to {MAX_IMAGE}")
    magic, board, major, minor, _, patch, _, build, schema, size, start = struct.unpack_from("<IBBBBHHIIII", image, 0x200)
    if magic != 0x57464B52:
        sys.exit("no information block at 0x200")
    if start != 0x08008000:
        sys.exit(f"linked for {start:#x}, an update must be linked for 0x08008000")
    if size != len(image):
        sys.exit("the size in the information block is not the size of the file")
    return f"board {board}, version {major}.{minor}.{patch}, build {build:08x}, schema {schema:08x}, {size} bytes"


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("image", nargs="?")
    p.add_argument("--key")
    p.add_argument("--development", action="store_true")
    p.add_argument("--new-key")
    p.add_argument("--public")
    a = p.parse_args()
    if a.new_key:
        key = Ed25519PrivateKey.generate()
        fd = os.open(a.new_key, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, "wb") as f:
            f.write(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
        print(key.public_key().public_bytes_raw().hex())
        return
    if a.public:
        print(load(a.public).public_key().public_bytes_raw().hex())
        return
    if not a.image or bool(a.key) == a.development:
        p.error("give an image, and either --key or --development")
    key = DEVELOPMENT if a.development else load(a.key)
    with open(a.image, "rb") as f:
        image = f.read()
    print(check(image))
    with open(a.image + ".sig", "wb") as f:
        f.write(key.sign(hashlib.sha256(image).digest()))


if __name__ == "__main__":
    main()
