#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""test_release.py BUILD: the steps for boards that leave the desk, for RK-PWR and RK-NAV. Builds with the development key and then with an own
key in the same folder. After that no file for a board may have the public development key in it, and the tools must refuse files that do not
belong together. BUILD/release is made and removed again."""
import shutil
import subprocess
import sys
from pathlib import Path

BOARD = Path(__file__).resolve().parents[1]
NAV = BOARD.parent / 'rk-nav'
sys.path.insert(0, str(BOARD / 'tools'))
import image                                                                          # noqa: E402

work = Path(sys.argv[1]).resolve() / 'release'
DEV = image.development_key().public_key().public_bytes_raw()


def run(*command, good=True):
    r = subprocess.run([str(c) for c in command], capture_output=True, text=True)
    text = r.stdout + r.stderr
    assert (r.returncode == 0) == good, (command, r.returncode, text[-2000:])
    return text


def make(board, *args, good=True):
    return run('make', '-s', '-C', board, f'BUILD={work}', *args, good=good)


def tool(*args, good=True):
    return run(sys.executable, '-B', BOARD / 'tools/image.py', *args, good=good)


def files(where):
    return {p.name: p.read_bytes() for p in where.glob('rk-*') if p.suffix in ('.bin', '.sig')}


def test():
    pem, own = work / 'own.pem', work / 'own'
    public = tool('new-key', pem).strip()
    key = bytes.fromhex(public)
    make(BOARD, 'images')
    make(NAV, 'factory')
    old = files(work)
    assert DEV in old['rk-pwr-factory.bin'] and DEV in old['rk-nav-factory.bin'] and 'rk-pwr.bin.sig' in old
    shutil.copytree(work, own, ignore=shutil.ignore_patterns('own', '*.o', '*.d', '*.elf'))
    print('     development key: both factory files are made')

    for board, goal in ((BOARD, 'images'), (NAV, 'factory')):
        for wrong in (DEV.hex(), DEV.hex().upper()):
            assert 'key' in make(board, goal, 'RELEASE=1', f'PUBKEY={wrong}', good=False)
        assert '64 hex digits' in make(board, goal, 'RELEASE=1', f'PUBKEY={public[:-2]}', good=False)
    print('     RELEASE=1 refuses the development key and a key that is too short')

    text = make(BOARD, 'images', 'RELEASE=1', f'PUBKEY={public}')
    make(NAV, 'factory', 'RELEASE=1', f'PUBKEY={public}')
    new = files(work)
    assert [n for n, d in new.items() if DEV in d] == [], 'the development key is in a file for a board'
    assert 'rk-pwr-factory.bin' not in new and 'rk-pwr.bin.sig' not in new, 'files of the older build are left'
    assert 'image.py factory' in text, 'the build says what is missing'
    assert all(key in new[n] for n in ('rk-pwr.bin', 'rk-pwr-loader.bin', 'rk-nav-boot.bin', 'rk-nav-factory.bin'))
    print('     own key in the same folder: nothing of the development key is left')

    program, loader, out = work / 'rk-pwr.bin', work / 'rk-pwr-loader.bin', work / 'rk-pwr-factory.bin'
    for bad in ((own / 'rk-pwr-loader.bin', program, '--key', pem), (loader, own / 'rk-pwr.bin', '--key', pem), (loader, program, '--development')):
        assert 'public key' in tool('factory', *bad[:2], out, *bad[2:], good=False) and not out.exists()
    assert 'public key' in tool('sign', own / 'rk-pwr.bin', '--key', pem, good=False)
    assert 'public key' in tool('sign', program, '--development', good=False)
    print('     sign and factory refuse files with another key')

    tool('sign', program, '--key', pem)
    tool('factory', loader, program, out, '--key', pem)
    data = out.read_bytes()
    assert DEV not in data and data.count(key) == 2 and len(program.with_suffix('.bin.sig').read_bytes()) == 64
    run(sys.executable, '-B', NAV / 'tools/sign_image.py', work / 'rk-nav.bin', '--key', pem)
    print('     signed and packed with the own key')


shutil.rmtree(work, ignore_errors=True)
work.mkdir(parents=True)
try:
    test()
finally:
    shutil.rmtree(work, ignore_errors=True)
print('PASS test_release')
