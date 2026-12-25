#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The pin generator must stop when a document and a board disagree. Works on changed copies of the board folders, never on the originals."""
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
ELECTRONICS = HERE.parents[1] / 'electronics'


def copy_boards(to):
    for board in ('rk-pwr', 'rk-nav'):
        (to / board).mkdir()
        for f in (ELECTRONICS / board).iterdir():
            if f.suffix in ('.md', '.kicad_pcb', '.kicad_sch'):
                shutil.copy(f, to / board / f.name)
        (to / board / 'fab').mkdir()
        shutil.copy(ELECTRONICS / board / 'fab' / f'{board}-bom.csv', to / board / 'fab')


def run(folder, out):
    r = subprocess.run([sys.executable, HERE / 'gen_pins.py', '--electronics', folder, '--out', out], capture_output=True, text=True,
                       env=os.environ | {'PYTHONDONTWRITEBYTECODE': '1'})
    return r.returncode, r.stdout + r.stderr


def change(path, old, new):
    text = path.read_text()
    changed, n = re.subn(old, new, text, count=1)
    if n != 1 or changed == text:
        raise SystemExit(f'the test does not fit any more: {old} not found in {path.name}')
    path.write_text(changed)
    return text


CASES = [
    ('a document names another net for a pin', 'rk-pwr/DESIGN.md', r'(\|[^|\n]*PB6[^|\n]*\|[^\n]*)EN_MAIN', r'\1EN_OTHER'),
    ('the board has a type with another memory size', 'rk-nav/rk-nav.kicad_pcb', r'STM32G474CET([36])', r'STM32G474CBT\1'),
    ('the BOM orders another type than the board shows', 'rk-nav/fab/rk-nav-bom.csv', r'(STM32G474CET[36]),STM32G474CET[36]', r'\1,STM32G474CBT6'),
    ('the document has no revision letter', 'rk-pwr/DESIGN.md', r'\| Revision \| [A-Z],', '| Revision | 2,'),
    ('two nets are swapped on the board', 'rk-pwr/rk-pwr.kicad_pcb', None, ('MUX_S1', 'MUX_S2')),
    ('two nets are swapped on the board', 'rk-nav/rk-nav.kicad_pcb', None, ('FSYNC_MCU', 'PPS_SYN')),
]


def swap(path, a, b):
    text = path.read_text()
    n = len(re.findall(rf'"/?(?:[^"]*/)?{a}"', text))
    if n == 0:
        raise SystemExit(f'the test does not fit any more: net {a} not found in {path.name}')
    new = re.sub(rf'("(?:[^"]*/)?)({a}|{b})(")', lambda m: m[1] + (b if m[2] == a else a) + m[3], text)
    path.write_text(new)
    return text


def main():
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        boards, out = tmp / 'electronics', tmp / 'out'
        boards.mkdir()
        out.mkdir()
        copy_boards(boards)
        code, text = run(boards, out)
        if code != 0:
            raise SystemExit(f'the unchanged copy fails:\n{text}')
        print('PASS unchanged copy accepted')
        for what, file, pattern, new in CASES:
            path = boards / file
            before = change(path, pattern, new) if pattern else swap(path, *new)
            code, text = run(boards, out)
            path.write_text(before)
            if code == 0:
                raise SystemExit(f'FAIL {file}: {what}, and the generator did not see it')
            first = next(row for row in text.splitlines() if row.startswith('ERROR'))
            print(f'PASS {file}: {what} -> {first.strip()[:150]}')


if __name__ == '__main__':
    main()
