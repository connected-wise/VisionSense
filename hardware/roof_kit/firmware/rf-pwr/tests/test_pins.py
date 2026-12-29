#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Compares src/g4/pins.h with the finished board and with the pin functions in the KiCad library."""
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE.parent / 'common'))
from gen_pins import ELEC, read_board, read_functions, read_symbols                  # noqa: E402

text = (HERE / 'src/g4/pins.h').read_text()
rows = re.findall(r'X\((\w+), ([A-G]), (\d+), (\d+), (\w+), \d, (\w+), (\d+)\)', text)
pads, value = read_board(ELEC / 'rf-pwr/rf-pwr.kicad_pcb')
names, can = read_symbols(ELEC / 'rf-pwr')['U4'], read_functions()
bad, seen = [], set()
for net, port, bit, num, start, run, af in rows:
    pin = f'P{port}{bit}'
    seen.add(num)
    if names[num].split('-')[0] != pin:
        bad.append(f'package pin {num} is {names[num]}, not {pin}')
    real = pads['U4'][num]
    if (net.startswith('NC_') and not real.startswith('unconnected-')) or (not net.startswith('NC_') and real != net):
        bad.append(f'{pin} is on net {real}, the list says {net}')
for net, unit, ch in re.findall(r'#define CH_(\w+)_(ADC\d) (\d+)u', text):
    num = next(r[3] for r in rows if r[0] == net)
    if f'{unit}_IN{ch}' not in can[(num, names[num].split('-')[0])]:
        bad.append(f'{net} is not on {unit}_IN{ch}')
for net, fn in (('CAN_RX', 'FDCAN1_RX'), ('CAN_TX', 'FDCAN1_TX')):
    num = next(r[3] for r in rows if r[0] == net)
    if fn not in can[(num, names[num].split('-')[0])]:
        bad.append(f'{net} is not {fn}')
for num, n in names.items():
    if re.match(r'P[A-G]\d', n) and num not in seen and pads['U4'][num] not in ('XTAL_I', 'XTAL_O', 'NRST', 'SWDIO', 'SWCLK', 'BOOT0'):
        bad.append(f'pin {num} {n} is missing')
if not value['Y1'].startswith('24'):
    bad.append(f'crystal is {value["Y1"]}')
print('\n'.join(bad) or f'rf-pwr: {len(rows)} pins fit the board')
sys.exit(bool(bad))
