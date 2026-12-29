#!/usr/bin/env python3
"""The order notes, DESIGN.md section 8.2 and the fabrication files must say the same.

usage: check_order_notes.py <folder with the gerber and drill files>
"""
import json
import os
import re
import sys

import config as c

fab = sys.argv[1]
notes = open(os.path.join(c.BOARD_DIR, 'scripts', 'order-notes.txt'), encoding='utf-8').read()
design = open(os.path.join(c.BOARD_DIR, 'DESIGN.md'), encoding='utf-8').read()
assert notes in design, 'DESIGN.md section 8.2 does not hold the text of order-notes.txt'

tools, n, cur = {}, {}, None
for line in open(os.path.join(fab, 'rk-car-PTH.drl'), encoding='latin-1'):
    m = re.match(r'T(\d+)C([\d.]+)', line)
    if m:
        tools[m.group(1)] = float(m.group(2))
    elif re.match(r'T\d+\s*$', line):
        cur = line.strip()[1:]
    elif line.startswith('X') and cur in tools:
        n[tools[cur]] = n.get(tools[cur], 0) + 1
assert min(n) == c.DRILL_NEW, n
for size, count in ((0.2, n[0.2]), (0.3, n[0.3])):
    assert f'{count} holes of {size:.2f} mm' in notes, (size, count)
job = json.load(open(os.path.join(fab, 'rk-car-job.gbrjob'), encoding='utf-8'))
g = job['GeneralSpecs']
assert g['Finish'] == 'ENIG' and g['ImpedanceControlled'] and g['LayerNumber'] == 10 and abs(g['BoardThickness'] - c.THICKNESS[1]) < 1e-6, g
size = [round(g['Size'][k] - .05) for k in 'XY']                    # the job file adds the width of the outline
assert f'Board: {size[0]} x {size[1]} mm' in notes, g['Size']
cu = {m['Name']: m['Thickness'] for m in job['MaterialStackup'] if m['Type'] == 'Copper'}
assert {k: v for k, v in cu.items() if v != 0.018} == {'F.Cu': 0.035, 'B.Cu': 0.035}, cu
print(f'order notes, DESIGN.md, drill file and job file agree: {n[0.2]} holes of 0.20 mm, {n[0.3]} of 0.30 mm, smallest tool {min(n)} mm, job file {g}')
