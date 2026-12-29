"""Puts order-notes.txt into the gerber zip and into fab/, after it compared the text with the files. build.py runs it.

    python scripts/order_notes.py

Exit code 1 if the text, DESIGN.md, the board file, the drill file and the job file do not agree.
"""
import collections
import json
import math
import os
import re
import sys
import tempfile
import zipfile

from ecn import BOARD, NAME

sys.path.insert(0, os.path.join(os.path.dirname(BOARD), 'tools'))
from kigen.build import SCR, inner, k10  # noqa: E402

pcb, zpath = f'{BOARD}/{NAME}.kicad_pcb', f'{BOARD}/fab/{NAME}-gerbers.zip'
notes = open(f'{BOARD}/order-notes.txt', encoding='utf-8').read()
flat = ' '.join(notes.split())
bad = []


def check(what, ok, detail=''):
    if not ok:
        bad.append(what)
    print(f'{"PASS" if ok else "FAIL"}  {what}{": " + str(detail) if detail != "" else ""}')


def near(P, x, y):
    """distance of a point to a pad outline, 0 inside"""
    inside, o = False, 99.0
    for (x1, y1), (x2, y2) in zip(P[-1:] + P[:-1], P):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
        dx, dy = x2 - x1, y2 - y1
        u = max(0, min(1, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy or 1)))
        o = min(o, math.hypot(x - x1 - u * dx, y - y1 - u * dy))
    return 0 if inside else o


check('DESIGN.md holds the same text', notes in open(f'{BOARD}/DESIGN.md', encoding='utf-8').read())
text = open(pcb, encoding='utf-8').read()
check('the board file asks for filled and capped vias', '(filling no)' not in text and '(capping no)' not in text and '(filling yes)' in text and '(capping yes)' in text)

with zipfile.ZipFile(zpath) as z:
    files = {n: z.read(n) for n in z.namelist() if not n.endswith('order-notes.txt')}
tools, count, cur = {}, {}, None
for line in files[f'{NAME}-PTH.drl'].decode().splitlines():
    if m := re.match(r'T(\d+)C([\d.]+)', line):
        tools[m[1]] = float(m[2])
    elif m := re.match(r'T(\d+)$', line):
        cur = m[1]
    elif line.startswith('X'):
        count[cur] = count.get(cur, 0) + 1
check('T1, all vias', f'Fill all {count["1"]} holes of {tools["1"]:.2f} mm (T1' in flat, count['1'])
rest = [t for t in tools if t != '1']
check('holes that stay open', len(rest) == 2 and all(f'{tools[t]:.2f} mm (T{t}, {count[t]} holes)' in flat for t in rest), [(tools[t], count[t]) for t in rest])
check('no other holes', not re.search(r'^X', files[f'{NAME}-NPTH.drl'].decode(), re.M))

job = json.loads(files[f'{NAME}-job.gbrjob'])
g = job['GeneralSpecs']
check('layers, finish, controlled impedance and thickness', f'{g["LayerNumber"]} layers' in flat and g['Finish'] == 'ENIG' and g['ImpedanceControlled'] and abs(g['BoardThickness'] - 1.6) < 0.05, g['BoardThickness'])
check('copper 35 um on every layer', all(m['Thickness'] == 0.035 for m in job['MaterialStackup'] if m['Type'] == 'Copper'))
track = min(min(d.get('MinLineWidth', 9) for d in job['DesignRules']), 9)
check('smallest track', f'Smallest track {track:.3f} mm' in flat, track)

with tempfile.TemporaryDirectory(dir=SCR) as tmp:
    k10('python3', inner(f'{os.path.dirname(BOARD)}/rk-net/route_dump.py'), inner(pcb), inner(f'{tmp}/d.json'))
    d = json.load(open(f'{tmp}/d.json'))
check('via pad and ring', {(v[3], v[4]) for v in d['vias']} == {(0.6, 0.35)} and 'Pad 0.60 mm, ring 0.125 mm' in flat)
smd = [q for q in d['pads'] if not q[7] and not q[1].startswith(('H', 'TP'))]        # without test points
hit = collections.Counter(next((q[1] for q in smd if near(q[4], x, y) < drill / 2), '') for net, x, y, dia, drill, lock in d['vias'])
del hit['']
want = f'{sum(hit.values())} of them open into solder pads'
check('holes in solder pads', want in flat and all(re.search(rf'\b{n} (under|at) {r}\b', flat) for r, n in hit.items()), dict(hit))

if not bad:
    files[f'{NAME}-order-notes.txt'] = notes.encode()
    with zipfile.ZipFile(zpath, 'w', zipfile.ZIP_DEFLATED) as z:
        for n in sorted(files):
            z.writestr(n, files[n])
    open(f'{BOARD}/fab/{NAME}-order-notes.txt', 'w', encoding='utf-8').write(notes)
    print(f'written: {NAME}-order-notes.txt in fab and in {NAME}-gerbers.zip')
sys.exit(bool(bad))
