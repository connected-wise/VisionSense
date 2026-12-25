"""Puts order-notes.txt of a board into its gerber zip and into fab/, after it compared the text with the files. Used by RK-NET and RK-NAV.

    python order_notes.py              for RK-NET
    python order_notes.py ../rk-nav    for RK-NAV

Run it after every build with --to out, because the build writes a new zip. Exit code 1 if text, DESIGN.md, board file, drill file and
job file do not agree.
"""
import json
import math
import os
import re
import sys
import tempfile
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from kigen.build import SCR, inner, k10  # noqa: E402

folder = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else HERE)
name = os.path.basename(folder)
pcb, zpath = f'{folder}/{name}.kicad_pcb', f'{folder}/fab/{name}-gerbers.zip'
notes = open(f'{folder}/order-notes.txt', encoding='utf-8').read()
flat = ' '.join(notes.split())
bad = 0


def check(what, ok, detail=''):
    global bad
    bad += not ok
    print(f'{"PASS" if ok else "FAIL"}  {what}{": " + str(detail) if detail != "" else ""}')


check('DESIGN.md holds the same text', notes in open(f'{folder}/DESIGN.md', encoding='utf-8').read())
text = open(pcb, encoding='utf-8').read()
check('the board file asks for filled and capped vias', '(filling yes)' in text and '(capping yes)' in text)

with zipfile.ZipFile(zpath) as z:
    files = {n: z.read(n) for n in z.namelist() if not n.endswith('order-notes.txt')}
tools, count, kind, cur, fn = {}, {}, {}, None, ''
for line in files[f'{name}-PTH.drl'].decode().splitlines():
    if line.startswith('; #@! TA.AperFunction'):
        fn = line.rsplit(',', 1)[1]
    elif m := re.match(r'T(\d+)C([\d.]+)', line):
        tools[m[1]], kind[m[1]] = float(m[2]), fn
    elif m := re.match(r'T(\d+)$', line):
        cur = m[1]
    elif line.startswith('X'):
        count[cur] = count.get(cur, 0) + 1
fill = [t for t in tools if tools[t] < 0.45]              # vias and the thermal holes of footprints
for t in fill:
    check(f'T{t}, {count[t]} holes of {tools[t]:.2f} mm, {kind[t]}', f'{count[t]} holes of {tools[t]:.2f} mm (T{t}' in flat)
rest = [t for t in tools if t not in fill]
sizes = [f'{tools[t]:.2f}' for t in rest]
check('no via among the holes that stay open', not any(kind[t] == 'ViaDrill' for t in rest))
check('holes that stay open', f'T{rest[0]} to T{rest[-1]} ({", ".join(sizes[:-1])} and {sizes[-1]} mm)' in flat, sizes)

job = json.loads(files[f'{name}-job.gbrjob'])
g = job['GeneralSpecs']
check('layers, finish, controlled impedance and thickness', f'{g["LayerNumber"]} layers' in flat and g['Finish'] == 'ENIG' and g['ImpedanceControlled'] and abs(g['BoardThickness'] - 1.6) < 0.05, g['BoardThickness'])
cu = [m['Thickness'] for m in job['MaterialStackup'] if m['Type'] == 'Copper']
check('copper 35 um outside, 15 um inside', cu[0] == cu[-1] == 0.035 and all(abs(c - 0.015) < 0.0005 for c in cu[1:-1]), cu)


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


with tempfile.TemporaryDirectory(dir=SCR) as tmp:
    k10('python3', inner(f'{HERE}/route_dump.py'), inner(pcb), inner(f'{tmp}/d.json'))
    d = json.load(open(f'{tmp}/d.json'))
smd = [q for q in d['pads'] if not q[7] and not q[1].startswith(('H', 'TP', 'FID'))]        # without cover strips and test points
hit = [(k, q[1]) for k, (net, x, y, dia, drill, lock) in enumerate(d['vias']) for q in smd if near(q[4], x, y) < drill / 2]
nv, parts = len({h[0] for h in hit}), len({h[1] for h in hit})
want = f'{nv} of the vias open into solder pads of {parts} parts'
check('holes in solder pads', want in flat, want)

if not bad:
    files[f'{name}-order-notes.txt'] = notes.encode()
    with zipfile.ZipFile(zpath, 'w', zipfile.ZIP_DEFLATED) as z:
        for n in sorted(files):
            z.writestr(n, files[n])
    open(f'{folder}/fab/{name}-order-notes.txt', 'w', encoding='utf-8').write(notes)
    print(f'written: {name}-order-notes.txt in fab and in {name}-gerbers.zip')
sys.exit(bool(bad))
