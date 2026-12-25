"""Puts order-notes.txt into the gerber zip and into fab/, after it compared the text with DESIGN.md, the drill file, the job file and the
board file. Run it after every build with --to out, because the build writes a new zip. Exit code 1 if something does not agree.

    python order_notes.py
"""
import collections
import csv
import json
import os
import re
import sys
import tempfile
import zipfile

from shapely.geometry import Point, Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from kigen.build import SCR, inner, k10  # noqa: E402

zpath = f'{HERE}/fab/rk-pwr-gerbers.zip'
notes = open(f'{HERE}/order-notes.txt', encoding='utf-8').read()
flat = ' '.join(notes.split())
bad = 0


def check(what, ok, detail=''):
    global bad
    bad += not ok
    print(f'{"PASS" if ok else "FAIL"}  {what}{": " + str(detail) if detail != "" else ""}')


check('DESIGN.md holds the same text', notes in open(f'{HERE}/DESIGN.md', encoding='utf-8').read())
with zipfile.ZipFile(zpath) as z:
    files = {n: z.read(n) for n in z.namelist() if not n.endswith('order-notes.txt')}

size, kind, count, cur, fn = {}, {}, collections.Counter(), None, ''
for line in files['rk-pwr-PTH.drl'].decode().splitlines():
    if line.startswith('; #@! TA.AperFunction'):
        fn = line.rsplit(',', 1)[1]
    elif m := re.match(r'T(\d+)C([\d.]+)', line):
        size[m[1]], kind[m[1]] = float(m[2]), fn
    elif m := re.match(r'T(\d+)$', line):
        cur = m[1]
    elif line.startswith('X'):
        count[cur] += 1
one, two = flat.split('4. Fill these holes')
for t in size:
    if size[t] < .45:
        part = one if kind[t] == 'ViaDrill' else two
        check(f'T{t}, {count[t]} holes of {size[t]:.2f} mm, {kind[t]}', f'{count[t]} holes of {size[t]:.2f} mm (T{t}' in part or f'{count[t]} of {size[t]:.2f} mm (T{t}' in part)
rest = [t for t in size if size[t] >= .45]
text = ', '.join(f'{size[t]:.2f}' for t in rest[:-1]) + f' and {size[rest[-1]]:.2f} mm'
check('holes that stay open', f'T{rest[0]} to T{rest[-1]} ({text})' in flat and not any(kind[t] == 'ViaDrill' for t in rest), text)

job = json.loads(files['rk-pwr-job.gbrjob'])
g = job['GeneralSpecs']
check('revision, layers, finish, thickness', f'rev {g["ProjectId"]["Revision"]},' in flat and f'{g["LayerNumber"]} layers' in flat and g['Finish'] == 'ENIG' and abs(g['BoardThickness'] - 1.6) < .05)
check('copper 70 um on every layer', [m['Thickness'] for m in job['MaterialStackup'] if m['Type'] == 'Copper'] == [.07] * 4)
least = [min(r[k] for r in job['DesignRules'] for k in ks if r.get(k)) for ks in (('MinLineWidth',), ('PadToPad', 'PadToTrack', 'TrackToTrack', 'TrackToRegion', 'RegionToRegion'))]
check('smallest track and gap', f'Smallest track {least[0]:.2f} mm, smallest gap {least[1]:.2f} mm' in flat, least)
check('no controlled impedance', not g.get('ImpedanceControlled') and '6. No controlled impedance.' in flat)

with tempfile.TemporaryDirectory(dir=SCR) as tmp:
    k10('python3', inner(f'{HERE}/../rk-net/route_dump.py'), inner(f'{HERE}/rk-pwr.kicad_pcb'), inner(f'{tmp}/d.json'))
    d = json.load(open(f'{tmp}/d.json'))
ring = sum(abs(v[3] - v[4] - .2) < 1e-6 for v in d['vias'])
check('vias with a 0.10 mm ring', min(v[3] - v[4] for v in d['vias']) > .199 and f'{ring} of the 0.30 mm holes have a pad of 0.50 mm' in flat, ring)
smd = [(q[1], Polygon(q[4])) for q in d['pads'] if not q[7] and not q[1].startswith(('H', 'TP', 'FID'))]
hit = {(v[1], v[2]) for v in d['vias'] for _, p in smd if p.distance(Point(v[1], v[2])) < v[4] / 2}
check('no via opens into a solder pad', not hit and 'None of them opens into a solder pad' in flat, len(hit))
# through-hole pins and the solder pads of fitted parts on the bottom side
fitted = {r for b in csv.DictReader(open(f'{HERE}/fab/rk-pwr-bom.csv', encoding='utf-8')) if b['Fitted'] == 'yes' for r in b['References'].split()}
wide = {(x, y) for x, y, dia, np in d['holes'] if dia > .45 and not np}
pins = [(q[1], Polygon(q[4])) for q in d['pads'] if q[7] and (q[5], q[6]) in wide and q[1] in fitted and q[1] not in ('J1', 'J101')]        # J1 and J101 are soldered as SMT parts
low = [Polygon(q[4]) for q in d['pads'] if not q[7] and q[3] == [5] and q[1] in fitted]
near = min(p.distance(q) for _, p in pins for q in low)
check('through-hole parts', sorted({r for r, _ in pins}) == sorted('J2 J3 J4 J5 J8 J9 J10 J11 J14 JP1'.split()) and 'pins of J2 to J5, J8 to J11, J14 and JP1' in flat)
check('distance to the parts on the bottom side', f'as close as {near:.1f} mm' in flat, f'{near:.2f} mm')
small = {(x, y) for x, y, dia, np in d['holes'] if dia < .45 and not np}
owner = {q[1] for q in d['pads'] if q[7] and (q[5], q[6]) in small}
check('parts with holes in the large pad', f'large solder pads of {len(owner)} parts' in flat, len(owner))

if not bad:
    files['rk-pwr-order-notes.txt'] = notes.encode()
    with zipfile.ZipFile(zpath, 'w', zipfile.ZIP_DEFLATED) as z:
        for n in sorted(files):
            z.writestr(n, files[n])
    open(f'{HERE}/fab/rk-pwr-order-notes.txt', 'w', encoding='utf-8').write(notes)
    print('written: rk-pwr-order-notes.txt in fab and in rk-pwr-gerbers.zip')
sys.exit(bool(bad))
