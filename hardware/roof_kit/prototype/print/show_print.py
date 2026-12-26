"""Pictures of the print files, made from the 3MF files and pieces.json: plates, pieces put together, pieces pulled apart.

    python show_print.py [C1 C2 T] [--out folder] [--each folder]

--each writes one large picture of every plate from two sides, to look for mistakes."""
import argparse
import colorsys
import json
import re
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

import printer as pr
from pictures import font, save, view
from plates import read_3mf
from solids import *

GROUP = dict(housing=(.80, .81, .83), lid=(.62, .67, .74), dome=(.93, .93, .90), rails=(.45, .50, .58), dummies=(.86, .66, .42), mounts=(.55, .70, .62), supports=(.55, .70, .62), walls=(.86, .87, .89), small=(.60, .70, .80), tests=(.70, .76, .82))


def colour(i, base=None):
    h, l, s = (i * .381966) % 1, .72, .38
    return colorsys.hls_to_rgb(h, l, s) if base is None else tuple(min(1, c * (.93 + .07 * (i % 3))) for c in base)


def sheet(ims, cols, path, limit=240e3):
    w, h = max(i.size[0] for i in ims), max(i.size[1] for i in ims)
    S = Image.new('RGB', (cols * w, -(-len(ims) // cols) * h), 'white')
    for k, i in enumerate(ims):
        S.paste(i, ((k % cols) * w, (k // cols) * h))
    save(S, path, limit)
    return path


def plate_view(f, q, size, az=-90, el=50):
    items = []
    bed = box(0, 0, -1.2, 330, 320, -.4)
    items.append((*arrays(bed), (.93, .94, .95)))
    for i, (_, v, t, Ms) in enumerate(read_3mf(f)):
        for M in Ms:
            items.append((np.asarray(v) @ np.array(M)[:, :3].T + np.array(M)[:, 3], t, colour(i)))
    return view(items, az=az, el=el, size=size, ratio=.95, text=q['file'][:-4])


def placed(data, stl_zip):
    import zipfile
    from plates import read_stl
    z = zipfile.ZipFile(stl_zip)
    for p in data['pieces']:
        m = closed(*read_stl(z.read(p['name'] + '.stl'))).transform(np.array(p['matrix']))
        for k in [m] + [m.transform(np.array(x)) for x in p['more']]:
            yield p, k


def together(stage, data, root, folder):
    L = list(placed(data, root / 'stl' / f'{stage}.zip'))
    items = [(*arrays(m), colour(i, GROUP.get(p['group'], (.7, .74, .78)))) for i, (p, m) in enumerate(L)]
    a = [view(items, az=az, el=22, size=900, ratio=.72, text=t) for az, t in ((-40, f'{stage}: all printed pieces in their place, from the front right'), (140, 'from the rear left'))]
    yield sheet(a, 2, folder / f'{stage}-together.jpg')
    apart = []
    for i, (p, m) in enumerate(L):
        pid = p['pid']
        if pid not in ('RK1-101', 'RK1-110', 'RK1-102') or (stage == 'C1' and p['letter'] == 'X'):
            continue
        b = np.array(m.bounding_box())
        c = (b[:3] + b[3:]) / 2
        d = np.array([np.sign(c[0]) * 45, np.sign(c[1]) * 45, {'RK1-101': 0, 'RK1-102': 120, 'RK1-110': 250}[pid]], float)
        if pid == 'RK1-101' and b[5] < 50:
            d[2] = -70
        apart.append((*arrays(m.translate(tuple(d))), colour('ABCDEFGHJKL'.find(p['letter']))))
    yield sheet([view(apart, az=az, el=el, size=900, ratio=1.0, text=t) for az, el, t in ((-40, 28, f'{stage}: the large pieces pulled apart, from above'), (-40, -28, 'from below'))], 2, folder / f'{stage}-apart.jpg')


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('stage', nargs='*')
    a.add_argument('--out', type=Path, default=HERE)
    a.add_argument('--each', type=Path)
    a = a.parse_args()
    D = json.loads((a.out / 'pieces.json').read_text())
    folder = a.out / 'pictures'
    folder.mkdir(exist_ok=True)
    for s in a.stage or D:
        Q = D[s]['plates']
        if a.each:
            a.each.mkdir(exist_ok=True, parents=True)
            for q in Q:
                f = a.out / 'plates' / q['file']
                sheet([plate_view(f, q, 900, -90, 55), plate_view(f, q, 900, 60, 30)], 2, a.each / (q['file'][:-4] + '.jpg'), 400e3)
            continue
        n = 12
        for k in range(0, len(Q), n):
            print(sheet([plate_view(a.out / 'plates' / q['file'], q, 460) for q in Q[k:k + n]], 4, folder / f"{s}-plates{'' if len(Q) <= n else '-' + str(k // n + 1)}.jpg").name, flush=True)
        if s != 'T':
            for f in together(s, D[s], a.out, folder):
                print(f.name, flush=True)


if __name__ == '__main__':
    main()
