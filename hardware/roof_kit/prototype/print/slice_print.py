"""Slices every plate with PrusaSlicer and writes slices.json: grams, hours and layers of each plate. An estimate with the speeds of the H2C, see slicer.py.

    python slice_print.py [C1 C2 T] [--pictures folder] [--only text]
"""
import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import slicer
from solids import HERE


def one(root, q, pictures):
    f = root / 'plates' / q['file']
    g = pictures / (f.stem + '.gcode') if pictures else False
    r = slicer.run(f, q['job'], q['support'], folder=pictures, build_plate_only='dome' in q['job'], keep=g, brim=q['brim'])
    if pictures:
        from pictures import save
        save(slicer.layers(g, (.004, .35, .75)), pictures / (f.stem + '.jpg'), 240e3)
        g.unlink()
    return r


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('stage', nargs='*')
    a.add_argument('--pictures', type=Path)
    a.add_argument('--only', default='')
    a.add_argument('--out', type=Path, default=HERE)
    a = a.parse_args()
    if a.pictures:
        a.pictures.mkdir(parents=True, exist_ok=True)
    data = json.loads((a.out / 'pieces.json').read_text())
    f = a.out / 'slices.json'
    res = json.loads(f.read_text()) if f.exists() else {}
    names = {q['file'] for s in data.values() for q in s['plates']}
    res = {k: v for k, v in res.items() if k in names}
    todo = [q for s in a.stage or data for q in data[s]['plates'] if a.only in q['file']]
    with ThreadPoolExecutor(2) as ex:
        for q, r in zip(todo, ex.map(lambda q: one(a.out, q, a.pictures), todo)):
            res[q['file']] = r
            print(f"{q['file']:44s} {r['g']:7.0f} g  {r['h']:5.1f} h  support {r['support_g']:5.0f} g  {r['layers']:5d} layers  {' | '.join(r['msg'])[:200]}", flush=True)
            f.write_text(json.dumps(dict(sorted(res.items())), indent=0) + '\n')
    for s in data:
        r = [res[q['file']] for q in data[s]['plates'] if q['file'] in res]
        print(f"{s}: {len(r)} of {len(data[s]['plates'])} plates, {sum(x['g'] for x in r) / 1000:.2f} kg, {sum(x['h'] for x in r):.0f} h")


if __name__ == '__main__':
    main()
