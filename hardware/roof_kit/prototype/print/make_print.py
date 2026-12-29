"""Builds all print files of the prototype from the CAD model.

    python make_print.py                 all stages: C1 fit model, C2 working pod, T test prints
    python make_print.py C1              one stage
    python make_print.py --list          pieces and plates only, no files

Environment: RK1_MODEL folder with mechanical, spec and electronics (default: the folder two levels up), PRINT_CACHE folder that keeps the CAD model between two runs.
Needs cadquery, numpy, scipy, shapely, matplotlib, pillow, numba and manifold3d.

Files: plates/<stage>-<number>-<name>.3mf, one for each plate, and stl/<stage>.zip with one STL for each piece, lying as it is printed.
The joint coupon T1 also comes as STEP.
pieces.json says where every piece belongs in the pod. check_print.py and slice_print.py read the files back.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

import printer as pr
from plates import brim, nest, stl, tower_place, write_3mf, write_zip
from solids import HERE, cad_state, load

STAGES = ('T', 'C1', 'C2')
ORDER = {  # order of the plates of a stage. Names that are missing here come last
    'C1': ('housing front left', 'housing front right', 'housing rear left', 'housing rear right', 'housing small parts', 'lid and cover', 'dome front', 'dome rear', 'posts and mounts', 'small parts', 'fins', 'dummies', 'tall parts', 'rail parts', 'rail tubes'),
    'C2': ('wall', 'dome front', 'dome rear', 'small parts'), 'T': ('T1 fit coupon PETG', 'T1', 'T2', 'T3', 'T4')}


def collect(stage, P):
    """Pieces, list of the wanted changes to the CAD parts, extra screws."""
    if stage == 'C1':
        import c1
        return c1.pieces(P), c1.CHANGES, c1.SCREWS
    if stage == 'C2':
        import c2
        return c2.pieces(P), c2.CHANGES, c2.SCREWS
    import tests
    return tests.pieces(P), [], []


def layout(stage, ps):
    """Plates of a stage in the order of printing. All pieces of a plate have the same settings."""
    g = {}
    for p in ps:
        g.setdefault((p.plate + (', supported' if stage == 'C1' and p.support and any(q.plate == p.plate and not q.support for q in ps) else ''), p.job), []).append(p)
    o = ORDER[stage]
    rank = lambda n: next((i for i, k in enumerate(o) if n.startswith(k)), len(o))
    out = []
    for (name, job), q in sorted(g.items(), key=lambda t: (rank(t[0][0]), t[0][0], t[0][1])):
        names = [n for n, _ in g if n == name]
        out += nest(q, stage, name if len(names) == 1 else f'{name} {pr.JOBS[job]["material"]}', job)
    for i, p in enumerate(out, 1):
        p.no = i
        p.tower = tower_place(p) if p.job == 'C2 wall' and any(q.support for q, *_ in p.items) else None      # place for a second filament below overhangs
    return out


def info(p):
    return dict(name=p.name, pid=p.pid, letter=p.letter, title=p.title, job=p.job, count=p.count, support=bool(p.support), group=p.group, plate=p.plate, note=p.note, mark=p.mark, label=p.label, brim=pr.JOBS[p.job]['brim'] if p.brim is None else p.brim,
                size=p.size.round(2).tolist(), cm3=round(p.m.volume() / 1000, 3), src=p.src, down=np.round(p.R[2] * -1, 4).tolist(), matrix=np.round(p.matrix, 6).tolist(), more=[np.round(x, 6).tolist() for x in p.more])


def run(stage, P, out, files=True):
    t = time.time()
    ps, changes, screws = collect(stage, P)
    n = [p.name for p in ps]
    if len(set(n)) != len(n):
        raise ValueError('two pieces with one name: ' + ', '.join(sorted({x for x in n if n.count(x) > 1})))
    plates = layout(stage, ps)
    data = dict(stage=stage, model_parts=len(P), pieces=[info(p) for p in ps],
                plates=[dict(file=q.file, job=q.job, side=q.side, support=any(p.support for p, *_ in q.items), tower=q.tower, brim=max(brim(p) for p, *_ in q.items), items=[dict(piece=p.name, angle=a, x=round(float(x), 3), y=round(float(y), 3)) for p, a, x, y in q.items]) for q in plates],
                changes=[dict(part=a, why=b, cm3=round(v.volume() / 1000, 2)) for a, b, v in changes], screws=[list(s) for s in screws], cad=cad_state(P, [n for p in ps for n in p.src]))
    if files:
        (out / 'plates').mkdir(parents=True, exist_ok=True)
        (out / 'stl').mkdir(exist_ok=True)
        for f in (out / 'plates').glob(f'{stage}-*.3mf'):
            f.unlink()
        for q in plates:
            by = {}
            for p, M in q.matrices():
                by.setdefault(p.name, (p, []))[1].append(M)
            write_3mf(out / 'plates' / q.file, f'{stage} plate {q.no}: {q.name}', [(f'{p.short} {p.title}', p.m, Ms) for p, Ms in by.values()])
        write_zip(out / 'stl' / f'{stage}.zip', [(p.name + '.stl', stl(p.m, f'{p.name} {p.title}')) for p in sorted(ps, key=lambda p: p.name)])
        if stage == 'T':
            import tests
            tests.step_files(out / 'stl')
        j = out / 'pieces.json'
        old = json.loads(j.read_text()) if j.exists() else {}
        old[stage] = data
        j.write_text(json.dumps({k: old[k] for k in STAGES if k in old}, indent=0) + '\n')
    print(f'{stage}: {len(ps)} different pieces, {sum(p.count for p in ps)} in all, {len(plates)} plates, {time.time() - t:.0f} s')
    for q in plates:
        print(f'  {q.file:42s} {q.job:9s} {q.side:5s} {len(q.items):3d} pieces, {max(p.size[2] for p, *_ in q.items):5.0f} mm high')
    return ps, plates


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('stage', nargs='*', choices=[[], *STAGES], default=[])
    a.add_argument('--list', action='store_true')
    a.add_argument('--out', type=Path, default=HERE)
    a = a.parse_args()
    P = load()
    for s in a.stage or STAGES:
        run(s, P, a.out, not a.list)


if __name__ == '__main__':
    sys.exit(main())
