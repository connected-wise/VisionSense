"""Builds the RK1 roof kit CAD and writes STEP, STL and GLB files.

    python build.py [--modules frame,skin] [--no-export] [--force]

Every module puts its parts into the register in util.py. Finished modules are cached as BREP files in RK1_WORK,
keyed by the content of the sources they depend on, so an edit rebuilds only what it touches.
"""
import hashlib
import importlib
import json
import sys
import time

import cadquery as cq

import export as X
import params as P
import util as U

COMMON = ['params', 'util']
DEPS = {
    'frame': ['frame'], 'enclosure': ['enclosure'], 'thermal': ['thermal', 'skin_surface'], 'boards': ['boards'],
    'mounts': ['mounts', 'frame', 'enclosure', 'skin_surface'], 'sensors_cad': ['sensors_cad', 'mounts'],
    'skin': ['skin', 'skin_surface', 'mounts', 'thermal'],
}
MODULES = list(DEPS)
META = ('name', 'group', 'color', 'mat', 'made', 'pid', 'mass', 'fastener', 'note', 'qty')


def key(mod):
    h = hashlib.sha256()
    for f in COMMON + DEPS[mod]:
        h.update((P.HERE / f'{f}.py').read_bytes())
    h.update(json.dumps(P.SPEC, sort_keys=True, default=str).encode())
    if mod == 'boards':
        for f in [P.HERE / 'boards.json'] + sorted(P.KIGEN.glob('rk-*/rk-*.step')):
            if f.exists():
                h.update(f.read_bytes())
    return h.hexdigest()[:16]


def save(mod, parts, k):
    d = P.WORK / 'cache' / mod
    d.mkdir(parents=True, exist_ok=True)
    for f in d.glob('*'):
        f.unlink()
    m = []
    for i, p in enumerate(parts):
        p.shape.exportBrep(str(d / f'{i}.brep'))
        if p.local is not None:
            p.local.exportBrep(str(d / f'{i}l.brep'))
        m.append({a: getattr(p, a) for a in META} | {'local': p.local is not None})
    (d / 'meta.json').write_text(json.dumps({'key': k, 'parts': m}))


def restore(mod, k):
    d = P.WORK / 'cache' / mod
    f = d / 'meta.json'
    if not f.exists():
        return None
    j = json.loads(f.read_text())
    if k and j['key'] != k:
        return None
    out = []
    for i, m in enumerate(j['parts']):
        loc = m.pop('local')
        out.append(U.Part(shape=cq.Shape.importBrep(str(d / f'{i}.brep')), local=cq.Shape.importBrep(str(d / f'{i}l.brep')) if loc else None, **m))
    return out


def load(modules=MODULES, force=False, stale_ok=False, quiet=False):
    """All parts of the roof assembly, from the cache where it is current."""
    parts = []
    for m in modules:
        k = key(m)
        got = None if force else restore(m, None if stale_ok else k)
        if got is None:
            t = time.time()
            U.REG.clear()
            importlib.import_module(m).build()
            got = list(U.REG)
            save(m, got, k)
            if not quiet:
                print(f'{m}: {len(got)} parts, {time.time() - t:.0f} s', flush=True)
        parts += got
    names = [p.name for p in parts]
    assert len(names) == len(set(names)), 'part names must be unique'
    return parts


def manufactured(parts):
    """First part of every part number that is made to drawing."""
    out = {}
    for p in parts:
        if p.made != 'bought' and p.pid not in out:
            out[p.pid] = p
    return dict(sorted(out.items()))


def main():
    a = sys.argv
    mods = a[a.index('--modules') + 1].split(',') if '--modules' in a else MODULES
    parts = load(mods, '--force' in a)
    if '--no-export' in a:
        return
    import cabin
    cab = cabin.parts()
    for d in ('step', 'stl', 'glb'):
        (P.MECH / d).mkdir(exist_ok=True)
        for f in (P.MECH / d).glob('*'):
            f.unlink()
    t = time.time()
    for ps in (parts, cab):
        for pid, p in manufactured(ps).items():
            s = p.local or p.shape
            n = f'{pid}_{p.name}' if p.name not in ('skin_front', 'skin_rear') else f'{pid}_{p.name}_half'
            X.write_step(s, P.MECH / 'step' / f'{n}.step', p.name)
            if p.made == 'printed':
                X.write_stl(s, P.MECH / 'stl' / f'{n}.stl')
    X.write_step_assembly(parts, P.MECH / 'step' / 'rk1_assembly.step', 'rk1')
    X.write_step_assembly(cab, P.MECH / 'step' / 'rk1_cabin_unit.step', 'rk1_cabin_unit')
    print(f'STEP and STL: {time.time() - t:.0f} s', flush=True)
    X.write_glb(parts, P.MECH / 'glb' / 'rk1_assembly.glb', .1, .2, fine=('skin', 'sensors'))
    X.write_glb(cab, P.MECH / 'glb' / 'rk1_cabin_unit.glb', .05, .2)
    print(f'all exports: {time.time() - t:.0f} s', flush=True)


if __name__ == '__main__':
    main()
