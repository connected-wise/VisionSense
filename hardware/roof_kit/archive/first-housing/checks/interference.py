"""Finds solids that share volume. Every pair of parts with overlapping boxes is intersected.

    python interference.py [--jobs 2]

A pair fails when the common volume is above LIMIT and the pair is not one of the joints in ALLOWED.
ALLOWED holds joints where the model overlaps on purpose: screws in tapped holes, a squeezed seal, a cable in its strain relief.
"""
import multiprocessing as mp
import re
import sys
import time

import common as C

LIMIT = 1.0                       # mm3
ALLOWED = [                       # name patterns of both parts, reason
    (r'cable_lidar', r'm12_lidar_a_plug|lidar_base', 'cable enters its connector'),
    (r'crossbar_(front|rear)', r'crossbar_(front|rear)_(caps|towers)', 'illustration of a generic crossbar'),
]
PARTS = None


def load():
    global PARTS
    PARTS = C.parts()


def vol(ij):
    i, j = ij
    a, b = PARTS[i], PARTS[j]
    t = time.time()
    try:
        c = a.shape.intersect(b.shape)
        v = sum(abs(s.Volume()) for s in c.Solids()) if c is not None else 0.0
        bb = c.BoundingBox() if v > 0 else None
        box = [round(q, 1) for q in (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)] if bb else None
        return a.name, b.name, v, box, time.time() - t, ''
    except Exception as e:
        return a.name, b.name, 0.0, None, time.time() - t, repr(e)[:80]


def main():
    load()
    bbs = [p.shape.BoundingBox() for p in PARTS]
    e = .02
    pairs = []
    for i in range(len(PARTS)):
        for j in range(i + 1, len(PARTS)):
            a, b = bbs[i], bbs[j]
            if min(a.xmax, b.xmax) - max(a.xmin, b.xmin) > e and min(a.ymax, b.ymax) - max(a.ymin, b.ymin) > e and min(a.zmax, b.zmax) - max(a.zmin, b.zmin) > e:
                pairs.append((i, j))
    n = int(sys.argv[sys.argv.index('--jobs') + 1]) if '--jobs' in sys.argv else 2
    pairs.sort(key=lambda q: -sum(PARTS[k].group == 'skin' for k in q))
    res = []
    with mp.get_context('spawn').Pool(n, initializer=load) as pool:
        for r in pool.imap_unordered(vol, pairs, chunksize=1):
            res.append(r)
            if '-v' in sys.argv:
                print(len(res), len(pairs), r[0], r[1], round(r[2], 1), f'{r[4]:.1f} s', r[5], flush=True)
    bad, ok, err = [], [], []
    for a, b, v, box, t, msg in sorted(res, key=lambda r: -r[2]):
        if msg:
            err.append(dict(a=a, b=b, error=msg)); continue
        if v <= LIMIT:
            continue
        why = next((w for p, q, w in ALLOWED if (re.fullmatch(p, a) and re.fullmatch(q, b)) or (re.fullmatch(p, b) and re.fullmatch(q, a))), None)
        (ok if why else bad).append(dict(a=a, b=b, mm3=round(v, 1), box=box, **({'reason': why} if why else {})))
    C.put('interference', dict(parts=len(PARTS), pairs_checked=len(pairs), limit_mm3=LIMIT, failures=bad, allowed_overlaps=ok, errors=err, passed=not bad and not err))
    print(f'{len(pairs)} pairs, {len(bad)} failures, {len(ok)} allowed, {len(err)} errors')
    for r in bad + err:
        print(r)


if __name__ == '__main__':
    main()
