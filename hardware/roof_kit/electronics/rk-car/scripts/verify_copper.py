#!/usr/bin/env python3
"""Compare the RK-CAR board with the upstream board. Needs numpy and shapely, no KiCad.

usage: verify_copper.py <work folder> <report.json>

The work folder holds, made by build.sh:
  gerb/up gerb/stripped gerb/eco gerb/final    gerber and drill sets
  up.pkl eco.pkl final.pkl                       geometry from dump_geometry.py
  up.net rk-car.net                            netlists
"""
import collections
import glob
import json
import os
import pickle
import re
import sys

from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import config as c

sys.path.insert(0, os.path.join(c.BOARD_DIR, '..', 'tools'))
from kigen.sexp import kid, kids, loads

# places where the change list allows copper to differ, mm
WINDOWS = {'bulk capacitors and three moved tracks (ECO-02)': (160.5, 101.4, 191.4, 138.6),
           'R41 strap (ECO-03)': (179.0, 85.5, 181.2, 86.9),
           'start chain (ECO-09)': (92.0, 57.8, 95.4, 61.6),
           'removed logo (ECO-08)': (59.9, 127.0, 72.5, 153.8)}
LAYERS = ['F.Cu'] + [f'In{i}.Cu' for i in range(1, 9)] + ['B.Cu']
SKIP = re.compile(r'^(%TF\.(ProjectId|CreationDate|GenerationSoftware)|G04 Created|; DRILL file|; #@! TF\.(CreationDate|GenerationSoftware|ProjectId)|;)')
XY = re.compile(r'[XYIJ]-?\d+')


def lines(p):
    return [x for x in open(p, encoding='latin-1').read().splitlines() if not SKIP.match(x)]


def layer_key(path):
    m = re.search(r'-([A-Za-z0-9_.]+)\.(\w+)$', os.path.basename(path))
    return m.group(1) if m else 'drill' + os.path.splitext(path)[1]


def compare(a, b):
    """identical text, or same commands with a largest coordinate shift in micrometre."""
    res = {}
    fa = {layer_key(p): p for p in glob.glob(a + '/*') if not p.endswith('.gbrjob')}
    fb = {layer_key(p): p for p in glob.glob(b + '/*') if not p.endswith('.gbrjob')}
    assert set(fa) == set(fb), set(fa) ^ set(fb)
    for k in sorted(fa):
        la, lb = lines(fa[k]), lines(fb[k])
        if la == lb:
            res[k] = 'identical'
            continue
        if len(la) != len(lb):
            res[k] = f'different, {len(la)} and {len(lb)} lines'
            continue
        worst = 0
        for x, y in zip(la, lb):
            if x != y:
                if XY.sub('', x) != XY.sub('', y):
                    worst = None
                    break
                for u, v in zip(XY.findall(x), XY.findall(y)):
                    worst = max(worst, abs(int(u[1:]) - int(v[1:])))
        res[k] = 'different commands' if worst is None else f'same commands, largest shift {worst / 1000:.3f} um'
    return res


def nets(path):
    t = loads(open(path, encoding='utf-8').read())
    return {str(kid(n, 'name')[1]): {(str(kid(x, 'ref')[1]), str(kid(x, 'pin')[1])) for x in kids(n, 'node')} for n in kids(kid(t, 'nets'), 'net')}


def drill(x):
    """ECO-12: both boards count as if the small holes had the new drill"""
    return c.DRILL_NEW if abs(x - c.DRILL_OLD) < 1e-4 else x


def copper(d, layer):
    out = []
    for net, lay, ps, _ in d['zones']:
        if lay == layer:
            for o, hs in ps:
                g = Polygon(o, hs)
                out.append(g if g.is_valid else g.buffer(0))
    return out


def widest(g):
    """width in mm of the widest place of a set of slivers, to 1 um"""
    lo = 0.0
    for p in getattr(g, 'geoms', [g]):
        if p.geom_type != 'Polygon' or p.is_empty or p.area < 1e-9 or p.buffer(-(lo + 0.001) / 2).is_empty:
            continue
        a, b = lo + 0.001, 20.0
        while b - a > 0.0005:
            m = (a + b) / 2
            a, b = (a, m) if p.buffer(-m / 2).is_empty else (m, b)
        lo = a
    return lo


def main(work, report):
    rep = {}
    g = lambda n: os.path.join(work, 'gerb', n)
    rep['artwork removed, upstream against stripped'] = compare(g('up'), g('stripped'))
    rep['file compaction, before against after'] = compare(g('eco'), g('final'))

    up, eco, fin = (pickle.load(open(os.path.join(work, n + '.pkl'), 'rb')) for n in ('up', 'eco', 'final'))
    rep['zone fill, file compaction, widest difference um'] = {
        lay: round(widest(unary_union(copper(eco, lay)).symmetric_difference(unary_union(copper(fin, lay)))) * 1000, 1) for lay in LAYERS}
    r = {'holes by drill mm': {k: {n: dict(sorted(collections.Counter(str(round(x[i], 2)) for x in d[k] if x[i]).items())) for n, d in (('upstream', up), ('rk_car', fin))}
                               for k, i in (('vias', 3), ('pads', 9))},
         'drill change': f'holes of {c.DRILL_OLD} mm upstream are {c.DRILL_NEW} mm in RK-CAR (ECO-12). Position, pad size and net are compared below, the drill of these holes is not'}
    for k, key in (('tracks', lambda t: tuple(round(x, 4) if isinstance(x, float) else x for x in t[:7])),
                   ('vias', lambda v: tuple(round(x, 4) if isinstance(x, float) else x for x in (*v[:3], drill(v[3]), v[4]))),
                   ('pads', lambda p: tuple(round(x, 4) if isinstance(x, float) else x for x in (*p[:9], drill(p[9]), *p[10:])))):
        a, b = (collections.Counter(map(key, d[k])) for d in (up, fin))
        gone, new = a - b, b - a
        r[k] = dict(upstream=sum(a.values()), rk_car=sum(b.values()), removed=sum(gone.values()), added=sum(new.values()))
        if k == 'tracks':
            r['nets with changed tracks'] = sorted({t[6] for t in list(gone) + list(new)})
            hs = {t[6] for t in up['tracks'] + fin['tracks'] if 'diff' in t[9]}
            r['changed tracks on differential pair nets'] = sorted({t[6] for t in list(gone) + list(new)} & hs)
            r['differential pair nets compared'] = len(hs)
        if k == 'pads':
            r['pads that changed'] = sorted(str(p[:3]) for p in list(gone) + list(new))
    rep['routing'] = r

    z = {}
    wins = unary_union([box(*w) for w in WINDOWS.values()])
    for lay in LAYERS:
        x = unary_union(copper(up, lay)).symmetric_difference(unary_union(copper(fin, lay)))
        out = x.difference(wins)
        w = widest(out)
        z[lay] = dict(changed_inside_windows_mm2=round(x.intersection(wins).area, 3), changed_outside_mm2=round(out.area, 4),
                      widest_sliver_outside_um=round(w * 1000, 1))
    rep['zone fill against upstream'] = z

    a, b = nets(os.path.join(work, 'up.net')), nets(os.path.join(work, 'rk-car.net'))
    d = {}
    for n in sorted(set(a) | set(b)):
        lost, got = a.get(n, set()) - b.get(n, set()), b.get(n, set()) - a.get(n, set())
        if lost or got:
            d[n] = dict(lost=sorted('.'.join(x) for x in lost), gained=sorted('.'.join(x) for x in got))
    rep['netlist'] = dict(upstream_nets=len(a), rk_car_nets=len(b), upstream_pins=sum(map(len, a.values())), rk_car_pins=sum(map(len, b.values())), changed=d)
    json.dump(rep, open(report, 'w'), indent=1)
    print(json.dumps(rep, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:3])
