#!/usr/bin/env python3
"""ECO-12 check: every hole of the released board against the copper of all ten layers. Needs numpy and shapely, no KiCad.

usage: check_holes.py <geometry pickle of dump_geometry.py> <report.json>

Tracks, arcs, pads, via rings and zone fills are taken from the board file. For every hole the script measures the smallest copper ring, the
distance from the hole wall to copper of another net on each layer and the distance to the next hole. It stops with an error when a limit of
the order text is not met. The limits stand in config.py.
"""
import collections
import json
import math
import sys

from shapely import STRtree
from shapely.affinity import rotate, translate
from shapely.geometry import LineString, Point, Polygon

import config as c
import pickle

LAYERS = ['F.Cu'] + [f'In{i}.Cu' for i in range(1, 9)] + ['B.Cu']
RING, WALL, WEB = 0.125, c.RULES['min_hole_clearance'], c.RULES['min_hole_to_hole']
EPS = 0.0015                                                                             # arcs are drawn as polygons, error up to 1 um


def shapes(d, lay):
    """(net, name, polygon) of all copper on one layer"""
    out = []
    for t in d['tracks']:
        if t[5] == lay:
            p = [t[:2], t[2:4]]
            if t[7]:                                                                     # arc: circle through start, middle, end
                (ax, ay), (bx, by), (ex, ey) = t[:2], t[7], t[2:4]
                q = 2 * (ax * (by - ey) + bx * (ey - ay) + ex * (ay - by))
                if abs(q) > 1e-9:
                    ux = ((ax * ax + ay * ay) * (by - ey) + (bx * bx + by * by) * (ey - ay) + (ex * ex + ey * ey) * (ay - by)) / q
                    uy = ((ax * ax + ay * ay) * (ex - bx) + (bx * bx + by * by) * (ax - ex) + (ex * ex + ey * ey) * (bx - ax)) / q
                    r = math.hypot(ax - ux, ay - uy)
                    a0, a1, a2 = (math.atan2(y - uy, x - ux) for x, y in ((ax, ay), (bx, by), (ex, ey)))
                    s1, s2 = (a1 - a0) % math.tau, (a2 - a0) % math.tau
                    s = s2 if s1 < s2 else s2 - math.tau
                    p = [(ux + r * math.cos(a0 + s * i / 24), uy + r * math.sin(a0 + s * i / 24)) for i in range(25)]
            out.append((t[6], 'track', LineString(p).buffer(t[4] / 2, 32)))
    for v, ls in zip(d['vias'], d['rings']):
        if lay in ls:
            out.append((v[4], 'via ring', Point(v[0], v[1]).buffer(v[2] / 2, 32)))
    for ref, num, net, x, ps in d['padshapes']:
        if x == lay:
            out += [(net, f'pad {ref}.{num}', Polygon(o, h)) for o, h in ps]
    for net, x, ps, _ in d['zones']:
        if x == lay:
            out += [(net, 'zone', g if g.is_valid else g.buffer(0)) for g in (Polygon(o, h) for o, h in ps)]
    return out


def main(pkl, report):
    d = pickle.load(open(pkl, 'rb'))
    # name, net, hole as (point or line, radius), plated, pad size
    holes = [(f'via {v[0]:.3f} {v[1]:.3f}', v[4], Point(v[0], v[1]), v[3] / 2, True, v[2]) for v in d['vias']]
    for ref, num, net, x, y, w, h, rot, plated in d['padholes']:
        half = abs(w - h) / 2
        s = Point(x, y) if half < 1e-6 else translate(rotate(LineString([(-half, 0), (half, 0)] if w > h else [(0, -half), (0, half)]), -rot, origin=(0, 0)), x, y)
        holes.append((f'pad {ref}.{num} {x:.3f} {y:.3f}', net, s, min(w, h) / 2, plated, None))
    small = [h for h in holes if abs(h[3] * 2 - c.DRILL_NEW) < 1e-6]
    rep = dict(holes=dict(sorted(collections.Counter(f'{h[3] * 2:.2f} mm {"plated" if h[4] else "not plated"}' for h in holes).items())),
               holes_smaller_than_the_new_tool=sum(h[3] * 2 < c.DRILL_NEW - 1e-6 for h in holes), board_thickness_mm=c.THICKNESS[1])
    rep['aspect_ratio'] = round(c.THICKNESS[1] / (2 * min(h[3] for h in holes)), 2)

    # ring of the small holes: distance from the hole wall to the edge of the own pad on the outer layers
    rings, seen = [], set()
    own = [(net, name, g) for lay in ('F.Cu', 'B.Cu') for net, name, g in shapes(d, lay) if name != 'track' and name != 'zone']
    tree = STRtree([g for *_, g in own])
    for name, net, p, r, plated, w in small:
        best = max((own[i][2].exterior.distance(p) - r for i in tree.query(p, 'within') if own[i][0] == net), default=-1)
        rings.append((round(best, 4), name, net))
    rep['smallest_ring_mm'] = dict(value=min(rings)[0], at=min(rings)[1], limit=RING)

    # holes that open into a solder pad
    nodrill = {(p[0], p[1]) for p in d['pads'] if not p[9]}
    smd = [(f'{ref}.{num}', Polygon(o)) for ref, num, net, x, ps in d['padshapes'] if x in ('F.Cu', 'B.Cu') and (ref, num) in nodrill and not ref.startswith(('TP', 'FD')) for o, _ in ps]
    tree = STRtree([g for _, g in smd])
    hit = [(name, smd[i][0]) for name, net, p, r, plated, w in small for i in tree.query(p, 'dwithin', r)]
    rep['small_holes_that_open_into_a_solder_pad'] = dict(holes=len({h for h, _ in hit}), pads=len({p for _, p in hit}),
                                                          pads_of_J1=len({p for _, p in hit if p.startswith('J1.')}), pads_of_J18=len({p for _, p in hit if p.startswith('J18.')}))
    rep['larger_plated_via_holes_in_a_solder_pad'] = sum(bool(len(tree.query(h[2], 'dwithin', h[3]))) for h in holes if h[0].startswith('via') and h[3] * 2 > c.DRILL_NEW + 1e-6)

    # hole wall to copper of another net
    wall, close, short = {}, 0, []
    for lay in LAYERS:
        s = shapes(d, lay)
        tree = STRtree([g for *_, g in s])
        worst = (9.0, '', '')
        for name, net, p, r, plated, _ in holes:
            for i in tree.query(p, 'dwithin', r + 0.6):
                n2, what, g = s[i]
                if n2 == net and net:
                    continue
                if name.startswith('pad ') and what == ' '.join(name.split()[:2]):
                    continue                                                             # own pad of a hole without a net
                x = g.distance(p) - r
                if x <= 0:
                    short.append((lay, name, net, what, n2))
                if abs(2 * r - c.DRILL_NEW) < 1e-6:
                    if x < c.RULES['min_hole_clearance'] + 0.05 - 1e-4 and (lay, name) not in seen:          # below the upstream rule of 0.22 mm
                        seen.add((lay, name))
                        close += 1
                    if x < worst[0]:
                        worst = (x, f'{name} {net}', f'{what} {n2}')
        wall[lay] = dict(value=round(worst[0], 4), hole=worst[1], copper=worst[2])
    rep['hole_wall_to_foreign_copper_mm'] = dict(limit=WALL, smallest=min(v['value'] for v in wall.values()), layers=wall)
    rep['places_below_0.22_mm'] = close
    rep['holes_that_touch_copper_of_another_net'] = short

    # hole to hole
    tree = STRtree([h[2] for h in holes])
    a, b = tree.query([h[2] for h in small], 'dwithin', 3.0)
    webs = []
    idx = {id(h): i for i, h in enumerate(holes)}
    for i, j in zip(a, b):
        h, k = small[i], holes[j]
        if idx[id(h)] != j:
            webs.append((h[2].distance(k[2]) - h[3] - k[3], h[0], k[0]))
    w = min(webs)
    rep['hole_to_hole_mm'] = dict(limit=WEB, value=round(w[0], 4), between=[w[1], w[2]], pairs_below_limit=sum(x[0] < WEB - EPS for x in webs))
    ok = (not short and rep['holes_smaller_than_the_new_tool'] == 0 and rep['smallest_ring_mm']['value'] >= RING - EPS
          and rep['hole_wall_to_foreign_copper_mm']['smallest'] >= WALL - EPS and w[0] >= WEB - EPS)
    rep['ok'] = ok
    json.dump(rep, open(report, 'w'), indent=1)
    print(json.dumps(rep, indent=1))
    if not ok:
        raise SystemExit('HOLES NOT OK')


if __name__ == '__main__':
    main(*sys.argv[1:3])
