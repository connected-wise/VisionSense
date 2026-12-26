"""Checks of the print files. Reads the 3MF files, the STL files and pieces.json back and compares them with the CAD model.

    python check_print.py [C1 C2 T] [--fast]

--fast leaves out the slow parts (thin walls, overhangs). A pass says that the geometry keeps the limit. It says nothing about a printed part."""
import argparse
import itertools
import json
import math
import re
import sys
import zipfile
from pathlib import Path

import numpy as np
import shapely

import printer as pr
from plates import area, read_3mf, read_stl
from solids import *

BAD = []
NUM = dict(done=0)


def say(ok, what, value='', limit=''):
    NUM['done'] += 1
    if not ok:
        BAD.append(what)
    print(f"  {'pass' if ok else 'FAIL'}  {what}" + (f': {value}' if value != '' else '') + (f' (limit {limit})' if limit != '' else ''), flush=True)


def group(t):
    print(f'\n{t}')


def mesh_of(v, f):
    return Manifold(Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32)))


class Item:
    """A piece as it stands in the files."""

    def __init__(s, d, m):
        s.__dict__.update(d)
        s.m = m
        s.first = m.transform(np.array(d['matrix']))
        s.at = [s.first] + [s.first.transform(np.array(x)) for x in d['more']]


def read(root, stage, data):
    z = zipfile.ZipFile(root / 'stl' / f'{stage}.zip')
    out, bad = {}, []
    for d in data['pieces']:
        m = closed(*read_stl(z.read(d['name'] + '.stl')))
        n = len(m.decompose())
        if n != 1 or abs(m.volume() / 1000 - d['cm3']) > max(.002, .001 * d['cm3']):
            bad.append((d['name'], n, round(m.volume() / 1000, 3), d['cm3']))
        out[d['name']] = Item(d, m)
    say(not bad, f'{len(out)} STL files are closed, one body each, volume as in the script', bad or 'all')
    return out


# ------------------------------------------------------------------ plates
def plates(root, data, items):
    seen, bad, high = {}, [], 0.0
    for q in data['plates']:
        objs = read_3mf(root / 'plates' / q['file'])
        x0, y0, x1, y1 = area(q['side'])
        reach = pr.PRINTER[q['side']]['z'] - pr.Z_SPARE
        feet, cnt = [], {}
        for (title, v, f, Ms), name in zip(objs, dict.fromkeys(i['piece'] for i in q['items'])):
            it = items[name]
            b = it.brim + (pr.JOBS[q['job']]['gap'] if it.brim else 0)
            m = mesh_of(v, f)
            if abs(m.volume() - it.m.volume()) > .001 * it.m.volume() + 1 or len(m.decompose()) != 1:
                bad.append((q['file'], name, 'another volume than the STL'))
            for M in Ms:
                w = m.transform(np.array(M))
                k = w.bounding_box()
                foot = shadow(w).buffer(b)
                c = foot.bounds
                if min(c[0] - x0, c[1] - y0, x1 - c[2], y1 - c[3]) < -.01:
                    bad.append((q['file'], name, 'outside of the area', np.round(c, 1).tolist()))
                if abs(k[2]) > .002 or k[5] > reach:
                    bad.append((q['file'], name, 'height', round(k[2], 3), round(k[5], 1)))
                if any(foot.intersects(o) for o in feet):
                    bad.append((q['file'], name, 'overlaps another piece'))
                feet.append(foot)
                high = max(high, k[5])
                cnt[name] = cnt.get(name, 0) + 1
        for n, c in cnt.items():
            seen[n] = seen.get(n, 0) + c
    say(not bad, f"{len(data['plates'])} plates: every piece with its brim inside the area of its nozzle, on the plate, no overlap, at most {high:.0f} mm high", bad or 'all')
    miss = {n: (seen.get(n, 0), i.count) for n, i in items.items() if seen.get(n, 0) != i.count}
    say(not miss, 'number of copies on the plates as in the list', miss or sum(seen.values()))


# ------------------------------------------------------------------ first layer
def first_layer(items, data):
    """Does each piece stand safely on the plate? Contact area, faces that start in the air less than a layer above the plate, height against width, and the pull on the plate when the centre of mass lies beside the foot."""
    F, small, air, slim, lean = pr.FOOT, [], [], [], []
    least, most, beside = (0.0, ''), (0.0, ''), []
    gap = {q['piece']: pr.JOBS[p['job']]['gap'] for p in data['plates'] for q in p['items']}
    for n, it in items.items():
        name = n.split('RK1-')[-1]
        a, b = plan(it.m, .1), plan(it.m, .35)
        load = it.m.volume() / 1000 / max(a.area / 100, 1e-3)
        least = max(least, (load, name))
        if load > F['load']:
            small.append((name, f'{a.area / 100:.2f} cm2 for {it.m.volume() / 1000:.0f} cm3'))
        over = b.difference(a.buffer(.5)).area / 100
        if over > F['step']:
            air.append((name, f'{over:.1f} cm2'))
        r = np.array(a.convex_hull.minimum_rotated_rectangle.exterior.coords)
        e = [r[1] - r[0], r[2] - r[1]]
        w = [np.linalg.norm(x) for x in e]
        high = it.m.bounding_box()[5]
        if high > F['tall'] * min(w) and (it.brim < F['tall_brim'] or high > F['high'] and gap[n] > 0):
            slim.append((name, f'{high:.0f} mm high on {min(w):.0f} mm, brim {it.brim}, gap {gap[n]}'))
        c, g = centre(it.m)[:2], it.m.volume() / 1000 * pr.MATERIAL[pr.JOBS[it.job]['material']]['density'] * 9.81e-3
        d, more = c - (r[0] + r[2]) / 2, 2 * it.brim * (gap[n] == 0)
        s = [x + more for x in w]
        pull = g * sum(6 * abs(d @ e[k] / w[k]) / (s[k] ** 2 * s[1 - k]) for k in (0, 1)) - g / (s[0] * s[1])      # weight beside the middle of a rectangle, N/mm2
        most = max(most, (pull, name))
        if pull > F['pull']:
            lean.append((name, f'{pull:.3f}'))
        off = a.convex_hull.exterior.distance(shapely.Point(c)) * (not a.convex_hull.contains(shapely.Point(c)))
        if off > 5:
            beside.append(f'{name} {off:.0f}')
    say(not small, 'first layer: contact with the plate for the size of each piece, cm3 on 1 cm2', small or f'at most {least[0]:.0f}, {least[1]}', f"{F['load']:g}")
    say(not air, 'first layer: no large face starts in the air less than one layer above the plate', air or 'none', f"{F['step']:g} cm2")
    say(not slim, f"first layer: pieces more than {F['tall']:g} times as high as their foot is wide have a brim of {F['tall_brim']:g} mm or more, above {F['high']:g} mm without a gap", slim or 'all')
    say(not lean, 'first layer: pull on the plate from the weight of pieces that lean, N/mm2', lean or f'at most {most[0]:.4f}, {most[1]}', f"{F['pull']:g}")
    print('        centre of mass more than 5 mm beside the foot, mm: ' + (', '.join(beside) or 'none'))


# ------------------------------------------------------------------ comparison with the CAD parts
def thick(m):
    """Rough thickness of a thin body: volume by half of the surface."""
    return 2 * m.volume() / max(m.surface_area(), 1e-9)


def distance(points, m, side=6.0):
    """Distance from each point to the surface of the mesh m, exact on the triangles near it."""
    import trimesh
    from scipy.spatial import cKDTree
    v, f = arrays(m)
    T = trimesh.Trimesh(v, f, process=False)
    s, k = trimesh.sample.sample_surface_even(T, 60000, seed=1) if T.area > 0 else (np.zeros((0, 3)), [])
    t = cKDTree(np.vstack([s, T.triangles_center]))
    k = np.concatenate([k, np.arange(len(f))])
    _, i = t.query(points, k=12)
    best = np.full(len(points), np.inf)
    for j in range(12):
        c = trimesh.triangles.closest_point(T.triangles[k[i[:, j]]], points)
        best = np.minimum(best, np.linalg.norm(c - points, axis=1))
    for q in np.nonzero(best > .3)[0]:                   # far: look at all triangles near the point
        lo, hi = T.triangles.min(1) - best[q], T.triangles.max(1) + best[q]
        j = np.nonzero(((points[q] >= lo) & (points[q] <= hi)).all(1))[0]
        if len(j):
            c = trimesh.triangles.closest_point(T.triangles[j], np.repeat(points[q:q + 1], len(j), 0))
            best[q] = min(best[q], np.linalg.norm(c - points[q], axis=1).min())
    return best


def inside(m, p):
    """Is the point p in the body m? Counts the faces on a ray."""
    return len(m.ray_cast(tuple(p), (p[0] + 611.3, p[1] + 417.7, p[2] + 353.9))) % 2 == 1


def compare(P, items, changes, skip=()):
    """Pieces of each CAD part put together, against the CAD part. Differences inside of the declared changes do not count."""
    import trimesh
    groups = []                                          # sets of CAD parts that share a piece
    for it in items.values():
        s = set(it.src) - set(skip)
        if not s:
            continue
        hit = [g for g in groups if g & s]
        for g in hit:
            groups.remove(g)
            s |= g
        groups.append(s)
    ch = {}
    for part, why, vol in changes:
        ch.setdefault(part, []).append(vol)
    rows, bad, far, points = [], [], [], 0
    for g in groups:
        cad = join([P[n].mesh() for n in g])
        mine = [m for it in items.values() if set(it.src) & g for m in it.at]
        put = join(mine)
        wanted = [v for n in g for v in ch.get(n, [])]
        for it in items.values():
            if set(it.src) & g and it.label:             # the sunk text
                b = np.array(it.label) + (-.05, -.05, -.05, .05, .05, .05)
                t = box(*b).transform(np.array(it.matrix))
                wanted += [t] + [t.transform(np.array(x)) for x in it.more]
        lost, extra = cad - put, put - cad
        if wanted:
            w = join(wanted)
            w = join([w, *[w.translate(tuple(.06 * s * np.eye(3)[k])) for k in range(3) for s in (1, -1)]])
            lost, extra = lost - w, extra - w
        worst = [(round(c.volume()), round(thick(c), 2), np.round(c.bounding_box(), 1).tolist()) for m in (lost, extra) for c in m.decompose() if thick(c) > .25 and c.volume() > 6]
        v, f = arrays(cad)                               # points on the CAD part: how far away is the next printed surface
        T = trimesh.Trimesh(v, f, process=False)
        pts, k = trimesh.sample.sample_surface_even(T, 4000, seed=2)
        d = distance(pts, put)
        d = np.array([0.0 if x > .3 and inside(cad, q + .1 * n) else x for x, q, n in zip(d, pts, T.face_normals[k])])      # not a surface: two bodies of the part touch here
        out = np.array([bool(wanted) and x > .3 and inside(w, q) for x, q in zip(d, pts)])      # in a listed change
        far += [(sorted(g)[0], round(float(x), 2), np.round(q, 1).tolist()) for x, q in zip(d[~out], pts[~out]) if x > .3]
        points += int((~out).sum())
        rows.append((sorted(g)[0], len(g), len(mine), cad.volume(), put.volume(), lost.volume(), extra.volume(), np.percentile(d[~out], 50), np.percentile(d[~out], 99.5), out.mean()))
        if worst:
            bad.append((sorted(g)[0], len(worst), sorted(worst, reverse=True)[:2]))
    rows.sort(key=lambda r: -r[3])
    print('     CAD part                   parts  pieces   CAD cm3  pieces cm3   missing   extra   surface: middle  99.5 %  points in changes')
    for r in rows:
        if r[3] > 40e3 or (r[5] + r[6]) > .02 * r[3]:
            print(f'     {r[0]:26s} {r[1]:4d} {r[2]:6d} {r[3] / 1000:10.1f} {r[4] / 1000:10.1f} {r[5] / 1000:9.2f} {r[6] / 1000:8.2f} {r[7]:12.3f} {r[8]:9.3f} mm {100 * r[9]:8.1f} %')
    print(f'     and {sum(1 for r in rows if not (r[3] > 40e3 or (r[5] + r[6]) > .02 * r[3]))} smaller ones that differ by less than 2 %')
    if skip == ():
        have = {n for it in items.values() for n in it.src}
        stems = {}
        for n in P:
            if n not in have and n[0] != '@':
                k = re.sub(r'(_[acr]?\d+)(?=_|$)', '', n)
                stems[k] = stems.get(k, 0) + 1
        print('     CAD parts without a printed piece: ' + ', '.join(k + (f' x{c}' if c > 1 else '') for k, c in sorted(stems.items())))
    say(not bad, f'{len(rows)} CAD parts: the pieces put together are the CAD part, apart from the listed changes', bad or 'no difference thicker than 0.25 mm')
    far.sort(key=lambda x: -x[1])
    say(len(far) <= .002 * points, f'{points} points on the CAD parts, outside of the listed changes: distance to the printed surface above 0.3 mm', f'{len(far)} points' + (f', the worst {far[:4]}' if far else ''), '0.2 %')


# ------------------------------------------------------------------ joints and clashes
STEPS = (60, 45, 30, 20, 15, 12, 10, 8, 6, 5, 4, 3, 2, 1.5, 1, .5, .2)


def push(name, movers, there, d, limit=2.0, start=60):
    """Moves pieces from outside along d to their place. Reports the largest overlap on the way, more than in the end position."""
    d = np.asarray(d, float)
    m, t = join(movers), join(there)
    end = (m ^ t).volume()
    worst = max(((m.translate(tuple(-d * s)) ^ t).volume(), s) for s in STEPS if s <= start)
    more = (m.translate(tuple(d)) ^ t).volume()          # 1 mm too far: shows that the pieces meet
    say(worst[0] <= limit and end <= limit, name, f'largest overlap on the way {worst[0]:.1f} mm3, at the end {end:.1f} mm3, pushed 1 mm too far {more:.0f} mm3', f'{limit:g} mm3')


def clashes(name, bodies, limit=3.0, known=()):
    b = [(n, m, np.array(m.bounding_box())) for n, m in bodies]
    hits = []
    for (n, m, p), (o, q, r) in itertools.combinations(b, 2):
        if (p[:3] < r[3:]).all() and (r[:3] < p[3:]).all():
            o_ = m ^ q
            v = o_.volume()
            if v > limit and thick(o_) > .03 and not any(re.fullmatch(k[0], n) and re.fullmatch(k[1], o) or re.fullmatch(k[0], o) and re.fullmatch(k[1], n) for k in known):
                hits.append((n, o, round(v, 1), np.round(o_.bounding_box(), 1).tolist()))
    say(not hits, name, hits or f'{len(b)} bodies, none', f'{limit:g} mm3')


def joints_c1(items):
    g = lambda pid, *l: [m for k in l for it in items.values() if it.pid == pid and it.letter.rstrip('0123456789') == k for m in it.at]
    for pid, t in (('RK1-101', 'housing'), ('RK1-110', 'dome')):
        push(f'{t}: the front quarters go together across the car', g(pid, 'A'), g(pid, 'B'), (0, -1, 0))
        push(f'{t}: the rear quarters go together across the car', g(pid, 'C'), g(pid, 'D'), (0, -1, 0))
        push(f'{t}: the front half goes onto the rear half along the car', g(pid, 'A', 'B'), g(pid, 'C', 'D'), (-1, 0, 0))
    q = g('RK1-101', *'ABCD')
    push('housing: keys from below', g('RK1-101', 'X'), q, (0, 0, 1))
    for k, t in dict(E='front tongues', F='rear stop lugs', G='left toe', H='right toe', J='nose', L='plate below the front radar').items():
        push(f'housing: {t} from below', g('RK1-101', k), q, (0, 0, 1))
    import order
    bad, miss, n = order.walk(items)
    say(not bad and not miss, f'the order of README.md, {len(order.steps())} steps: {n} moves, each piece on its way against all pieces that are there already', (bad, miss) if bad or miss else 'nothing in the way, no piece left over', '3 mm3')
    v, low = order.on_bars(items)
    say(v < 3 and low > 3, 'the housing stands on the two wooden bars with its floor, lugs and connector hang free', f'{v:g} mm3 in the way, lowest point {low:.0f} mm above the bench', '3 mm3, 3 mm')
    lid = g('RK1-102', *'ABCD')
    push('lid: keys from above', g('RK1-102', 'X'), lid, (0, 0, -1), start=30)
    push('lid: goes into the housing from above', lid, q, (0, 0, -1), limit=3)
    push('dome: goes onto the housing from above', g('RK1-110', *'ABCD'), q, (0, 0, -1), limit=3)
    for s in 'LR':
        r = [m for k in 'ABCD' for m in items[f'C1_RK1-201{s}-{k}'].at] if f'C1_RK1-201{s}-A' in items else []
        if r:
            plugs = [m for m in items['C1_RK1-201-X'].at if (m.bounding_box()[1] + m.bounding_box()[4] > 0) == (s == 'L')]
            push(f'rail {s}: plugs go into the tube', plugs[:1], r[:1], (-1, 0, 0) if plugs[0].bounding_box()[0] > r[0].bounding_box()[0] else (1, 0, 0), limit=5)


def walls_c2(P, items, T):
    """C2: the ring of walls against the metal frame and everything that stands beside it."""
    import c2
    import order
    Q, D, H, M, W = c2.modules()
    F, B = c2.frame_model()
    g = lambda pid, l: [m for k in l for m in items[f'C2_{pid}-{k}'].at]
    walls = join(g('RK1-101', 'ABCD'))
    obs = c2.obstacles(P, F, B)
    hits = {n: round(v, 1) for n, o in obs.items() for v in [(walls ^ o).volume()] if v > 3.0}
    say(not hits, f'walls beside {len(obs)} parts of frame, boards and sensors', hits or 'no clash', '3 mm3')
    land = plan(walls, F.STRIP_Z[1] + .3)
    holes = shapely.union_all([shapely.Point(p).buffer(3.4) for p in F.WALL_X])
    off = F.BAND.difference(land).difference(holes)
    rest = [q for q in getattr(off, 'geoms', [off]) if q.area > 2]
    say(off.area < .01 * F.BAND.area, 'foot of the walls covers the seal strip of the metal plate', f'{100 * (1 - off.area / F.BAND.area):.1f} %, open at ' + (', '.join(f'({q.centroid.x:.0f}, {q.centroid.y:.0f}) {q.area:.0f} mm2' for q in rest) or 'no place'), '99 %')
    c = shapely.Point(F.BOARD.bounds[0], F.BOARD.bounds[1])
    near = [c.distance(o) for o in (D.pocket_plan('R3', 0.0), D.pocket_plan('R4', 0.0), D.pocket_plan('R1', 0.0), D.pocket_plan('R2', 0.0))]
    print(f'        land beside the corner of RK-PWR at ({c.x:.0f}, {c.y:.0f}): {min(near):.1f} mm from the board to the outer face of the wall')
    b = walls.bounding_box()
    say(b[2] >= F.STRIP_Z[1] - .01, 'the walls stand flat on the strip', f'lowest point {b[2]:.2f}', f'{F.STRIP_Z[1]:g}')
    out = walls - prism(D.outline(-.05), 0, 300)
    pad = box(D.CONN[0] - 25.1, -D.B - 9, 0, D.CONN[0] + 25.1, -D.B + 1, 200)
    say((out - pad).volume() < 5, 'nothing but the pad behind the connector stands out of the outline of the pod', f'{(out - pad).volume():.0f} mm3', '5 mm3')
    push('walls: front quarters go together across the car', g('RK1-101', 'A'), g('RK1-101', 'B'), (0, -1, 0))
    push('walls: rear quarters go together across the car', g('RK1-101', 'C'), g('RK1-101', 'D'), (0, -1, 0))
    push('walls: the front half goes onto the rear half along the car', g('RK1-101', 'AB'), g('RK1-101', 'CD'), (-1, 0, 0))
    first = [o for n, o in obs.items() if re.fullmatch(r'plate|heat_block|fan_plate|lug_.*|tie_bases|ground_stud', n)]
    push('walls: the ring goes down over plate, heat block and fan plate', [walls], first, (0, 0, -1), limit=3)
    push('metal ring and posts go down into the walls', [o for n, o in obs.items() if n == 'lid_ring' or n.startswith('post_')], [walls], (0, 0, -1), limit=3)
    push('camera posts go down through the wells', [o for n, o in obs.items() if n.startswith('cam_post_')], [walls], (0, 0, -1), limit=3)
    there = {'walls': walls} | {n: o for n, o in obs.items() if re.fullmatch(r'plate|heat_block|fan_plate|lug_.*|lid_ring|post_\d|cam_post_.*|conn_holder|spacer_.*|pod_gland.*|pod_vent|connector.*|c2_.*', n)}
    for n, pat, way, more in order.c2_ways():
        w = order.clear(join([o for k, o in obs.items() if re.fullmatch(pat, k)]), there | {k: o for k, o in obs.items() if any(re.fullmatch(e, k) for e in more)}, way)
        say(not w, f'C2 with walls, posts and ring in place: {n} goes in from above', w or 'free, way ' + ' '.join(str(tuple(round(float(v), 1) + 0.0 for v in q)) for q in way), '3 mm3')
    rod_ = lambda p, z, r: Manifold.cylinder(100, r, r, 32).translate((*p, z))
    keys = [('fan plate, before the walls stand', F.FAN_FOOT, F.PT + 6, 3.5, False), ('heat block', F.BLOCK_X, F.PT + 8, 3.5, True), ('RK-CAR', [p for p in Q.CAR_X if p != Q.CAR_PIN], 70, 2.0, True), ('shelves', [p for v in Q.SHELF_X.values() for p in v], 68, 3.0, True), ('inside fan', [(Q.IFAN['c'][0] + a, Q.IFAN['c'][1] + b) for a in (25, -25) for b in (25, -25)], 84, 3.0, True)]
    for n, pts, z, r, up in keys:
        w = {str(tuple(round(float(v)) for v in p)): round(x) for p in pts for x in [(rod_(p, z, r) ^ (walls if up else join([o for k, o in obs.items() if k.startswith(('plate', 'heat_block', 'lug_'))]))).volume()] if x > 1}
        say(not w, f'C2: straight way for the key from above, {n}', w or f'{len(pts)} screws free')
    push('lid goes onto the metal ring inside the walls', [P['pod_lid'].mesh()], [walls], (0, 0, -1), limit=3)
    for a, t, u in (('AB', 'front', (0, -1, 0)), ('CD', 'rear', (0, -1, 0))):
        push(f'dome: {t} quarters go together', g('RK1-110', a[0]), g('RK1-110', a[1]), u)
    push('dome: goes onto the walls from above', g('RK1-110', 'ABCD'), [walls], (0, 0, -1), limit=3)
    # places of the screws: free way for the key
    print(f'        walls {walls.volume() / 1000:.0f} cm3, that is {walls.volume() / 1000 * pr.MATERIAL["ASA"]["density"] / 1000:.2f} kg as solid ASA')


# ------------------------------------------------------------------ walls and overhangs
def thinnest(m, n=900, seed=3):
    """Wall thickness at points spread over the surface: way from the point inwards to the next face. Returns thickness and area share."""
    import trimesh
    v, f = arrays(m)
    T = trimesh.Trimesh(v, f, process=False)
    p, k = trimesh.sample.sample_surface(T, n, seed=seed)
    nn = T.face_normals[k]
    out = np.full(n, np.nan)
    for i in range(n):
        a = p[i] - nn[i] * .004
        h = m.ray_cast(tuple(a), tuple(a - nn[i] * 60))
        if len(h):
            r = h[0]
            if np.dot(np.asarray(r.normal), nn[i]) < -.7:                # the face behind runs nearly along
                out[i] = r.distance * 60
    return out


def walls_all(items):
    """For each piece: thickness that 99 % of the surface reach, share of the surface below the limit of the kind, share below 0.7 mm (less than two lines), the limit."""
    rows = {}
    for n, it in items.items():
        lim = {'C2 wall': pr.LIMIT['wall_wet'], 'C2 dome': pr.LIMIT['dome'], 'C1 dome': pr.LIMIT['dome']}.get(it.job, pr.LIMIT['wall'])
        t = thinnest(it.m)
        ok = np.isfinite(t)
        rows[n] = float(np.nanpercentile(t, 1)) if ok.any() else 99.0, float((t[ok] < lim - .1).sum()) / len(t), float((t[ok] < .7).sum()) / len(t), lim
    return rows


def overhang(it, h=.4):
    """Areas that hang free: for each layer the part that is more than 1.4 times the layer height (55 degrees) outside of the layer below. Returns the area in cm2 and the widest free span in mm."""
    m = it.m
    z1 = m.bounding_box()[5]
    low, total, wide, at = m.slice(h / 2), 0.0, 0.0, None
    for z in np.arange(1.5 * h, z1, h):
        c = m.slice(float(z))
        o = c - low.offset(1.43 * h, JoinType.Round, 2.0, 16)
        a = o.area()
        if a > .5:
            total += a
            while not (e := o.offset(-(wide / 2 + .5), JoinType.Miter, 2.0)).is_empty() and e.area() > .2:
                wide += 1.0
                at = float(z)
        low = c
    return total / 100, wide, at


# ------------------------------------------------------------------ main
WAY = {  # overlaps of printed pieces that are meant: reason stands in README.md
    'C1': ()}


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('stage', nargs='*')
    a.add_argument('--fast', action='store_true')
    a.add_argument('--out', type=Path, default=HERE)
    a = a.parse_args()
    data = json.loads((a.out / 'pieces.json').read_text())
    P = load()
    import make_print
    res = a.out / 'checks.json'
    keep = json.loads(res.read_text()) if res.exists() else {}
    for s in a.stage or data:
        group(f'== {s}: files')
        items = read(a.out, s, data[s])
        plates(a.out, data[s], items)
        first_layer(items, data[s])
        was = data[s]['cad']
        now = cad_state(P, was)
        new = [n for n in was if n not in now or any(abs(x - y) > max(.11, 1e-4 * abs(x) * (i == 0)) for i, (x, y) in enumerate(zip(was[n], now[n])))]
        say(not new, 'the print files belong to the CAD model that is loaded now', f'changed since then: {", ".join(new)}. Run make_print.py again' if new else f'{len(was)} CAD parts as they were')
        if s != 'T':
            group(f'== {s}: against the CAD model')
            _, changes, _ = make_print.collect(s, P)
            compare(P, items, changes, skip=('pod_body', 'pod_seam_mesh_') if s == 'C2' else ())
            group(f'== {s}: joints')
            joints_c1(items) if s == 'C1' else walls_c2(P, items, data)
            group(f'== {s}: clashes of printed pieces')
            clashes('no two pieces in the same place', [(f'{it.name}{"" if len(it.at) == 1 else "#" + str(i + 1)}', m) for it in items.values() for i, m in enumerate(it.at)], known=WAY.get(s, ()))
        if not a.fast:
            group(f'== {s}: walls and overhangs')
            w = walls_all(items)
            edge = {n: f'{100 * r[2]:.0f} %' for n, r in w.items() if r[2] > (.08 if s != 'C2' else .02)}
            say(not edge, 'share of each piece that is thinner than 0.7 mm: feather edges that the slicer leaves out', edge or f'at most {100 * max(r[2] for r in w.values()):.1f} %', '8 %, C2 2 %')
            thin = {n: f'{r[0]:.1f}' for n, r in w.items() if r[1] > .02}
            print('        more than 2 % of the surface below the limit of the kind (1.2 mm, dome 2.5, walls of C2 3.0), thickness in mm: ' + (', '.join(f'{n[len(s) + 1:]} {t}' for n, t in thin.items()) or 'none'))
            o = {n: overhang(it) for n, it in items.items()}
            free = {n: f'{r[1]:.0f} mm at z {r[2]:.0f}' for n, r in o.items() if r[1] > pr.LIMIT['bridge'] and not items[n].support}
            say(all(o[n][1] <= pr.LIMIT['bridge_hidden'] for n in free), f"pieces without support have no free span above {pr.LIMIT['bridge_hidden']:g} mm. Above {pr.LIMIT['bridge']:g} mm", free or 'none')
            sup = {n: r for n, r in o.items() if items[n].support}
            print('        faces that need support, cm2: ' + (', '.join(f'{n[len(s) + 1:]} {r[0]:.0f}' for n, r in sup.items()) or 'none'))
            keep[s] = {n: dict(thin=round(w[n][0], 2), below=round(w[n][1], 3), overhang_cm2=round(o[n][0], 1), span=o[n][1]) for n in items}
            res.write_text(json.dumps(keep, indent=0) + '\n')
    print(f"\n{NUM['done']} checks, {len(BAD)} failed" + (': ' + '; '.join(BAD) if BAD else ''))
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
