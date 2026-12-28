"""Checks of the unit: overlaps, loose parts, cables, service, the view of every sensor on two real SUVs, size, mass, heat.

    python check.py [--cap] [parts] [joined] [cables] [service] [view] [numbers]        no word: all. Exit code 1 when a check fails

The view check wants embreex (pip install embreex), without it trimesh is very slow.
"""
import collections
import itertools
import math
import multiprocessing
import os
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor

import cadquery as cq
import numpy as np
import shapely
import trimesh
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from scipy.spatial import cKDTree

import heat
import sight
import unit as K

FIRST = 1080 * 1120 * 390 / 1e6          # litres, box around the first design with its roof frame, git b327167
CORES = min(4, os.cpu_count() or 1)
bad = []


def say(ok, text):
    print('ok  ' if ok else 'FAIL', text, flush=True)
    if not ok:
        bad.append(text)


# pairs that are pressed together on purpose
PRESSED = [('lidar_seat', 'seat_screws'), ('head', 'band'), ('shell', 'shell_clips')]
LOOK_ONLY = ('wordmark_', 'cable_')


def solid(p):
    return K.comp(p.shape.vals() if hasattr(p.shape, 'vals') else [p.shape])


def mesh(p, tol=.1):
    v, f = solid(p).tessellate(tol, .2)
    return trimesh.Trimesh([q.toTuple() for q in v], f)


# ------------------------------------------------------------------ parts in one another
def _pairs(job):
    """Overlaps of one share of the pairs. Compared solid by solid, only where the boxes around them meet."""
    folder, names, k = job
    box = lambda q: (lambda b: np.array([b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax]))(q.BoundingBox())
    sh = {n: [(q, box(q)) for q in cq.Shape.importBrep(f'{folder}/{n}.brep').Solids()] for n in names}
    near = lambda a, b: (a[:3] < b[3:] - .02).all() and (b[:3] < a[3:] - .02).all()
    todo = []
    for a, b in itertools.combinations(sh, 2):
        if (a, b) not in PRESSED and (b, a) not in PRESSED:
            todo += [(a, b, p, q) for p, bp in sh[a] for q, bq in sh[b] if near(bp, bq)]
    out = collections.Counter()
    for a, b, p, q in todo[k::CORES]:
        out[a, b] += sum(abs(s.Volume()) for s in p.intersect(q).Solids())
    return out, len(todo)


def clashes(ps):
    """Every pair of parts whose boxes overlap, exact. Fresh processes, because the CAD kernel does not survive a fork."""
    ps = [p for p in ps if not p.name.startswith(LOOK_ONLY)]
    with tempfile.TemporaryDirectory() as t, ProcessPoolExecutor(CORES, mp_context=multiprocessing.get_context('spawn')) as ex:
        for p in ps:
            solid(p).exportBrep(f'{t}/{p.name}.brep')
        r = list(ex.map(_pairs, [(t, [p.name for p in ps], k) for k in range(CORES)]))
    n = sum((q for q, _ in r), collections.Counter())
    return sorted(((round(v), a, b) for (a, b), v in n.items() if v > 1), reverse=True), r[0][1]


def parts(ps, lidar):
    for n in ('lid', 'shell', 'hatch', 'head', 'band', 'base_plate', 'sensor_plate', 'bridge', 'tray'):
        s = solid(next(p for p in ps if p.name == n))
        if not (s.isValid() and len(s.Solids()) == 1):
            say(False, f'{n} is not one closed solid')
    c, n = clashes(ps)
    say(not c, f'{len(ps)} parts, {n} pairs of solids compared, none inside another' if not c else f'parts in one another: {c}')


# ------------------------------------------------------------------ nothing floats
def joined(ps, lidar):
    """Every body touches a neighbour (0.3 mm at most), and so on down to the base plate. Heat path of the computer the same way."""
    ps = [p for p in ps if p.group != 'crossbars' and not p.name.startswith(('wordmark_', 'fan_rotor'))]
    name, m, pts = [], [], []
    for p in ps:
        wire = p.name.startswith(('cable_', 'panel_wires'))
        for q in [solid(p)] if wire else solid(p).Solids():
            v, f = q.tessellate(*((.6, 1.2) if wire else (.1, .3)))
            t = trimesh.Trimesh([k.toTuple() for k in v], f, process=False)
            name.append(p.name), m.append(t), pts.append(np.vstack([t.vertices, trimesh.sample.sample_surface(t, int(t.area / 9) + 40, seed=1)[0]]))
    tree = [cKDTree(p) for p in pts]
    lo, hi = np.array([t.bounds[0] for t in m]), np.array([t.bounds[1] for t in m])
    root = list(range(len(m)))

    def top(i):
        while root[i] != i:
            root[i] = root[root[i]]
            i = root[i]
        return i

    def near(i, j):
        """Smallest distance from points on one body to the surface of the other, both ways."""
        d = 9.0
        for a, b in ((i, j), (j, i)) if len(pts[i]) < len(pts[j]) else ((j, i), (i, j)):
            p = pts[a][((pts[a] > lo[b] - .3) & (pts[a] < hi[b] + .3)).all(1)]
            if len(p) and d > .3:
                k = np.argsort(tree[b].query(p)[0])[:60]
                d = min(d, trimesh.proximity.closest_point(m[b], p[k])[1].min())
        return d

    size = np.prod(hi - lo, axis=1)
    todo = [(size[i] * size[j], i, j) for i in range(len(m)) for j in np.nonzero(((lo < hi[i] + .3) & (hi > lo[i] - .3)).all(1))[0] if i < j]
    for _, i, j in sorted(todo):
        if top(i) != top(j) and near(i, j) <= .3:
            root[top(i)] = top(j)
    base = top(name.index('base_plate'))
    loose = sorted({name[i] for i in range(len(m)) if top(i) != base})
    say(not loose, f'{len(m)} bodies, each one touches its neighbour down to the base plate, nothing floats' if not loose else f'not attached: {loose}')
    path = ('carrier_posts', 'carrier'), ('jetson_module', 'jetson_plate'), ('jetson_plate', 'module_pad'), ('module_pad', 'case'), ('case', 'carrier_posts'), ('case', 'heat_sink')
    open_ = [q for q in path if min(near(i, j) for i in range(len(m)) if name[i] == q[0] for j in range(len(m)) if name[j] == q[1]) > .05]
    say(not open_, 'heat path closed: module, gel pad, floor of the box, heat sink' if not open_ else f'gap in the heat path: {open_}')


# ------------------------------------------------------------------ cables
def wires(ps, lidar):
    """Distance of every cable from all other parts and from the other cables, apart from its two ends."""
    rest = [p for p in ps if not p.name.startswith(LOOK_ONLY + ('fan_rotor', 'panel_wires')) and p.group != 'crossbars']
    ms = [mesh(p) for p in rest]
    me = trimesh.util.concatenate(ms)
    names = np.repeat([p.name for p in rest], [len(m.faces) for m in ms])
    out, lines = [], {}
    for n, d, p in K.cables(lidar):
        q = K.tube(p, d)[1]
        q = np.concatenate([np.linspace(a, b, max(2, int(np.linalg.norm(b - a) / 4))) for a, b in zip(q[:-1], q[1:])])
        lines[n] = (d, q)
        q = q[(np.linalg.norm(q - q[0], axis=1) > 9) & (np.linalg.norm(q - q[-1], axis=1) > 9)]
        _, dist, tri = trimesh.proximity.closest_point(me, q)
        for i in np.where(dist < d / 2 - .3)[0]:
            out.append((n, str(names[tri[i]]), q[i].round().tolist(), round(float(dist[i]), 1)))
    for a, b in itertools.combinations(lines, 2):
        d = np.linalg.norm(lines[a][1][:, None] - lines[b][1][None], axis=2)
        i, j = np.unravel_index(d.argmin(), d.shape)
        if d[i, j] < (lines[a][0] + lines[b][0]) / 2 - .5:
            out.append((a, b, lines[a][1][i].round().tolist(), round(float(d[i, j]), 1)))
    return out


def cables(ps, lidar):
    w = wires(ps, lidar)
    say(not w, f'{len(K.cables(lidar))} cables clear of all parts and of each other' if not w else f'cables touch: {w}')


# ------------------------------------------------------------------ service
def touches(tool, ps):
    """Names of the parts that a body cuts by more than 1 mm3."""
    box = lambda q: (lambda b: np.array([b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax]))(q.BoundingBox())
    t, out = box(tool), set()
    for p in ps:
        for q in solid(p).Solids():
            u = box(q)
            if (t[:3] < u[3:]).all() and (u[:3] < t[3:]).all() and p.name not in out and sum(s.Volume() for s in tool.intersect(q).Solids()) > 1:
                out.add(p.name)
    return out


def service(ps, lidar):
    """Covers and computer come off the way the guide says, with everything else in place."""
    gone = ('lid', 'lid_lip', 'lid_fasteners', 'hatch', 'edge_hatch', 'locks', 'shell', 'edge_shell', 'shell_clips', 'wordmark_left', 'wordmark_right')
    stay = [p for p in ps if p.name not in gone and p.group != 'crossbars']
    # body: no corner of a part that stays may leave the room inside the body, at any height of the body
    v = np.concatenate([mesh(p).vertices for p in stay])
    hit = 0
    for z in np.arange(K.BODY[0] + 8, K.BODY[1] + .1, 4.0):
        w = K.outline(*K.sec(z, K.WALL))
        room = shapely.Polygon([w.positionAt(t).toTuple()[:2] for t in np.linspace(0, 1, 200, endpoint=False)])
        above = v[(v[:, 2] >= z - 2)]                                      # everything above this height passes it on the way
        hull = shapely.MultiPoint(above[:, :2]).convex_hull
        hit = max(hit, hull.difference(room).area)
    tabs = set()
    for s in solid(next(p for p in ps if p.name == 'shell_clips')).Solids():
        b = s.BoundingBox()
        tabs |= touches(K.bx(b.xmin, b.xmax, b.ymin, b.ymax, b.zmax, 420).val(), [p for p in stay if p.name != 'grille'])
    say(hit < 1 and not tabs, 'body lifts off upwards over the head, lid and hatch removed' if hit < 1 and not tabs else f'body hits something on its way up: {hit:.0f} mm2, {tabs}')
    # computer
    b = K.comp([solid(p) for p in ps if p.group in ('box', 'boards')]).BoundingBox()
    hit = touches(K.bx(b.xmin - 400, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax).val(), [p for p in ps if p.group not in ('box', 'boards', 'cabling', 'crossbars') and p.name not in ('hatch', 'edge_hatch', 'locks')])
    say(not hit, f'computer slides out to the rear, {b.ylen:.0f} x {b.zlen:.0f} mm, nothing in its way' if not hit else f'in the way of the computer: {hit}')
    say(K.RHOLE > max(K.LIDAR[0] / 2, K.RSEAT), f'lid lifts off over the lidar: opening {2 * K.RHOLE:.0f} mm, foot {2 * K.RSEAT:.0f} mm, lidar {K.LIDAR[0]:.0f} mm')


# ------------------------------------------------------------------ view
def scene(ps):
    m = {p.name: mesh(p, .3) for p in ps}
    names = list(m)
    return names, trimesh.util.concatenate([m[n] for n in names]), np.repeat(np.arange(len(names)), [len(m[n].faces) for n in names])


def look(sc, start, dirs, skip):
    """Name of the first part on every ray, None when it goes free."""
    names, me, owner = sc
    loc, ray, tri = me.ray.intersects_location(np.repeat([start], len(dirs), 0), dirs)
    best = {}
    for p, r, t in zip(loc, ray, tri):
        n, d = names[owner[t]], np.linalg.norm(p - start)
        if not n.startswith(skip) and (r not in best or d < best[r][0]):
            best[r] = (d, n)
    return [best.get(k, (0, None))[1] for k in range(len(dirs))]


def fan(yaw, hs, vs):
    y, v = np.meshgrid(np.radians(yaw + np.asarray(hs)), np.radians(vs))
    y, v = y.ravel(), v.ravel()
    return np.c_[np.cos(v) * np.cos(y), np.cos(v) * np.sin(y), np.sin(v)]


def cams(x=0.0, z=0.0, scale=1.0):
    """The eight cameras: eye 3 mm behind the front of the lens. Unit at x, z in the frame of the car."""
    out = []
    for n, (f, _, p, pic) in K.CAM.items():
        e = np.array(K.camera_point(n, 1.6)) * scale + (x, 0, z)
        out.append(sight.Cam(n, e, K.YAW[f], -p, pic))
    return out


def view(ps, lidar):
    sc = scene([p for p in ps if p.group in ('skin', 'sensors', 'crossbars', 'mounts')])
    for c in cams():
        hit = look(sc, c.p, c.rays(48, 38), (f'camera_{c.name}',))
        own, share = sorted({h for h in hit if h and not h.startswith(('crossbar', 'runner'))}), sum(h is not None for h in hit) / len(hit)
        say(not own and share < .06, f'camera {c.name}: {c.lens[0]} x {c.lens[1]} degrees, ' + (f'crossbar in {100 * share:.0f} % of the picture' if share else 'nothing of the unit or the crossbars in the picture') + (f', own parts: {own}' if own else ''))
    for n, q in K.RADARS.items():
        p, d = K.radar_place(n)
        c, s = math.cos(math.radians(q)), math.sin(math.radians(q))
        hit = look(sc, np.array([p[0] - (d - .5) * c, p[1] - (d - .5) * s, K.ZC]), fan(q, np.linspace(-75, 75, 31), np.linspace(-12, 12, 9)), (f'radar_{n}', 'band'))
        frame = sum(h == 'head' for h in hit) / len(hit)
        own = {h for h in hit if h and h != 'head'}
        say(not own and frame < .12, f'radar {n}: 150 x 24 degrees through the black liner, white frame at the edge of {100 * frame:.0f} % of it' + (f', in the way: {own}' if own else ''))
    if lidar:
        z = K.ZLID + 38.5                # ASSUMED: optical centre in the middle of the window
        o = np.array([K.X0, 0, z])
        for v in (-15.84, -15, -14, -13.5, -12):
            hit = look(sc, o, fan(0, np.arange(0, 360, 3), [v]), ('lidar_base', 'lidar_window', 'lidar_cap'))
            if not any(hit):
                break
            print(f'     lidar, {v} degrees: {sum(h is not None for h in hit) / len(hit) * 100:.0f} % of the circle ends on {sorted(set(filter(None, hit)))}')
        up = look(sc, o, fan(0, np.arange(0, 360, 3), [-8, 0, 8, 15.84]), ('lidar_base', 'lidar_window', 'lidar_cap'))
        say(v <= -13.5 and not any(hit) and not any(up), f'lidar: free all around from {v} to 15.84 degrees, optical centre {z:.0f} mm above the crossbars')
    around(sc)


def around(sc):
    """All eight cameras on two SUVs, with the body of the car, the crossbars and the unit in the way."""
    unit = sc[1].submesh([[i for i in range(len(sc[2])) if not sc[0][sc[2][i]].startswith('camera_')]], append=True)
    for name, c in sight.CARS.items():
        u = unit.copy()
        u.apply_scale(.001)
        u.apply_translation((c['x'], 0, c['bar']))
        body = sight.car(name)
        me, eyes, s = trimesh.util.concatenate([body, u]), cams(c['x'], c['bar'], .001), sight.Around(body)
        a = np.radians(np.arange(0, 360, 1.0))
        rim = {(r, h): sight.seen(me, eyes, np.c_[r * np.cos(a), r * np.sin(a), np.full(len(a), h)]) for r, h in ((6, 1.4), (6, 1.8), (8, .8), (8, 1.4), (8, 1.8), (30, .8), (30, 1.8))}
        gap = {k: int((v == 0).sum()) for k, v in rim.items() if (v == 0).any()}
        say(not gap, f'{name} SUV: seen in all 360 directions around the middle of the car: a person from 6 m, an object 0.8 m high from 8 m' if not gap else f'{name} SUV: directions without a camera: {gap}')
        g, k = s.dist(s.ground(me, eyes)), s.dist(s.child(me, eyes))
        f = lambda d: f"front {d['front']:.1f}, rear {d['rear']:.1f}, sides {max(d['left'], d['right']):.1f} m, {d['area']:.0f} m2"
        print(f'     {name} SUV, hidden from the bumper on: ground {f(g)}. Object 0.8 m high {f(k)}')
        lim = dict(big=(1.6, 4.6, 1.9, 45), mid=(.7, 1.6, 1.4, 13))[name]
        say(all(v < l for v, l in zip((k['front'], k['rear'], max(k['left'], k['right']), k['area']), lim)), f'{name} SUV: close range as designed')


# ------------------------------------------------------------------ size, mass, heat
def numbers(ps, lidar):
    own = K.unit_parts(ps)
    kg = lambda g: sum(p.mass or 0 for p in own if p.group in g)
    total, out = sum(p.mass or 0 for p in own) + .8, kg(('box', 'boards'))
    b = Bnd_Box()                       # from the exact surfaces, not from the triangles of an earlier check
    BRepBndLib.AddOptimal_s(K.comp([solid(p) for p in own if not p.name.startswith('wordmark')]).wrapped, b, False, False)
    x0, y0, z0, x1, y1, z1 = b.Get()
    vol = (x1 - x0) * (y1 - y0) * (z1 - z0) / 1e6
    print(f'     unit {x1 - x0:.0f} x {y1 - y0:.0f} x {z1 - z0:.0f} mm, top {z1:.0f} mm above the crossbars, {total:.1f} kg with 0.8 kg for screws. The computer that slides out is {out:.1f} kg of it')
    say(vol < .25 * FIRST, f'space taken {vol:.0f} l, first design {FIRST:.0f} l, limit is a quarter')
    for m, (w, lim) in heat.MODULE.items():
        t = heat.plate(w, heat.OTHER[m], 45, 1.0)
        say(t <= lim, f'{m} at {w} W, 45 C outside, sun, car standing, both fans at full speed: module plate {t:.0f} C, limit {lim} C')


if __name__ == '__main__':
    lidar, want = '--cap' not in sys.argv, [a for a in sys.argv[1:] if a[0] != '-']
    ps = list(K.build(lidar=lidar))
    for f in (parts, joined, cables, service, view, numbers):
        if not want or f.__name__ in want:
            f(ps, lidar)
    print('FAILED' if bad else 'all checks passed')
    sys.exit(bool(bad))
