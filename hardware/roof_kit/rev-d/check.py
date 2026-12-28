"""Checks of the unit: parts that overlap, cables, the view of every sensor, mass, size, heat.

    python check.py [--cap]            exit code 1 when a check fails
"""
import itertools
import math
import sys

import numpy as np
import trimesh

import heat
import unit as K

FIRST = 1080 * 1120 * 390 / 1e6          # litres, box around the first design with its roof frame, git b327167
bad = []


def say(ok, text):
    print('ok  ' if ok else 'FAIL', text, flush=True)
    if not ok:
        bad.append(text)


# pairs that touch or are pressed together on purpose
PRESSED = [('lidar_foot', 'seat_screws'), ('bridge', 'spacers')]


def solid(p):
    return K.comp(p.shape.vals() if hasattr(p.shape, 'vals') else [p.shape])


def mesh(p):
    v, f = solid(p).tessellate(.08, .15)
    return trimesh.Trimesh([q.toTuple() for q in v], f)


def clashes(ps):
    """Every pair of parts whose boxes overlap, exact. Printed fields and marks on the belt do not count."""
    ps = [p for p in ps if not p.name.startswith(('inlay_', 'wordmark_', 'cable_'))]
    sh = {p.name: solid(p) for p in ps}
    bb = {n: s.BoundingBox() for n, s in sh.items()}
    near = lambda A, B: all(getattr(A, k + 'min') < getattr(B, k + 'max') - .02 and getattr(B, k + 'min') < getattr(A, k + 'max') - .02 for k in 'xyz')
    out = []
    for a, b in itertools.combinations(sh, 2):
        if near(bb[a], bb[b]) and (a, b) not in PRESSED and (b, a) not in PRESSED:
            v = sum(abs(s.Volume()) for s in sh[a].intersect(sh[b]).Solids())
            if v > 1:
                out.append((round(v), a, b))
    return sorted(out, reverse=True)


def wires(ps, lidar):
    """Distance of every cable from all other parts, apart from its two ends."""
    rest = trimesh.util.concatenate([mesh(p) for p in ps if not p.name.startswith(('cable_', 'inlay_', 'wordmark_', 'fan_rotor'))])
    names = np.concatenate([[p.name] * len(mesh(p).faces) for p in ps if not p.name.startswith(('cable_', 'inlay_', 'wordmark_', 'fan_rotor'))])
    out = []
    for n, d, p in K.cables(lidar)[0]:
        q = K.tube(p, d)[1]
        q = np.concatenate([np.linspace(a, b, max(2, int(np.linalg.norm(b - a) / 4))) for a, b in zip(q[:-1], q[1:])])
        q = q[(np.linalg.norm(q - q[0], axis=1) > 24) & (np.linalg.norm(q - q[-1], axis=1) > 6)]
        _, dist, tri = trimesh.proximity.closest_point(rest, q)
        for i in np.where(dist < d / 2 - .3)[0]:
            out.append((n, str(names[tri[i]]), q[i].round().tolist(), round(float(dist[i]), 1)))
    return out


def scene(ps):
    m = {p.name: mesh(p) for p in ps}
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


def views(ps, lidar):
    sc = scene([p for p in ps if p.group in ('skin', 'sensors', 'crossbars')])
    for n in K.CAM:
        (x, y, yaw), fov = K.at(n), K.CAM[n][3]
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        hs = np.linspace(-fov / 2, fov / 2, 25)
        half = 36 if fov > 60 else 12
        vs = np.linspace(-half, half, 19)
        hit = look(sc, np.array([x - 2 * c, y - 2 * s, K.ZS]), fan(yaw, hs, vs), (f'camera_{n}', 'inlay'))
        own = sorted({h for h in hit if h and not h.startswith('crossbar')})
        top = max((v for h, v in zip(hit, np.repeat(vs, len(hs))) if h), default=None)
        share = sum(h is not None for h in hit) / len(hit)
        say(not own and (top is None or top < -3), f'camera {n}: picture {fov} x {2 * half} degrees, ' + (f'crossbar in {100 * share:.0f} % of it, only lower than {top:.0f} degrees' if top is not None else 'nothing in it') + (f', own parts in it: {own}' if own else ''))
    for n, q in K.RADARS.items():
        x, y = K.corner(q)
        hs, vs = np.linspace(-75, 75, 31), np.linspace(-12, 12, 9)
        hit = look(sc, np.array([x, y, K.ZS]), fan(q, hs, vs), (f'radar_{n}', 'inlay', 'tub'))
        low = {h for h in hit if h and not h.startswith('crossbar')}
        top = max((v for h, v in zip(hit, np.repeat(vs, len(hs))) if h), default=None)
        say(not low and (top is None or top <= -3), f'radar {n}: 150 x 24 degrees' + (f', crossbar only lower than {top:.0f} degrees' if top is not None else ' free') + (f', in the way: {low}' if low else ''))
    if lidar:
        z = K.ZLID + 38.5                # ASSUMED: optical centre in the middle of the window
        for v in (-15.84, -15, -14, -13.5, -12):
            hit = look(sc, np.array([0, 0, z]), fan(0, np.arange(0, 360, 3), [v]), ('lidar_base', 'lidar_window', 'lidar_cap'))
            if not any(hit):
                break
            print(f'     lidar, {v} degrees: {sum(h is not None for h in hit) / len(hit) * 100:.0f} % of the circle ends on {sorted(set(filter(None, hit)))}')
        up = look(sc, np.array([0, 0, z]), fan(0, np.arange(0, 360, 3), [-8, 0, 8, 15.84]), ('lidar_base', 'lidar_window', 'lidar_cap'))
        say(v <= -13.5 and not any(hit) and not any(up), f'lidar: free all around from {v} to 15.84 degrees, optical centre {z:.0f} mm above the crossbars')


def numbers(ps):
    own = K.unit_parts(ps)
    kg = sum(p.mass or 0 for p in own) + .8
    b = np.array([mesh(p).bounds for p in own if not p.name.startswith(('inlay', 'wordmark'))])
    lo, hi = b[:, 0].min(0), b[:, 1].max(0)
    ext = hi - lo
    vol = ext[0] * ext[1] * ext[2] / 1e6
    print(f'     unit {ext[0]:.0f} x {ext[1]:.0f} x {ext[2]:.0f} mm, top {hi[2]:.0f} mm above the crossbars, {kg:.1f} kg with 0.8 kg for screws and small parts')
    say(vol < .25 * FIRST, f'space taken {vol:.0f} l, first design {FIRST:.0f} l, limit is a quarter')
    for m, (w, lim) in heat.MODULE.items():
        t = heat.plate(w, heat.OTHER[m], 45, 1.0)
        say(t <= lim, f'{m} at {w} W, 45 C outside, sun, car standing, both fans at full speed: module plate {t:.0f} C, limit {lim} C')


if __name__ == '__main__':
    lidar = '--cap' not in sys.argv
    ps = list(K.build(lidar=lidar, ctx=True))
    for n in ('lid', 'tub'):
        p = next(p for p in ps if p.name == n)
        say(solid(p).isValid() and len(solid(p).Solids()) == 1 and mesh(p).is_watertight, f'{n} is one closed solid')
    c = clashes([p for p in ps if p.group != 'crossbars'] + [p for p in ps if p.group == 'crossbars'])
    say(not c, f'{len(ps)} parts, no part in another one' if not c else f'parts in one another: {c}')
    w = wires(ps, lidar)
    say(not w, 'cables clear of all parts' if not w else f'cables touch: {sorted({(a, b, *c, d) for a, b, c, d in w})}')
    views(ps, lidar)
    numbers(ps)
    print('FAILED' if bad else 'all checks passed')
    sys.exit(bool(bad))
