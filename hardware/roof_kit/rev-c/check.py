"""Checks of the pod: parts that overlap, the view of every sensor, mass, size, heat.

    python check.py            exit code 1 when a check fails
"""
import itertools
import math
import sys

import numpy as np
import trimesh

import heat
import pod as K

FIRST = 1080 * 1120 * 390 / 1e6          # litres, box around the first design with its roof frame, git b327167
bad = []


def say(ok, text):
    print('ok  ' if ok else 'FAIL', text)
    if not ok:
        bad.append(text)


# pairs that touch or are pressed together on purpose
PRESSED = [('pod_body', 'mount_screws'), ('seat', 'seat_screws')]


def solid(p):
    return K.comp(p.shape.vals() if hasattr(p.shape, 'vals') else [p.shape])


def mesh(p):
    v, f = solid(p).tessellate(.08, .15)
    return trimesh.Trimesh([q.toTuple() for q in v], f)


def clashes(ps):
    """Every pair of parts whose boxes overlap. The cover is tested with its mesh, because its many faces make the exact way slow."""
    sh = {p.name: solid(p) for p in ps}
    bb = {n: s.BoundingBox() for n, s in sh.items()}
    near = lambda A, B: all(getattr(A, k + 'min') < getattr(B, k + 'max') - .02 and getattr(B, k + 'min') < getattr(A, k + 'max') - .02 for k in 'xyz')
    cover = mesh(next(p for p in ps if p.name == 'pod_cover'))
    out = []
    for p, q in itertools.combinations(ps, 2):
        a, b = p.name, q.name
        if not near(bb[a], bb[b]) or (a, b) in PRESSED:
            continue
        if 'pod_cover' in (a, b):
            o = mesh(q if a == 'pod_cover' else p)
            pts = np.vstack([o.vertices, trimesh.sample.sample_surface(o, 3000, seed=1)[0]])
            pts = pts[cover.contains(pts)]
            v = int((trimesh.proximity.closest_point(cover, pts)[1] > .25).sum()) if len(pts) else 0      # points deeper than 0.25 mm inside the sheet
        else:
            v = sum(abs(s.Volume()) for s in sh[a].intersect(sh[b]).Solids())
        if v > 1:
            out.append((round(v), a, b))
    return sorted(out, reverse=True)


def scene(ps):
    m = {p.name: mesh(p) for p in ps}
    names = list(m)
    all_ = trimesh.util.concatenate([m[n] for n in names])
    owner = np.repeat(np.arange(len(names)), [len(m[n].faces) for n in names])
    return names, all_, owner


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
    sc = scene(ps)
    for n, (x, y, yaw, fov) in K.CAM.items():
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        hs = np.linspace(-fov / 2, fov / 2, 25)
        half = 36 if fov > 60 else 12
        vs = np.linspace(-half, half, 19)
        hit = look(sc, np.array([x - 5 * c, y - 5 * s, K.ZSENS]), fan(yaw, hs, vs), (f'window_{n}', f'camera_{n}'))
        who = {}
        for h, v in zip(hit, np.repeat(vs, len(hs))):
            if h:
                who.setdefault(h.rsplit('_', 1)[0] if h[-1].isdigit() else h, []).append(v)
        share = sum(h is not None for h in hit) / len(hit)
        own = [k for k in who if k.startswith(('pod_', 'window', 'camera', 'rear_'))]
        top = max((max(v) for v in who.values()), default=None)
        say(not own and (top is None or top < -3), f'camera {n}: picture {fov} x {2 * half} degrees, {100 * share:.1f} % covered by ' + (', '.join(f'{k} (below {max(v):.0f} degrees)' for k, v in who.items()) or 'nothing'))
    for n, q in K.RADARS.items():
        c, s = math.cos(math.radians(q)), math.sin(math.radians(q))
        hs, vs = np.linspace(-60, 60, 25), np.linspace(-15, 15, 11)
        hit = look(sc, np.array([K.FACE * c, K.FACE * s, K.ZSENS]), fan(q, hs, vs), (f'radar_{n}',))
        low = {h.rsplit('_', 1)[0] for h in hit if h}
        top = max((v for h, v in zip(hit, np.repeat(vs, len(hs))) if h), default=None)
        say(low <= {'rail', 'crossbar', 'foot'} and (top is None or top <= -5), f'radar {n}: 120 x 30 degrees' + (f', {" and ".join(sorted(low))} below {top:.0f} degrees, free above' if low else ' free'))
    if lidar:
        z = K.ZC + K.DISC_T + 47
        hit = look(sc, np.array([0, 0, z]), fan(0, np.arange(0, 360, 4), [-15, -13, -8, 0, 15]), ('lidar',))
        say(not any(hit), f'lidar: 360 degrees, 15 down to 15 up free, optical centre {z:.0f} mm above the crossbar' + (f', in the way: {set(filter(None, hit))}' if any(hit) else ''))


def numbers(ps):
    pod = K.pod_parts(ps)
    kg = sum(p.mass or 0 for p in pod) + .35
    r = sum(p.mass or 0 for p in ps if p.group == 'rails')
    b = [solid(p).BoundingBox() for p in pod]
    ext = [max(getattr(q, k + 'max') for q in b) - min(getattr(q, k + 'min') for q in b) for k in 'xyz']
    vol = ext[0] * ext[1] * ext[2] / 1e6
    print(f'     pod {ext[0]:.0f} x {ext[1]:.0f} x {ext[2]:.0f} mm, {kg:.1f} kg with 0.35 kg for wires and small parts, rails and feet {r:.1f} kg')
    say(vol < .25 * FIRST, f'space taken {vol:.1f} l, first design {FIRST:.0f} l, limit is a quarter')
    say(max(ext[:2]) <= 320, 'body and cover fit on the bed of the printer, 330 x 320 mm')
    for m, (w, lim) in heat.MODULE.items():
        for f in (2, 1):
            t = heat.plate(w, heat.OTHER[m], 45, f)
            say(t <= lim, f'{m} at {w} W, 45 C outside, sun, {f} fan(s): module plate {t:.0f} C, limit {lim} C')


if __name__ == '__main__':
    lidar = '--cap' not in sys.argv
    ps = K.build(lidar=lidar, ctx=False)
    c = clashes(ps)
    say(not c, f'{len(ps)} parts, no part in another one' if not c else f'parts in one another: {c}')
    b = K.cover().val()
    say(b.isValid() and mesh(next(p for p in ps if p.name == 'pod_cover')).is_watertight, 'cover is one closed solid')
    views(K.build(lidar=lidar, ctx=True), lidar)
    numbers(ps)
    print('FAILED' if bad else 'all checks passed')
    sys.exit(bool(bad))
