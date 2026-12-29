"""What the cameras see around a real car. Rays against the car body, the crossbars and the unit itself.

Car frame: x forward from the middle of the car, y left, z up from the ground, metres. Lenses are equidistant.
Close range object: cylinder 0.8 m high and 0.3 m wide, the test object of UN Regulation 158. It counts as seen
when its top 150 mm show over the full width.
"""
import math
from pathlib import Path

import numpy as np
import trimesh

# big: Nissan Patrol size, 1.91 m to the roof. mid: Lexus RX size, about 1.58 m. bar: top of the crossbars.
# x: place of the unit, so far forward that the front camera looks just over the edge of the roof and the hood in one line
CARS = {'big': dict(bar=1.960, x=-.75), 'mid': dict(bar=1.620, x=-.60)}


def car(name):
    d = np.load(Path(__file__).with_name('cars.npz'))
    return trimesh.Trimesh(d[name + '_V'] / 1000, d[name + '_F'].astype(int), process=False)


class Cam:
    def __init__(s, name, pos, yaw, pitch, lens):
        s.name, s.p, s.lens = name, np.array(pos, float), lens
        y, p = math.radians(yaw), math.radians(pitch)
        f = np.array([math.cos(y) * math.cos(p), math.sin(y) * math.cos(p), math.sin(p)])
        l = np.array([-math.sin(y), math.cos(y), 0])
        s.R = np.array([f, l, np.cross(f, l)])                  # forward, left, up

    def inside(s, P):
        """Which points lie in the picture."""
        d = (P - s.p) @ s.R.T
        d /= np.linalg.norm(d, axis=1)[:, None]
        a, q = np.degrees(np.arccos(np.clip(d[:, 0], -1, 1))), np.hypot(d[:, 1], d[:, 2]) + 1e-12
        return (np.abs(d[:, 1]) / q * a <= s.lens[0] / 2) & (np.abs(d[:, 2]) / q * a <= s.lens[1] / 2)

    def rays(s, w, h):
        u, v = np.meshgrid((np.arange(w) + .5) / w * 2 - 1, 1 - (np.arange(h) + .5) / h * 2)
        a, b = u.ravel() * s.lens[0] / 2, v.ravel() * s.lens[1] / 2
        t, q = np.radians(np.hypot(a, b)), np.hypot(a, b) + 1e-12
        return np.c_[np.cos(t), -a / q * np.sin(t), b / q * np.sin(t)] @ s.R


def free(mesh, e, P):
    """Points P with nothing between them and the eye e."""
    D = P - e
    L = np.linalg.norm(D, axis=1)
    loc, ray, _ = mesh.ray.intersects_location(np.tile(e, (len(P), 1)), D / L[:, None], multiple_hits=False)
    t = np.full(len(P), 1e9)
    t[ray] = np.linalg.norm(loc - e, axis=1)
    return t > L - .03


def seen(mesh, cams, P):
    n = np.zeros(len(P), int)
    for c in cams:
        i = np.nonzero(c.inside(P))[0]
        if len(i):
            n[i] += free(mesh, c.p, P[i])
    return n


class Around:
    """Grid on the ground around the car."""
    def __init__(s, body, step=.1, r=9.0):
        V = body.vertices
        b = V[(V[:, 2] > .25) & (V[:, 2] < 1.0)]
        s.hi, s.lo, s.step = b[:, 0].max(), b[:, 0].min(), step
        s.xs, s.ys = np.arange(-r - 1, r + 1.01, step), np.arange(-r, r + .01, step)
        X, Y = np.meshgrid(s.xs, s.ys, indexing='ij')
        s.G = np.c_[X.ravel(), Y.ravel()]
        k = np.clip(np.round((b[:, 0] - s.xs[0]) / step).astype(int), 0, len(s.xs) - 1)
        half = np.zeros(len(s.xs))
        np.maximum.at(half, k, np.minimum(np.abs(b[:, 1]), 1.02))
        s.half, s.w = half, half.max()
        s.out = np.abs(s.G[:, 1]) >= np.repeat(half, len(s.ys))

    def ground(s, mesh, cams):
        r = np.zeros(len(s.G), int)
        r[s.out] = seen(mesh, cams, np.c_[s.G[s.out], np.full(s.out.sum(), .005)])
        return r

    def child(s, mesh, cams, h=.8, d=.3):
        g, r = s.G[s.out], np.zeros(len(s.G), int)
        o = np.zeros(len(g), int)
        for c in cams:
            q = g - c.p[:2]
            n = np.c_[-q[:, 1], q[:, 0]] / np.linalg.norm(q, axis=1)[:, None] * d * .45
            ok = np.ones(len(g), bool)
            for z in (h - .15, h - .01):
                for k in (-1, 0, 1):
                    i = np.nonzero(ok)[0]
                    ok[i] &= seen(mesh, [c], np.c_[g[i] + k * n[i], np.full(len(i), z)]) > 0
            o += ok
        r[s.out] = o
        return r

    def dist(s, n):
        """Farthest hidden point in front, behind and at the sides, from the bumper or the side of the car, and the hidden area within 5 m."""
        g, bad = s.G, (n == 0) & s.out
        f = lambda m, v: float(v[m].max() + s.step / 2) if m.any() else 0.
        lane, mid = np.abs(g[:, 1]) < .8, (g[:, 0] < s.hi - .3) & (g[:, 0] > s.lo + .3)
        near = (g[:, 0] < s.hi + 5) & (g[:, 0] > s.lo - 5) & (np.abs(g[:, 1]) < s.w + 5)
        return dict(front=f(bad & lane & (g[:, 0] > s.hi), g[:, 0] - s.hi), rear=f(bad & lane & (g[:, 0] < s.lo), s.lo - g[:, 0]),
                    left=f(bad & mid & (g[:, 1] > 0), g[:, 1] - s.w), right=f(bad & mid & (g[:, 1] < 0), -g[:, 1] - s.w), area=float((bad & near).sum() * s.step ** 2))
