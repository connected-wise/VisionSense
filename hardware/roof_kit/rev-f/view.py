"""What cameras and lidar of revision F see on a real car.   python view.py OUT.glb big|mid cameras|near|lidar

OUT.glb comes from outside.py. Rays run against the car body, the crossbars and the unit itself, see ../rev-e/sight.py.
"""
import math
import sys
from pathlib import Path

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'rev-e'))
sys.dont_write_bytecode = True
import sight

PLACE = dict(big=-.60, mid=-.55)        # middle of the unit from the middle of the car, m
WIDE, FRONT = (118, 92), (100, 78)       # lens of the side and rear cameras, lens of the front pair
TILT = -3                               # degrees, all cameras, TILT in outside.py
PUPIL = .004                            # entrance pupil behind the front of the lens
LIDAR = (0, 0, .234)


def unit(glb, off, lidar):
    s, out = trimesh.load(glb), []
    for n in s.graph.nodes_geometry:
        T, g = s.graph[n]
        k = n.lower()
        if k.startswith(('window', 'camera_', 'wordmark')) or lidar and k in ('lidar_base', 'lidar_window', 'lidar_cap'):
            continue
        out.append(s.geometry[g].copy().apply_transform(T))
    m = trimesh.util.concatenate(out)
    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))      # y up in the file
    m.apply_translation(off)
    return m


def cameras(off):
    out = []

    def cam(name, x, y, yaw, pitch, lens):
        a, b = math.radians(yaw), math.radians(pitch)
        d = np.array([math.cos(a) * math.cos(b), math.sin(a) * math.cos(b), math.sin(b)])
        out.append(sight.Cam(name, np.array([x, y, .097]) + off - PUPIL * d, yaw, pitch, lens))
    cam('rear', -.205, .1475, 180, TILT, WIDE)
    for s, n in ((1, 'left'), (-1, 'right')):
        cam('front ' + n, .205, s * .146, 0, TILT, FRONT)
        cam(n + ' front', .086, s * .2425, s * 75, TILT, WIDE)
        cam(n + ' rear', -.086, s * .2425, s * 105, TILT, WIDE)
    return out


if __name__ == '__main__':
    glb, car, what = sys.argv[1:4]
    off = np.array([PLACE[car], 0, sight.CARS[car]['bar']])
    body, u = sight.car(car), unit(glb, off, what == 'lidar')
    both, cams = trimesh.util.concatenate([body, u]), cameras(off)
    if what == 'cameras':
        r = sight.Around(body, step=.2)
        a, g = np.meshgrid(np.radians(np.arange(0, 360, 2.0)), np.array([4, 5, 6, 8, 10, 13, 17, 22, 30, 40.0]), indexing='ij')
        P = np.c_[(g * np.cos(a)).ravel() + off[0], (g * np.sin(a)).ravel()]
        ok = ~((np.abs(P[:, 1]) < r.w + .15) & (P[:, 0] < r.hi + .15) & (P[:, 0] > r.lo - .15))
        for h in (1.25, .9):
            n = sight.seen(both, cams, np.c_[P, np.full(len(P), h)])
            far = n.reshape(a.shape)[:, 5:].min(1)
            print(f'{h} m high, 4 to 40 m: ' + ', '.join(f'{k} or more cameras {100 * (n[ok] >= k).mean():.1f} %' for k in (1, 2)) + f'. One camera only from 13 m on, degrees: {[int(round(math.degrees(v))) for v in a[far < 2, 0]]}')
    elif what == 'near':
        r = sight.Around(body, step=.2)
        for n, h in (('person 1.4 m', 1.4), ('object 0.8 m', .8)):
            d = r.dist(r.child(both, cams, h))
            print(f'{n} hidden up to: ' + ', '.join(f'{k} {d[k]:.1f} m' for k in ('front', 'rear', 'left', 'right')))
    else:
        e, el = off + LIDAR, np.arange(-30, 0, .25)
        c = np.radians(el)
        low = []
        for t in np.radians(np.arange(0, 360, 5.0)):
            D = np.c_[np.cos(c) * math.cos(t), np.cos(c) * math.sin(t), np.sin(c)]
            loc, ray, _ = both.ray.intersects_location(np.tile(e, (len(el), 1)), D, multiple_hits=False)
            hit = np.zeros(len(el), bool)
            hit[ray] = np.hypot(*(loc - e)[:, :2].T) < 3.2
            low.append(el[np.nonzero(hit)[0].max() + 1] if hit.any() else el[0])
        low = np.array(low)
        print(f'lowest free beam: front {low[0]}, side {low[18]}, rear {low[36]}, worst {low.max()} at {int(low.argmax() * 5)} degrees')
