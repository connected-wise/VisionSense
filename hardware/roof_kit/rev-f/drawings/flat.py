"""Flat patterns of the sheet metal parts for the laser, as DXF, taken from the solids of ../unit.py.

Each plane part of a bent sheet is cut in the middle of its thickness and laid into one plane. Every bend is shortened by
2 tan(a/2) (r + t) - a (r + K t), K = 0.44. A shop with other tools makes its own flat pattern from the STEP file.
Layers: cut (outline and holes, holes for threads in core size), bend (middle of a bend).
"""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[1] / 'mechanical' / 'drawings')]
sys.dont_write_bytecode = True
import ezdxf
import numpy as np
from shapely import affinity
from shapely.geometry import box
from shapely.ops import unary_union

import unit as U
import views as V

K = .44


def short(a, r, t):
    """How much shorter the sheet is than the two outer lengths, bend by the angle a."""
    a = math.radians(a)
    return 2 * math.tan(a / 2) * (r + t) - a * (r + K * t)


def panel(s, corner, u, n, t, depth=None):
    """Plane part of the sheet. corner: point on the outer edge, u: along the panel, n: normal of its outer face."""
    u, n, c = V.unit(u), V.unit(n), np.array(corner, float)
    v, d = np.cross(n, u), t / 2 if depth is None else depth
    f = V.section_faces(V.shape_of(s), tuple(c - n * d), tuple(n), lambda p: ((np.array(p) - c) @ u, (np.array(p) - c) @ v))
    return unary_union([getattr(q, 'poly', q) for q in f])


def chain(first, rest):
    """first: panel that stays, u measured from its bend. rest: [(panel, length to the next bend or None, shortening)], flat pattern along x."""
    b = rest[0][2]
    out, bends, x = [affinity.translate(first.intersection(box(-1e4, -1e4, 1e4, 1e4)), 0, 0)], [], 0
    out = [affinity.translate(affinity.scale(first.intersection(box(b / 2, -1e4, 1e4, 1e4)), -1, -1, origin=(0, 0)), b / 2, 0)]
    for i, (p, l, b) in enumerate(rest):
        nxt = rest[i + 1][2] if i + 1 < len(rest) else 0
        hi = 1e4 if l is None else l - nxt / 2
        out.append(affinity.translate(p.intersection(box(b / 2, -1e4, hi, 1e4)), x - b / 2, 0))
        bends.append(x)
        x += hi - b / 2
    g = unary_union([q.buffer(1e-4, join_style='mitre') for q in out]).buffer(-1e-4, join_style='mitre')
    assert g.geom_type == 'Polygon', g.geom_type
    return g, bends


def sheets():
    """Number: outline, bends as (x, angle), thickness, name."""
    r = {}
    zb = U.ZB[1]
    r['F-03'] = panel(U.base(), (0, 0, zb), (1, 0, 0), (0, 0, 1), 5, .01), [], 5.0, 'base-plate'
    # cover sheet: side, top, side
    s, w, z = U.cover(), U.SINK[2] + 1.3, U.SINK[3] + U.SINK[4] + 1.1
    b = short(90, 1, 1)
    side = lambda sy: panel(s, (0, sy * w, z), (0, 0, -1), (0, sy, 0), 1)
    top = panel(s, (0, w, z), (0, -1, 0), (0, 0, 1), 1)
    g, x = chain(side(1), [(top, 2 * w, b), (side(-1), None, b)])
    r['F-05'] = g, [(q, 90) for q in x], 1.0, 'cover-sheet'
    b = short(90, 2, 2)
    s = U.shroud()                                       # outer edge at x = -180, z = zb
    g, x = chain(panel(s, (-180, 0, zb), (1, 0, 0), (0, 0, -1), 2), [(panel(s, (-180, 0, zb), (0, 0, 1), (-1, 0, 0), 2), None, b)])
    r['F-06'] = g, [(x[0], 90)], 2.0, 'fan-plate'
    s, t = U.connector_plate(), 2.5
    b = short(90, 2.5, t)
    c = (U.CONN[0], 0, zb)
    g, x = chain(panel(s, c, (1, 0, 0), (0, 0, -1), t), [(panel(s, c, (0, 0, 1), (-1, 0, 0), t), None, b)])
    r['F-19'] = g, [(x[0], 90)], t, 'connector-plate'
    # camera bracket: foot, riser, table leaning 3 degrees
    s, a = U.camera_local(), math.radians(-U.TILT['camera'])
    l, h = U.CAMBOX[1] + 1, U.CAMBOX[0] / 2
    x0 = -l - t
    ztop = U.CAM_Z - h * math.cos(a) - (x0 + h * math.sin(a)) * math.tan(a)      # upper face of the table at the rear face
    b2 = short(90 - math.degrees(a), 2.5, t)
    zt = U.CAM_Z - h / math.cos(a) - x0 * math.tan(a)
    g, x = chain(panel(s, (x0, 0, zb), (1, 0, 0), (0, 0, -1), t), [(panel(s, (x0, 0, zb), (0, 0, 1), (-1, 0, 0), t), zt - zb, b), (panel(s, (x0, 0, zt), (math.cos(a), 0, -math.sin(a)), (math.sin(a), 0, math.cos(a)), t), None, b2)])
    r['F-11'] = g, [(x[0], 90), (x[1], 90 - math.degrees(a))], t, 'camera-bracket'
    # radar bracket: foot, riser, plate leaning 2 degrees
    s, a, d = U.radar_local(), math.radians(-U.TILT['radar']), U.RADAR[2]
    e = 27 * math.sin(a)
    x0, zr = -d - t - e, U.P.SENS['R1']['pos'][2]
    # rear face of the plate: points x cos a - (z - zr) sin a = -(d + t), meets x = x0
    zc = zr + (x0 * math.cos(a) + d + t) / math.sin(a)
    g, x = chain(panel(s, (x0, 0, zb), (1, 0, 0), (0, 0, -1), t), [(panel(s, (x0, 0, zb), (0, 0, 1), (-1, 0, 0), t), zc - zb, b), (panel(s, (x0, 0, zc), (math.sin(a), 0, math.cos(a)), (-math.cos(a), 0, math.sin(a)), t), None, 0.0)])
    r['F-12'] = g, [(x[0], 90), (x[1], math.degrees(a))], t, 'radar-bracket'
    for k, w, n in (('F-28', 17.2, 'window-front'), ('F-29', U.SIDE['half'], 'window-side')):
        r[k] = box(-w + 5, -12.2, w - 5, 12.2).buffer(4.7, quad_segs=32), [], 1.5, n
    return r


# ------------------------------------------------------------------ DXF
def circle(p):
    """Centre and radius when a ring is a circle."""
    q = np.array(p.coords)[:-1]
    c = (q.min(0) + q.max(0)) / 2
    d = np.hypot(*(q - c).T)
    return (c, d.mean()) if len(q) > 11 and np.ptp(d) < .02 else None


def bulges(ring, tol=.012):
    """Points of a ring as (x, y, bulge), runs of points on one circle become one arc."""
    q = [tuple(p) for p in np.array(ring.simplify(.0005).coords)[:-1]]
    n = len(q)
    lens = [math.dist(q[i], q[(i + 1) % n]) for i in range(n)]
    k = max(range(n), key=lambda i: lens[i])             # start at the end of the longest straight line
    q = q[(k + 1) % n:] + q[:(k + 1) % n] + [q[(k + 1) % n]]
    out, i = [], 0
    while i < n:
        j, best = i + 2, None
        while j <= n and max(math.dist(q[m], q[m + 1]) for m in (j - 2, j - 1)) < 6:
            a, b, c = (np.array(q[m]) for m in (i, (i + j) // 2, j))
            d = 2 * ((b - a)[0] * (c - a)[1] - (b - a)[1] * (c - a)[0])
            if abs(d) < 1e-9:
                break
            A, B, C = a @ a, b @ b, c @ c
            m = np.array([A * (b - c)[1] + B * (c - a)[1] + C * (a - b)[1], -(A * (b - c)[0] + B * (c - a)[0] + C * (a - b)[0])]) / d
            rad = math.dist(m, a)
            if rad > 60 or max(abs(math.dist(m, q[o]) - rad) for o in range(i, j + 1)) > tol:
                break
            w = sum(math.remainder(math.atan2(q[o + 1][1] - m[1], q[o + 1][0] - m[0]) - math.atan2(q[o][1] - m[1], q[o][0] - m[0]), 2 * math.pi) for o in range(i, j))
            best, j = (j, w), j + 1
        if best and best[0] - i >= 3:
            out.append((*q[i], math.tan(best[1] / 4)))
            i = best[0]
        else:
            out.append((*q[i], 0))
            i += 1
    return out


def write(path, g, bends):
    doc = ezdxf.new('R2010', units=4)
    doc.layers.add('cut', color=7), doc.layers.add('bend', color=5, linetype='CONTINUOUS')
    m = doc.modelspace()
    for ring in [g.exterior, *g.interiors]:
        c = circle(ring)
        if c:
            m.add_circle([round(float(v), 3) for v in c[0]], round(float(c[1]) * 20) / 20, dxfattribs={'layer': 'cut'})
        else:
            m.add_lwpolyline([(round(x, 4), round(y, 4), b) for x, y, b in bulges(ring)], format='xyb', close=True, dxfattribs={'layer': 'cut'})
    for x, _ in bends:
        for q in (lambda s: s.geoms if hasattr(s, 'geoms') else [s])(box(x - 1e-4, -1e4, x + 1e-4, 1e4).intersection(g)):
            m.add_line((x, q.bounds[1]), (x, q.bounds[3]), dxfattribs={'layer': 'bend'})
    doc.header['$MEASUREMENT'] = 1
    doc.saveas(path)
    a = doc.audit()
    assert not a.errors, a.errors


if __name__ == '__main__':
    out = HERE / 'dxf'
    out.mkdir(exist_ok=True)
    for k, (g, bends, t, n) in sheets().items():
        write(out / f'{k}-{n}-{t:g}mm.dxf', g, bends)
        x0, y0, x1, y1 = g.bounds
        print(f'{k} {n}: {x1 - x0:.1f} x {y1 - y0:.1f} x {t:g} mm, {len(g.interiors)} holes, bends at ' + ', '.join(f'{x - x0:.2f} ({a:.0f} degrees)' for x, a in bends))
