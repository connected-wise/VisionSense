"""Shapes that several parts of the pod share. Plan views from dims.py become solids with true arcs."""
import math

import cadquery as cq
import numpy as np

from dims import *
from util import REG, add, at, bx, comp, cyl, fuse, hexa, pipe, poly, poly_xz, poly_yz, put, rbx, wp      # noqa: F401, also for the part modules


def _circle(a, b, c):
    (x1, y1), (x2, y2), (x3, y3) = a, b, c
    d = 2 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
    if abs(d) < 1e-9:
        return None
    s = [q[0] ** 2 + q[1] ** 2 for q in (a, b, c)]
    u = ((s[0] * (y2 - y3) + s[1] * (y3 - y1) + s[2] * (y1 - y2)) / d, (s[0] * (x3 - x2) + s[1] * (x1 - x3) + s[2] * (x2 - x1)) / d)
    return *u, math.hypot(x1 - u[0], y1 - u[1])


def wire(ring, z=0.0):
    """Closed wire at height z. Runs of short steps with equal turns, which shapely writes for round corners, become arcs."""
    q = [tuple(map(float, p)) for p in ring.simplify(1e-4).coords[:-1]]
    n = len(q)
    v = np.array(q)
    e = np.roll(v, -1, 0) - v
    ln = np.hypot(*e.T)
    an = np.arctan2(e[:, 1], e[:, 0])
    turn = (an - np.roll(an, 1) + math.pi) % (2 * math.pi) - math.pi                      # at vertex i, between edge i-1 and edge i
    soft = [math.radians(.05) < abs(t) < math.radians(9) for t in turn]
    start = next((i for i in range(n) if not soft[i] or (not soft[i - 1])), 0)
    pt = lambda i: cq.Vector(*q[i % n], z)
    ed, i, end = [], start, start + n
    while i < end:
        j = i
        if soft[(i + 1) % n] or soft[i % n]:                                              # longest run of points on one circle from here
            k = i + 2
            while k <= end:
                m = (i + k) // 2
                c = _circle(q[i % n], q[m % n], q[k % n]) if m not in (i, k) else None
                if c is None or c[2] > 200 or max(ln[h % n] for h in range(i, k)) > c[2] * math.radians(9.5) or any(abs(math.hypot(q[h % n][0] - c[0], q[h % n][1] - c[1]) - c[2]) > .012 for h in range(i, k + 1)):
                    break
                j = k
                k += 1
        if j > i + 1:
            ed.append(cq.Edge.makeThreePointArc(pt(i), pt((i + j) // 2), pt(j)))
            i = j
        else:
            ed.append(cq.Edge.makeLine(pt(i), pt(i + 1)))
            i += 1
    return cq.Wire.assembleEdges(ed)


def prism(g, z0, z1):
    """Plan view extruded from z0 to z1."""
    out = []
    for p in (g.geoms if hasattr(g, 'geoms') else [g]):
        if p.area < 1:
            continue
        out.append(cq.Solid.extrudeLinear(wire(p.exterior, z0), [wire(h, z0) for h in p.interiors], cq.Vector(0, 0, z1 - z0)))
    return wp(out[0]) if len(out) == 1 else wp(comp(out))


def octagon(off, z0, z1, r=CORNER_R):
    a, b, c = A - off, B - off, CH - off * (2 - math.sqrt(2))
    p = [(a, b - c), (a - c, b), (-a + c, b), (-a, b - c), (-a, -b + c), (-a + c, -b), (a - c, -b), (a, -b + c)]
    s = cq.Workplane('XY').workplane(offset=z0).polyline(p).close().extrude(z1 - z0)
    return s.edges('|Z').fillet(max(3.0, r - off)) if r else s


def pocket(sid, grow=0.0):
    """Radar pocket."""
    s = P.SENS[sid]
    w, h, d = max(s['size'][:2]) / 2 + PAD + grow, min(s['size'][:2]) / 2 + PAD + grow, s['size'][2]
    back = -d - DEEP[sid] - grow
    if sid == 'R0':
        q = bx(back, 30, -w, w, -h, h).edges('|X').fillet(8 + grow)
    else:
        q = fuse([bx(-x - grow, 30 if i == 0 else 0, -y - grow, y + grow, -h, h).edges('|X').fillet((8, 8, 4)[i] + grow) for i, (x, y) in enumerate(steps(sid))])
    return wp(at(q, sid))


def yaw(s, sid):
    """From the upright frame of a camera (x along the view, z up, origin at the front of the lens) to the kit frame."""
    p = P.SENS[sid]
    return wp(put(s, p['pos'], P.rot((0, 0, p['rpy'][2]))))


def cam_hole(sid, grow=0.0):
    """Camera well above the lid level, closed box. cooling.py takes the space in the air from it."""
    return prism(well_plan(sid, grow), LEDGE - grow, WELL_TOP + CAP_T)


def fan_bay(g=0.0):
    return bx(-A - 5, XR - 4 + g, -BAY - g, BAY + g, FAN_Z - 42 - g, ZR + 5)


def mirror(s, sy=-1):
    """Left side part to the right side of the car for sy = -1."""
    s = s if isinstance(s, cq.Workplane) else wp(s)
    return s if sy > 0 else wp(comp(s.vals()).mirror('XZ'))


def ring(p, d, ro, ri, h):
    return cyl(p, d, ro, h).cut(cyl(tuple(a - b for a, b in zip(p, d)), d, ri, h + 2))


def move(p, d, t):
    return tuple(a + b * t for a, b in zip(p, d))


def cbore(p, d, r, l, rh, lh):
    """Tool for a hole with a flat counterbore. One solid, because overlapping solids in one compound break the boolean operations."""
    return cyl(move(p, d, -1), d, r, l + 1).union(cyl(move(p, d, -1), d, rh, lh + 1))


def csink(p, d, r, l, rh):
    """Tool for a hole with a countersink of 90 degrees."""
    return cyl(move(p, d, -1), d, r, l + 1).union(wp(cq.Solid.makeCone(rh + .01, r, rh + .01 - r, cq.Vector(*move(p, d, -.01)), cq.Vector(*d))))
