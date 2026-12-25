"""Small CadQuery helpers and the part register."""
import math
from dataclasses import dataclass

import cadquery as cq
import numpy as np
from OCP.gp import gp_Trsf

import params as P


@dataclass
class Part:
    name: str                 # node name, unique
    group: str                # skin, box, boards, sensors, mounts, rails, cabling, crossbars
    shape: object
    color: str
    mat: str = 'none'
    made: str = 'bought'      # machined, sheet, printed, thermoformed, turned, cut, bought
    pid: str = ''             # part number of the manufactured part; mirrored parts carry their own
    mass: float = None        # kg, only when it is known better than volume times density
    fastener: bool = False    # left out of the interference pairs that touch by design
    note: str = ''
    qty: int = 1
    local: object = None      # shape in its own drawing frame, for STEP and drawings

    def kg(self):
        if self.mass is not None:
            return self.mass
        return self.shape.Volume() * 1e-9 * P.MAT[self.mat]


REG = []


def add(name, group, shape, color, mat='none', made='bought', pid='', **k):
    if isinstance(shape, cq.Workplane):
        v = shape.vals()
        shape = v[0] if len(v) == 1 else cq.Compound.makeCompound(v)
    p = Part(name, group, shape, color, mat, made, pid or (name if made != 'bought' else ''), **k)
    if any(q.name == name for q in REG):
        raise ValueError(f'duplicate part name {name}')
    REG.append(p)
    return p


def bx(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def rbx(x0, x1, y0, y1, z0, z1, r, axis='Z'):
    return bx(x0, x1, y0, y1, z0, z1).edges(f'|{axis}').fillet(r)


def cyl(p, d, r, h):
    """Cylinder from point p along direction d."""
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, h, cq.Vector(*p), cq.Vector(*d)))


def hexa(p, d, af, h):
    pl = cq.Plane(origin=tuple(p), normal=tuple(d))
    return cq.Workplane(pl).polygon(6, af / math.cos(math.pi / 6)).extrude(h)


def poly(pts, z0, z1):
    return cq.Workplane('XY').workplane(offset=z0).polyline(pts).close().extrude(z1 - z0)


def poly_xz(pts, y0, y1):
    """Polygon in x, z extruded from y0 to y1."""
    return cq.Workplane('XZ').workplane(offset=-y0).polyline(pts).close().extrude(-(y1 - y0))


def poly_yz(pts, x0, x1):
    return cq.Workplane('YZ').workplane(offset=x0).polyline(pts).close().extrude(x1 - x0)


def slot_y(x0, x1, z, w, y0, y1):
    """Horizontal slot along x, cut along y. x0 and x1 are the end centre positions."""
    s = bx(x0, x1, y0, y1, z - w / 2, z + w / 2)
    return s.union(cyl((x0, y0, z), (0, 1, 0), w / 2, y1 - y0)).union(cyl((x1, y0, z), (0, 1, 0), w / 2, y1 - y0))


def loc(pos, R=np.eye(3)):
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in (R[0][0], R[0][1], R[0][2], pos[0], R[1][0], R[1][1], R[1][2], pos[1], R[2][0], R[2][1], R[2][2], pos[2])])
    return cq.Location(t)


def put(shape, pos, R=np.eye(3)):
    s = shape.val() if isinstance(shape, cq.Workplane) else shape
    return s.moved(loc(pos, R))


def at(shape, sid):
    """Move a shape from a sensor frame (x along the view direction) into the kit frame."""
    s = P.SENS[sid]
    return put(shape, s['pos'], P.rot(s['rpy']))


def wp(shape):
    return cq.Workplane(obj=shape)


def my(shape):
    """Mirror in the xz plane (left to right)."""
    s = shape.val() if isinstance(shape, cq.Workplane) else shape
    return s.mirror('XZ')


def mx(shape):
    s = shape.val() if isinstance(shape, cq.Workplane) else shape
    return s.mirror('YZ')


def pipe(pts, r, tan=None):
    """Round cable through the given points."""
    path = cq.Workplane('XY').spline([cq.Vector(*p) for p in pts], tangents=tan)
    d = path.val().tangentAt(0)
    return cq.Workplane(cq.Plane(origin=tuple(pts[0]), normal=d.toTuple())).circle(r).sweep(path)


def fuse(items):
    r = items[0] if isinstance(items[0], cq.Workplane) else wp(items[0])
    for i in items[1:]:
        r = r.union(i if isinstance(i, cq.Workplane) else wp(i))
    return r


def comp(items):
    v = []
    for i in items:
        v += i.vals() if isinstance(i, cq.Workplane) else [i]
    return cq.Compound.makeCompound(v)


def cap_screw(p, d, m):
    """Head of a socket head cap screw sitting on point p, pointing out along d."""
    dk, k = {3: (5.5, 3), 4: (7, 4), 5: (8.5, 5), 6: (10, 6), 8: (13, 8)}[m]
    s = cyl(p, d, dk / 2, k)
    q = tuple(p[i] + d[i] * k * .45 for i in range(3))
    return s.cut(hexa(q, d, {3: 2.5, 4: 3, 5: 4, 6: 5, 8: 6}[m], k))
