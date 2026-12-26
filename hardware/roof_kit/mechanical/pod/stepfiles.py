"""STEP files of the pod: one of the whole kit, one for every made part. Called by pod.py --step.

RK1-101 housing, RK1-102 lid, RK1-105 lidar plate, RK1-110 dome and the eight caps RK1-114 keep the kit frame, so that their positions can be read against dims.py.
All other parts lie in their own frame: parts of a camera or radar as the sensor looks along x, the rest with the corner of their box at the origin.
Threads are core holes in every file. README.md lists them with sizes and depths.
"""
import math
import re

import cadquery as cq
from OCP.BRep import BRep_Tool
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.BRepTools import BRepTools
from OCP.gp import gp_Vec

from shape import *          # first: it sets the search path
import catalog
import export as X
import hardware
import top

OUT = HERE / 'step'
KIT_FRAME = ('101', '102', '103', '105', '110', '114')          # keep the kit frame
NO_FILE = {'115', '124', '125', '134', '135', '136', '137', '140', '141', '142', '143', '144', '223', '225', '227'}      # strips, foams, prints, cords: README.md and parts.csv say enough


def own_frame(p, num):
    """Shape of a part as the shop wants to see it."""
    s = p.shape
    if num in KIT_FRAME:
        return s
    m = re.search(r'_([cr]\d)', p.name)
    if m and m[1].upper() in P.SENS:
        u = P.SENS[m[1].upper()]
        R = P.rot((0, 0, u['rpy'][2])).T
        s = s.translate(cq.Vector(*(-v for v in u['pos']))).moved(cq.Location(cq.Plane(origin=(0, 0, 0), xDir=tuple(R[:, 0]), normal=tuple(R[:, 2]))))
    b = s.copy(mesh=False).BoundingBox()
    return s.translate(cq.Vector(-b.xmin, -b.ymin, -b.zmin))


def small_cap(s):
    """The same cap with only the piece of the dome surface that it needs. The whole surface makes a file of 2 MB for each cap."""
    f = next(f for f in s.Faces() if f.geomType() == 'BSPLINE')
    u0, u1, v0, v1 = BRepTools.UVBounds_s(f.wrapped)
    g = BRep_Tool.Surface_s(f.wrapped).Copy()          # a copy, the dome uses the same surface
    g.Segment(u0 - .004, u1 + .004, v0 - .03, v1 + .03)
    above = cq.Solid(BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(g, 1e-6).Face(), gp_Vec(0, 0, 30)).Shape())
    x, y, z = min(top.dome_seats(), key=lambda p: math.hypot(p[0] - s.Center().x, p[1] - s.Center().y))
    c = cyl((x, y, z + top.SEAT_D - 1.2), (0, 0, 1), 7.85, 12).union(ring((x, y, z), (0, 0, 1), 7.85, 6.85, top.SEAT_D - 1)).cut(wp(above)).val()
    if abs(c.Volume() - s.Volume()) > 1 or not c.isValid():
        raise ValueError('the cap file differs from the model')
    return c


def plain_screws(s):
    """Screws without the key socket, for a small assembly file."""
    out = []
    dk, k, _ = hardware.HEAD[s.head][1][s.size]
    r = hardware.CORE[s.size] / 2 - .03
    for p, d in s.at:
        n = tuple(-v for v in d)
        if s.head == 'csk':
            h = cq.Solid.makeCone(dk / 2 - .3, r, dk / 2 - .3 - r, cq.Vector(*move(p, d, .3)), cq.Vector(*d))
        elif s.head == 'set':
            h = None
        else:
            h = cyl(move(p, n, s.washer), n, dk / 2, k).val()
        out.append(cyl(move(p, n, s.washer), d, r, s.length).val())
        if h is not None:
            out.append(h)
    return comp(out)


# Parts with much detail and no use in the assembly file: (pattern, None = left out)
LEFT_OUT = r'crossbar_\d|fan_(left|right)_rotor|.*_parts_black|camera_c\d_(spring|baffle)|window_(glue|print)_.*|pad_.*|fan_inserts|wordmark_.*|tie_bases|ffc_[ab]|pod_seam_mesh'


def assembly(ps, path):
    small = {s.name: plain_screws(s) for s in hardware.all_screws()}
    small |= {f'pod_dome_cap_{i}': cyl((x, y, z + top.SEAT_D - 1.2), (0, 0, 1), 7.85, 1.2).val() for i, (x, y, z) in enumerate(top.dome_seats())}      # without the surface of the dome

    class Q:
        pass
    parts = []
    for p in ps:
        if p.group == 'kit' or re.fullmatch(LEFT_OUT, p.name):
            continue
        q = Q()
        q.name, q.group, q.color, q.shape = p.name, p.group, p.color, small.get(p.name, p.shape)
        parts.append(q)
    X.write_step_assembly(parts, path, 'RK1')
    return len(parts)


def write_all(ps, kit=(), whole=True):
    """Returns (file, bytes) of all files."""
    ps = [*ps, *kit]
    OUT.mkdir(exist_ok=True)
    done = []
    for num, name, pat, *_ in catalog.MADE:
        if num in NO_FILE:
            continue
        q = [p for p in ps if re.fullmatch(pat, p.name)]
        if not q:
            continue
        if num in ('102', '103'):                       # several model parts make one piece
            s = q[0].shape.fuse(*[p.shape for p in q[1:]], tol=1e-3) if num == '102' else comp([p.shape for p in q])
        elif num == '114':                             # eight pieces, their tops follow the dome
            s = comp([small_cap(p.shape) for p in q])
        else:
            v = own_frame(q[0], num)
            s = v.Solids()[0] if num in ('221', '222', '219', '220') and len(v.Solids()) > 1 else v
        f = OUT / f'RK1-{num}-{re.sub("[^a-z0-9]+", "-", name.lower()).strip("-")}.step'
        X.write_step(s, f, f'RK1-{num}')
        done.append((f.name, f.stat().st_size))
    if whole:
        f = OUT / 'RK1-000-pod-with-rails.step'
        assembly(ps, f)
        done.append((f.name, f.stat().st_size))
    return done
