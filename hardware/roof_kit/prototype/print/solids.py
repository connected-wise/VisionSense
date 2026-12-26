"""Tools for closed meshes: from the CAD model to pieces that can be printed. All cuts, joints and texts are made on meshes with the library manifold3d,
because it always gives a closed result and is fast. Units mm.

    load(root)              all parts of the pod: name -> Part, built once and kept in the folder PRINT_CACHE when that is set
    solid(shape, tol)       closed mesh of a CadQuery shape
    box, cyl, prism, text   simple bodies
"""
import hashlib
import io
import math
import os
import pickle
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

try:
    import manifold3d as mf
except ImportError:
    sys.exit('The library manifold3d is missing: pip install manifold3d')
from manifold3d import CircularQuality, CrossSection, JoinType, Manifold, Mesh

HERE = Path(__file__).resolve().parent
MODEL = Path(os.environ.get('RK1_MODEL', HERE.parents[1])).resolve()        # folder with mechanical, spec, electronics
CACHE = os.environ.get('PRINT_CACHE')
sys.dont_write_bytecode = True
sys.path[:0] = [str(MODEL / 'mechanical/pod'), str(MODEL / 'mechanical/cad')]
TOL, ANG = .05, .2          # distance and angle (rad) of the mesh to the CAD face
ROUND = CircularQuality(0, 6.0, .35)     # smallest angle and edge of the many sided figures that stand for circles


# ------------------------------------------------------------------ from CAD to a closed mesh
def weld(v, f, tol=1e-4):
    v, f = np.asarray(v, float), np.asarray(f, np.int64)
    p = cKDTree(v).query_pairs(tol, output_type='ndarray')
    _, l = connected_components(coo_matrix((np.ones(len(p)), (p[:, 0], p[:, 1])), (len(v),) * 2), directed=False)
    _, i = np.unique(l, return_index=True)
    f = l[f]
    return v[i], f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]


def _mend(f):
    """Triangles that close the slits left where the mesher used different points on the two sides of an edge."""
    e = np.vstack([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    c = defaultdict(int)
    for a, b in e.tolist():
        c[a, b] += 1
    nx = defaultdict(list)
    for (a, b), n in c.items():
        nx[b] += [a] * max(0, n - c.get((b, a), 0))
    nx = {k: v for k, v in nx.items() if v}
    out = []
    while nx:
        s = x = next(iter(nx))
        L = [s]
        while True:
            if x not in nx:
                raise ValueError('open mesh')
            y = nx[x].pop()
            if not nx[x]:
                del nx[x]
            if y == s:
                break
            L.append(y)
            x = y
        out += [(L[0], L[i], L[i + 1]) for i in range(1, len(L) - 1)]
    return np.vstack([f, out]) if out else f


def closed(v, f):
    v, f = weld(v, f)
    m = Manifold(Mesh(v.astype(np.float32), _mend(f).astype(np.uint32)))
    if m.status() != mf.Error.NoError or m.volume() <= 0:
        raise ValueError(f'mesh is not closed: {m.status()}, {m.volume():.1f}')
    return m


def solid(shape, tol=TOL, ang=ANG):
    """Closed mesh of a CadQuery shape or workplane. Several bodies in it are joined."""
    import cadquery as cq
    import export
    s = shape.val() if isinstance(shape, cq.Workplane) and shape.size() == 1 else shape
    if isinstance(s, cq.Workplane):
        s = cq.Compound.makeCompound([x for x in s.vals()])
    out = []
    for b in s.Solids():
        v, _, f = export.mesh(b, tol, ang)
        out.append(closed(v, f))
    return join(out)


def arrays(m):
    q = m.to_mesh()
    return np.asarray(q.vert_properties, float)[:, :3], np.asarray(q.tri_verts, np.int64)


def join(ms):
    ms = [m for m in ms if not m.is_empty()]
    return ms[0] if len(ms) == 1 else Manifold.batch_boolean(ms, mf.OpType.Add) if ms else Manifold()


# ------------------------------------------------------------------ model of the pod
class Part:
    def __init__(s, name, group, mat, made, pid, kg, brep):
        s.name, s.group, s.mat, s.made, s.pid, s.kg, s.brep, s._m = name, group, mat, made, pid, kg, brep, {}

    @property
    def shape(s):
        import cadquery as cq
        return cq.Shape.importBrep(io.BytesIO(s.brep))

    def mesh(s, tol=TOL, ang=ANG):
        if (tol, ang) not in s._m:
            s._m[tol, ang] = solid(s.shape, tol, ang)
        return s._m[tol, ang]


def stamp():
    """Changes whenever a source file of the model changes."""
    import printer
    h = hashlib.sha256(repr(sorted(printer.SELF_CUT.items())).encode())
    for d in ('mechanical/pod', 'mechanical/cad', 'spec'):
        for f in sorted((MODEL / d).glob('*')):
            if f.suffix in ('.py', '.yaml', '.json', '.csv'):
                h.update(f.name.encode() + f.read_bytes())
    for f in sorted((MODEL / 'electronics').glob('**/*')):
        if f.is_file() and f.suffix in ('.yaml', '.json', '.csv', '.kicad_pcb'):
            h.update(f.name.encode() + str(f.stat().st_size).encode())
    return h.hexdigest()[:16]


def load():
    """All parts of the pod with the crossbars left out."""
    f = Path(CACHE) / f'pod-{stamp()}.pkl' if CACHE else None
    if f and f.exists():
        return {k: Part(*v) for k, v in pickle.loads(f.read_bytes()).items()}
    import hardware
    import printer
    hardware.CORE.update(printer.SELF_CUT)              # threads of the housing as holes in which a screw cuts its own thread
    import pod
    raw = {}
    for p in pod.build(True):
        b = io.BytesIO()
        p.shape.exportBrep(b)
        raw[p.name] = (p.name, p.group, p.mat, p.made, p.pid, p.kg(), b.getvalue())
    import top
    t, g = top.DOME['wall'] / 2, printer.FIT['key'] / 2
    for n, d in (('@dome out', t - g), ('@dome in', t + g)):                                              # bodies below two surfaces in the wall of the dome, for the half step
        b = io.BytesIO()
        top.dome_solid(d).val().exportBrep(b)
        raw[n] = (n, 'help', '', '', '', 0.0, b.getvalue())
    if f:
        f.parent.mkdir(parents=True, exist_ok=True)
        for old in f.parent.glob('pod-*.pkl'):
            old.unlink()
        f.write_bytes(pickle.dumps(raw))
    return {k: Part(*v) for k, v in raw.items()}


# ------------------------------------------------------------------ simple bodies
def box(x0, y0, z0, x1, y1, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


AXIS = dict(x=(0, 90, 0), y=(-90, 0, 0), z=(0, 0, 0))


def cyl(p, r, h, axis='z', r2=None, n=None):
    """From the point p along the axis, h may be negative. r2: radius at the far end."""
    m = Manifold.cylinder(abs(h), r, r if r2 is None else r2, n or ROUND)
    if h < 0:
        m = m.mirror((0, 0, 1))
    return m.rotate(AXIS[axis]).translate(tuple(p))


def section(poly):
    """CrossSection of a shapely area."""
    import shapely
    g = [q for q in getattr(poly, 'geoms', [poly]) if q.geom_type == 'Polygon' and q.area > 1e-6]
    c = []
    for q in g:
        q = shapely.geometry.polygon.orient(q)
        c += [np.asarray(q.exterior.coords)[:-1, :2]] + [np.asarray(i.coords)[:-1, :2] for i in q.interiors]
    return CrossSection.non_zero([np.asarray(x, float) for x in c])


def prism(poly, z0, z1):
    return Manifold.extrude(poly if isinstance(poly, CrossSection) else section(poly), z1 - z0).translate((0, 0, z0))


def plan(m, z):
    """shapely area of the section at the height z."""
    return areas(m.slice(z))


def centre(m):
    """Centre of mass."""
    v, f = arrays(m)
    T = v[f]
    w = np.einsum('ij,ij->i', T[:, 0], np.cross(T[:, 1], T[:, 2]))
    return (T.sum(1) * w[:, None]).sum(0) / (4 * w.sum())


def shadow(m):
    return areas(m.project())


def areas(cs):
    import shapely
    p = [np.asarray(q) for q in cs.to_polygons() if len(q) > 2]
    a = [.5 * float(np.sum(q[:, 0] * np.roll(q[:, 1], -1) - np.roll(q[:, 0], -1) * q[:, 1])) for q in p]
    out = shapely.union_all([shapely.Polygon(q).buffer(0) for q, k in zip(p, a) if k > 0])
    return out.difference(shapely.union_all([shapely.Polygon(q).buffer(0) for q, k in zip(p, a) if k < 0]))


_font = {}


def text(s, size, depth):
    """Letters standing on z = 0, middle of the text at 0, 0. size: height of a capital letter."""
    from matplotlib import font_manager
    from matplotlib.textpath import TextPath
    k = _font.setdefault('p', font_manager.FontProperties(family='DejaVu Sans', weight='bold'))
    t = TextPath((0, 0), s, size=size / .729, prop=k)
    c = CrossSection.non_zero([np.asarray(q)[:-1] if np.allclose(q[0], q[-1]) else np.asarray(q) for q in t.to_polygons() if len(q) > 3]).simplify(.02)
    x0, y0, x1, y1 = c.bounds()
    return Manifold.extrude(c, depth).translate((-(x0 + x1) / 2, -(y0 + y1) / 2, 0)), x1 - x0, y1 - y0


def place(m, origin, x, n):
    """Move a body from the plane z = 0 to the plane through origin with the direction x and the normal n."""
    x, n = np.asarray(x, float), np.asarray(n, float)
    n /= np.linalg.norm(n)
    x = x - n * (x @ n)
    x /= np.linalg.norm(x)
    return m.transform(np.column_stack([x, np.cross(n, x), n, np.asarray(origin, float)]))


def tidy(m, z0, z1, thin=.8, slit=0.0, step=1.0, free=None):
    """Takes away standing skins thinner than thin and fills slits and pockets narrower than slit, layer by layer between z0 and z1. free: plan that stays open.
    Returns the mesh, what was taken away and what was added."""
    import shapely
    off, on = [], []
    parts = lambda g: [q for q in getattr(g, 'geoms', [g]) if q.geom_type == 'Polygon' and q.area > 1.0]
    for z in np.arange(z0, z1 - 1e-6, step):
        a, b = max(z, z0 + .01), min(z + step, z1)
        lo, hi = plan(m, a + .02), plan(m, b - .02)
        both, any_ = lo.intersection(hi), lo.union(hi)
        r = thin / 2
        for q in parts(any_.difference(any_.buffer(-r + .02, join_style='mitre').buffer(r + .02, join_style='mitre'))):
            off.append(prism(q.buffer(.03), a - .02, b + .02))
        if slit:
            g = both.buffer(slit / 2).buffer(-slit / 2 - .01).difference(both)
            for q in parts(g if free is None else g.difference(free)):
                on.append(prism(q.buffer(.05), a - .02, b + .02))
    m = m - join(off) if off else m
    m = m + join(on) if on else m
    m = max(m.decompose(), key=lambda c: c.volume())
    return m, off, on


def numbered(P, stem):
    """Names of the CAD parts stem0, stem1 and so on, as many as the model has."""
    return sorted((k for k in P if k.startswith(stem) and k[len(stem):].isdigit()), key=lambda k: int(k[len(stem):]))


def cad_state(P, names):
    """Volume and outer size of CAD parts, to see later whether the print files still belong to the model."""
    return {n: [round(P[n].mesh().volume())] + [round(float(x), 1) for x in P[n].mesh().bounding_box()] for n in sorted(set(names)) if n in P}
