"""Views of the CAD solids for the sheets: projections with hidden lines removed, sections by cutting the solids, holes read from the solids.

A View maps kit coordinates to paper. Dimensions take points of the model in kit coordinates and write the distance that lies between them.
Results of the projection are kept in a cache folder (RK1_DRAWING_CACHE, else the folder for temporary files), the key is a hash of the shape.
"""
import hashlib
import io
import math
import os
import pickle
import tempfile
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepLib import BRepLib
from OCP.GCPnts import GCPnts_TangentialDeflection
from OCP.GeomAbs import GeomAbs_Line
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from shapely.affinity import rotate
from shapely.geometry import LineString, MultiLineString, Point, Polygon, box
from shapely.ops import linemerge, unary_union

from paper import BLACK, GREY, HAIR, THICK, THIN, T_DIM, T_NOTE, VISIBLE, num, width

CACHE = Path(os.environ.get('RK1_DRAWING_CACHE') or Path(tempfile.gettempdir()) / 'rk1-drawings')
CACHE.mkdir(parents=True, exist_ok=True)
HIDDEN = (2.2, 1.0)
CHAIN = (6.0, 1.0, 1.0, 1.0)

# name: direction to the viewer, direction to the right on paper
DIRS = {'above': ((0, 0, 1), (1, 0, 0)), 'below': ((0, 0, -1), (1, 0, 0)), 'front': ((1, 0, 0), (0, 1, 0)), 'rear': ((-1, 0, 0), (0, -1, 0)),
        'left': ((0, 1, 0), (-1, 0, 0)), 'right': ((0, -1, 0), (1, 0, 0))}


def shape_of(s):
    if isinstance(s, cq.Workplane):
        v = s.vals()
        return v[0] if len(v) == 1 else cq.Compound.makeCompound(v)
    return s


class Box:
    pass


def bounds(shape):
    """Box around a part from the points of a fine mesh. The box that the kernel gives for spline faces is some mm too large."""
    pts = [p.toTuple() for p in shape_of(shape).tessellate(.02, .1)[0]]
    b = Box()
    for i, k in enumerate('xyz'):
        u = [p[i] for p in pts]
        setattr(b, k + 'min', min(u)), setattr(b, k + 'max', max(u)), setattr(b, k + 'len', max(u) - min(u))
    return b


def group(shapes):
    return cq.Compound.makeCompound([shape_of(s) for s in shapes])


def _key(shape, *a):
    b = io.BytesIO()
    shape.exportBrep(b)
    return hashlib.sha1(b.getvalue() + repr(a).encode()).hexdigest()


def cached(key, f):
    p = CACHE / f'{key}.pkl'
    if p.exists():
        return pickle.loads(p.read_bytes())
    v = f()
    t = p.with_suffix('.tmp')
    t.write_bytes(pickle.dumps(v))
    t.replace(p)
    return v


def unit(v):
    v = np.array(v, float)
    return v / np.linalg.norm(v)


def _curve(edge, tol):
    a = BRepAdaptor_Curve(edge.wrapped)
    if a.GetType() == GeomAbs_Line:
        p, q = a.Value(a.FirstParameter()), a.Value(a.LastParameter())
        return [(p.X(), p.Y(), p.Z()), (q.X(), q.Y(), q.Z())]
    g = GCPnts_TangentialDeflection(a, .12, tol, 3)
    return [(g.Value(i + 1).X(), g.Value(i + 1).Y(), g.Value(i + 1).Z()) for i in range(g.NbPoints())]


def _merge(lines):
    """Joins pieces that meet end to end and drops doubles."""
    seen, out = set(), []
    for q in lines:
        q = [(round(x, 4), round(y, 4)) for x, y, *_ in q]
        if len(q) == 2 and math.dist(*q) < 1e-3:
            continue
        k = min(tuple(q), tuple(q[::-1]))
        if k not in seen:
            seen.add(k)
            out.append(q)
    if not out:
        return []
    m = linemerge(MultiLineString(out)) if len(out) > 1 else LineString(out[0])
    return [list(g.coords) for g in (m.geoms if hasattr(m, 'geoms') else [m])]


def project(shape, toward, right, hidden=False, tol=.02):
    """Visible sharp edges with outlines, visible smooth edges, hidden edges, as lines in view coordinates (mm of the model)."""
    shape = shape_of(shape)

    def run():
        h = HLRBRep_Algo()
        h.Add(shape.wrapped)
        h.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*map(float, toward)), gp_Dir(*map(float, right)))))
        h.Update()
        h.Hide()
        s = HLRBRep_HLRToShape(h)
        n = unit(toward)
        r = unit(np.array(right, float) - n * (np.array(right, float) @ n))
        b = shape.BoundingBox()
        c8 = np.array([(x, y, z) for x in (b.xmin, b.xmax) for y in (b.ymin, b.ymax) for z in (b.zmin, b.zmax)])
        lim = [(min(c8 @ a) - .5, max(c8 @ a) + .5) for a in (r, np.cross(n, r))]
        inside = lambda q: all(l[0] <= p[i] <= l[1] for p in q for i, l in enumerate(lim))      # a curve that leaves the box of the shape is an error of the projection

        def get(*names):
            out = []
            for n in names:
                c = getattr(s, n)()
                if c is None or c.IsNull():
                    continue
                BRepLib.BuildCurves3d_s(c)
                out += [q for q in (_curve(e, tol) for e in cq.Shape.cast(c).Edges()) if inside(q)]
            return _merge(out)
        return get('VCompound', 'OutLineVCompound'), get('Rg1LineVCompound'), get('HCompound', 'OutLineHCompound') if hidden else []
    return cached(_key(shape, 'hlr2', toward, right, hidden, tol), run)


def project_mesh(shape, toward, right, tol=.04):
    """The same as project() without hidden edges, calculated on a mesh. For whole assemblies: the exact way takes minutes there and loses or adds single lines."""
    shape = shape_of(shape)

    def run():
        from OCP.BRepMesh import BRepMesh_IncrementalMesh
        from OCP.HLRBRep import HLRBRep_PolyAlgo, HLRBRep_PolyHLRToShape
        q = shape.copy()
        BRepMesh_IncrementalMesh(q.wrapped, tol, False, .15, True)
        h = HLRBRep_PolyAlgo()
        h.Load(q.wrapped)
        h.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*map(float, toward)), gp_Dir(*map(float, right)))))
        h.Update()
        s = HLRBRep_PolyHLRToShape()
        s.Update(h)

        def get(*names):
            out = []
            for n in names:
                c = getattr(s, n)()
                if c is not None and not c.IsNull():
                    out += [[e.startPoint().toTuple(), e.endPoint().toTuple()] for e in cq.Shape.cast(c).Edges()]
            return [list(LineString(l).simplify(tol / 4).coords) for l in _merge(out) if len(l) > 1]
        return get('VCompound', 'OutLineVCompound'), get('Rg1LineVCompound'), []
    return cached(_key(shape, 'mesh1', toward, right, tol), run)


def silhouette(shape, toward, right, tol=.03):
    """Outline of a shape as a polygon in view coordinates, from a fine mesh. For lofted faces, whose outline the projection above does not find."""
    shape = shape_of(shape)
    n = unit(toward)
    r = unit(np.array(right, float) - n * (np.array(right, float) @ n))
    u = np.cross(n, r)

    def run():
        vs, fs = shape.tessellate(tol, .15)
        q = np.array([v.toTuple() for v in vs])
        q = np.stack([q @ r, q @ u], 1)
        t = [Polygon(q[list(f)]) for f in fs]
        g = unary_union([p.buffer(.004, 1) for p in t if p.area > 1e-5])
        return g.buffer(-.004).simplify(.02)
    return cached(_key(shape, 'sil1', tuple(np.round(n, 6)), tuple(np.round(r, 6)), tol), run)


def polygon(face, uv, tol=.02):
    """Plane face as a shapely polygon in the coordinates given by uv(point)."""
    def ring(w):
        pts = []
        for e in _ordered(w):
            pts += [uv(p) for p in e[:-1]]
        return pts
    o = Polygon(ring(face.outerWire()), [r for r in (ring(w) for w in face.innerWires()) if len(r) > 2])
    return o if o.is_valid else o.buffer(0)


def _ordered(w, tol=.02):
    """Edges of a wire as point lists, head to tail."""
    from OCP.BRepTools import BRepTools_WireExplorer
    from OCP.TopAbs import TopAbs_REVERSED
    x, out = BRepTools_WireExplorer(w.wrapped), []
    while x.More():
        e = cq.Edge(x.Current())
        q = _curve(e, tol)
        out.append(q[::-1] if x.Current().Orientation() == TopAbs_REVERSED else q)
        x.Next()
    return out


def section_faces(shape, origin, normal, uv):
    """Polygons of the cut through a shape."""
    shape = shape_of(shape)
    n = unit(normal)

    def run():
        b = shape.BoundingBox()
        r = 2.2 * max(b.DiagonalLength, 50)
        c = np.array([(b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2])
        c = c - n * float((c - np.array(origin, float)) @ n)
        plane = cq.Face.makePlane(r, r, cq.Vector(*c), cq.Vector(*n))
        out = []
        for s in shape.Solids() or [shape]:
            q = plane.intersect(s)
            for f in (q.Faces() if q is not None else []):
                if f.Area() > .02:
                    out.append(polygon(f, uv))
        return out
    return cached(_key(shape, 'sec1', tuple(np.round(origin, 6)), tuple(np.round(n, 6)), uv(np.array((1., 2., 3.)))), run)


def cut_away(shape, origin, normal):
    """The part of a shape behind the plane. normal points to the viewer."""
    shape = shape_of(shape)
    n = unit(normal)
    b = shape.BoundingBox()
    k = [float((np.array((x, y, z)) - np.array(origin, float)) @ n) for x in (b.xmin, b.xmax) for y in (b.ymin, b.ymax) for z in (b.zmin, b.zmax)]
    if max(k) <= 1e-6:
        return shape
    if min(k) >= -1e-6:
        return None

    def run():
        r = 3 * b.DiagonalLength + 100
        c = np.array([(b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2])
        c = c - n * float((c - np.array(origin, float)) @ n)
        x = np.cross(n, (0, 0, 1.0)) if abs(n[2]) < .9 else np.array((1.0, 0, 0))
        pl = cq.Plane(origin=tuple(c), xDir=tuple(x), normal=tuple(n))
        q = shape.cut(cq.Workplane(pl).rect(r, r).extrude(r).val())
        o = io.BytesIO()
        q.exportBrep(o)
        return o.getvalue()
    return cq.Shape.importBrep(io.BytesIO(cached(_key(shape, 'cut1', tuple(np.round(origin, 6)), tuple(np.round(n, 6))), run)))


def hatch(poly, spacing, angle):
    """Lines of a hatch inside a polygon in paper mm."""
    if poly.is_empty:
        return []
    c = (0, 0)
    q = rotate(poly, -angle, origin=c)
    x0, y0, x1, y1 = q.bounds
    out = []
    y = math.ceil(y0 / spacing) * spacing
    while y < y1:
        g = q.intersection(LineString([(x0 - 1, y), (x1 + 1, y)]))
        for s in (g.geoms if hasattr(g, 'geoms') else [g]):
            if s.geom_type == 'LineString' and s.length > .15:
                out.append(list(rotate(s, angle, origin=c).coords))
        y += spacing
    return out


def _lines_of(g):
    return [q for q in (g.geoms if hasattr(g, 'geoms') else [g]) if q.geom_type == 'LineString' and not q.is_empty]


def edge_of(b, axis, off):
    """Place of a dimension line, off mm beside the box of the view."""
    lo, hi = (b[1], b[3]) if axis == 'h' else (b[0], b[2])
    return hi + off if off > 0 else lo + off


class View:
    """Projection of the model on a sheet. origin: point of the model that lies at the paper point at."""

    def __init__(self, sheet, d, scale, at, origin=(0, 0, 0)):
        self.s = sheet
        self.n, self.r = (unit(v) for v in (DIRS[d] if isinstance(d, str) else d))
        self.r = unit(self.r - self.n * (self.r @ self.n))
        self.u = np.cross(self.n, self.r)
        self.k = scale
        o = np.array(origin, float)
        self.o = (float(o @ self.r), float(o @ self.u))
        self.at = at
        self.box = None                                # paper box of what was drawn
        self.geo = []                                  # lines of the solids on paper, extension lines end there

    # ------------------------------------------------------------ coordinates
    def uv(self, p):
        p = np.asarray(p, float)
        return float(p @ self.r), float(p @ self.u)

    def pp(self, u, v):
        return self.at[0] + (u - self.o[0]) * self.k, self.at[1] + (v - self.o[1]) * self.k

    def p(self, *q):
        """Paper point of a point of the model."""
        q = q[0] if len(q) == 1 else q
        return self.pp(*self.uv(q))

    def _grow(self, x0, y0, x1, y1):
        b = self.box
        self.box = (x0, y0, x1, y1) if b is None else (min(b[0], x0), min(b[1], y0), max(b[2], x1), max(b[3], y1))

    # ------------------------------------------------------------ drawing
    def _lines(self, lines, w, color=BLACK, dash=None, clip=None, tag='model'):
        for q in lines:
            pts = [self.pp(x, y) for x, y, *_ in q]
            if clip is not None:
                g = LineString(pts).intersection(clip)
                parts = [list(h.coords) for h in (g.geoms if hasattr(g, 'geoms') else [g]) if h.geom_type == 'LineString']
            else:
                parts = [pts]
            for r in parts:
                if len(r) > 1:
                    close = len(r) > 3 and math.dist(r[0], r[-1]) < 1e-6
                    self.s.line(r[:-1] if close else r, w, color, dash, close, tag=tag)
                    x, y = zip(*r)
                    self._grow(min(x), min(y), max(x), max(y))
                    if tag != 'hidden':
                        self.geo.append(LineString(r))

    def solids(self, shapes, hidden=False, w=VISIBLE, smooth=True, color=BLACK, clip=None, tag='model', loft=None, mesh=False):
        """Outside view of one shape or a list of shapes. loft: shape in the list with lofted faces. Its outline is added, its seam at y = 0 is left out. mesh: see project_mesh()."""
        s = shapes if not isinstance(shapes, (list, tuple)) else (group(shapes) if len(shapes) > 1 else shapes[0])
        v, r, h = project_mesh(s, self.n, self.r, tol=min(.1, .01 / self.k)) if mesh else project(s, self.n, self.r, hidden, tol=.02 / self.k * .5)
        if loft is not None:
            v, r = self._loft(loft, v, r, None if loft is shapes else .25 if mesh else 1.0)
        if hidden:
            self._lines(h, HAIR, '#666666', HIDDEN, clip, 'hidden')
        if smooth:
            self._lines(r, HAIR, GREY, None, clip, tag)
        self._lines(v, w, color, None, clip, tag)
        return self

    def _loft(self, shape, v, r, short=1.0):
        drop = [LineString([self.uv(p) for p in q]) for q in (_curve(e, .02) for e in shape_of(shape).Edges()) if all(abs(p[1]) < .01 for p in q) and math.dist(q[0], q[-1]) > 3]
        drop = [q for q in drop if q.length > .5]
        if drop:
            z = unary_union(drop).buffer(.1)
            v, r = ([list(g.coords) for l in k for g in _lines_of(LineString(l).difference(z)) if g.length > .2] for k in (v, r))
        g = silhouette(shape, self.n, self.r)
        rings = [LineString(e.coords) for p in (g.geoms if hasattr(g, 'geoms') else [g]) for e in [p.exterior, *p.interiors]]
        if short is None:                              # the part alone: its true outline instead of all lines close to it
            z = g.difference(unary_union(rings).buffer(.6))
            v, r = ([list(q.coords) for l in k for q in _lines_of(LineString(l).intersection(z)) if q.length > .2] for k in (v, r))
            return v + [list(e.coords) for e in rings], r
        have = unary_union([LineString(l) for l in v if len(l) > 1]).buffer(.35)
        return v + [list(q.coords) for e in rings for q in _lines_of(e.difference(have)) if q.length > short], r

    def section(self, parts, origin, behind=True, spacing=2.0, w=THICK, clip=None, style=None, w_behind=VISIBLE * .7, thin=.9, loft=None, mesh=False):
        """Cut through parts: [(name, shape)]. origin lies in the cut plane. style: name -> dict(angle, spacing, fill, solid). Returns name -> polygon on paper."""
        out = {}
        if behind:
            rest = [q for q in (cut_away(s, origin, self.n) for _, s in parts) if q is not None]
            if rest:
                v, r, _ = project_mesh(group(rest), self.n, self.r, tol=min(.1, .01 / self.k)) if mesh else project(group(rest), self.n, self.r, False, tol=.02 / self.k * .5)
                if loft is not None:
                    v, r = self._loft(cut_away(loft, origin, self.n), v, r, .25 if mesh else 1.0)
                self._lines(v, w_behind, BLACK, None, clip)
        for i, (n, s) in enumerate(parts):
            f = section_faces(s, origin, self.n, self.uv)
            if not f:
                continue
            g = unary_union(f)
            g = self.paper(g)
            if clip is not None:
                g = g.intersection(clip)
            if g.is_empty:
                continue
            out[n] = g
            st = dict(angle=45 if i % 2 == 0 else -45, spacing=spacing * (1 if i % 4 < 2 else .8))
            st.update((style(n) if callable(style) else style or {}) or {})
            for p in (g.geoms if hasattr(g, 'geoms') else [g]):
                if p.geom_type != 'Polygon' or p.area < .01:
                    continue
                th = 2 * p.area / max(p.length, 1e-6)      # mean thickness
                dark = st.get('solid') or th < thin
                self.s.area(p, st.get('dark', '#3a3a3a') if dark else st.get('fill', '#ffffff'), 0, tag='cut')
                if not dark and st['spacing']:
                    for h in hatch(p, st['spacing'], st['angle']):
                        self.s.line(h, HAIR, st.get('color', '#444444'), tag='hatch')
                for r in [p.exterior, *p.interiors]:
                    self.s.line(list(r.coords)[:-1], w if not dark else .18, BLACK, None, True, tag='model')
                    self.geo.append(LineString(r.coords))
                self._grow(*p.bounds)
        return out

    def paper(self, g):
        """shapely geometry from view coordinates to paper."""
        from shapely.affinity import affine_transform
        return affine_transform(g, [self.k, 0, 0, self.k, self.at[0] - self.o[0] * self.k, self.at[1] - self.o[1] * self.k])

    def center(self, p, r, color=BLACK, w=HAIR):
        """Centre cross of a circle of radius r."""
        x, y = self.p(p)
        e = r * self.k + 1.2
        for a, b in (((x - e, y), (x + e, y)), ((x, y - e), (x, y + e))):
            self.s.line([a, b], w, color, (3.0, .7, .7, .7) if e > 4 else None, tag='centre')

    def axis(self, a, b, ext=3.0, color=BLACK):
        """Centre line between two points of the model, longer by ext on paper."""
        (x0, y0), (x1, y1) = self.p(a), self.p(b)
        d = math.hypot(x1 - x0, y1 - y0) or 1
        ux, uy = (x1 - x0) / d * ext, (y1 - y0) / d * ext
        self.s.line([(x0 - ux, y0 - uy), (x1 + ux, y1 + uy)], HAIR, color, CHAIN, tag='centre')

    def label(self, s, sub='', dy=6.0, where='top', dx=0):
        x0, y0, x1, y1 = self.box
        y = y1 + dy if where == 'top' else y0 - dy
        self.s.view_label((x0 + x1) / 2 + dx, y, s, sub)

    # ------------------------------------------------------------ dimensions
    def h(self, a, b, off, tol='', pre='', suf='', d=2, below=None, **k):
        """Horizontal dimension between two points of the model. off: distance of the line from the drawn view in paper mm, positive above, negative below."""
        return self._dim(a, b, off, 'h', tol, pre, suf, d, **k)

    def v(self, a, b, off, tol='', pre='', suf='', d=2, **k):
        """Vertical dimension. off positive: right of the view, negative: left of it."""
        return self._dim(a, b, off, 'v', tol, pre, suf, d, **k)

    def _dim(self, a, b, off, axis, tol, pre, suf, d, at=None, text=None, **k):
        pa, pb = self.p(a), self.p(b)
        i = 0 if axis == 'h' else 1
        v = abs(pa[i] - pb[i]) / self.k
        pos = at if at is not None else edge_of(self.box, axis, off)
        cross = int(np.argmax(np.abs(self.u if axis == 'h' else self.r)))      # axis of the model along the extension lines
        pa, pb = (self._touch(q, i, pos, float(m[cross]) == 0.0) for q, m in ((pa, a), (pb, b)))
        s = text or f'{pre}{num(v, d)}{suf}{(" " + tol) if tol else ""}'
        self.s.dim(pa, pb, pos, s, axis, **k)
        return v

    def _touch(self, q, i, pos, free):
        """Start of an extension line. free: the coordinate along the line is not given (0), then the line starts at the next edge of the part. The same for a point outside of the view."""
        lo, hi = (self.box[1], self.box[3]) if i == 0 else (self.box[0], self.box[2])
        if not free and lo - .1 <= q[1 - i] <= hi + .1:
            return q
        from shapely.strtree import STRtree
        if len(self.geo) != getattr(self, '_n', None):
            self._n, self._tree = len(self.geo), STRtree(self.geo)
        z = box(q[0] - .12, lo - 1, q[0] + .12, hi + 1) if i == 0 else box(lo - 1, q[1] - .12, hi + 1, q[1] + .12)
        t = []
        for j in self._tree.query(z):
            g = self.geo[j].intersection(z)
            if not g.is_empty:
                t += [g.bounds[1], g.bounds[3]] if i == 0 else [g.bounds[0], g.bounds[2]]
        c = min(t, key=lambda w: abs(w - pos)) if t else (hi if pos > (lo + hi) / 2 else lo)
        return (q[0], c) if i == 0 else (c, q[1])

    def wide(self, a, b, off, tol='', pre='', suf='', d=2, to=None, at=None, text=None, **k):
        """Horizontal dimension between two positions a and b along the model axis that points to the right.
        The extension lines start at the edge of the view, or at the height to (model coordinate, one value or two)."""
        return self._ax('h', a, b, off, tol, pre, suf, d, to, at, text, **k)

    def high(self, a, b, off, tol='', pre='', suf='', d=2, to=None, at=None, text=None, **k):
        """The same for the axis that points up."""
        return self._ax('v', a, b, off, tol, pre, suf, d, to, at, text, **k)

    def _ax(self, axis, a, b, off, tol, pre, suf, d, to, at, text, **k):
        i, j = (int(np.argmax(np.abs(w))) for w in ((self.r, self.u) if axis == 'h' else (self.u, self.r)))
        x0, y0, x1, y1 = self.box
        edge = ((y1 if off > 0 else y0) if axis == 'h' else (x1 if off > 0 else x0)) if at is None or to is None else 0
        to = to if isinstance(to, (tuple, list)) else (to, to)
        pts = []
        for c, t in zip((a, b), to):
            q = [0.0, 0.0, 0.0]
            q[i], q[j] = c, 0.0 if t is None else t
            x, y = self.p(q)
            pts.append(((x, edge if t is None else y) if axis == 'h' else (edge if t is None else x, y)))
        s = text or f'{pre}{num(abs(a - b), d)}{suf}{(" " + tol) if tol else ""}'
        self.s.dim(*pts, at if at is not None else edge_of(self.box, axis, off), s, axis, **k)
        return abs(a - b)

    def dia(self, c, r, at, pre='Ø', suf='', tol='', d=2, lines=(), **k):
        """Diameter of a circle around c with radius r, as a leader to its edge."""
        x, y = self.p(c)
        a = math.atan2(at[1] - y, at[0] - x)
        tip = (x + math.cos(a) * r * self.k, y + math.sin(a) * r * self.k)
        self.s.leader(tip, at, [f'{pre}{num(2 * r, d)}{suf}{(" " + tol) if tol else ""}', *lines], **k)

    def note(self, p, at, s, **k):
        """Text with a leader to a point of the model."""
        self.s.leader(self.p(p), at, s, **k)

    def ordinate(self, pts, zero, side, off, axis='x', gap=3.3, d=2, size=2.7, start=1.0):
        """Distances of many points from one zero point, as numbers at the edge of the view. axis x: numbers above or below the view, y: beside it."""
        i = 0 if axis == 'x' else 1
        z = self.p(zero)
        x0, y0, x1, y1 = self.box
        q = sorted({round(self.p(p)[i], 3): self.p(p) for p in list(pts) + [zero]}.items())
        pos = [k for k, _ in q]                        # move the numbers apart
        for _ in range(200):
            moved = False
            for j in range(len(pos) - 1):
                if pos[j + 1] - pos[j] < gap - 1e-6:
                    m = (gap - (pos[j + 1] - pos[j])) / 2
                    pos[j] -= m
                    pos[j + 1] += m
                    moved = True
            if not moved:
                break
        edge = {('x', 1): y1, ('x', -1): y0, ('y', 1): x1, ('y', -1): x0}[(axis, side)]
        for (k, p), t in zip(q, pos):
            v = (k - z[i]) / self.k
            a, b, c = edge + side * start, edge + side * (off - 3.2), edge + side * off
            f = (lambda m, n: (m, n)) if axis == 'x' else (lambda m, n: (n, m))
            self.s.line([f(k, a), f(k, b), f(t, c)], HAIR, tag='ext')
            s = num(v, d)
            if axis == 'x':
                self.s.text(t + size * .35, c + side * .8, s, size, 'l' if side > 0 else 'r', rot=90)
            else:
                self.s.text(c + side * .8, t - size * .35, s, size, 'l' if side > 0 else 'r')


# ---------------------------------------------------------------- holes
def holes(shape, axis, rmax=30.0):
    """Cylindrical holes parallel to axis. Returns dicts: centre (point of the model at the middle), r, lo, hi (along the axis)."""
    shape = shape_of(shape)
    n = unit(axis)

    def run():
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.TopAbs import TopAbs_REVERSED
        got = {}
        for f in shape.Faces():
            if f.geomType() != 'CYLINDER':
                continue
            a = BRepAdaptor_Surface(f.wrapped)
            c = a.Cylinder()
            d = c.Axis().Direction()
            v = np.array((d.X(), d.Y(), d.Z()))
            if abs(abs(v @ n) - 1) > 1e-6 or c.Radius() > rmax:
                continue
            if f.wrapped.Orientation() != TopAbs_REVERSED:      # a pin, not a hole
                if c.Direct():
                    continue
            elif not c.Direct():
                continue
            l = c.Location()
            q = np.array((l.X(), l.Y(), l.Z()))
            o = q - n * (q @ n)
            t = [float(np.array(e.toTuple()) @ n) for e in f.Vertices()] or [0, 0]
            k = (*np.round(o, 2), round(c.Radius(), 3))
            got.setdefault(k, (o, c.Radius(), []))[2].append((min(t), max(t), abs(a.LastUParameter() - a.FirstUParameter()) * (max(t) - min(t))))
        out = []
        for o, r, iv in got.values():
            runs = []                                  # faces of one hole touch each other, two holes on one axis do not
            for lo, hi, sp in sorted(iv):
                if runs and lo <= runs[-1][1] + .05:
                    runs[-1] = [runs[-1][0], max(hi, runs[-1][1]), runs[-1][2] + sp]
                else:
                    runs.append([lo, hi, sp])
            out += [dict(c=tuple(o + n * (lo + hi) / 2), r=r, lo=lo, hi=hi, full=sp / (2 * math.pi * (hi - lo))) for lo, hi, sp in runs if hi - lo > .05]
        return out
    return cached(_key(shape, 'holes3', tuple(n), rmax), run)


def metal_behind(shape, bottoms, into, reach=20.0):
    """Thickness of the wall behind the bottom of blind holes, measured with five rays each. bottoms: [(centre of the bottom, radius)],
    into: direction in which the holes were drilled. 0: the hole opens into something. reach: no other side found."""
    shape = shape_of(shape)
    n = unit(into)

    def run():
        from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
        from OCP.gp import gp_Dir, gp_Lin, gp_Pnt
        x = IntCurvesFace_ShapeIntersector()
        x.Load(shape.wrapped, 1e-4)
        a = unit(np.cross(n, (1, 0, 0) if abs(n[0]) < .7 else (0, 1, 0)))
        b = np.cross(n, a)
        out = []
        for c, r in bottoms:
            t = []
            for u, w in ((0, 0), (.8, 0), (-.8, 0), (0, .8), (0, -.8)):
                p = np.array(c) + (a * u + b * w) * r - n * .1
                x.Perform(gp_Lin(gp_Pnt(*map(float, p)), gp_Dir(*map(float, n))), 0, reach + .1)
                h = sorted(x.WParameter(i + 1) for i in range(x.NbPnt()))
                h = [q for i, q in enumerate(h) if not i or q - h[i - 1] > 1e-3]
                t.append(0.0 if not h or h[0] > .15 else (h[1] - h[0] if len(h) > 1 else reach))
            out.append(min(t))
        return out
    return cached(_key(shape, 'behind1', tuple(n), reach, tuple((*np.round(c, 3), round(r, 3)) for c, r in bottoms)), run)
