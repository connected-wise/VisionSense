"""The outer surface of the fairing as a function, plus tools that turn it into solids.

The surface is a ring. Parameter u runs round the plan outline, parameter v runs from the bottom edge, up the side,
over the shoulder, across the deck and up the collar at the mast. In plan every line of constant v is a blend between a
superellipse (the outline) and a circle (the collar), so the corners stay soft and no crease can appear.
"""
import numpy as np
from scipy.interpolate import BSpline

from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing
from OCP.BRepFill import BRepFill
from OCP.BRepLib import BRepLib
from OCP.GeomAbs import GeomAbs_C2
from OCP.GeomAPI import GeomAPI_PointsToBSplineSurface
from OCP.gp import gp_Pnt
from OCP.ShapeFix import ShapeFix_Solid
from OCP.TColgp import TColgp_Array2OfPnt
from OCP.TopAbs import TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

import cadquery as cq
import params as P

S = P.SK


def _ray_outline(ph):
    """Superellipse point at the reference height in the direction of the polar angle ph."""
    c, s = np.cos(ph), np.sin(ph)
    n = S['n']
    r = (np.abs(c / S['a']) ** n + np.abs(s / S['b']) ** n) ** (-1 / n)
    return r * c, r * s


def _arc_table():
    ph = np.linspace(-np.pi, np.pi, 200001)
    x, y = _ray_outline(ph)
    ds = np.hypot(np.diff(x), np.diff(y))
    a = np.concatenate([[0], np.cumsum(ds)])
    return ph, x, y, a


_PH, _X, _Y, _A = _arc_table()
PERIM = _A[-1]


def outline_at(s):
    """Outline point for the arc position s (mm). s = 0 at the front centre (x = +a), positive to the left (+y)."""
    a0 = _A[len(_A) // 2]
    a = np.mod(np.asarray(s) + a0, PERIM)
    return np.interp(a, _A, _X), np.interp(a, _A, _Y)


def _lerp(x, front, mid, tail):
    """Smooth change along the car: front value at the nose, mid value at x = -60, tail value at the rear."""
    k = np.where(x > -60, (x + 60) / (S['a'] + 60), (-60 - x) / (S['a'] - 60))
    k = np.clip(k, 0, 1)
    w = k ** 2 * (3 - 2 * k) * 0.55 + 0.45 * k ** 3
    return mid + (np.where(x > -60, front, tail) - mid) * w


LREF = (S['a'] + S['b']) / 2 - S['collar_r']


def profile(xo, yo):
    """Control points (inset q, height z) of the section through one outline point."""
    zb = _lerp(xo, S['band_nose'], S['band_mid'], S['band_nose'] + 1)
    hs = _lerp(xo, S['sh_nose'], S['sh_mid'], S['sh_tail'])
    zd, L, zr = S['deck'], LREF, S['zref']
    d = np.tan(np.radians(S['draft']))
    q = [-(zr - P.SKIN_Z0) * d, -(zr - 40) * d, 0, (zb - 8 - zr) * d, (zb + 5 - zr) * d + .6, 9.5, 36, 105, 205,
         L - 200, L - 122, L - 70, L - 36, L - 12, L - 4, L]
    z = [P.SKIN_Z0, 40, zr, zb - 8, zb + 5, hs - 4, hs + 2.5, hs + .40 * (zd - hs) + 1.5, hs + .82 * (zd - hs), zd + .5, zd + 2.2,
         zd + 9, zd + 25, zd + 57, S['collar_z'] - 14, S['collar_z']]
    q = [np.broadcast_to(np.asarray(v, float), np.shape(xo)) for v in q]
    z = [np.broadcast_to(np.asarray(v, float), np.shape(xo)) for v in z]
    return np.stack(q, -1), np.stack(z, -1)


def _radius(ph, lam):
    """Radius of the plan contour with level lam: 0 is the collar circle, 1 the outline."""
    rc = S['collar_r']
    l = np.clip(lam, 0, None)
    a, b = rc + (S['a'] - rc) * l, rc + (S['b'] - rc) * l
    n = 2 + (S['n'] - 2) * np.clip(l, 0, 1) ** 1.6
    return (np.abs(np.cos(ph) / a) ** n + np.abs(np.sin(ph) / b) ** n) ** (-1 / n)


def _basis(n):
    k = 3
    kn = np.concatenate([[0] * k, np.linspace(0, 1, n - k + 1), [1] * k])
    return kn, k


def surface(s, v):
    """Outer skin points for arrays of arc position s and profile parameter v in [0, 1]. Shape (len(s), len(v), 3)."""
    s, v = np.atleast_1d(s).astype(float), np.atleast_1d(v).astype(float)
    xo, yo = outline_at(s)
    q, z = profile(xo, yo)
    kn, k = _basis(q.shape[1])
    B = BSpline.design_matrix(np.clip(v, 0, 1 - 1e-12), kn, k).toarray()
    qq, zz = q @ B.T, z @ B.T
    ph = np.arctan2(yo, xo)[:, None]
    r = _radius(ph, 1 - qq / LREF)
    return np.stack([r * np.cos(ph), r * np.sin(ph), zz], -1)


def normals(s, v, h=.05, hv=1e-4):
    a = surface(np.asarray(s) + h, v) - surface(np.asarray(s) - h, v)
    v = np.asarray(v, float)
    v0, v1 = np.clip(v - hv, 0, 1), np.clip(v + hv, 0, 1)
    b = surface(s, v1) - surface(s, v0)
    n = np.cross(a, b)
    return n / np.linalg.norm(n, axis=-1, keepdims=True)


def offset(s, v, d):
    """Points at distance d inside the outer surface. The bottom and collar rows stay in their planes."""
    p = surface(s, v)
    if d == 0:
        return p
    n = normals(s, v)
    if n[len(n) // 2, 0] @ [*p[len(n) // 2, 0, :2], 0] < 0:
        n = -n
    p = p - d * n
    v = np.asarray(v)
    if v[0] == 0:
        nn = n[:, 0]
        k = d / np.hypot(nn[:, 0], nn[:, 1])
        q = surface(s, v[:1])[:, 0]
        p[:, 0] = q - np.c_[nn[:, 0] / np.hypot(nn[:, 0], nn[:, 1]) * k, nn[:, 1] / np.hypot(nn[:, 0], nn[:, 1]) * k, 0 * k]
    if v[-1] == 1:
        q = surface(s, v[-1:])[:, 0]
        rr = np.hypot(q[:, 0], q[:, 1])
        p[:, -1] = np.c_[q[:, 0] * (1 - d / rr), q[:, 1] * (1 - d / rr), q[:, 2]]
    return p


def height(x, y, d=0.0):
    """Skin height over a plan point (outer surface when d = 0). NaN outside the outline."""
    x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
    out = np.full(x.shape, np.nan)
    vv = np.linspace(.18, 1, 500)
    for i in np.ndindex(x.shape):
        ph = np.arctan2(y[i], x[i])
        xo, yo = _ray_outline(ph)
        s = _arc_of(xo, yo)
        p = offset(np.array([s - 1, s, s + 1]), vv, d)[1] if d else surface([s], vv)[0]
        r = np.hypot(p[:, 0], p[:, 1])
        o = np.argsort(r)
        out[i] = np.interp(np.hypot(x[i], y[i]), r[o], p[o, 2], right=np.nan)
    return out


def _arc_of(xo, yo):
    return np.interp(np.arctan2(yo, xo), _PH, _A) - _A[len(_A) // 2]


# --------------------------------------------------------------------------- solids
def _bspl(points):
    n, m, _ = points.shape
    a = TColgp_Array2OfPnt(1, n, 1, m)
    for i in range(n):
        for j in range(m):
            a.SetValue(i + 1, j + 1, gp_Pnt(*map(float, points[i, j])))
    f = GeomAPI_PointsToBSplineSurface()
    f.Interpolate(a)
    return f.Surface()


def _face(surf, tol=1e-4):
    return BRepBuilderAPI_MakeFace(surf, tol).Face()


def _iso_edges(sf):
    u0, u1, v0, v1 = sf.Bounds()
    return [BRepBuilderAPI_MakeEdge(c).Edge() for c in (sf.UIso(u0), sf.UIso(u1), sf.VIso(v0), sf.VIso(v1))]


def slab(s_arr, v_arr, d0, d1):
    """Closed solid between the offsets d0 and d1 of the outer surface over the given grid."""
    a, b = _bspl(offset(s_arr, v_arr, d0)), _bspl(offset(s_arr, v_arr, d1))
    sew = BRepBuilderAPI_Sewing(2e-2)
    sew.Add(_face(a)); sew.Add(_face(b))
    for ea, eb in zip(_iso_edges(a), _iso_edges(b)):
        f = BRepFill.Face_s(ea, eb)
        sew.Add(f)
    sew.Perform()
    ex = TopExp_Explorer(sew.SewedShape(), TopAbs_SHELL)
    sh = TopoDS.Shell_s(ex.Current())
    so = BRepBuilderAPI_MakeSolid(sh).Solid()
    BRepLib.OrientClosedSolid_s(so)
    fx = ShapeFix_Solid(so); fx.Perform()
    r = cq.Shape.cast(fx.Solid())
    if r.Volume() < 0:
        r = cq.Shape.cast(so.Reversed())
    return r


def s_range(front=True, extra=0.0, step=17.0):
    """Arc positions of the front or rear half, extended past x = 0 by extra mm. Denser in the corners."""
    q = PERIM / 4 + extra
    dense = np.linspace(-q, q, 4001)
    x, y = outline_at(dense if front else dense + PERIM / 2)
    ang = np.unwrap(np.arctan2(np.gradient(y), np.gradient(x)))
    w = np.abs(np.gradient(ang, dense))
    dens = 1 / step + w * 7.0
    cum = np.concatenate([[0], np.cumsum((dens[1:] + dens[:-1]) / 2 * np.diff(dense))])
    n = int(np.ceil(cum[-1])) | 1
    r = np.interp(np.linspace(0, cum[-1], n), cum, dense)
    r = (r - r[::-1]) / 2
    return r if front else r + PERIM / 2


def v_grid(v0=0.0, v1=1.0, n=58):
    """Profile parameters spaced by arc length and curvature along the front centre section."""
    v = np.linspace(v0, v1, 6001)
    acc = np.zeros(6000)
    for s in (0.0, PERIM * .125, PERIM / 4):
        p = surface([s], v)[0]
        dp = np.diff(p, axis=0)
        l = np.linalg.norm(dp, axis=1)
        a = np.abs(np.diff(np.unwrap(np.arctan2(dp[:, 2], -np.hypot(p[1:, 0], p[1:, 1]) + np.hypot(p[:-1, 0], p[:-1, 1]))), prepend=0))
        a[0] = 0
        acc += l / l.sum() + 1.6 * a / max(a.sum(), 1e-9)
    c = np.concatenate([[0], np.cumsum(acc)])
    r = np.interp(np.linspace(0, c[-1], n), c, v)
    r[0], r[-1] = v0, v1
    return r


def v_of_z(z, s=0.0):
    """Profile parameter where the section at arc position s first reaches height z."""
    v = np.linspace(0, 1, 4001)
    return float(np.interp(z, surface([s], v)[0][:, 2], v))
