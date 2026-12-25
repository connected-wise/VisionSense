"""Signal checks of the finished boards, by calculation. Reads the .kicad_pcb files, no KiCad needed.

    python signal_integrity.py                 all boards, tables to stdout, figures to figures/si_*.png
    python signal_integrity.py rk-net rk-nav   some boards
    python signal_integrity.py --solver        only the solver check against published formulas
    python signal_integrity.py --json FILE     also write every number to a JSON file

Needs numpy, scipy, shapely and matplotlib. A parsed board and solved cross sections are cached in $RK1_TEST_CACHE
(default: the temporary folder of the system). Exit code 1 if a result of an interface
in use is outside a limit (GROUPS and LIMITS).
"""
import argparse
import collections
import hashlib
import json
import math
import os
import pickle
import re
import sys
import tempfile

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sla
import shapely
from shapely.affinity import rotate as shp_rotate, translate as shp_translate
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union
from shapely.strtree import STRtree

HERE = os.path.dirname(os.path.abspath(__file__))
ELEC = os.path.dirname(HERE)
CACHE = os.environ.get('RK1_TEST_CACHE', os.path.join(tempfile.gettempdir(), 'rk1_tests'))
BOARDS = ['rk-car', 'rk-cam4', 'rk-net', 'rk-nav', 'rk-pwr']
E0, MU0, C0 = 8.8541878e-12, 4e-7 * math.pi, 2.99792458e8
VERSION = 7                                 # raise it when the parser or the solver changes, it empties the cache


# ---------------------------------------------------------------- board file
TOK = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))')


def loads(text):
    """S-expression to nested lists of strings."""
    stack = [[]]
    for m in TOK.finditer(text):
        if m.group(1):
            stack.append([])
        elif m.group(2):
            n = stack.pop()
            stack[-1].append(n)
        elif m.group(3) is not None:
            stack[-1].append(m.group(3))
        else:
            stack[-1].append(m.group(4))
    return stack[0][0]


def kids(n, k):
    return [c for c in n if isinstance(c, list) and c and c[0] == k]


def kid(n, k, d=None):
    for c in n:
        if isinstance(c, list) and c and c[0] == k:
            return c
    return d


def nums(n):
    return [float(v) for v in n[1:] if not isinstance(v, list) and re.fullmatch(r'-?[\d.]+(e-?\d+)?', v)]


def rot(x, y, a):
    """KiCad rotation, y axis down, a in degrees."""
    a = math.radians(a)
    return x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)


def arc_points(s, m, e, step=0.02):
    (ax, ay), (bx, by), (cx, cy) = s, m, e
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-12:
        return [s, e]
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    a0, a1, a2 = (math.atan2(p[1] - uy, p[0] - ux) for p in (s, m, e))
    sweep = (a2 - a0) % (2 * math.pi)
    if (a1 - a0) % (2 * math.pi) > sweep:
        sweep -= 2 * math.pi
    n = max(2, int(abs(sweep) * r / step) + 1)
    return [s] + [(ux + r * math.cos(a0 + sweep * i / n), uy + r * math.sin(a0 + sweep * i / n)) for i in range(1, n)] + [e]


def pad_shape(kind, w, h, pad):
    """Pad outline around (0, 0), not rotated."""
    if kind == 'circle':
        return Point(0, 0).buffer(w / 2, 16)
    if kind == 'oval':
        r = min(w, h) / 2
        d = (max(w, h) / 2 - r)
        line = LineString([(-d, 0), (d, 0)] if w > h else [(0, -d), (0, d)]) if d > 1e-6 else Point(0, 0)
        return line.buffer(r, 12)
    if kind == 'roundrect':
        r = min(w, h) * float((kid(pad, 'roundrect_rratio') or [0, 0.25])[1])
        ch = kid(pad, 'chamfer')
        if ch:
            c = min(w, h) * float(kid(pad, 'chamfer_ratio')[1])
            g = box(-w / 2, -h / 2, w / 2, h / 2)
            for name, sx, sy in (('top_left', -1, -1), ('top_right', 1, -1), ('bottom_left', -1, 1), ('bottom_right', 1, 1)):
                if name in ch[1:]:
                    x, y = sx * w / 2, sy * h / 2
                    g = g.difference(Polygon([(x, y), (x - sx * c, y), (x, y - sy * c)]))
            return g if r < 1e-6 else g.buffer(-r).buffer(r, 8)
        if r < 1e-6:
            return box(-w / 2, -h / 2, w / 2, h / 2)
        g = box(-w / 2 + r, -h / 2 + r, w / 2 - r, h / 2 - r)
        g = (g if g.area > 0 else LineString([(-w / 2 + r, -h / 2 + r), (w / 2 - r, h / 2 - r)])).buffer(r, 8)
        return g
    if kind == 'custom':
        parts = []
        opt = kid(pad, 'options')
        anchor = kid(opt, 'anchor')[1] if opt and kid(opt, 'anchor') else 'circle'
        parts.append(Point(0, 0).buffer(w / 2, 12) if anchor == 'circle' else box(-w / 2, -h / 2, w / 2, h / 2))
        for p in (kid(pad, 'primitives') or [])[1:]:
            wd = nums(kid(p, 'width') or ['width', '0'])
            wd = wd[0] if wd else 0
            if p[0] == 'gr_poly':
                pts = []
                for q in kid(p, 'pts')[1:]:
                    if q[0] == 'xy':
                        pts.append(tuple(nums(q)))
                    elif q[0] == 'arc':
                        pts += arc_points(*(tuple(nums(kid(q, k))) for k in ('start', 'mid', 'end')))
                g = Polygon(pts).buffer(0)
                parts.append(g.buffer(wd / 2) if wd else g)
            elif p[0] == 'gr_line':
                parts.append(LineString([nums(kid(p, 'start')), nums(kid(p, 'end'))]).buffer(max(wd, 0.01) / 2))
            elif p[0] == 'gr_circle':
                c, e = nums(kid(p, 'center')), nums(kid(p, 'end'))
                parts.append(Point(c).buffer(math.dist(c, e) + wd / 2))
            elif p[0] == 'gr_rect':
                a, b = nums(kid(p, 'start')), nums(kid(p, 'end'))
                parts.append(box(min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1])).buffer(wd / 2))
        return unary_union(parts)
    return box(-w / 2, -h / 2, w / 2, h / 2)


Track = collections.namedtuple('Track', 'net layer pts width arc')
Via = collections.namedtuple('Via', 'net x y d drill l1 l2 free')         # free: unused rings on inner layers are left out
Pad = collections.namedtuple('Pad', 'ref num net x y ang kind shape w h layers drill geom fn mask_margin paste_margin slot')
Fp = collections.namedtuple('Fp', 'ref value name side x y ang attrs props n_pads court silk')


class Pcb:
    def layer_names(self, spec):
        out = []
        for s in spec:
            if s == '*.Cu':
                out += self.copper
            elif s == 'F&B.Cu':
                out += ['F.Cu', 'B.Cu']
            elif s == '*.Mask':
                out += ['F.Mask', 'B.Mask']
            elif s == '*.Paste':
                out += ['F.Paste', 'B.Paste']
            else:
                out.append(s)
        return out


def parse(path):
    t = loads(open(path, encoding='utf-8').read())
    b = Pcb()
    b.path = path
    b.copper = [l[1] for l in sorted((l for l in kid(t, 'layers')[1:] if l[1].endswith('.Cu')),
                                     key=lambda l: {'F.Cu': -1, 'B.Cu': 99}.get(l[1], int(re.sub(r'\D', '', l[1]) or 0)))]
    b.thickness = nums(kid(kid(t, 'general'), 'thickness'))[0]
    b.setup = {k: kid(kid(t, 'setup'), k) for k in ('pad_to_mask_clearance', 'solder_mask_min_width', 'allow_soldermask_bridges_in_footprints', 'tenting', 'covering',
                                                  'plugging', 'capping', 'filling', 'pad_to_paste_clearance', 'pad_to_paste_clearance_ratio')}
    st = kid(kid(t, 'setup'), 'stackup')
    b.finish = (kid(st, 'copper_finish') or [0, '?'])[1]
    b.stack = []                            # copper and dielectric sheets from top to bottom
    for l in kids(st, 'layer'):
        ty = kid(l, 'type')[1]
        if ty not in ('copper', 'prepreg', 'core') and 'Mask' not in ty:
            continue
        th = [float(x[1]) for x in kids(l, 'thickness')]
        er = [float(x[1]) for x in kids(l, 'epsilon_r')]
        td = [float(x[1]) for x in kids(l, 'loss_tangent')]
        mat = [x[1] for x in kids(l, 'material')]
        b.stack.append(dict(name=l[1], type=ty, t=sum(th), er=er[0] if er else None, tand=td[0] if td else None, mat='+'.join(mat), tand_all=td))
    b.tracks, b.vias, b.pads, b.zones, b.fps, b.edge, b.texts, b.raw_zones, b.graphics = [], [], [], collections.defaultdict(list), {}, [], [], [], []
    seen = collections.Counter()
    net = lambda n: (kid(n, 'net') or [0, ''])[-1]
    for n in t[1:]:
        if not isinstance(n, list):
            continue
        if n[0] == 'segment':
            b.tracks.append(Track(net(n), kid(n, 'layer')[1], [tuple(nums(kid(n, 'start'))), tuple(nums(kid(n, 'end')))], nums(kid(n, 'width'))[0], False))
        elif n[0] == 'arc':
            p = arc_points(*(tuple(nums(kid(n, k))) for k in ('start', 'mid', 'end')))
            b.tracks.append(Track(net(n), kid(n, 'layer')[1], p, nums(kid(n, 'width'))[0], True))
        elif n[0] == 'via':
            x, y = nums(kid(n, 'at'))[:2]
            ly = kid(n, 'layers')
            b.vias.append(Via(net(n), x, y, nums(kid(n, 'size'))[0], nums(kid(n, 'drill'))[0], ly[1], ly[2], (kid(n, 'remove_unused_layers') or ['', 'no'])[1] == 'yes'))
        elif n[0] == 'zone':
            for f in kids(n, 'filled_polygon'):
                lay = kid(f, 'layer')[1]
                pts = []
                for q in kid(f, 'pts')[1:]:
                    if q[0] == 'xy':
                        pts.append(tuple(nums(q)))
                    else:
                        pts += arc_points(*(tuple(nums(kid(q, k))) for k in ('start', 'mid', 'end')))
                if len(pts) > 2:
                    g = Polygon(pts)
                    b.zones[(net(n), lay)].append(g if g.is_valid else g.buffer(0))
            b.raw_zones.append(dict(net=net(n), layers=[x for k in ('layer', 'layers') for x in (kid(n, k) or [])[1:]], keepout=kid(n, 'keepout') is not None,
                                    priority=(kid(n, 'priority') or [0, '0'])[1]))
        elif n[0] in ('gr_line', 'gr_arc', 'gr_rect', 'gr_circle', 'gr_poly') and (kid(n, 'layer') or [0, ''])[1] == 'Edge.Cuts':
            b.edge.append(shape_points(n))
        elif n[0] in ('gr_line', 'gr_arc', 'gr_rect', 'gr_circle', 'gr_poly', 'gr_text') and (kid(n, 'layer') or [0, ''])[1] in ('F.SilkS', 'B.SilkS', 'F.Mask', 'B.Mask', 'F.Cu', 'B.Cu'):
            b.graphics.append((n[0], kid(n, 'layer')[1], n[1] if n[0] == 'gr_text' else '', nums(kid(n, 'at')) if n[0] == 'gr_text' else shape_points(n)))
        elif n[0] == 'footprint':
            at = nums(kid(n, 'at'))
            fx, fy, fa = at[0], at[1], at[2] if len(at) > 2 else 0.0
            props = {p[1]: p[2] for p in kids(n, 'property')}
            ref = props.get('Reference', '')
            seen[ref] += 1
            key = ref if seen[ref] == 1 else f'{ref}#{seen[ref]}'
            side = 'top' if kid(n, 'layer')[1] == 'F.Cu' else 'bottom'
            court, silk = [], []
            for g in n:
                if isinstance(g, list) and g and g[0] in ('fp_line', 'fp_arc', 'fp_rect', 'fp_circle', 'fp_poly') and kid(g, 'layer'):
                    l = kid(g, 'layer')[1]
                    if l == 'Edge.Cuts' or l.endswith('CrtYd') or l.endswith('SilkS'):
                        p = [(fx + q[0], fy + q[1]) for q in (rot(*z, fa) for z in shape_points(g))]
                        sw = kid(g, 'stroke')
                        wd = nums(kid(sw, 'width'))[0] if sw and kid(sw, 'width') else 0.12
                        (b.edge if l == 'Edge.Cuts' else court if l.endswith('CrtYd') else silk).append(p if not l.endswith('SilkS') else (l, p, wd))
            np_ = 0
            for p in kids(n, 'pad'):
                pa = nums(kid(p, 'at'))
                ang = pa[2] if len(pa) > 2 else 0.0
                dx, dy = rot(pa[0], pa[1], fa)
                w, h = nums(kid(p, 'size'))
                dr = kid(p, 'drill')
                dv = nums(dr) if dr else []
                off = nums(kid(dr, 'offset')) if dr and kid(dr, 'offset') else [0, 0]
                g = pad_shape(p[3], w, h, p)
                g = shp_translate(g, off[0], off[1])
                g = shp_rotate(g, -ang, origin=(0, 0))
                g = shp_translate(g, fx + dx, fy + dy)
                mm, pm = kid(p, 'solder_mask_margin'), kid(p, 'solder_paste_margin')
                b.pads.append(Pad(key, p[1], net(p), fx + dx, fy + dy, ang, p[2], p[3], w, h, b.layer_names([x for x in kid(p, 'layers')[1:]] if kid(p, 'layers') else []),
                                  dv[0] if dv else 0.0, g, (kid(p, 'pinfunction') or [0, ''])[1], float(mm[1]) if mm else None, float(pm[1]) if pm else None,
                                  dv if len(dv) > 1 else None))
                np_ += 1
            attrs = (kid(n, 'attr') or [0])[1:]
            if any(c == 'dnp' for c in attrs):
                pass
            b.fps[key] = Fp(ref, props.get('Value', ''), n[1], side, fx, fy, fa, attrs, props, np_, court, silk)
    return b


def shape_points(n):
    k = n[0].split('_')[1]
    if k == 'line':
        return [tuple(nums(kid(n, 'start'))), tuple(nums(kid(n, 'end')))]
    if k == 'arc':
        return arc_points(*(tuple(nums(kid(n, q))) for q in ('start', 'mid', 'end')), step=0.1)
    if k == 'rect':
        (x0, y0), (x1, y1) = nums(kid(n, 'start')), nums(kid(n, 'end'))
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]
    if k == 'circle':
        c, e = nums(kid(n, 'center')), nums(kid(n, 'end'))
        r = math.dist(c, e)
        return [(c[0] + r * math.cos(a), c[1] + r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 73)]
    pts = []
    for q in kid(n, 'pts')[1:]:
        pts += [tuple(nums(q))] if q[0] == 'xy' else arc_points(*(tuple(nums(kid(q, z))) for z in ('start', 'mid', 'end')))
    return pts + pts[:1]


def load(name, path=None):
    """Parsed board, from the cache if the file has not changed."""
    path = path or os.path.join(ELEC, name, name + '.kicad_pcb')
    h = hashlib.sha256(open(path, 'rb').read() + str(VERSION).encode()).hexdigest()[:16]
    os.makedirs(CACHE, exist_ok=True)
    f = os.path.join(CACHE, f'{name}-{h}.pkl')
    if os.path.exists(f):
        return pickle.load(open(f, 'rb'))
    b = parse(path)
    b.name = name
    pickle.dump(b, open(f, 'wb'))
    return b


# ---------------------------------------------------------------- 2D field solver
def grid(breaks, dmin, dmax, ratio=1.35):
    """Grid lines through all breaks, fine at each break and growing between them."""
    br = sorted(set(round(b, 6) for b in breaks))
    out = [br[0]]
    for a, b in zip(br, br[1:]):
        half, d, pts = (b - a) / 2, dmin, []
        x = 0.0
        while x + d < half:
            x += d
            pts.append(x)
            d = min(d * ratio, dmax)
        if pts:
            k = half / (pts[-1] + d) if len(pts) else 1
            pts = [p * k for p in pts]
            left = [a + p for p in pts] + [a + half]
            out += left + [b - p for p in reversed(pts)] + [b]
        else:
            out += [a + half, b]
    return np.array(out)


def solve(slabs, cond, x_lim, y_top, mask=None, dmin=0.002, dmax=0.08, y0=0.0, top_gnd=False, side='open'):
    """Capacitance matrix of conductors over (or between) planes, finite volumes on a graded grid.

    slabs  [(y0, y1, er, tand)] horizontal dielectric sheets, air elsewhere
    cond   [(x0, x1, y0, y1, k)] rectangles in mm; k = conductor number, 0 = ground
    mask   [(x0, x1, y0, y1, er, tand)] extra dielectric boxes that replace the sheets
    Returns C (F/m), C_air (F/m), and the dielectric loss matrix G/w (F/m). Conductors k = 1..n.
    The plane y = y0 is ground, the top is ground too (far away for a microstrip).
    """
    n = max(c[4] for c in cond)
    X = grid([-x_lim, x_lim] + [v for c in cond for v in c[:2]] + [v for m in (mask or []) for v in m[:2]], dmin, dmax * 3)
    Y = grid([y0, y_top] + [v for s in slabs for v in s[:2]] + [v for c in cond for v in c[2:4]] + [v for m in (mask or []) for v in m[2:4]], dmin, dmax * 3)
    nx, ny = len(X), len(Y)
    dx, dy = np.diff(X), np.diff(Y)
    xc, yc = (X[1:] + X[:-1]) / 2, (Y[1:] + Y[:-1]) / 2
    er = np.ones((ny - 1, nx - 1))
    td = np.zeros_like(er)
    for a, b, e, t in slabs:
        m = (yc > a) & (yc < b)
        er[m, :], td[m, :] = e, t
    for x0, x1, a, b, e, t in (mask or []):
        m = np.ix_((yc > a) & (yc < b), (xc > x0) & (xc < x1))
        er[m], td[m] = e, t
    tag = -np.ones((ny, nx), int)
    tag[0, :] = tag[-1, :] = 0
    if side == 'ground':
        tag[:, 0] = tag[:, -1] = 0
    for x0, x1, a, b, k in cond:
        ix, iy = (X > x0 - 1e-7) & (X < x1 + 1e-7), (Y > a - 1e-7) & (Y < b + 1e-7)
        tag[np.ix_(iy, ix)] = k
    idx = np.arange(nx * ny).reshape(ny, nx)

    def matrix(e):
        p = np.zeros((ny + 1, nx + 1))
        p[1:-1, 1:-1] = e
        ddx, ddy = np.zeros(nx + 1), np.zeros(ny + 1)
        ddx[1:-1], ddy[1:-1] = dx, dy
        gx = (p[:-1, 1:-1] * ddy[:-1, None] + p[1:, 1:-1] * ddy[1:, None]) / 2 / dx[None, :]
        gy = (p[1:-1, :-1] * ddx[None, :-1] + p[1:-1, 1:] * ddx[None, 1:]) / 2 / dy[:, None]
        a = np.concatenate([idx[:, :-1].ravel(), idx[:-1, :].ravel()])
        b = np.concatenate([idx[:, 1:].ravel(), idx[1:, :].ravel()])
        g = np.concatenate([gx.ravel(), gy.ravel()])
        r, c = np.concatenate([a, b, a, b]), np.concatenate([b, a, a, b])
        return sp.csr_matrix((np.concatenate([-g, -g, g, g]), (r, c)), shape=(nx * ny,) * 2)

    f = tag.ravel()
    free = f < 0
    V0 = np.stack([(f == k).astype(float) for k in range(1, n + 1)], axis=1)
    out = []
    for e in (er, np.ones_like(er)):
        A = matrix(e)
        V = V0.copy()
        lu = sla.splu(A[free][:, free].tocsc())
        V[free] = lu.solve(-(A[free][:, ~free] @ V0[~free]))
        out.append(E0 * (V.T @ (A @ V)))
        if len(out) == 1:
            L = E0 * (V.T @ (matrix(er * td) @ V))
    return out[0], out[1], L


def rlgc(slabs, cond, x_lim, y_top, f, mask=None, sigma=5.0e7, rough=1.5e-3, **kw):
    """Matrices C, L, G/w, R at frequency f. R from the incremental inductance rule: every copper face moves back by d."""
    C, Ca, G = solve(slabs, cond, x_lim, y_top, mask, **kw)
    L = MU0 * E0 * np.linalg.inv(Ca)
    delta = math.sqrt(1 / (math.pi * f * MU0 * sigma)) * 1e3
    d = 0.0005                                                  # mm, small against copper, large against rounding
    tmin = min(min(c[1] - c[0], c[3] - c[2]) for c in cond)
    d = min(d, tmin / 8)
    y0 = kw.get('y0', 0.0)
    c2 = [(a + d, b - d, e + d, g - d, k) for a, b, e, g, k in cond]
    k2 = dict(kw, y0=y0 - d)
    _, Ca2, _ = solve([(y0 - d, y_top + d, 1, 0)], c2, x_lim, y_top + (d if y_top < 5 else 0), None, **k2)
    L2 = MU0 * E0 * np.linalg.inv(Ca2)
    R = 2 * math.pi * f * (L2 - L) * (delta / 2) / d
    R = R * (1 + 2 / math.pi * math.atan(1.4 * (rough / delta) ** 2))    # Hammerstad roughness factor
    return C, L, G, R


def z_single(C, L):
    return math.sqrt(L[0, 0] / C[0, 0]), C0 * math.sqrt(L[0, 0] * C[0, 0])


def modes(C, L):
    """Odd and even mode impedance of a symmetric pair: Z = sqrt(L/C) per line."""
    co, ce = (C[0, 0] + C[1, 1]) / 2 - C[0, 1], (C[0, 0] + C[1, 1]) / 2 + C[0, 1]
    lo, le = (L[0, 0] + L[1, 1]) / 2 - L[0, 1], (L[0, 0] + L[1, 1]) / 2 + L[0, 1]
    return math.sqrt(lo / co), math.sqrt(le / ce), co, lo


# published formulas for the check
def hammerstad_jensen(u, er):
    """Microstrip without thickness, Hammerstad and Jensen 1980. Returns Z0, er_eff."""
    fu = 6 + (2 * math.pi - 6) * math.exp(-(30.666 / u) ** 0.7528)
    z1 = 376.73 / (2 * math.pi) * math.log(fu / u + math.sqrt(1 + 4 / u ** 2))
    a = 1 + math.log((u ** 4 + (u / 52) ** 2) / (u ** 4 + 0.432)) / 49 + math.log(1 + (u / 18.1) ** 3) / 18.7
    b = 0.564 * ((er - 0.9) / (er + 3)) ** 0.053
    ee = (er + 1) / 2 + (er - 1) / 2 * (1 + 10 / u) ** (-a * b)
    return z1 / math.sqrt(ee), ee


def kirschning_jansen(u, g, er):
    """Coupled microstrip without thickness, static part, Kirschning and Jansen 1984. Returns Z odd, Z even."""
    zl, ee = hammerstad_jensen(u, er)
    ln, ex = math.log, math.exp
    q1 = 0.8695 * u ** 0.194
    q2 = 1 + 0.7519 * g + 0.189 * g ** 2.31
    q3 = 0.1975 + (16.6 + (8.4 / g) ** 6) ** -0.387 + ln(g ** 10 / (1 + (g / 3.4) ** 10)) / 241
    q4 = 2 * q1 / q2 / (ex(-g) * u ** q3 + (2 - ex(-g)) * u ** -q3)
    q5 = 1.794 + 1.14 * ln(1 + 0.638 / (g + 0.517 * g ** 2.43))
    q6 = 0.2305 + ln(g ** 10 / (1 + (g / 5.8) ** 10)) / 281.3 + ln(1 + 0.598 * g ** 1.154) / 5.1
    q7 = (10 + 190 * g * g) / (1 + 82.3 * g ** 3)
    q8 = ex(-6.5 - 0.95 * ln(g) - (g / 0.15) ** 5)
    q9 = ln(q7) * (q8 + 1 / 16.5)
    q10 = (q2 * q4 - q5 * ex(ln(u) * q6 * u ** -q9)) / q2
    ao = 0.7287 * (ee - (er + 1) / 2) * (1 - ex(-0.179 * u))
    bo = 0.747 * er / (0.15 + er)
    co = bo - (bo - 0.207) * ex(-0.414 * u)
    do = 0.593 + 0.694 * ex(-0.562 * u)
    eo = ((er + 1) / 2 + ao - ee) * ex(-co * g ** do) + ee
    v = u * (20 + g * g) / (10 + g * g) + g * ex(-g)
    ae = 1 + ln((v ** 4 + (v / 52) ** 2) / (v ** 4 + 0.432)) / 49 + ln(1 + (v / 18.1) ** 3) / 18.7
    be = 0.564 * ((er - 0.9) / (er + 3)) ** 0.053
    ev = (er + 1) / 2 + (er - 1) / 2 * (1 + 10 / v) ** (-ae * be)
    zo = zl * math.sqrt(ee / eo) / (1 - zl / 376.73 * math.sqrt(ee) * q10)
    ze = zl * math.sqrt(ee / ev) / (1 - zl / 376.73 * math.sqrt(ee) * q4)
    return zo, ze


def cohn_stripline(w, s, b, er):
    """Edge coupled stripline without thickness, exact (Cohn 1955). s=None: one line."""
    from scipy.special import ellipk
    K = lambda k: ellipk(k * k)
    t = lambda x: math.tanh(math.pi * x / 2 / b)
    if s is None:
        k = t(w)
        return 30 * math.pi / math.sqrt(er) * K(math.sqrt(1 - k * k)) / K(k)
    ke, ko = t(w) * t(w + s), t(w) / t(w + s)
    return tuple(30 * math.pi / math.sqrt(er) * K(math.sqrt(1 - k * k)) / K(k) for k in (ko, ke))


def check_solver(show=True):
    rows = []
    h = 0.1
    for u, er in ((0.5, 4.5), (1.0, 4.1), (2.0, 4.4)):
        C, Ca, _ = solve([(0, h, er, 0)], [(-u * h / 2, u * h / 2, h, h, 1)], 3.0, 4.0, dmin=0.0005)
        z, _ = z_single(C, MU0 * E0 * np.linalg.inv(Ca))
        rows.append((f'microstrip w/h={u} er={er}', 'Hammerstad, Jensen 1980', hammerstad_jensen(u, er)[0], z))
    for u, g, er in ((1.2, 1.7, 4.1), (1.7, 1.5, 4.1), (1.3, 1.0, 4.5)):
        w, s = u * h, g * h
        C, Ca, _ = solve([(0, h, er, 0)], [(-s / 2 - w, -s / 2, h, h, 1), (s / 2, s / 2 + w, h, h, 2)], 3.0, 4.0, dmin=0.0005)
        zo, ze, _, _ = modes(C, MU0 * E0 * np.linalg.inv(Ca))
        ko, ke = kirschning_jansen(u, g, er)
        rows += [(f'coupled microstrip w/h={u} s/h={g} er={er}, odd', 'Kirschning, Jansen 1984', ko, zo), ('  same, even', 'Kirschning, Jansen 1984', ke, ze)]
    b = 0.4
    for w, s, er in ((0.15, None, 4.0), (0.12, 0.10, 4.0), (0.15, 0.125, 4.3)):
        if s is None:
            C, Ca, _ = solve([(0, b, er, 0)], [(-w / 2, w / 2, b / 2, b / 2, 1)], 2.0, b, dmin=0.0005)
            rows.append((f'stripline w={w} b={b} er={er}', 'Cohn, exact', cohn_stripline(w, None, b, er), z_single(C, MU0 * E0 * np.linalg.inv(Ca))[0]))
        else:
            C, Ca, _ = solve([(0, b, er, 0)], [(-s / 2 - w, -s / 2, b / 2, b / 2, 1), (s / 2, s / 2 + w, b / 2, b / 2, 2)], 2.0, b, dmin=0.0005)
            zo, ze, _, _ = modes(C, MU0 * E0 * np.linalg.inv(Ca))
            eo, ee = cohn_stripline(w, s, b, er)
            rows += [(f'coupled stripline w={w} s={s} b={b} er={er}, odd', 'Cohn, exact', eo, zo), ('  same, even', 'Cohn, exact', ee, ze)]
    # loss: textbook stripline (Pozar, example 3.5): b 3.2 mm, w 2.66 mm, t 0.01 mm, er 2.2, tan d 0.001, 10 GHz, smooth copper 5.8e7 S/m
    C, L, G, R = rlgc([(0, 3.2, 2.2, 0.001)], [(-1.33, 1.33, 1.595, 1.605, 1)], 12, 3.2, 10e9, sigma=5.8e7, rough=0, dmin=0.0008, dmax=0.1)
    z = z_single(C, L)[0]
    rows += [('stripline loss, conductor, Np/m x 1000', 'Pozar, example 3.5', 122.0, 1000 * R[0, 0] / 2 / z),
             ('stripline loss, dielectric, Np/m x 1000', 'Pozar, example 3.5', 155.0, 1000 * math.pi * 10e9 * G[0, 0] * z)]
    if show:
        print(f'{"case":58s} {"source":26s} {"published":>9s} {"solver":>8s} {"error":>7s}')
        for a, s, p, c in rows:
            print(f'{a:58s} {s:26s} {p:9.2f} {c:8.2f} {100 * (c / p - 1):+6.2f} %')
    return rows


# ---------------------------------------------------------------- nets as graphs
class Net:
    """Copper of one net as a graph. Nodes (x, y, layer), edges are straight pieces, vias join layers."""

    def __init__(self, b, name):
        self.b, self.name = b, name
        self.pads = [p for p in b.by_pad[name]]
        self.vias = b.by_via[name]
        segs = []
        for t in b.by_track[name]:
            for a, c in zip(t.pts, t.pts[1:]):
                if math.dist(a, c) > 1e-6:
                    segs.append((a, c, t.layer, t.width))
        # split a piece where another one, a via or a pad centre ends on its middle
        ends = collections.defaultdict(set)
        for a, c, l, w in segs:
            ends[l] |= {a, c}
        for v in self.vias:
            for l in b.copper:
                ends[l].add((v.x, v.y))
        out = []
        for a, c, l, w in segs:
            L = math.dist(a, c)
            ux, uy = (c[0] - a[0]) / L, (c[1] - a[1]) / L
            cut = [0.0, L]
            for q in ends[l]:
                s = (q[0] - a[0]) * ux + (q[1] - a[1]) * uy
                if 1e-3 < s < L - 1e-3 and abs((q[0] - a[0]) * uy - (q[1] - a[1]) * ux) < 2e-3:
                    cut.append(s)
            cut = sorted(cut)
            for s, e in zip(cut, cut[1:]):
                out.append(((a[0] + ux * s, a[1] + uy * s), (a[0] + ux * e, a[1] + uy * e), l, w))
        self.segs = out
        self.adj = collections.defaultdict(list)      # node -> [(node, length, kind, index)]
        self.nodes = {}
        for i, (a, c, l, w) in enumerate(out):
            self.link(self.node(a, l), self.node(c, l), math.dist(a, c), 'seg', i)
        z = b.z
        for i, v in enumerate(self.vias):
            ls = [l for l in b.copper if self.key((v.x, v.y), l) in self.adj or l in ('F.Cu', 'B.Cu')]
            hub = ('via', i)
            for l in ls:
                for k in list(self.adj):               # tracks that end inside the via pad but not in its centre
                    if k[0] != 'via' and k[0] != 'pad' and k[2] == l and math.hypot(k[0] / 1e3 - v.x, k[1] / 1e3 - v.y) < v.d / 2:
                        self.link((*hub, l), k, 0.0, 'join', i)
            for l1, l2 in zip(ls, ls[1:]):
                self.link((*hub, l1), (*hub, l2), abs(z[l1] - z[l2]), 'via', i)
        for i, p in enumerate(self.pads):
            hub = ('pad', i)
            g = p.geom.buffer(0.005)
            for k in list(self.adj):
                if k[0] in ('pad',):
                    continue
                if k[0] == 'via':
                    v = self.vias[k[1]]
                    if k[2] in p.layers and g.contains(Point(v.x, v.y)):
                        self.link(hub, k, 0.0, 'join', i)
                elif k[2] in p.layers and g.contains(Point(k[0] / 1e3, k[1] / 1e3)):
                    self.link(hub, k, math.hypot(k[0] / 1e3 - p.x, k[1] / 1e3 - p.y) * 0, 'join', i)

    @staticmethod
    def key(p, l):
        return (round(p[0] * 1e3), round(p[1] * 1e3), l)

    def node(self, p, l):
        k = self.key(p, l)
        for dx in (0, -1, 1):
            for dy in (0, -1, 1):
                q = (k[0] + dx, k[1] + dy, l)
                if q in self.adj:
                    return q
        self.adj[k]
        return k

    def link(self, a, b, d, kind, i):
        if a != b:
            self.adj[a].append((b, d, kind, i))
            self.adj[b].append((a, d, kind, i))

    def path(self, src):
        """Shortest distances from a node (Dijkstra)."""
        import heapq
        dist, prev, h, n = {src: 0.0}, {}, [(0.0, 0, src)], 0
        while h:
            d, _, u = heapq.heappop(h)
            if d > dist[u]:
                continue
            for v, w, kind, i in self.adj[u]:
                if d + w < dist.get(v, 1e9) - 1e-12:
                    dist[v] = d + w
                    prev[v] = (u, kind, i)
                    n += 1
                    heapq.heappush(h, (d + w, n, v))
        return dist, prev

    def trunk(self, prefer=None):
        """Main path: between the two pads that are farthest apart along the copper. Returns dict with length, segs, vias, stubs."""
        ids = [i for i in range(len(self.pads)) if ('pad', i) in self.adj]
        if len(ids) < 2:
            return None
        best = None
        for i in ids:
            d, prev = self.path(('pad', i))
            for j in ids:
                if j > i and ('pad', j) in d and (best is None or d[('pad', j)] > best[0]):
                    best = (d[('pad', j)], i, j, prev)
        if best is None:
            return None
        L, i, j, prev = best
        segs, vias, u = [], [], ('pad', j)
        on = {u}
        order = []
        while u in prev:
            p, kind, k = prev[u]
            if kind == 'seg':
                segs.append(k)
                order.append(('seg', k, u, p))
            elif kind == 'via':
                if not vias or vias[-1] != k:
                    vias.append(k)
                order.append(('via', k, u, p))
            u = p
            on.add(u)
        rest = [k for k in range(len(self.segs)) if k not in set(segs)]
        # dead copper: pieces that hang on the trunk, but not inside a pad of the trunk
        cover = unary_union([self.pads[q].geom for q in range(len(self.pads))]) if self.pads else None
        stub = 0.0
        for k in rest:
            a, c, l, w = self.segs[k]
            ln = LineString([a, c])
            stub += ln.difference(cover).length if cover is not None else ln.length
        others = [self.pads[q] for q in range(len(self.pads)) if q not in (i, j)]
        off = [p for q, p in enumerate(self.pads) if ('pad', q) not in on]
        return dict(length=L, a=self.pads[i], b=self.pads[j], segs=segs[::-1], vias=vias[::-1], stub=stub, others=others, off=off, order=order[::-1])


def prepare(b):
    """Lookup tables used by the analysis."""
    b.by_track, b.by_via, b.by_pad = (collections.defaultdict(list) for _ in range(3))
    for t in b.tracks:
        b.by_track[t.net].append(t)
    for v in b.vias:
        b.by_via[v.net].append(v)
    for p in b.pads:
        if set(p.layers) & set(b.copper):
            b.by_pad[p.net].append(p)
    b.z, z = {}, 0.0                                   # centre of each copper sheet, mm from the top
    for s in b.stack:
        if s['type'] == 'copper':
            b.z[s['name']] = z + s['t'] / 2
        z += s['t']
    b.cu = {s['name']: s['t'] for s in b.stack if s['type'] == 'copper'}
    b.plane = {}                                       # layer -> (all zone copper, zone copper by net)
    for l in b.copper:
        by = {n: unary_union(g) for (n, k), g in b.zones.items() if k == l}
        b.plane[l] = by
    b.trees = {}                                       # same layer copper of tracks, pads, vias
    for l in b.copper:
        g, info = [], []
        for t in b.tracks:
            if t.layer == l:
                g.append(LineString(t.pts).buffer(t.width / 2, 4))
                info.append(('track', t.net, t.width))
        for p in b.pads:
            if l in p.layers:
                g.append(p.geom)
                info.append(('pad', p.net, p.ref + '.' + p.num))
        for v in b.vias:
            g.append(Point(v.x, v.y).buffer(v.d / 2, 6))
            info.append(('via', v.net, ''))
        b.trees[l] = (STRtree(g), np.array(g, object), info)
    b.edges = {}
    return b


def dielectrics(b, l0, l1):
    """Sheets between two copper layers, heights counted from the lower one (l1 below l0). Copper between them counts as the prepreg beside it."""
    names = [s['name'] for s in b.stack]
    i, j = names.index(l0), names.index(l1)
    return b.stack[i + 1:j]


EPS_MASK, TAND_MASK, T_MASK_BASE, T_MASK_CU = 3.5, 0.025, 0.020, 0.012     # solder mask is not described in the board files, assumed


def section(b, layer, w, s, up, dn, side=None, f=None, extra=None):
    """Cross section for one line (s None) or a pair on `layer`, over plane `dn` and under plane `up` (None = no plane).

    side = (left, right) distance of coplanar ground or None. extra = [(gap, width)] further single lines to the right (aggressors).
    """
    t = b.cu[layer]
    lay = b.copper
    if up is None and dn is None:
        return None
    flip = dn is None                                  # bottom layer: mirror so that the plane is at y = 0
    lo, hi = (up, None) if flip else (dn, up)
    d0 = dielectrics(b, lo, layer) if flip else dielectrics(b, layer, lo)
    d0 = d0 if flip else d0[::-1]                      # from the plane to the trace
    slabs, y = [], 0.0
    for q in d0:
        er, td = (q['er'], q['tand']) if q['er'] else (4.2, 0.02)
        slabs.append((y, y + q['t'], er, td or 0.02))
        y += q['t']
    h, mask, top = y, None, None
    cond = []
    if s is None:
        cond.append((-w / 2, w / 2, h, h + t, 1))
        edges = (-w / 2, w / 2)
    else:
        cond += [(-s / 2 - w, -s / 2, h, h + t, 1), (s / 2, s / 2 + w, h, h + t, 2)]
        edges = (-s / 2 - w, s / 2 + w)
    x, k = edges[1], max(c[4] for c in cond)
    for g, wx in (extra or []):
        k += 1
        cond.append((x + g, x + g + wx, h, h + t, k))
        x += g + wx
    X = max(3.0, x + 1.5) if hi is None else max(1.6, x + 1.0)
    if side:
        if side[0] is not None:
            cond.append((max(-X, edges[0] - side[0] - 1.0), edges[0] - side[0], h, h + t, 0))
        if side[1] is not None:
            cond.append((x + side[1], min(X, x + side[1] + 1.0), h, h + t, 0))
    if hi is None:
        outer = layer in ('F.Cu', 'B.Cu')
        top = h + t + 4.0
        if outer:
            slabs.append((h, h + T_MASK_BASE, EPS_MASK, TAND_MASK))
            mask = [(c[0] - T_MASK_CU, c[1] + T_MASK_CU, h, h + t + T_MASK_CU, EPS_MASK, TAND_MASK) for c in cond]
        else:                                          # one plane only (split in the other), laminate continues
            slabs.append((h, h + 1.0, 4.2, 0.02))
    else:
        d1 = dielectrics(b, hi, layer)[::-1]
        y = h + t
        slabs.append((h, h + t, d1[0]['er'], d1[0]['tand'] or 0.02))       # resin of the sheet above fills beside the trace
        # the trace is etched on a core: resin fills from the prepreg side
        pp = d1[0] if d1[0]['type'] == 'prepreg' else d0[-1]
        slabs[-1] = (h, h + t, pp['er'] or 4.2, pp['tand'] or 0.02)
        for q in d1:
            slabs.append((y, y + q['t'], q['er'] or 4.2, q['tand'] or 0.02))
            y += q['t']
        top = y
    return slabs, cond, X, top, mask


def cached(key, fn):
    os.makedirs(CACHE, exist_ok=True)
    if not hasattr(cached, 'd'):
        cached.f = os.path.join(CACHE, f'sections-{VERSION}.pkl')
        try:
            cached.d = pickle.load(open(cached.f, 'rb'))
        except (OSError, EOFError, pickle.UnpicklingError):
            cached.d = {}
        cached.n = 0
    if key not in cached.d:
        cached.d[key] = fn()
        cached.n += 1
        if cached.n % 40 == 0:
            save_cache()
    return cached.d[key]


def save_cache():
    if hasattr(cached, 'd') and cached.n:
        tmp = cached.f + f'.{os.getpid()}'
        pickle.dump(cached.d, open(tmp, 'wb'))
        os.replace(tmp, cached.f)


def line(b, layer, w, s, up, dn, side, f):
    """Impedance, delay per mm, loss per mm of a cross section. Pair: differential values."""
    q = lambda v: None if v is None else round(v / 0.01) * 0.01
    side = None if side is None or side == (None, None) else tuple(q(v) for v in side)
    key = ('line', b.name, layer, round(w, 3), None if s is None else round(s, 3), up, dn, side, round(f / 1e8))

    def fn():
        C, L, G, R = rlgc(*section(b, layer, w, s, up, dn, side)[:4], f, section(b, layer, w, s, up, dn, side)[4], dmin=0.0015)
        if s is None:
            z, v = math.sqrt(L[0, 0] / C[0, 0]), math.sqrt(L[0, 0] * C[0, 0])
            r, g = R[0, 0], 2 * math.pi * f * G[0, 0]
            return dict(z=z, tpd=v * 1e9, ac=r / 2 / z * 8.686e-3, ad=g * z / 2 * 8.686e-3)
        zo, ze, co, lo = modes(C, L)
        g = 2 * math.pi * f * ((G[0, 0] + G[1, 1]) / 2 - G[0, 1])
        r = (R[0, 0] + R[1, 1]) / 2 - R[0, 1]
        return dict(z=2 * zo, zcom=ze / 2, tpd=math.sqrt(lo * co) * 1e9, ac=r / 2 / zo * 8.686e-3, ad=g * zo / 2 * 8.686e-3)
    return cached(key, fn)                             # z ohm, tpd ns/mm (s/m x 1e9 = ns/m x 1), losses dB/mm


# ---------------------------------------------------------------- walk along a net
STEP = 0.1                                              # sample distance along a track, mm


def crossing_width(geom, x, y, ux, uy):
    """Width of a pad across the track direction at one point."""
    ln = LineString([(x - 4 * -uy, y - 4 * ux), (x + 4 * -uy, y + 4 * ux)]).intersection(geom)
    return ln.length


def covered(poly, pts):
    from shapely import contains_xy, prepare as shp_prepare
    shp_prepare(poly)
    return contains_xy(poly, pts[:, 0], pts[:, 1])


def walk(b, net, tr, partner=None):
    """Samples along the main path of a net: position, layer, width, gap to the partner, reference planes, copper beside it."""
    P = []
    for kind, k, u, v in tr['order']:
        if kind == 'via':
            P.append(('via', k, u[2], v[2]))
            continue
        a, c, l, w = net.segs[k]
        L = math.dist(a, c)
        # orientation: u is nearer to pad a of the trunk in the reversed order
        ka = net.key(a, l)
        rev = abs(ka[0] - v[0]) + abs(ka[1] - v[1]) > 4
        if not rev:
            a, c = c, a
        a, c = c, a
        n = max(1, int(round(L / STEP)))
        ux, uy = (c[0] - a[0]) / L, (c[1] - a[1]) / L
        for i in range(n):
            s = (i + 0.5) * L / n
            P.append(('s', a[0] + ux * s, a[1] + uy * s, l, w, ux, uy, L / n))
    S = [p for p in P if p[0] == 's']
    if not S:
        return P, None
    xy = np.array([(p[1], p[2]) for p in S])
    lay = np.array([p[3] for p in S])
    wid = np.array([p[4] for p in S])
    d = np.array([(p[5], p[6]) for p in S])
    dl = np.array([p[7] for p in S])
    pad = np.zeros(len(S), bool)
    for p in net.pads:
        for l in set(p.layers) & set(lay):
            m = (lay == l)
            q = np.zeros(len(S), bool)
            q[m] = covered(p.geom, xy[m])
            for i in np.nonzero(q)[0]:
                wid[i] = max(wid[i], crossing_width(p.geom, *xy[i], *d[i]))
                pad[i] = True
    gap = np.full(len(S), np.nan)
    side = np.zeros(len(S))                            # side of the partner: +1 left of the direction, -1 right
    pw = np.full(len(S), np.nan)
    if partner is not None:
        for l in set(lay):
            sg = [(a, c, w) for a, c, k, w in partner.segs if k == l]
            if not sg:
                continue
            A, B, W = np.array([x[0] for x in sg]), np.array([x[1] for x in sg]), np.array([x[2] for x in sg])
            U = B - A
            LL = np.hypot(U[:, 0], U[:, 1])
            U = U / LL[:, None]
            m = np.nonzero(lay == l)[0]
            for i in m:
                q = xy[i] - A
                s_ = np.clip((q * U).sum(1), 0, LL)
                r_ = A + U * s_[:, None] - xy[i]
                dd = np.hypot(r_[:, 0], r_[:, 1])
                dd = np.where(np.abs(U @ d[i]) > 0.6, dd, 9.0)
                j = int(np.argmin(dd))
                if dd[j] < 2.0:
                    gap[i] = dd[j] - wid[i] / 2 - W[j] / 2
                    side[i] = 1 if r_[j][0] * d[i][1] - r_[j][1] * d[i][0] > 0 else -1
                    pw[i] = W[j]
    ref_up, ref_dn = np.full(len(S), None, object), np.full(len(S), None, object)
    net_up, net_dn = np.full(len(S), '', object), np.full(len(S), '', object)
    for l in set(lay):
        m = np.nonzero(lay == l)[0]
        i0 = b.copper.index(l)
        for up in (True, False):
            order = b.copper[:i0][::-1] if up else b.copper[i0 + 1:]
            todo = m.copy()
            for q in order:
                if not len(todo):
                    break
                h = abs(b.z[q] - b.z[l])
                if h > 0.75:                           # farther planes do not guide the field
                    break
                nrm = np.stack([-d[todo][:, 1], d[todo][:, 0]], 1)
                off = (wid[todo] / 2 + 0.5 * min(h, 0.2))[:, None]
                ok = {}
                for nn, poly in b.plane[q].items():
                    c0 = covered(poly, xy[todo])
                    if c0.any():
                        ok[nn] = c0 & covered(poly, xy[todo] + nrm * off) & covered(poly, xy[todo] - nrm * off)
                hit = np.zeros(len(todo), bool)
                for nn, o in ok.items():
                    (ref_up if up else ref_dn)[todo[o]] = q
                    (net_up if up else net_dn)[todo[o]] = nn
                    hit |= o
                todo = todo[~hit]
    return P, dict(xy=xy, lay=lay, w=wid, d=d, dl=dl, pad=pad, gap=gap, side=side, pw=pw, up=ref_up, dn=ref_dn, nup=net_up, ndn=net_dn)


def edge_tree(b, l):
    """Boundary pieces of the filled areas of a layer."""
    if l not in b.edges:
        g, nn = [], []
        for n, poly in b.plane[l].items():
            for p in getattr(poly, 'geoms', [poly]):
                for ring in [p.exterior, *p.interiors]:
                    c = np.asarray(ring.coords)
                    g.append(shapely.linestrings(np.stack([c[:-1], c[1:]], 1)))
                    nn += [n] * (len(c) - 1)
        g = np.concatenate(g) if g else np.array([], object)
        b.edges[l] = (STRtree(g), g, np.array(nn, object))
    return b.edges[l]


def beside(b, s, own):
    """Nearest other copper on the same layer for every sample: distance to filled areas on both sides, and other tracks within 0.6 mm."""
    n = len(s['dl'])
    pour = np.full((n, 2), np.nan)
    near = []
    for l in set(s['lay']):
        idx = np.nonzero(s['lay'] == l)[0]
        nrm = np.stack([s['d'][idx][:, 1], -s['d'][idx][:, 0]], 1)             # left of the direction, y axis down
        et, eg, en = edge_tree(b, l)
        pts = shapely.points(s['xy'][idx])
        if len(eg):
            for k, sg in enumerate((1, -1)):
                rays = shapely.linestrings(np.stack([s['xy'][idx], s['xy'][idx] + sg * nrm * (s['w'][idx][:, None] / 2 + 0.6)], 1))
                i, j = et.query(rays, predicate='intersects')
                q = np.array([x not in own for x in en[j]], bool)
                i, j = i[q], j[q]
                r = shapely.distance(pts[i], shapely.intersection(rays[i], eg[j])) - s['w'][idx][i] / 2
                for u, v in zip(i, r):
                    pour[idx[u], k] = np.nanmin([pour[idx[u], k], max(v, 0.02)])
        tree, geo, info = b.trees[l]
        i, j = tree.query(pts, predicate='dwithin', distance=s['w'][idx] / 2 + 0.6)
        q = np.array([info[x][0] == 'track' and info[x][1] not in own and info[x][1] not in ('GND', 'CHASSIS', '') for x in j], bool)
        i, j = i[q], j[q]
        r = shapely.distance(pts[i], geo[j]) - s['w'][idx][i] / 2
        near += [(idx[u], info[v][1], max(float(x), 0.02), info[v][2]) for u, v, x in zip(i, j, r)]
    return pour, near


def via_model(b, v, other, l_in, l_out, er=4.2):
    """Rough line model of one via (or a pair of vias) and its open end. Returns Z, length mm, stub mm, antipad mm."""
    zi, zo = sorted((b.z[l_in], b.z[l_out]))
    stub = max(b.z[b.copper[-1]] - zo, zi - b.z[b.copper[0]])
    anti = []
    for l in b.copper[1:-1]:
        for nn, g in b.plane[l].items():
            if nn == v.net:
                continue
            r = g.distance(Point(v.x, v.y))
            if 0 < r < 1.5:
                anti.append(r * 2)
    D = np.median(anti) if anti else 1.0
    dr = max(v.drill, 0.2)
    zc = 60 / math.sqrt(er) * math.log(max(D, dr * 1.2) / dr)
    if other is not None:
        p = math.hypot(v.x - other.x, v.y - other.y)
        zd = min(2 * zc, 120 / math.sqrt(er) * math.acosh(max(p / dr, 1.05)))
        return zd, zo - zi, stub, D
    return zc, zo - zi, stub, D


def cascade(parts, z0, f):
    """S11, S21 of lossy line pieces and shunt stubs in a row. parts: ('line', Z, ps, dB) or ('stub', Z, ps)."""
    w = 2 * math.pi * f
    A = np.eye(2, dtype=complex)
    for p in parts:
        if p[0] == 'line':
            g = p[3] / 8.686 + 1j * w * p[2] * 1e-12
            m = np.array([[np.cosh(g), p[1] * np.sinh(g)], [np.sinh(g) / p[1], np.cosh(g)]])
        else:
            m = np.array([[1, 0], [1j * math.tan(min(1.5, w * p[2] * 1e-12)) / p[1], 1]])
        A = A @ m
    a, bb, c, d = A[0, 0], A[0, 1], A[1, 0], A[1, 1]
    q = a + bb / z0 + c * z0 + d
    return (a + bb / z0 - c * z0 - d) / q, 2 / q


Group = collections.namedtuple('Group', 'board name rx z tol zsys f skew_pair skew_lane loss use why')
# z: line impedance the board was drawn for (net class), zsys: impedance of the standard, used for the return loss
# skew limits in ps, loss limit in dB for this board part, f = Nyquist frequency in Hz
G = 1e9
GROUPS = [
    Group('rk-cam4', 'GMSL2, chip to capacitor', r'/Deserializer/SIO[A-D]_[PN]', 50, 10, 50, 3 * G, None, None, 1.0, 'yes', 'MAX96724 input, 6 Gbit/s, coax 50 ohm'),
    Group('rk-cam4', 'GMSL2, capacitor to jack', r'/Connectors/PoC[A-D]', 50, 10, 50, 3 * G, None, None, 1.0, 'yes', 'coax side with camera power'),
    Group('rk-cam4', 'CSI D-PHY', r'(/Connectors/CSI[01]\.\w+)_[PN]', 90, 15, 100, 0.75 * G, 10, 60, 1.5, 'yes', 'D-PHY 1.5 Gbit/s per lane'),
    Group('rk-car', 'CSI D-PHY', r'(/CSI/CAM\d\.CSI\d_\w+)[+-]', 90, 15, 100, 0.75 * G, 10, 60, 1.5, 'yes', 'D-PHY 1.5 Gbit/s per lane'),
    Group('rk-car', 'PCIe C5 x4, NVMe', r'(/M\.2/PCIe_\{C5x4\}\.\w+|/M\.2/M2_M_PET\d)[+_-][PN]?', 85, 15, 85, 8 * G, 2, None, 8.0, 'yes', 'PCIe Gen 4, 16 GT/s'),
    Group('rk-car', 'PCIe C2 x1, RK-NET', r'(/(?:Expansion connector|SoM_IO2)/(?:PCIe_\{C2x1\}R?[._]\w+|P[EH][RT]0_C2|C2_REFCLK))[+_-][PN]?', 85, 15, 85, 1.25 * G, 20, None, 3.0, 'yes', 'PCIe Gen 1, 2.5 GT/s'),
    Group('rk-car', 'SFI 10G, uplink', r'(/(?:SFP|SoM_IO2)/SFI[._]\w+?)[+_-][PN]?', 85, 15, 100, 5.15625 * G, 5, None, 6.0, 'yes', 'SFI 10.3125 Gbit/s'),
    Group('rk-car', 'USB 3.2', r'(/(?:Recovery USB|USB Hub)/USB\w*?(?:\.|_)(?:CONN_)?(?:[RT]X)(?:\d|_\{\d\})?)[+_-][PN]?', 90, 15, 90, 5 * G, 2, None, 6.0, 'service', 'USB 10 Gbit/s'),
    Group('rk-car', 'USB 2.0', r'(/[^/]+/(?:USB\d\.D|USBC\d_D|USB_FTDI|WIFI_BT_USB_D))[+_-][PN]?', 90, 15, 90, 0.24 * G, 100, None, 1.5, 'service', 'USB 480 Mbit/s'),
    Group('rk-car', 'PCIe C1 and C3', r'(/(?:Expansion connector|M\.2)/(?:PCIe_\{C[13]x[12]\}\.(?:CLK|[RT]X[01])|PET\d_C3|M2_E_PET0))[+_-][PN]?', 85, 15, 85, 8 * G, 2, None, 8.0, 'free', 'PCIe Gen 4, 16 GT/s'),
    Group('rk-net', 'PCIe', r'(PCIE_(?:TXC?|RX|CLK))_[PN]', 85, 15, 85, 1.25 * G, 20, None, 1.0, 'yes', 'PCIe Gen 1, 2.5 GT/s'),
    Group('rk-net', '1000BASE-T, port 1', r'(IM_[A-D]|P1[A-D])_[PN]', 100, 15, 100, 0.0625 * G, 50, None, 0.5, 'yes', '1000BASE-T, 125 MBd'),
    Group('rk-net', '1000BASE-T, chip side', r'(P[2-5][A-D])_[PN]', 100, 15, 100, 0.0625 * G, 50, None, 0.5, 'yes', '1000BASE-T, 125 MBd'),
    Group('rk-net', '1000BASE-T, cable side', r'(L[2-5][A-D])_[PN]', 100, 15, 100, 0.0625 * G, 50, None, 0.5, 'yes', '1000BASE-T, 125 MBd'),
    Group('rk-net', 'CAN FD', r'(RADAR\d_CAN|CAN\d_C)[HL]', 120, None, 120, 0.004 * G, 1000, None, 0.5, 'yes', 'CAN FD, 5 Mbit/s'),
    Group('rk-net', 'RS-422', r'(NAV_(?:TX|RX|PPS|FSYNC))_[PN]', 100, None, 100, 0.005 * G, 1000, None, 0.5, 'yes', 'RS-422, 921600 baud'),
    Group('rk-nav', 'GNSS antenna', r'RF_(?:MAIN|HEAD)', 50, 10, 50, 1.575 * G, None, None, 0.5, 'yes', 'L1 at 1575 MHz'),
    Group('rk-nav', 'RS-422', r'((?:TX|RX|PPS|FSYNC))_[PN]', 100, None, 100, 0.005 * G, 1000, None, 0.5, 'yes', 'RS-422, 921600 baud'),
    Group('rk-pwr', 'Service CAN', r'(SVC_CAN)_[HL]', 120, None, 120, 0.004 * G, 1000, None, 0.5, 'yes', 'CAN FD, 5 Mbit/s'),
]
SINGLE = ('GMSL2', 'GNSS')


def find(b, g):
    """(name, net P, net N) of a group; net N None for single lines."""
    names = sorted(b.by_pad)
    if g.name.startswith(SINGLE):
        return [(n, n, None) for n in names if re.fullmatch(g.rx, n) and b.by_track[n]]
    d = collections.defaultdict(list)
    for n in names:
        m = re.fullmatch(g.rx, n)
        if m and b.by_track[n]:
            d[m.group(1)].append(n)
    out = []
    for k, v in sorted(d.items()):
        if len(v) == 2:
            v.sort(key=lambda n: (n.endswith(('-', '_N', 'L')), n))
            out.append((k, v[0], v[1]))
        else:
            print(f'   {b.name}: {k}: {len(v)} nets, skipped', file=sys.stderr)
    return out


def analyse(b, g, name, np_, nn_):
    if g.f > 1e9 and 'CLK' in name:                     # reference clocks run at 100 or 156 MHz, judge them up to 0.5 GHz
        g = g._replace(f=0.5e9)
    P = Net(b, np_)
    N = Net(b, nn_) if nn_ else None
    tp = P.trunk()
    if tp is None:
        return dict(name=name, error='no path between two pads')
    r = dict(name=name, length=tp['length'], vias=len(tp['vias']), ends=[f'{p.ref}.{p.num}' for p in (tp['a'], tp['b'])], stub_copper=tp['stub'],
             off=[f'{p.ref}.{p.num}' for p in tp['off']], also=[f'{p.ref}.{p.num}' for p in tp['others']])
    tn = None
    if N:
        tn = N.trunk()
        if tn is None:
            return dict(r, error='no path on the second net')
        r.update(length_n=tn['length'], vias_n=len(tn['vias']), stub_copper=max(tp['stub'], tn['stub']))
        if {tn['a'].ref, tn['b'].ref} != {tp['a'].ref, tp['b'].ref}:
            r['warn'] = f"ends differ: {tp['a'].ref}-{tp['b'].ref} and {tn['a'].ref}-{tn['b'].ref}"
    seq, s = walk(b, P, tp, N)
    if s is None:
        return dict(r, error='no track')
    own = {np_, nn_}
    pour, near = beside(b, s, own)
    n = len(s['dl'])
    pos = np.cumsum(s['dl']) - s['dl'] / 2
    pitch = 1.0
    coupled = ~np.isnan(s['gap']) & (s['gap'] < pitch) & (s['gap'] > 0.03)
    z, loss, tpd = np.full(n, np.nan), np.zeros(n), np.zeros(n)
    q = lambda v, st=0.01: round(round(v / st) * st, 4)
    for i in range(n):
        up, dn = s['up'][i], s['dn'][i]
        if up is None and dn is None:
            continue
        w = min(q(s['w'][i], 0.05) if s['pad'][i] else round(s['w'][i], 3), 3.0)
        side = [None if np.isnan(v) or v > 0.5 else q(max(v, 0.1), 0.05) for v in pour[i]]
        if N and coupled[i]:
            side = (side[1], side[1]) if s['side'][i] > 0 else (side[0], side[0])     # the far side is mirrored
            gp = q(max(s['gap'][i], 0.05), 0.01 if s['gap'][i] < 0.3 and not s['pad'][i] else 0.05)
            x = line(b, s['lay'][i], w, gp, up, dn, side, g.f)
            z[i] = x['z']
        else:
            x = line(b, s['lay'][i], w, None, up, dn, tuple(side), g.f)
            z[i] = x['z'] * (2 if N else 1)
        loss[i], tpd[i] = (x['ac'] + x['ad']) * s['dl'][i], x['tpd']
    bad = np.isnan(z)
    r['no_ref_mm'] = float(s['dl'][bad].sum())
    good = ~bad
    if good.any():
        body = good & ~s['pad']
        body = body if body.any() else good
        r['z_mean'] = float((z[body] * s['dl'][body]).sum() / s['dl'][body].sum())
        # smoothed over 1 mm, so a corner does not count
        zz = np.where(good, z, r['z_mean'])
        k = max(1, int(1.0 / STEP))
        sm = np.convolve(np.pad(zz, k // 2, mode='edge'), np.ones(k) / k, 'valid')[:n]
        sm = np.where(s['pad'], np.nan, sm)
        if np.isfinite(sm).any():
            i, j = int(np.nanargmin(sm)), int(np.nanargmax(sm))
            r['z_min'], r['z_max'] = (float(sm[i]), [round(float(v), 2) for v in s['xy'][i]], s['lay'][i]), (float(sm[j]), [round(float(v), 2) for v in s['xy'][j]], s['lay'][j])
        tol = g.tol or 15
        out = body & ((zz > g.z * (1 + tol / 100)) | (zz < g.z * (1 - tol / 100)))
        r['z_out_mm'] = float(s['dl'][out].sum())
        lw = collections.Counter()
        for i in np.nonzero(body)[0]:
            lw[(s['lay'][i], round(float(s['w'][i]), 3), None if not (N and coupled[i]) else round(float(s['gap'][i]), 2), s['up'][i], s['dn'][i])] += s['dl'][i]
        r['main'] = [(*k_, round(v, 1), round(float(np.median(z[[i for i in np.nonzero(body)[0] if (s['lay'][i], round(float(s['w'][i]), 3), None if not (N and coupled[i]) else round(float(s['gap'][i]), 2), s['up'][i], s['dn'][i]) == k_]])), 1)) for k_, v in lw.most_common(4)]
        r['uncoupled_mm'] = float(s['dl'][body & ~coupled].sum()) if N else 0.0
    r['loss'] = float(loss.sum())
    r['delay'] = float((tpd * s['dl']).sum()) + sum(abs(b.z[p[2]] - b.z[p[3]]) for p in seq if p[0] == 'via') * 6.8
    if N:
        _, sn = walk(b, N, tn, P)
        dp = sum(line_delay(b, l) * v for l, v in per_layer(s).items())
        dn_ = sum(line_delay(b, l) * v for l, v in per_layer(sn).items())
        via = lambda t, net: sum(d for u in t['order'] if u[0] == 'via' for d in [abs(b.z[u[2][2]] - b.z[u[3][2]])])
        r['skew_mm'] = tp['length'] - tn['length']
        r['skew'] = dp + via(tp, P) * 6.8 - dn_ - via(tn, N) * 6.8
    # reference plane: runs without a plane in the adjacent layer, net of the plane, changes
    gaps = []
    adj = {l: (b.copper[b.copper.index(l) - 1] if b.copper.index(l) else None, b.copper[b.copper.index(l) + 1] if l != b.copper[-1] else None) for l in b.copper}
    vxy = [(P.vias[k].x, P.vias[k].y, P.vias[k].d) for k in tp['vias']] + ([(N.vias[k].x, N.vias[k].y, N.vias[k].d) for k in tn['vias']] if N else [])
    for si, (key, nk) in enumerate((('up', 'nup'), ('dn', 'ndn'))):
        miss = np.array([adj[l][si] is not None and adj[l][si] in PLANES[b.name] and s[key][i] != adj[l][si] for i, l in enumerate(s['lay'])])
        for i in range(n):
            if miss[i] and any(math.hypot(s['xy'][i][0] - x, s['xy'][i][1] - y) < 0.75 for x, y, d in vxy):
                miss[i] = False                        # own antipad
            if miss[i] and s['pad'][i]:
                miss[i] = False
        i = 0
        while i < n:
            if miss[i]:
                j = i
                while j + 1 < n and miss[j + 1]:
                    j += 1
                gaps.append((adj[s['lay'][i]][si], float(s['dl'][i:j + 1].sum()), [round(float(v), 2) for v in s['xy'][(i + j) // 2]], s['lay'][i]))
                i = j + 1
            else:
                i += 1
    r['plane_gaps'] = [x for x in gaps if x[1] >= 0.15]
    nets = collections.Counter()
    for i in range(n):
        nets[(s['nup'][i], s['ndn'][i])] += s['dl'][i]
    r['ref_nets'] = {f'{u or "-"} / {d or "-"}': round(v, 1) for (u, d), v in nets.most_common(6)}
    # vias: return via and stub
    vs = []
    gnd = np.array([(v.x, v.y) for v in b.by_via['GND']] + [(p.x, p.y) for p in b.by_pad['GND'] if p.drill]) if b.by_via['GND'] else np.zeros((0, 2))
    parts, i, z0 = [], 0, g.z
    for p in seq:
        if p[0] == 'via':
            v = P.vias[p[1]]
            o = min((N.vias[k] for k in range(len(N.vias))), key=lambda u: math.hypot(u.x - v.x, u.y - v.y), default=None) if N else None
            zv, ln, st, D = via_model(b, v, o, p[2], p[3])
            c = ((v.x + o.x) / 2, (v.y + o.y) / 2) if o else (v.x, v.y)
            dist = np.sort(np.hypot(gnd[:, 0] - c[0], gnd[:, 1] - c[1]))[:2] if len(gnd) else [99, 99]
            vs.append(dict(at=[round(v.x, 2), round(v.y, 2)], layers=f'{p[2]}-{p[3]}', stub=round(st, 2), gnd=round(float(dist[0]), 2), gnd2=round(float(dist[1]), 2), z=round(zv), anti=round(float(D), 2)))
            parts.append(('line', zv, ln * 6.8, 0.0))
            if st > 0.05:
                parts.append(('stub', zv, st * 6.8))
        else:
            if not np.isnan(z[i]):
                parts.append(('line', z[i], tpd[i] * s['dl'][i], loss[i]))
            i += 1
    r['via_list'] = vs
    merged = []
    for p in parts:
        if merged and p[0] == 'line' and merged[-1][0] == 'line' and abs(merged[-1][1] - p[1]) < 0.2:
            m = merged[-1]
            merged[-1] = ('line', p[1], m[2] + p[2], m[3] + p[3])
        else:
            merged.append(p)
    r['parts'] = merged
    zb = r.get('z_mean', g.z)
    s11, s21 = cascade(merged, g.zsys, g.f)
    r['il'] = -20 * math.log10(abs(s21))
    r['rl'] = -20 * math.log10(max(max(abs(cascade(merged, g.zsys, f)[0]) for f in np.linspace(g.f / 20, g.f, 25)), 1e-6))
    # neighbours
    ag = {}
    for i, nn, dd, w in near:
        a = ag.setdefault(nn, dict(len=0.0, seen=set(), d=9, at=None, lay=None, w=w, wsum=0.0))
        if i not in a['seen']:
            a['seen'].add(i)
        a.setdefault('best', {})
        a['best'][i] = min(a['best'].get(i, 9), dd)
        if dd < a['d']:
            a['d'], a['at'], a['lay'], a['i'] = dd, [round(float(v), 2) for v in s['xy'][i]], s['lay'][i], i
    r['near'] = []
    for nn, a in ag.items():
        L = sum(s['dl'][i] for i in a['best'])
        dm = sum(a['best'][i] * s['dl'][i] for i in a['best']) / L
        r['near'].append(dict(net=nn, len=round(float(L), 1), dmin=round(a['d'], 3), dmean=round(float(dm), 3), at=a['at'], layer=a['lay'], w=a['w'],
                              up=s['up'][a['i']], dn=s['dn'][a['i']]))
    r['near'].sort(key=lambda a: -a['len'] * math.exp(-a['dmean'] / 0.12))
    r['near'] = r['near'][:12]
    r['trace'] = dict(pos=pos.tolist(), z=[None if np.isnan(v) else float(v) for v in z], lay=list(s['lay']), pad=s['pad'].tolist())
    r['w_g'] = (float(np.median(s['w'][~s['pad']])) if (~s['pad']).any() else float(np.median(s['w'])), float(np.nanmedian(s['gap'][coupled])) if coupled.any() else None)
    return r


def per_layer(s):
    d = collections.Counter()
    for l, v in zip(s['lay'], s['dl']):
        d[l] += v
    return d


def line_delay(b, l):
    """Delay in ps/mm of a usual track on a layer (outer about 5.7, inner about 6.8)."""
    if l in ('F.Cu', 'B.Cu'):
        return 5.7 if b.name != 'rk-nav' else 6.0
    er = [d['er'] for s in (1,) for d in b.stack if d['er']]
    return math.sqrt(sum(er) / len(er)) / C0 * 1e9


PLANES = {'rk-car': {'In1.Cu', 'In3.Cu', 'In4.Cu', 'In6.Cu', 'In8.Cu'}, 'rk-cam4': {'In1.Cu', 'In2.Cu'}, 'rk-net': {'In1.Cu', 'In4.Cu'},
          'rk-nav': {'In1.Cu', 'In2.Cu'}, 'rk-pwr': {'In1.Cu', 'In2.Cu'}}


def crosstalk(b, r, a, g, tr):
    """Near and far end noise of one neighbour, as a part of its own swing. The neighbour is taken as one line, a pair partner halves it or less."""
    w, s = r['w_g']
    up, dn, layer = a['up'], a['dn'], a['layer']
    if up is None and dn is None:
        return None
    dq = max(0.1, round(a['dmean'] / 0.05) * 0.05)
    key = ('xt', b.name, layer, round(w, 3), None if s is None else round(s, 2), round(a['w'], 3), round(dq, 3), up, dn)

    def fn():
        sl, co, x, top, mask = section(b, layer, w, None if s is None else max(0.05, round(s, 2)), up, dn, None, extra=[(dq, a['w'])])
        C, Ca, _ = solve(sl, co, x, top, mask, dmin=0.002)
        L = MU0 * E0 * np.linalg.inv(Ca)
        k = len(C) - 1
        za = math.sqrt(L[k, k] / C[k, k])
        v = 1 / math.sqrt(L[k, k] * C[k, k])
        if s is None:
            zd, cm, lm = math.sqrt(L[0, 0] / C[0, 0]), -C[0, k], L[0, k]
        else:
            zo = modes(C[:2, :2], L[:2, :2])[0]
            zd, cm, lm = 2 * zo, abs(C[0, k] - C[1, k]) / 2, abs(L[0, k] - L[1, k])
        return dict(kb=v / 4 * (cm * zd + lm / za), kf=(cm * zd - lm / za) / 2, v=v)
    x = cached(key, fn)
    ln = a['len'] * 1e-3
    return x['kb'] * min(1, 2 * ln / x['v'] / tr), x['kf'] * ln / tr


def run(names, show=True):
    res = {}
    for n in names:
        b = prepare(load(n))
        for g in (g for g in GROUPS if g.board == n):
            rows = []
            for name, p, m in find(b, g):
                r = analyse(b, g, name, p, m)
                rows.append(r)
            tr = 0.2 / g.f if g.f > 1e8 else 1e-9
            for r in rows:
                r['xt'] = []
                for a in r.get('near', [])[:3]:
                    x = crosstalk(b, r, a, g, tr)
                    if x:
                        r['xt'].append((a['net'], a['len'], a['dmin'], a['dmean'], float(x[0]), float(x[1]), a['at'], a['layer']))
                r['xt'].sort(key=lambda t: -max(abs(t[4]), abs(t[5])))
            res[(n, g.name)] = rows
            save_cache()
            if show:
                table(g, rows)
    return res


def table(g, rows):
    print(f'\n{g.board}: {g.name}   target {g.z} ohm, Nyquist {g.f / 1e9:g} GHz, {g.why}, in use: {g.use}')
    print(f'{"net or pair":38s} {"len mm":>7s} {"skew mm":>8s} {"ps":>6s} {"Z mean":>7s} {"min":>6s} {"max":>6s} {"out mm":>6s} {"loss dB":>7s} {"RL dB":>6s} {"vias":>4s} {"gaps":>4s} {"xtalk %":>7s}')
    for r in rows:
        if 'error' in r:
            print(f'{r["name"]:38s} {r["error"]}')
            continue
        x = max((max(abs(t[4]), abs(t[5])) for t in r['xt']), default=0) * 100
        print(f'{r["name"][-38:]:38s} {r["length"]:7.1f} {r.get("skew_mm", 0):8.3f} {r.get("skew", 0):6.1f} {r.get("z_mean", 0):7.1f} {r.get("z_min", [0])[0]:6.1f} {r.get("z_max", [0])[0]:6.1f} '
              f'{r.get("z_out_mm", 0):6.1f} {r["loss"]:7.2f} {r["rl"]:6.1f} {r["vias"]:4d} {len(r["plane_gaps"]):4d} {x:7.2f}  {r.get("warn", "")}')


# ---------------------------------------------------------------- limits
# Assumed limits, from memory of the usual design guides, not from an opened document. The tolerance of the impedance,
# the skew and the loss stand in GROUPS. rl: return loss up to the Nyquist frequency at the impedance of the standard, dB.
# xt: one neighbour, part of its swing. gap: length without reference plane, mm.
# gnd: nearest ground via of a signal via, as a part of the wavelength at the Nyquist frequency.
# stub: the quarter wave resonance of a via stub must be this many times the Nyquist frequency.
LIMITS = dict(rl=10.0, xt=0.03, gap=1.0, gnd=0.1, stub=3.0, z_out=0.05)


def judge(res):
    """Results outside a limit: (board, group, use, net, what, value, limit, place)."""
    out = []
    for (board, gname), rows in res.items():
        g = next(q for q in GROUPS if q.board == board and q.name == gname)
        for r in rows:
            add = lambda what, val, lim, at='': out.append((board, gname, g.use, r['name'], what, val, lim, at))
            if 'error' in r:
                add('path', r['error'], '')
                continue
            if g.tol and r['length'] > 3:
                if abs(r.get('z_mean', g.z) / g.z - 1) > g.tol / 100:
                    add('mean impedance, ohm', round(r['z_mean'], 1), f'{g.z} +-{g.tol} %')
                if r.get('z_out_mm', 0) > max(2.0, LIMITS['z_out'] * r['length']):
                    m = max((r['z_min'], r['z_max']), key=lambda v: abs(v[0] / g.z - 1))
                    add('length outside the impedance tolerance, mm', round(r['z_out_mm'], 1), 'the larger of 2 mm and 5 %', f'{m[0]:.0f} ohm at {m[1]} {m[2]}')
            if g.skew_pair and abs(r.get('skew', 0)) > g.skew_pair:
                add('skew within the pair, ps', round(float(r['skew']), 1), g.skew_pair)
            if g.loss and r['loss'] > g.loss:
                add('loss, dB', round(r['loss'], 2), g.loss)
            if g.f >= 0.5e9 and r['rl'] < LIMITS['rl']:
                add('return loss, dB', round(r['rl'], 1), LIMITS['rl'])
            for x in r['xt'][:1]:
                if max(abs(x[4]), abs(x[5])) > LIMITS['xt']:
                    add(f'crosstalk from {x[0]}, %', round(100 * max(abs(x[4]), abs(x[5])), 1), 100 * LIMITS['xt'], f'{x[6]} {x[7]}')
            if g.f >= 0.5e9 and 'CLK' not in r['name']:
                for q in r['plane_gaps']:
                    if q[1] > LIMITS['gap']:
                        add(f'no copper in {q[0]} over a length, mm', round(q[1], 2), LIMITS['gap'], f'{q[2]} {q[3]}')
                for v in r['via_list']:
                    far = LIMITS['gnd'] * 1e12 / 6.8 / g.f                                            # mm
                    if v['gnd'] > far:
                        add('signal via to the nearest ground via, mm', v['gnd'], round(far, 1), str(v['at']))
                    fr = 1e3 / (4 * 6.8 * v['stub'] * 1.35) if v['stub'] > 0.05 else 999            # GHz, pads slow the stub by about a third
                    if fr < LIMITS['stub'] * g.f / 1e9:
                        add('stub resonance, GHz', round(fr, 1), LIMITS['stub'] * g.f / 1e9, f"{v['at']} stub {v['stub']} mm")
    return out


# the 50 way flat cable joins pin n of J6 on rk-cam4 to pin n of J11 (deserializer board A) or J10 (board B) on rk-car
CABLE = dict(length=100.0, loss_db_per_m_1ghz=4.0, delay=4.6)            # assumed: 100 mm of flat cable, ps/mm


def camera_links(res):
    """CSI from the deserializer to the module: board, flat cable, board. Loss and delay against the clock pair of the port."""
    A = {r['name']: r for r in res.get(('rk-cam4', 'CSI D-PHY'), [])}
    B = {r['name']: r for r in res.get(('rk-car', 'CSI D-PHY'), [])}
    if not A or not B:
        return []
    cam, car = load('rk-cam4'), load('rk-car')
    pin = lambda b, ref: {p.num: p.net for p in b.pads if p.ref == ref}
    j6, out = pin(cam, 'J6'), []
    for ref in ('J11', 'J10'):
        j = pin(car, ref)
        for port in ('CSI0', 'CSI1'):
            rows = []
            for n, net in j6.items():
                m = re.fullmatch(rf'/Connectors/{port}\.(\w+)_P', net)
                if m:
                    a, b_ = A[net[:-2]], B[j[n][:-1]]
                    ok = j[n].endswith('+')
                    f = 0.75
                    rows.append(dict(port=f'{ref} {port}', lane=m.group(1), to=j[n][:-1], polarity=ok, delay=a['delay'] + b_['delay'] + CABLE['length'] * CABLE['delay'],
                                     loss=a['loss'] + b_['loss'] + CABLE['loss_db_per_m_1ghz'] * CABLE['length'] / 1e3 * math.sqrt(f)))
            clk = next(q['delay'] for q in rows if q['lane'] == 'CLK')
            for q in rows:
                q['to_clock'] = q['delay'] - clk
            out += rows
    return out


# ---------------------------------------------------------------- figures
INK, SOFT, GRID, BLUE, ORANGE = '#191919', '#666666', '#e4e4e4', '#257de0', '#f47230'


def style(ax):
    for k in ('top', 'right', 'left'):
        ax.spines[k].set_visible(False)
    ax.spines['bottom'].set_color('#bbbbbb')
    ax.tick_params(colors=SOFT, length=0, labelsize=9)
    ax.set_axisbelow(True)


def figures(res):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'text.color': INK, 'axes.labelcolor': SOFT})
    os.makedirs(os.path.join(HERE, 'figures'), exist_ok=True)
    # 1: mean impedance of every pair or line as a deviation from the value the board was drawn for
    G = [g for g in GROUPS if (g.board, g.name) in res and g.tol and any('z_mean' in r for r in res[(g.board, g.name)])]
    fig, ax = plt.subplots(figsize=(8.6, 0.42 * len(G) + 1.5), dpi=150)
    for y, g in enumerate(reversed(G)):
        ax.add_patch(plt.Rectangle((-g.tol, y - 0.32), 2 * g.tol, 0.64, color='#efefef', lw=0, zorder=1))
        v = [100 * (r['z_mean'] / g.z - 1) for r in res[(g.board, g.name)] if 'z_mean' in r and r['length'] > 3]
        ax.scatter(v, [y] * len(v), s=34, color=BLUE, edgecolor='white', lw=0.8, zorder=3)
    ax.axvline(0, color='#999999', lw=1, zorder=2)
    ax.set_yticks(range(len(G)), [f'{g.board}  {g.name}, {g.z} ohm' for g in reversed(G)])
    ax.tick_params(axis='y', labelcolor=INK)
    ax.set_xlim(-18, 18)
    ax.set_xticks(range(-15, 16, 5), [f'{v:+d} %' if v else '0' for v in range(-15, 16, 5)])
    style(ax)
    fig.suptitle('Calculated mean impedance against the value the tracks were drawn for', x=0.01, ha='left', fontsize=11, color=INK)
    ax.set_title('One dot is one pair or line longer than 3 mm. Grey is the assumed tolerance.', loc='left', fontsize=9, color=SOFT)
    fig.tight_layout(rect=(0, 0, 1, 0.99))
    fig.savefig(os.path.join(HERE, 'figures', 'si_impedance.png'))
    plt.close(fig)
    # 2: impedance along the path
    want = [('rk-cam4', 'GMSL2, capacitor to jack', '/Connectors/PoCA', 'Camera input A on rk-cam4, 50 ohm'), ('rk-car', 'CSI D-PHY', '/CSI/CAM0.CSI3_D1', 'Camera data lane on rk-car, 90 ohm'),
            ('rk-car', 'PCIe C5 x4, NVMe', '/M.2/PCIe_{C5x4}.TX1', 'SSD transmit lane 1 on rk-car, 85 ohm'), ('rk-car', 'SFI 10G, uplink', '/SFP/SFI.TX', '10 Gbit/s uplink transmit on rk-car, 85 ohm'),
            ('rk-nav', 'GNSS antenna', 'RF_MAIN', 'Main antenna input on rk-nav, 50 ohm')]
    want = [(next(g for g in GROUPS if g.board == b and g.name == n), next(r for r in res[(b, n)] if r['name'] == net), txt) for b, n, net, txt in want if (b, n) in res]
    if not want:
        return
    fig, axs = plt.subplots(len(want), 1, figsize=(8.6, 1.65 * len(want) + 0.7), dpi=150)
    for ax, (g, r, txt) in zip(np.atleast_1d(axs), want):
        pos, z, pad = r['trace']['pos'], np.array([np.nan if v is None else v for v in r['trace']['z']]), np.array(r['trace']['pad'])
        ax.axhspan(g.z * (1 - g.tol / 100), g.z * (1 + g.tol / 100), color='#efefef', lw=0)
        ax.axhline(g.z, color='#999999', lw=1)
        ax.plot(pos, np.where(pad, np.nan, z), color=BLUE, lw=1.6)
        ax.set_ylim(g.z * 0.6, g.z * 1.4)
        ax.set_xlim(0, pos[-1])
        style(ax)
        ax.set_title(txt, loc='left', fontsize=9.5, color=INK)
        ax.set_ylabel('ohm', fontsize=9)
    ax.set_xlabel('distance along the track, mm', fontsize=9)
    fig.suptitle('Impedance along five paths. Grey is the assumed tolerance, pads are left out.', x=0.01, ha='left', fontsize=11, color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    fig.savefig(os.path.join(HERE, 'figures', 'si_path.png'))
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('boards', nargs='*')
    ap.add_argument('--solver', action='store_true')
    ap.add_argument('--json')
    ap.add_argument('--pickle', help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.solver:
        rows = check_solver()
        return int(max(abs(c / p - 1) for _, _, p, c in rows) > 0.03)
    res = run(a.boards or BOARDS)
    links = camera_links(res)
    if links:
        print('\nCamera ports from the deserializer to the module, with 100 mm of flat cable (assumed)')
        for q in links:
            print(f"{q['port']:10s} {q['lane']:4s} to {q['to']:22s} polarity {'right' if q['polarity'] else 'WRONG'}, {q['delay']:6.0f} ps, {q['to_clock']:+6.1f} ps to the clock, loss {q['loss']:.2f} dB at 0.75 GHz")
    bad = judge(res)
    print(f'\nOutside a limit: {len(bad)}')
    for q in bad:
        print('  ' + ' | '.join(str(v) for v in q))
    if a.pickle:
        pickle.dump(res, open(a.pickle, 'wb'))
    if a.json:
        json.dump({f'{k[0]}: {k[1]}': [{x: y for x, y in r.items() if x not in ('trace', 'parts')} for r in v] for k, v in res.items()}, open(a.json, 'w'), indent=1, default=str)
    if not a.boards:
        figures(res)
    return int(any(q[2] == 'yes' for q in bad) or any(not q['polarity'] or abs(q['to_clock']) > 60 for q in links))


if __name__ == '__main__':
    sys.exit(main())
