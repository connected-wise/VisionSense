"""Power copper test of the RK1 boards, calculated from the finished .kicad_pcb files.

    python power_integrity.py --check                    solver against known answers and against rk-pwr/check_copper.py
    python power_integrity.py --run rk-pwr [TEXT]        voltage drop, neck, via and pin currents of every path whose name holds TEXT
    python power_integrity.py --heat rk-pwr              temperature rise from the copper loss of all paths together
    python power_integrity.py --sense                    error of the current measurements caused by copper between shunt and tap
    python power_integrity.py --sweep                    module supply of RK-CAR with other contacts, other plating and missing vias
    python power_integrity.py --decoupling               impedance of the module supply and of the core rails
    python power_integrity.py --spice rk-pwr             runs the SPICE cases of rk-pwr/sim or rk-car/sim again in a copy, compares (rk-pwr: 2 minutes)
    python power_integrity.py --spice-copper             the 1 ms peak on RK-PWR once more, with the resistance of the board copper
    python power_integrity.py --figures                  pictures in figures/pi_*.png
    python power_integrity.py --report                   writes the tables into power_integrity.md

Every step ends in less than a minute per board on two cores, except where power_integrity.md says otherwise. Results are kept
in the folder PI_CACHE (default: power_integrity below the system's temporary folder), never in the repository.
Needs numpy, scipy, matplotlib, Pillow and KiCad 10. The command for KiCad's own Python is in PI_KICAD_PYTHON (default "python3").
If that Python sees the repository under another path, give it in PI_MOUNT.

Method: tracks, arcs, pads, vias and filled zones of one net are drawn on a square grid for every copper layer. A strip between two
cell centres conducts with the share of its area that is copper and with the copper thickness of the stackup. Vias are resistors
from layer to layer. A pad is one solid piece of metal. The sparse system of all cells is solved for the DC potential.
"""
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor


if '--extract' not in sys.argv:                                  # KiCad's Python has no numpy
    import numpy as np
    from PIL import Image, ImageDraw
    from scipy.ndimage import uniform_filter
    from scipy.sparse import coo_matrix, csr_matrix, diags
    from scipy.sparse.csgraph import connected_components
    from scipy.sparse.linalg import splu

HERE = os.path.dirname(os.path.abspath(__file__))
ELEC = os.path.dirname(HERE)
CACHE = os.environ.get('PI_CACHE', os.path.join(tempfile.gettempdir(), 'power_integrity'))
KICAD = os.environ.get('PI_KICAD_PYTHON', 'python3').split()
REPO, MOUNT = os.path.abspath(os.path.join(ELEC, '..', '..', '..')), os.environ.get('PI_MOUNT', '')

T_CU = 85.0                                                      # copper temperature, C
WALL = {'rk-pwr': 0.025, 'rk-net': 0.020, 'rk-car': 0.020, 'rk-cam4': 0.020}      # plating in the holes, mm, assumed


def rho(t):
    """resistivity of annealed copper, ohm mm"""
    return 1.724e-5 * (1 + 0.00393 * (t - 20))


# ---------------------------------------------------------------- geometry
def extract(path):
    """Copper of a board as plain polygons. Needs the pcbnew module of KiCad 10."""
    import pcbnew
    pcbnew.SwigPyIterator.next = pcbnew.SwigPyIterator.__next__
    b = pcbnew.LoadBoard(path)
    mm = lambda v: round(v / 1e6, 5)
    cu = list(b.GetEnabledLayers().CuStack())
    bb = b.GetBoardEdgesBoundingBox()
    out = dict(layers=[b.GetStandardLayerName(l) for l in cu], names=[b.GetLayerName(l) for l in cu],
               box=[mm(bb.GetX()), mm(bb.GetY()), mm(bb.GetWidth()), mm(bb.GetHeight())], fills=[], tracks=[], vias=[], pads=[], parts={})

    def outline(ps):
        r = []
        for i in range(ps.OutlineCount()):
            o = ps.Outline(i)
            r.append([[(mm(o.CPoint(k).x), mm(o.CPoint(k).y)) for k in range(o.PointCount())]]
                     + [[(mm(h.CPoint(k).x), mm(h.CPoint(k).y)) for k in range(h.PointCount())] for h in (ps.Hole(i, j) for j in range(ps.HoleCount(i)))])
        return r

    for z in b.Zones():
        if z.GetIsRuleArea():
            continue
        for i, l in enumerate(cu):
            if z.IsOnLayer(l) and z.HasFilledPolysForLayer(l):
                for p in outline(z.GetFilledPolysList(l)):
                    out['fills'].append([z.GetNetname(), i, p])
    for t in b.GetTracks():
        n = t.GetNetname()
        if t.Type() == pcbnew.PCB_VIA_T:
            top, bot = cu.index(t.TopLayer()), cu.index(t.BottomLayer())
            fl = [i for i in range(top, bot + 1) if t.FlashLayer(cu[i])]
            out['vias'].append([n, mm(t.GetPosition().x), mm(t.GetPosition().y), mm(t.GetWidth(cu[top])), mm(t.GetDrillValue()), top, bot, fl])
        elif t.Type() == pcbnew.PCB_ARC_T:
            ps = pcbnew.SHAPE_POLY_SET()
            t.TransformShapeToPolygon(ps, t.GetLayer(), 0, 5000, pcbnew.ERROR_INSIDE)
            for p in outline(ps):
                out['fills'].append([n, cu.index(t.GetLayer()), p])
        else:
            s, e = t.GetStart(), t.GetEnd()
            out['tracks'].append([n, cu.index(t.GetLayer()), mm(s.x), mm(s.y), mm(e.x), mm(e.y), mm(t.GetWidth())])
    for f in b.GetFootprints():
        ref = f.GetReference()
        out['parts'][ref] = [f.GetValue(), mm(f.GetPosition().x), mm(f.GetPosition().y), 'B' if f.IsFlipped() else 'F', bool(f.IsDNP())]
        for p in f.Pads():
            fl = [i for i, l in enumerate(cu) if p.IsOnLayer(l) and p.FlashLayer(l)]
            sh = []
            for i in fl:
                ps = pcbnew.SHAPE_POLY_SET()
                p.TransformShapeToPolygon(ps, cu[i], 0, 5000, pcbnew.ERROR_INSIDE)
                sh.append([i, outline(ps)])
            if len(sh) > 1 and all(q[1] == sh[0][1] for q in sh):
                sh = [[[q[0] for q in sh], sh[0][1]]]
            else:
                sh = [[[q[0]], q[1]] for q in sh]
            d = p.GetDrillSize()
            plated = p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH
            if p.GetNetname() or plated:
                out['pads'].append([ref, p.GetNumber(), p.GetNetname(), mm(p.GetPosition().x), mm(p.GetPosition().y), sh, [mm(d.x), mm(d.y)] if plated else None, p.GetPinFunction()])
    json.dump(out, sys.stdout)


def kicad_path(p):
    p = os.path.abspath(p)
    return MOUNT + p[len(REPO):] if MOUNT and p.startswith(REPO) else p


class Board:
    def __init__(self, name):
        self.name, self.pcb = name, os.path.join(ELEC, name, name + '.kicad_pcb')
        text = open(self.pcb, 'rb').read()
        os.makedirs(CACHE, exist_ok=True)
        f = os.path.join(CACHE, f'{name}-{hashlib.sha1(text).hexdigest()[:12]}.json')
        if not os.path.exists(f):
            r = subprocess.run(KICAD + [kicad_path(os.path.abspath(__file__)), '--extract', kicad_path(self.pcb)], capture_output=True)
            if r.returncode or not r.stdout.startswith(b'{'):
                raise SystemExit('extract failed: ' + r.stderr.decode()[-2000:])
            open(f + '.tmp', 'wb').write(r.stdout); os.replace(f + '.tmp', f)
        d = json.load(open(f))
        self.__dict__.update({k: d[k] for k in ('layers', 'box', 'fills', 'tracks', 'vias', 'pads', 'parts')})
        self.stack(text.decode('utf-8', 'replace'))
        self.wall = WALL.get(name, 0.020)

    def stack(self, s):
        """copper thickness and depth of every layer from the stackup block of the board file, mm"""
        for m in re.finditer(r'\(stackup', s):
            k = s.find('copper_finish', m.start()); b = s[m.start():k if 0 < k - m.start() < 20000 else m.start() + 8000]
            it = re.findall(r'\(layer\s*"([^"]+)"\s*\(type\s*"([^"]+)"\)(?:\s*\(color[^)]*\))?\s*\(thickness\s*([\d.]+)', b)
            cu = {n: float(t) for n, k2, t in it if k2 == 'copper'}
            if all(l in cu for l in self.layers):
                break
        else:
            raise SystemExit('no stackup in ' + self.name)
        z, self.thick, self.z = 0.0, [], []
        for n, k2, t in it:
            if 'Mask' in n:
                continue
            t = float(t)
            if k2 == 'copper':
                self.thick.append(t); self.z.append(z + t / 2)
            z += t

    def pins(self, net, ref, only=None):
        r = [i for i, p in enumerate(self.pads) if p[2] == net and p[0] == ref and (only is None or p[1] in only)]
        if not r:
            raise SystemExit(f'{self.name}: no pad of {ref} {only or ""} on {net}')
        return r


class Canvas:
    """Anti-aliased polygon fill (exact area coverage in 1/256 steps), ss sub-cells per cell"""
    def __init__(s, win, g, ss):
        from matplotlib.backends.backend_agg import RendererAgg
        from matplotlib.transforms import Affine2D
        s.x0, s.y0, s.nx, s.ny = win
        s.ss, k = ss, ss / g
        s.r = RendererAgg(s.nx * ss, s.ny * ss, 72)
        s.tr = Affine2D().translate(-s.x0, -s.y0).scale(k, -k).translate(0, s.ny * ss)      # the renderer flips y once more
        s.gc = s.r.new_gc(); s.gc.set_linewidth(0); s.gc.set_snap(False); s.gc.set_antialiased(True)

    def fill(s, rings):
        from matplotlib.path import Path
        v, c = [], []
        for r in rings:
            v += list(r) + [r[0]]; c += [1] + [2] * (len(r) - 1) + [79]
        s.r.draw_path(s.gc, Path(np.array(v, float), c), s.tr, (0, 0, 0, 1))

    def cells(s):
        """coverage of every cell, and of the strips between neighbouring cell centres along x and y"""
        a = np.asarray(s.r.buffer_rgba())[:, :, 3].astype(np.float32) / 255
        q, h = s.ss, s.ss // 2
        cov = a.reshape(s.ny, q, s.nx, q).mean((1, 3))
        cx = a.reshape(s.ny, q, s.nx * q).mean(1)                                          # columns, averaged over the cell height
        cx = cx[:, h:-h].reshape(s.ny, s.nx - 1, q)
        cy = a.reshape(s.ny * q, s.nx, q).mean(2)[h:-h].reshape(s.ny - 1, q, s.nx)
        return cov, cx.mean(2) * (cx.min(2) > .02), cy.mean(1) * (cy.min(1) > .02)         # a slit across the strip cuts it


def circle(x, y, r, n=24):
    r /= math.sqrt(math.sin(2 * math.pi / n) / (2 * math.pi / n))                 # same area as the circle
    return [(x + r * math.cos(2 * math.pi * i / n), y + r * math.sin(2 * math.pi * i / n)) for i in range(n)]


def capsule(x1, y1, x2, y2, w):
    r, a = w / 2, math.atan2(y2 - y1, x2 - x1)
    return [(x2 + r * math.cos(a + t), y2 + r * math.sin(a + t)) for t in np.linspace(-math.pi / 2, math.pi / 2, 9)] + \
           [(x1 + r * math.cos(a + t), y1 + r * math.sin(a + t)) for t in np.linspace(math.pi / 2, 3 * math.pi / 2, 9)]


def coverage(b, net, g, win, ss=4):
    """copper of the net (None: any net) on the grid: per layer None or (cells, strips along x, strips along y)"""
    im = [None] * len(b.layers)

    def on(l):
        if im[l] is None:
            im[l] = Canvas(win, g, ss)
        return im[l]
    ok = (lambda m: True) if net is None else (lambda m: m == net)
    for m, l, p in b.fills:
        if ok(m):
            on(l).fill(p)
    for m, l, x1, y1, x2, y2, w in b.tracks:
        if ok(m):
            on(l).fill([capsule(x1, y1, x2, y2, w)])
    for m, x, y, dia, drill, top, bot, fl in b.vias:
        if ok(m):
            for l in fl:
                on(l).fill([circle(x, y, dia / 2)])
    for p in b.pads:
        if ok(p[2]):
            for ls, sh in p[5]:
                for l in ls:
                    for rings in sh:
                        on(l).fill(rings)
    return [None if i is None else i.cells() for i in im]


def window(b, net, g, pad=0.5):
    xs, ys = [], []
    for m, l, p in b.fills:
        if m == net:
            xs += [q[0] for q in p[0]]; ys += [q[1] for q in p[0]]
    for m, l, x1, y1, x2, y2, w in b.tracks:
        if m == net:
            xs += [x1, x2]; ys += [y1, y2]
    for p in b.pads:
        if p[2] == net:
            for ls, sh in p[5]:
                for r in sh:
                    xs += [q[0] for q in r[0]]; ys += [q[1] for q in r[0]]
    x0, y0 = math.floor((min(xs) - pad) / g) * g, math.floor((min(ys) - pad) / g) * g
    return x0, y0, int(math.ceil((max(xs) + pad - x0) / g)), int(math.ceil((max(ys) + pad - y0) / g))


# ---------------------------------------------------------------- linear solver
def solve_spd(A, rhs, pos, tol=1e-9, log=None, w=0.7):
    """Conjugate gradient with a smoothed aggregation multigrid. pos = integer (layer, row, column) of every unknown. A coarse unknown is
    a connected piece of copper inside 3 x 3 cells of the finer grid. Small systems are solved directly."""
    direct = lambda M: splu(M.tocsc(), permc_spec='MMD_AT_PLUS_A', options=dict(SymmetricMode=True))
    if A.shape[0] < 40000:
        return direct(A).solve(rhs)
    A = A.tocsr()
    lev, M, p0 = [], A, pos.copy()
    while M.shape[0] > 6000 and len(lev) < 10:
        n, Di = M.shape[0], 1 / M.diagonal()
        c = p0.copy(); c[:, 1:] //= 3
        key = (c[:, 0] << 40) | (c[:, 1] << 20) | c[:, 2]
        C = M.tocoo(); s = (key[C.row] == key[C.col]) & (C.row < C.col)
        m, inv = connected_components(coo_matrix((np.ones(int(s.sum())), (C.row[s], C.col[s])), shape=(n, n)), directed=False)
        first = np.zeros(m, np.int64); first[inv[::-1]] = np.arange(n)[::-1]
        T = csr_matrix((np.ones(n), (np.arange(n), inv)), shape=(n, m))
        P = (T - diags(0.66 * Di) @ (M @ T)).tocsr(); R = P.T.tocsr()
        lev.append((M, Di, P, R)); M, p0 = (R @ (M @ P)).tocsr(), c[first]
    F = direct(M)

    def cycle(k, r):
        if k == len(lev):
            return F.solve(r)
        M, Di, P, R = lev[k]
        x = w * Di * r
        x += w * Di * (r - M @ x)
        x += P @ cycle(k + 1, R @ (r - M @ x))
        for _ in range(2):
            x += w * Di * (r - M @ x)
        return x
    x, r = np.zeros(len(rhs)), rhs.astype(float).copy()
    z = cycle(0, r); p = z.copy(); rz = r @ z; r0 = np.linalg.norm(rhs)
    for it in range(200):
        q = A @ p; a = rz / (p @ q)
        x += a * p; r -= a * q
        if np.linalg.norm(r) < tol * r0:
            if log is not None:
                log.append((len(rhs), it + 1))
            return x
        z = cycle(0, r); s = r @ z; p = z + s / rz * p; rz = s
    raise SystemExit('linear solver did not converge')


# ---------------------------------------------------------------- DC current field of one net
class Field:
    pass


def dc(b, net, terms, g=0.1, temp=T_CU, win=None, tie=0.0, only_layers=None):
    """terms: list of (name, pad indices, amps, ohm per pad). amps > 0 flows into the copper, None marks the reference at 0 V.
    Pads of one terminal hang on one node through 'ohm per pad' each (0: soldered to one solid piece of metal)."""
    r_cu = rho(temp)
    x0, y0, nx, ny = win or window(b, net, g)
    cf = coverage(b, net, g, (x0, y0, nx, ny))
    cov = [None if c is None else c[0] for c in cf]
    nl = len(b.layers)
    idx = np.full((nl, ny, nx), -1, np.int64)
    n = 0
    for l in range(nl):
        if cov[l] is not None and (only_layers is None or l in only_layers):
            m = cov[l] > .02
            idx[l][m] = np.arange(n, n + int(m.sum())); n += int(m.sum())
    I, J, C, kind = [], [], [], []
    for l in range(nl):
        if cov[l] is None:
            continue
        for ia, ib, cc in ((idx[l][:, :-1], idx[l][:, 1:], cf[l][1]), (idx[l][:-1], idx[l][1:], cf[l][2])):
            ok = (ia >= 0) & (ib >= 0) & (cc > 0)
            I.append(ia[ok]); J.append(ib[ok]); C.append(b.thick[l] / r_cu * cc[ok])
    # zero ohm groups: pads and via discs
    zi, zj = [], []

    def merge(c):
        c = c[c >= 0]
        if len(c) > 1:
            zi.append(np.full(len(c) - 1, c[0])); zj.append(c[1:])
        return int(c[0]) if len(c) else -1

    def disc(l, x, y, r):
        i0, i1 = int((y - r - y0) / g), int((y + r - y0) / g); j0, j1 = int((x - r - x0) / g), int((x + r - x0) / g)
        i0, j0, i1, j1 = max(i0, 0), max(j0, 0), min(i1, ny - 1), min(j1, nx - 1)
        yy, xx = np.mgrid[i0:i1 + 1, j0:j1 + 1]
        k = np.hypot(x0 + (xx + .5) * g - x, y0 + (yy + .5) * g - y) <= r
        c = idx[l][i0:i1 + 1, j0:j1 + 1][k]
        if not (c >= 0).any():
            c = idx[l][min(ny - 1, max(0, int((y - y0) / g))), min(nx - 1, max(0, int((x - x0) / g)))].reshape(1)
        return c
    padnode, paded = {}, np.zeros((nl, ny, nx), bool)
    for i, p in enumerate(b.pads):
        if p[2] != net:
            continue
        rep = []
        for ls, sh in p[5]:
            for l in ls:
                r = np.concatenate([np.array(q[0]) for q in sh])
                j0, j1 = max(0, int((r[:, 0].min() - x0) / g)), min(nx - 1, int((r[:, 0].max() - x0) / g))
                i0, i1 = max(0, int((r[:, 1].min() - y0) / g)), min(ny - 1, int((r[:, 1].max() - y0) / g))
                t = Image.new('L', ((j1 - j0 + 1) * 4, (i1 - i0 + 1) * 4)); td = ImageDraw.Draw(t)
                for q in sh:
                    td.polygon([((x - x0 - j0 * g) / g * 4 - .5, (y - y0 - i0 * g) / g * 4 - .5) for x, y in q[0]], fill=255)
                m = np.asarray(t.resize((j1 - j0 + 1, i1 - i0 + 1), Image.BOX)) > 100
                if not m.any():
                    m = np.asarray(t.resize((j1 - j0 + 1, i1 - i0 + 1), Image.BOX)); m = m == m.max()
                rep.append(merge(idx[l][i0:i1 + 1, j0:j1 + 1][m]))
                paded[l][i0:i1 + 1, j0:j1 + 1] |= m
        rep = [q for q in rep if q >= 0]
        if len(rep) > 1:                                       # plated hole with a soldered pin: one solid piece
            zi.append(np.full(len(rep) - 1, rep[0])); zj.append(np.array(rep[1:]))
        padnode[i] = rep[0] if rep else -1
    vi = []
    for m, x, y, dia, drill, top, bot, fl in b.vias:
        if m == net:
            has = []
            for l in fl:
                c = disc(l, x, y, drill / 2)
                k = merge(c)
                if k >= 0:
                    has.append((l, k))
            for (la, ka), (lb, kb) in zip(has, has[1:]):
                vi.append((ka, kb, math.pi * (drill + 0) * b.wall / (r_cu * (b.z[lb] - b.z[la])), x, y, drill, la, lb))
    # terminal nodes
    tn = []
    for name, pl, amps, r in terms:
        nodes = [padnode[i] for i in pl if padnode[i] >= 0]
        if r == 0:
            if len(nodes) > 1:
                zi.append(np.full(len(nodes) - 1, nodes[0])); zj.append(np.array(nodes[1:]))
            tn.append(nodes[0])
        else:
            t = n; n += 1
            tn.append(t)
            I.append(np.full(len(nodes), t)); J.append(np.array(nodes)); C.append(np.full(len(nodes), 1 / r))
    if vi:
        I.append(np.array([v[0] for v in vi])); J.append(np.array([v[1] for v in vi])); C.append(np.array([v[2] for v in vi]))
    I, J, C = np.concatenate(I), np.concatenate(J), np.concatenate(C).astype(float)
    if zi:
        zi, zj = np.concatenate(zi), np.concatenate(zj)
        nn, lab = connected_components(coo_matrix((np.ones(len(zi)), (zi, zj)), shape=(n, n)), directed=False)
    else:
        nn, lab = n, np.arange(n)
    a, q = lab[I], lab[J]
    ok = a != q
    a, q, c = a[ok], q[ok], C[ok]
    _, part = connected_components(coo_matrix((np.ones(len(a)), (a, q)), shape=(nn, nn)), directed=False)
    ref = next(i for i, t in enumerate(terms) if t[2] is None)
    if any(part[lab[t]] != part[lab[tn[ref]]] for t in tn):
        bad = [terms[i][0] for i, t in enumerate(tn) if part[lab[t]] != part[lab[tn[ref]]]]
        raise SystemExit(f'{b.name} {net}: not connected: {bad}')
    keep = part == part[lab[tn[ref]]]
    keep[lab[tn[ref]]] = False
    new = np.full(nn, -1, np.int64); new[keep] = np.arange(int(keep.sum()))
    N = int(keep.sum())
    na, nq = new[a], new[q]
    dia = np.bincount(na[na >= 0], c[na >= 0], N) + np.bincount(nq[nq >= 0], c[nq >= 0], N)
    both = (na >= 0) & (nq >= 0)
    A = coo_matrix((np.concatenate([dia, -c[both], -c[both]]), (np.concatenate([np.arange(N), na[both], nq[both]]), np.concatenate([np.arange(N), nq[both], na[both]]))), shape=(N, N)).tocsr()
    rhs = np.zeros(N)
    for (name, pl, amps, r), t in zip(terms, tn):
        if amps is not None:
            rhs[new[lab[t]]] += amps
    # positions for the coarse grids
    pos = np.zeros((nn, 3), np.int64)
    ll, yy, xx = np.nonzero(idx >= 0)
    pos[lab[idx[ll, yy, xx]]] = np.stack([ll, yy, xx], 1)
    log = []
    v = solve_spd(A, rhs, pos[keep], log=log)
    vn = np.full(nn, np.nan); vn[keep] = v; vn[lab[tn[ref]]] = 0.0
    F = Field()
    F.b, F.net, F.g, F.win, F.cov, F.temp, F.terms, F.log, F.nodes = b, net, g, (x0, y0, nx, ny), cov, temp, terms, log, N
    F.V = np.full((nl, ny, nx), np.nan); F.V[idx >= 0] = vn[lab[idx[idx >= 0]]]
    F.pad = paded
    F.vt = [float(vn[lab[t]]) for t in tn]
    F.amps = [t[2] if t[2] is not None else -sum(u[2] for u in terms if u[2] is not None) for t in terms]
    F.loss = sum(i * u for i, u in zip(F.amps, F.vt))
    F.pads = {}
    for (name, pl, amps, r), t, u in zip(terms, tn, F.vt):
        for i in pl:
            vp = float(vn[lab[padnode[i]]])
            F.pads[(b.pads[i][0], b.pads[i][1], i)] = (name, vp, (u - vp) / r if r else None)
    F.padv = {(b.pads[i][0], b.pads[i][1], i): float(vn[lab[k]]) for i, k in padnode.items() if k >= 0}      # every pad of the net
    F.vias = sorted(((abs(vn[lab[k1]] - vn[lab[k2]]) * gv, x, y, d, la, lb) for k1, k2, gv, x, y, d, la, lb in vi if not math.isnan(vn[lab[k1]])), reverse=True)
    # face currents, A per mm of width, and heat per cell
    F.jx, F.jy, F.q = np.zeros((nl, ny, nx), np.float32), np.zeros((nl, ny, nx), np.float32), np.zeros((nl, ny, nx))
    for l in range(nl):
        if cov[l] is None:
            continue
        gs = b.thick[l] / r_cu
        V = F.V[l]
        for ax, jj in ((1, F.jx[l]), (0, F.jy[l])):
            s1 = (slice(None), slice(0, -1)) if ax else (slice(0, -1), slice(None)); s2 = (slice(None), slice(1, None)) if ax else (slice(1, None), slice(None))
            gg = gs * cf[l][1 if ax else 2]
            i = np.nan_to_num((V[s1] - V[s2]) * gg)
            jj[s1] += i / g / 2; jj[s2] += i / g / 2
            q = np.nan_to_num((V[s1] - V[s2]) ** 2 * gg)
            F.q[l][s1] += q / 2; F.q[l][s2] += q / 2
    return F


def hot(F, avg=1.0, skip=None):
    """most loaded copper: mean over avg x avg mm, outside the pads. Returns A/mm, layer, x, y, then the cross-section through that point"""
    g, k = F.g, max(1, int(round(avg / F.g)) | 1)
    best = (0,)
    for l, co in enumerate(F.cov):
        if co is None:
            continue
        w = uniform_filter(co.astype(float), k, mode='constant')
        jx, jy = uniform_filter(F.jx[l].astype(float), k, mode='constant') / np.maximum(w, .05), uniform_filter(F.jy[l].astype(float), k, mode='constant') / np.maximum(w, .05)
        m = np.hypot(jx, jy)
        m[(co < .9) | F.pad[l] | (w < .12)] = 0
        if skip is not None:
            m[skip[l]] = 0
        i, j = np.unravel_index(m.argmax(), m.shape)
        d = m[i, j] / F.b.thick[l]
        if d > best[0]:
            best = (d, float(m[i, j]), l, i, j, jx[i, j] / m[i, j], jy[i, j] / m[i, j])
    if best[0] == 0:
        return None
    d, lin, l, i, j, ux, uy = best
    cur, wid = 0.0, 0.0
    for s in (1, -1):
        t = 0.0 if s == 1 else -.5 * g
        while True:
            y, x = i + .5 + s * abs(t) / g * ux, j + .5 - s * abs(t) / g * uy
            a, c = int(y), int(x)
            if not (0 <= a < F.win[3] and 0 <= c < F.win[2]) or F.cov[l][a, c] < .5 or abs(t) > 40:
                break
            co = F.cov[l][a, c]
            cur += (F.jx[l][a, c] * ux + F.jy[l][a, c] * uy) * g / 2
            wid += g / 2 * co
            t = abs(t) + g / 2
    return dict(a_per_mm=lin, a_per_mm2=d, layer=F.b.layers[l], x=F.win[0] + (j + .5) * g - F.b.box[0], y=F.win[1] + (i + .5) * g - F.b.box[1], neck_mm=wid, neck_a=abs(cur),
                ipc_rise=ipc_rise(abs(cur), wid * F.b.thick[l], l in (0, len(F.b.layers) - 1)))


def ipc_rise(i, area_mm2, outer):
    """IPC-2221: I = k dT^0.44 A^0.725, A in square mil, k = 0.048 outside, 0.024 inside"""
    a = area_mm2 / 0.0254 ** 2
    return (i / ((0.048 if outer else 0.024) * a ** 0.725)) ** (1 / 0.44)


# ---------------------------------------------------------------- temperature rise
K_CU, K_FR4_IN, K_FR4_Z = 0.385, 0.0008, 0.0003                 # W/(mm K), copper, laminate along and across the board
H_AIR = 10e-6                                                   # W/(mm2 K) on each side: still air plus radiation, assumed


def heat(b, sources, g=0.5, h=H_AIR):
    """Rise above the air for a heat map in W per cell. sources: list of (win, grid, q[layer, y, x], vias).
    Heat conduction in the real copper of all nets, in the laminate and in all via barrels, h on both faces."""
    nl = len(b.layers)
    x0, y0, w, hh = b.box
    nx, ny = int(math.ceil(w / g)), int(math.ceil(hh / g))
    cf = coverage(b, None, g, (x0, y0, nx, ny))
    idx = np.arange(nl * ny * nx).reshape(nl, ny, nx)
    I, J, C = [], [], []
    for l in range(nl):
        d = (b.z[l + 1] - b.z[l] if l < nl - 1 else 0) / 2 + (b.z[l] - b.z[l - 1] if l else 0) / 2
        c = cf[l] or (0, np.zeros((ny, nx - 1)), np.zeros((ny - 1, nx)))
        for a, e, s in ((idx[l][:, :-1], idx[l][:, 1:], c[1]), (idx[l][:-1], idx[l][1:], c[2])):
            I.append(a.ravel()); J.append(e.ravel()); C.append((K_CU * b.thick[l] * s + K_FR4_IN * d).ravel())
        if l < nl - 1:
            I.append(idx[l].ravel()); J.append(idx[l + 1].ravel()); C.append(np.full(ny * nx, K_FR4_Z * g * g / (b.z[l + 1] - b.z[l] - b.thick[l] / 2 - b.thick[l + 1] / 2)))
    vi = []
    for n, x, y, dia, drill, top, bot, fl in b.vias:
        i, j = min(ny - 1, max(0, int((y - y0) / g))), min(nx - 1, max(0, int((x - x0) / g)))
        vi += [(idx[a, i, j], idx[c, i, j], K_CU * math.pi * drill * b.wall / (b.z[c] - b.z[a])) for a, c in zip(fl, fl[1:])]
    if vi:
        I.append(np.array([v[0] for v in vi])); J.append(np.array([v[1] for v in vi])); C.append(np.array([v[2] for v in vi]))
    I, J, C = np.concatenate(I), np.concatenate(J), np.concatenate(C)
    N = nl * ny * nx
    dg = np.bincount(I, C, N) + np.bincount(J, C, N)
    dg[idx[0]] += h * g * g; dg[idx[-1]] += h * g * g
    A = coo_matrix((np.concatenate([dg, -C, -C]), (np.concatenate([np.arange(N), I, J]), np.concatenate([np.arange(N), J, I]))), shape=(N, N)).tocsr()
    q = np.zeros((nl, ny, nx))
    for (wx, wy, mx, my), gg, m in sources:
        l, i, j = np.nonzero(m > 0)
        a, c = np.clip(((wy + (i + .5) * gg - y0) / g).astype(int), 0, ny - 1), np.clip(((wx + (j + .5) * gg - x0) / g).astype(int), 0, nx - 1)
        np.add.at(q, (l, a, c), m[l, i, j])
    pos = np.stack([v.ravel() for v in np.mgrid[0:nl, 0:ny, 0:nx]], 1).astype(np.int64)
    return solve_spd(A, q.ravel(), pos, tol=1e-7).reshape(nl, ny, nx), q


# ---------------------------------------------------------------- the paths of every board
def cases(name):
    """list of dict(id, net, volt, terms = [(part, amps or None, pins or None, ohm per pin)], duty = heating factor, note)
    amps > 0 flows from the part into the copper, None is the reference and takes the rest"""
    out = []

    def c(title, net, volt, *terms, g=None, duty=1.0, peak=False, note=''):
        out.append(dict(title=title, net=net, volt=volt, terms=[tuple(t) + (None, None, 0)[len(t) - 1:] for t in terms], g=g, duty=duty, peak=peak, note=note))
    if name == 'rk-pwr':
        # 9.5 V at the board, 300 W on the 23.5 V bus (calc.py: 33.6 A, inductor 16.3 A, duty 0.61)
        IB, IL, IO, D = 33.6, 16.3, 12.77, 0.61
        c('Battery stud to Q1, Q2', 'VBAT_RAW', 9.5, ('J1', None), ('Q1', -IB / 2), ('Q2', -IB / 2))
        c('Battery stud to Q1 alone (the FETs share badly)', 'VBAT_RAW', 9.5, ('J1', None), ('Q1', -IB * .65), ('Q2', -IB * .35))
        c('Q1, Q2 to Q3', 'VSRC', 9.5, ('Q3', None), ('Q1', IB / 2), ('Q2', IB / 2))
        c('Q3 to R201', 'VSNS_FE', 9.5, ('Q3', None), ('R201', -IB))
        c('R201 to L1, protected battery', 'VPROT', 9.5, ('R201', None), ('L1', -IB))
        c('L1 to both phases', 'VIN_PWR', 9.5, ('L1', None), ('Q4', -IB / 2), ('Q8', -IB / 2))
        for p, (q1, q2, q3, q4, l, r, ro, ch, cb) in dict(A=('Q4', 'Q5', 'Q6', 'Q7', 'L2', 'R202', 'R204', ('C24', 'C25'), 'C16'), B=('Q8', 'Q9', 'Q10', 'Q11', 'L3', 'R203', 'R205', ('C52', 'C53'), 'C44')).items():
            # at 9.5 V the first half bridge stays on, the two FETs of the second one carry the full inductor current in turns. Rms values
            r3, r4 = IL * math.sqrt(D), IL * math.sqrt(1 - D)
            c(f'Phase {p}, switch node 1, {q1} to {l}', f'SW1_{p}', 9.5, (l, None), (q1, IL))
            c(f'Phase {p}, switch node 2, {l} to {q3} (rms)', f'SW2_{p}', 9.5, (l, None), (q3, -r3))
            c(f'Phase {p}, switch node 2, {l} to {q4} (rms)', f'SW2_{p}', 9.5, (l, None), (q4, -r4))
            c(f'Phase {p}, {q3} to {r} (rms)', f'CS_{p}', 9.5, (r, None), (q3, r3))
            c(f'Phase {p}, {q4} to {ro}', f'VO_{p}', 23.5, (ro, None), (q4, IL * (1 - D)))
            c(f'Phase {p}, ripple current into {ch[0]} and {ch[1]} (rms)', f'VO_{p}', 23.5, (q4, None), (ch[0], -3.95), (ch[1], -3.95), note='rms value of the pulsed current, calc.py: 7.9 A')
        c('Bus at 300 W, 11 A to the carrier', '+23V5', 23.5, ('R204', None), ('R205', IO / 2), ('R206', -9.0), ('U13', -2.75), ('U16', -.6), ('U19', -.1), ('U20', -.1), ('U24', -.11), ('U25', -.11))
        c('Bus with every sensor output at its limit', '+23V5', 23.5, ('R204', None), ('R205', 7.02), *[(f'U{16 + i}', -2.14) for i in range(3)], *[(f'U{19 + i}', -1.09) for i in range(7)])
        c('Carrier output, R206 to Q19', 'VCAR_S', 23.5, ('R206', None), ('Q19', -11.0))
        c('Carrier output, Q19 to J2', 'VCAR', 23.5, ('Q19', None), ('J2', -11.0, None, .005))
        c('Carrier output in the 1 ms peak of a T5000', 'VCAR', 23.5, ('Q19', None), ('J2', -16.3, None, .005), peak=True)
        c('12 V converter to L5', 'SW_12', 12, ('U13', None), ('L5', -5.0))
        c('12 V bus, L5 to the camera switches', '+12V', 12, ('L5', None), ('U26', -2.5), ('U27', -2.5))
        c('Camera A output', '+V_CAM0', 12, ('U26', None), ('J3', -2.64)); c('Camera B output', '+V_CAM1', 12, ('U27', None), ('J4', -2.64))
        c('Lidar A output', '+V_LIDAR0', 23.5, ('U16', None), ('J5', -2.14))
        for i in range(5):
            c(f'Radar {i} output', f'+V_RADAR{i}', 23.5, (f'U{19 + i}', None), ('J8', -1.09))
        c('Fan 1 output', '+V_FAN0', 23.5, ('U24', None), ('J9', -1.09)); c('Fan 2 output', '+V_FAN1', 23.5, ('U25', None), ('J10', -1.09))
        # ground: the load current comes back to the connectors on the left, the rest of the inductor current through the shunts
        c('Ground return at 300 W, all loads', 'GND', 9.5, ('J101', None), ('R202', (IB - IO) / 2), ('R203', (IB - IO) / 2), ('J2', 9.0, None, .005), ('J3', 2.5), ('J4', 2.5), ('U13', -2.25), ('J5', .6), ('J8', .2, ('6', '7')), ('J9', .11), ('J10', .11), g=.25)
        c('Ground return, carrier peak of a T5000', 'GND', 9.5, ('J101', None), ('R202', 14.0), ('R203', 14.0), ('J2', 16.3, None, .005), g=.25, peak=True)
    if name == 'rk-car':
        # T5000 kit: 130 W on SYS_VIN_HV = 8.2 A, 6 A on SYS_VIN_MV (upper limit), every converter at the highest load of the table in the text
        HV, MV, I5, I33, I12, I18, I115 = 8.2, 6.0, 6.4, 6.0, 2.0, 1.35, 1.0
        i = dict(U11=HV * 15.9 / 23.5 / .93, U75=MV * 5 / 23.5 / .9, U12=I5 * 5 / 23.5 / .9, U13=I33 * 3.32 / 23.5 / .9, U8=I12 * 12 / 23.5 / .92)
        tot = sum(i.values())
        rc = .030                                                 # one contact of the module connector, ohm
        c('J2 to Q32, Q33', 'VCC_IN', 23.5, ('J2', None, None, .005), ('Q32', -5.5), ('Q33', -5.5))
        c('Q32, Q33 to Q41, Q42', 'VCC_NO_OVP', 23.5, ('Q32', None), ('Q33', 5.5), ('Q41', -5.5), ('Q42', -5.5))
        c('VCC to all converters', 'VCC', 23.5, ('Q41', None), ('Q42', tot / 2), *[(k, -v) for k, v in i.items()])
        c('Module supply, U11 to L3', '/DCDC/16V_SW', 15.9, ('U11', None), ('L3', -HV), g=.05)
        c('Module supply, L3 to R65', '/DCDC/16V_OUT', 15.9, ('L3', None), ('R65', -HV))
        c('Module supply, R65 to J1, T5000 at 130 W', 'SYS_VIN_HV', 15.9, ('R65', None), ('J1', -HV, None, rc))
        c('Module supply, T5000 at 130 W, contacts without resistance', 'SYS_VIN_HV', 15.9, ('R65', None), ('J1', -HV, None, 1e-5), peak=True, note='worst sharing between the pins')
        c('Module supply, R65 to J1, T4000 at 90 W', 'SYS_VIN_HV', 15.9, ('R65', None), ('J1', -5.66, None, rc))
        c('Module supply, T5000 330 W for 1 ms, start of the step', 'SYS_VIN_HV', 15.9, ('R65', HV), ('J1', -20.8, None, rc), ('C405', 4.2), ('C406', None), ('C407', 4.2), peak=True, note='the three 1 mF capacitors give 12.6 A')
        c('Module supply, T4000 200 W for 1 ms, start of the step', 'SYS_VIN_HV', 15.9, ('R65', 5.66), ('J1', -12.6, None, rc), ('C405', 2.3), ('C406', None), ('C407', 2.3), peak=True)
        c('Always-on 5 V, U75 to L8', '/DCDC/5V_{AON}_SW', 5, ('U75', None), ('L8', -MV), g=.05)
        c('Always-on 5 V, L8 to R366', '/DCDC/5V_{AON}_OUT', 5, ('L8', None), ('R366', -MV))
        c('Always-on 5 V, R366 to Q9', '+5V_AON', 5, ('R366', None), ('Q9', -MV), ('U79', -.3), g=.05)
        c('Always-on 5 V, Q9 to R76', 'Net-(Q9-D)', 5, ('Q9', None), ('R76', -MV), g=.05)
        c('SYS_VIN_MV, R76 to J1', '+5V_SOM', 5, ('R76', None), ('J1', -MV, None, rc))
        c('5 V, U12 to L1', '/DCDC/5V_SW', 5, ('U12', None), ('L1', -I5), g=.05)
        c('5 V, L1 to R77', '/DCDC/5V_OUT', 5, ('L1', None), ('R77', -I5), g=.05)
        c('5 V to all switches', '+5V', 5, ('R77', None), *[(u, -.9) for u in ('U18', 'U20', 'U23', 'U35', 'U40')], ('U44', -.5), ('U46', -.5), ('U7', -.54), ('U69', -.26), ('U30', -.1), g=.15)
        c('3.3 V, U13 to L2', '/DCDC/3V3_SW', 3.32, ('U13', None), ('L2', -I33), g=.05)
        c('3.3 V, L2 to R258', '/DCDC/3V3_OUT', 3.32, ('L2', None), ('R258', -I33), g=.05)
        c('3.3 V to all loads', '+3V3', 3.32, ('R258', None), ('R213', -3.0), ('J12', -.9), ('U21', -.8), ('U45', -.3), ('U47', -.3), ('R249', -.2), ('U56', -.2), ('U14', -.1), ('U30', -.2), g=.2)
        c('NVMe drive, R213 to J13', '/M.2/3V3_M2', 3.32, ('R213', None), ('J13', -3.0, None, .02))
        c('12 V, U8 to L6', '/DCDC/12V_SW', 12, ('U8', None), ('L6', -I12), g=.05)
        c('12 V, L6 to R22', '/DCDC/12V_OUT', 12, ('L6', None), ('R22', -I12), g=.05)
        c('12 V to R247', '+12V', 12, ('R22', None), ('R247', -I12))
        c('12 V to J18, RK-NET', '/Expansion connector/+12V_FMC', 12, ('R247', None), ('J18', -I12, None, .02))
        c('1.8 V, U7 to L7', '/DCDC/1V8_SW', 1.8, ('U7', None), ('L7', -I18), g=.05)
        c('1.8 V, L7 to R10', '/DCDC/1V8_OUT', 1.8, ('L7', None), ('R10', -I18), g=.05)
        c('1.8 V to V_ADJ of RK-NET', '+1V8', 1.8, ('R10', None), ('R248', -.6), ('U5', -.15), ('U78', -.15), ('U1', -.1), ('U80', -.1), ('U43', -.1), ('U48', -.05), ('U49', -.1), g=.15)
        c('1.15 V to the hub', '+1V15', 1.15, ('R7', None), ('U21', -I115))
        sink = {k: a - i[k] for k, a in dict(U11=HV, U75=MV, U12=I5, U13=I33, U8=I12).items()}      # a buck converter takes this from the ground
        gnd = [(j, .9) for j in ('J3', 'J5', 'J6', 'J7', 'J9')] + [('J10', .8), ('J11', .8), ('U56', .2), ('U14', .1), ('U30', .3), ('U5', .75), ('J1', HV + MV, None, rc)] + [(k, -v, ('3', '4', '27')) for k, v in sink.items()] + [('J13', 3.0, None, .02), ('J12', .9), ('J18', I12 + .6, None, .02), ('U21', 1.8), ('U7', .54 - I18), ('U69', .26 - I115)]
        c('Ground return, T5000, every rail at its highest load', 'GND', 23.5, ('J2', None, None, .005), *gnd, g=.3)
    if name == 'rk-cam4':
        c('J1 to the fuse', '/Connectors/DC_UNFUSED', 12, ('J1', None), ('F1', -1.71), g=.05)
        c('Fuse to Q2', '/Connectors/DC_IN', 12, ('F1', None), ('Q2', -1.71), g=.05)
        c('12 V to U9 and the converters', '+12V', 12, ('Q2', None), ('U9', -1.56), ('U4', -.075), ('U5', -.075))
        for k, (ch, j, l) in enumerate((('A', 'J2', ('L1', 'L5', 'L9', 'L13')), ('B', 'J3', ('L2', 'L6', 'L10', 'L14')), ('C', 'J4', ('L3', 'L7', 'L11', 'L15')), ('D', 'J5', ('L4', 'L8', 'L12', 'L16')))):
            c(f'Camera {ch}, U9 to {l[0]}', f'/Power/POC_V{ch}', 12, ('U9', None), (l[0], -.39), g=.05)
            c(f'Camera {ch}, {l[3]} to {j}', f'/Connectors/PoC{ch}', 12, (l[3], None), (j, -.39), g=.05)
        c('Ground return', 'GND', 12, ('J1', None, ('2',)), ('J2', .39), ('J3', .39), ('J4', .39), ('J5', .39), ('U7', .3), ('U4', -.1), ('U5', -.05))
    if name == 'rk-net':
        sys.path.insert(0, os.path.join(ELEC, 'rk-net'))
        from calc import LOADS, budget
        a, p, pin = budget()
        amp = lambda *n: sum(LOADS[k][1] for k in n)
        i12 = {r: pin[r] / 12 for r in pin}
        can = [f'U1{k}' for k in range(5)]
        c('12 V from J1 to the converters and the fuse', '+12V_FMC', 12, ('J1', None, None, .02), ('U3', -i12['3V3']), ('U4', -i12['5V']), ('U5', -i12['1V2']), ('F1', -.29))
        c('12 V to RK-NAV', '+12V_NAV', 12, ('F1', None), ('J7', -.29))
        c('3.3 V, U3 to L1', 'SW_3V3', 3.33, ('U3', None), ('L1', -a['3V3']), g=.05)
        c('3.3 V to all loads', '+3V3', 3.33, ('L1', None), ('U6', -amp('KSZ9567S AVDDH and VDDHS'), ('4', '6')), ('U1', -amp('I210-IT')), ('U2', -amp('KSZ9567S VDDIO')), *[(u, -.02) for u in can], ('U15', -.1), ('U28', -.075))
        c('5 V to the CAN transceivers', '+5V', 5, ('L2', None), *[(u, -.07) for u in can])
        c('Core 1.2 V, U5 to L3', 'SW_1V2', 1.2, ('U5', None), ('L3', -1.4), g=.05)
        c('Core 1.2 V to U2 and the beads', '+1V2', 1.2, ('L3', None), ('U2', -.9), ('FB1', -.25), ('FB2', -.25))
        c('Analog 1.2 V to U2', '+1V2A', 1.2, ('FB1', None), ('FB2', .25), ('U2', -.5))
        c('2.5 V to U2', '+2V5', 2.5, ('U6', None), ('U2', -.4))
        c('Ground return', 'GND', 12, ('J1', None, None, .02), ('U2', 1.845), ('U1', .25), ('U5', i12['1V2'] - 1.4, ('15', '16', '17')), ('U3', i12['3V3'] - a['3V3'], ('15', '16', '17')), ('U4', i12['5V'] - a['5V'], ('15', '16', '17')), *[(u, .09) for u in can], ('J7', .29), g=.2)
    return out


def barrel(amps, drill, wall, length, t=T_CU):
    """K between the middle of a via barrel and its pads: heat in the barrel leaves only through both ends, I^2 rho L^2 / (8 k A^2)"""
    a = math.pi * drill * wall
    return amps * amps * rho(t) * length * length / (8 * K_CU * a * a)


def key(name, title):
    return f'{name}-{re.sub("[^a-z0-9]+", "-", title.lower()).strip("-")}'


def run_case(b, c):
    terms = [(ref + ('' if not pins else ' pins ' + ','.join(pins)), b.pins(c['net'], ref, pins), amps, r) for ref, amps, pins, r in c['terms']]
    w = window(b, c['net'], .1)
    g = c['g'] or (.1 if w[2] * w[3] < 1.2e6 else .2)
    F = dc(b, c['net'], terms, g=g)
    F.duty = c['duty']
    return F


def summary(b, c, F):
    ref = next(k for k, t in enumerate(c['terms']) if t[1] is None)
    drops = {t[0]: 1e3 * abs(v) for k, (t, v) in enumerate(zip(c['terms'], F.vt)) if k != ref}
    pins = {}
    for (part, num, _), v in F.pads.items():
        if v[2] is not None:
            pins.setdefault(part, []).append((abs(float(v[2])), num))
    pins = {k: dict(pins=len(v), most=[max(v)[1], round(max(v)[0], 4)], least=[min(v)[1], round(min(v)[0], 4)], mean=round(sum(a for a, _ in v) / len(v), 4)) for k, v in pins.items()}
    h = hot(F)
    v = F.vias[0] if F.vias else None
    d = dict(board=b.name, title=c['title'], net=c['net'], volt=c['volt'], amps=float(abs(F.amps[ref]) if c['net'] == 'GND' else sum(abs(a) for a in F.amps) / 2), grid=F.g, unknowns=F.nodes, solver=F.log, drops_mv={k: round(x, 3) for k, x in drops.items()}, loss_w=float(F.loss) * F.duty,
             duty=c['duty'], peak=c['peak'], note=c['note'], hot=h and {k: (float(x) if not isinstance(x, str) else x) for k, x in h.items()},
             via=v and dict(amps=float(v[0]), x=float(v[1] - b.box[0]), y=float(v[2] - b.box[1]), drill=v[3], layers=[b.layers[v[4]], b.layers[v[5]]], ipc_rise=float(ipc_rise(v[0], math.pi * v[3] * b.wall, False)), barrel_rise=float(barrel(v[0], v[3], b.wall, b.z[-1] - b.z[0])),
                               over=[round(float(q[0]), 2) for q in F.vias[:200] if q[0] > .5 * v[0]][:12]),
             pins=pins, balance=float(sum(F.amps)))
    return d


def do_run(name, text=''):
    b = Board(name)
    os.makedirs(os.path.join(CACHE, 'res'), exist_ok=True)
    for c in cases(name):
        if text.lower() not in c['title'].lower():
            continue
        F = run_case(b, c)
        s = summary(b, c, F)
        k = os.path.join(CACHE, 'res', key(name, c['title']))
        json.dump(s, open(k + '.json', 'w'), indent=1)
        np.savez_compressed(k + '.npz', win=np.array(F.win), g=F.g, q=(F.q * F.duty).astype(np.float32))
        h = s['hot'] or dict(a_per_mm=0, a_per_mm2=0, layer='-', x=0, y=0, neck_mm=0, neck_a=0, ipc_rise=0)
        v = s['via'] or dict(amps=0, drill=0, x=0, y=0, ipc_rise=0, barrel_rise=0)
        print(f"{c['title'][:58]:58s} {s['amps']:5.1f} A drop {max(s['drops_mv'].values()):6.1f} mV loss {s['loss_w']:.3f} W  neck {h['a_per_mm']:4.1f} A/mm {h['a_per_mm2']:4.0f} A/mm2 {h['layer']} ({h['x']:.1f},{h['y']:.1f}) {h['neck_mm']:.1f} mm"
              f" {h['neck_a']:.1f} A ipc {h['ipc_rise']:.0f} K  via {v['amps']:.2f} A d{v['drill']} ({v['x']:.1f},{v['y']:.1f}) barrel {v['barrel_rise']:.2f} K" + ''.join(f"  {k} {v['most']} .. {v['least']}" for k, v in s['pins'].items()), flush=True)


def do_heat(name):
    b = Board(name)
    src, tot = [], 0.0
    for c in cases(name):
        if c['peak'] or 'alone' in c['title'] or 'every sensor' in c['title']:
            continue
        z = np.load(os.path.join(CACHE, 'res', key(name, c['title'])) + '.npz')
        src.append((tuple(z['win']), float(z['g']), z['q'])); tot += float(z['q'].sum())
    t, q = heat(b, src)
    np.savez_compressed(os.path.join(CACHE, 'res', name + '-heat.npz'), t=t.astype(np.float32), q=q.astype(np.float32))
    l, i, j = np.unravel_index(t.argmax(), t.shape)
    r = dict(board=name, loss_w=tot, mean_rise=float(t.mean()), max_rise=float(t.max()), layer=b.layers[l], x=float(j * .5 + .25), y=float(i * .5 + .25), balance=float(t[0].sum() + t[-1].sum()) * H_AIR * .25 / tot)
    json.dump(r, open(os.path.join(CACHE, 'res', name + '-heat.json'), 'w'), indent=1)
    print(r)


# ---------------------------------------------------------------- current sense taps
SENSE = [                                                        # board, shunt, ohm, (path, tap part) on both sides, what reads it
    ('rk-pwr', 'R201', .75e-3, ('Q3 to R201', 'NT1'), ('R201 to L1, protected battery', 'NT2'), 'battery current limit and monitor'),
    ('rk-pwr', 'R204', 6e-3, ('Phase A, Q7 to R204', 'R24'), ('Bus at 300 W, 11 A to the carrier', 'R25'), 'average current loop, phase A'),
    ('rk-pwr', 'R205', 6e-3, ('Phase B, Q11 to R205', 'R40'), ('Bus at 300 W, 11 A to the carrier', 'R41'), 'average current loop, phase B'),
    ('rk-pwr', 'R204', 6e-3, ('Phase A, Q7 to R204', 'U5'), ('Bus at 300 W, 11 A to the carrier', 'U5'), 'phase current monitor A'),
    ('rk-pwr', 'R205', 6e-3, ('Phase B, Q11 to R205', 'U6'), ('Bus at 300 W, 11 A to the carrier', 'U6'), 'phase current monitor B'),
    ('rk-pwr', 'R206', 2e-3, ('Bus at 300 W, 11 A to the carrier', 'NT5'), ('Carrier output, R206 to Q19', 'NT6'), 'carrier output switch'),
    ('rk-car', 'R65', 1e-3, ('Module supply, L3 to R65', 'R364'), ('Module supply, R65 to J1, T5000 at 130 W', 'R370'), 'module supply monitor'),
    ('rk-car', 'R366', 1e-3, ('Always-on 5 V, L8 to R366', 'R314'), ('Always-on 5 V, R366 to Q9', 'R367'), 'always-on 5 V monitor'),
    ('rk-car', 'R77', 1e-3, ('5 V, L1 to R77', 'R315'), ('5 V to all switches', 'R368'), '5 V monitor'),
    ('rk-car', 'R258', 1e-3, ('3.3 V, L2 to R258', 'R316'), ('3.3 V to all loads', 'R369'), '3.3 V monitor')]


def do_sense():
    out, B, R = [], {}, {}
    for bd, sh, ohm, a, e, what in SENSE:
        b = B.setdefault(bd, None) or Board(bd); B[bd] = b
        err = amps = 0
        for k, (title, tap) in enumerate((a, e)):
            if (bd, title) not in R:
                R[bd, title] = run_case(b, next(c for c in cases(bd) if c['title'] == title))
            F = R[bd, title]
            pad = np.mean([v for q, v in F.padv.items() if q[0] == sh]); t = np.mean([v for q, v in F.padv.items() if q[0] == tap])
            err += (t - pad) * (1 if k == 0 else -1)
            if k == 0:
                i = next(i for i, q in enumerate(F.terms) if q[0] == sh)
                amps = abs(F.amps[i])
        out.append(dict(board=bd, shunt=sh, use=what, amps=float(amps), shunt_mv=float(1e3 * ohm * amps), tap_error_mv=float(1e3 * err), error_pct=float(100 * err / (ohm * amps))))
        print(out[-1], flush=True)
    json.dump(out, open(os.path.join(CACHE, 'res', 'sense.json'), 'w'), indent=1)


# ---------------------------------------------------------------- what the result depends on
def do_sweep():
    """the module supply of RK-CAR with other contacts, other plating and a missing via"""
    title, out = 'Module supply, R65 to J1, T5000 at 130 W', []
    for what, rc, wall, tool, cut in (('as in the table: contact 30 mOhm, hole 0.20 mm, 20 um copper', .030, .020, .2, 0), ('contact 15 mOhm', .015, .020, .2, 0), ('contact 5 mOhm', .005, .020, .2, 0),
                                      ('hole 0.20 mm, 10 um copper', .030, .010, .2, 0), ('hole 0.10 mm as in the board before the audit', .030, .020, .1, 0), ('the two busiest vias open', .030, .020, .2, 2)):
        b = Board('rk-car'); b.wall = wall
        c = dict(next(c for c in cases('rk-car') if c['title'] == title))
        c['terms'] = [t[:3] + (rc if t[0] == 'J1' else t[3],) for t in c['terms']]
        for v in b.vias:
            v[4] = tool if v[4] <= .2 else v[4]
        if cut:
            seen = []
            for v in run_case(b, c).vias:
                if v[1:3] not in seen:
                    seen.append(v[1:3])
            b.vias = [v for v in b.vias if (v[1], v[2]) not in seen[:cut]]
        s = summary(b, c, run_case(b, c)); j, v = s['pins']['J1'], s['via']
        out.append(dict(case=what, drop_mv=s['drops_mv']['J1'], pin=j['most'][0], pin_a=j['most'][1], via_a=v['amps'], barrel_rise=v['barrel_rise'], via_at=[round(v['x'], 1), round(v['y'], 1)]))
        print(out[-1], flush=True)
    json.dump(out, open(os.path.join(CACHE, 'res', 'sweep.json'), 'w'), indent=1)


# ---------------------------------------------------------------- checks with a known answer
def synthetic(tracks=(), vias=(), pads=(), fills=(), box=(0, 0, 100, 50), layers=('F.Cu', 'B.Cu'), thick=(.035, .035), z=(.0175, 1.5825), wall=.025):
    b = Board.__new__(Board)
    b.name, b.layers, b.box, b.parts = 'known answer', list(layers), list(box), {}
    b.tracks, b.vias, b.fills, b.pads = [list(t) for t in tracks], [list(v) for v in vias], [list(f) for f in fills], [list(p) for p in pads]
    b.thick, b.z, b.wall = list(thick), list(z), wall
    return b


def do_check():
    out = []

    def show(what, got, want, unit, tol):
        ok = abs(got / want - 1) <= tol
        out.append(dict(case=what, solver=float(got), expected=float(want), unit=unit, error_pct=float(100 * (got / want - 1)), limit_pct=100 * tol, ok=bool(ok)))
        print(f"{'ok  ' if ok else 'FAIL'} {what:66s} {got:10.4f} {want:10.4f} {unit:6s} {100 * (got / want - 1):+6.2f} %", flush=True)
    ring = lambda x, y, r, n=90: [(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)) for k in range(n)]
    box = lambda x, y, w, h: [(x - w / 2, y - h / 2), (x + w / 2, y - h / 2), (x + w / 2, y + h / 2), (x - w / 2, y + h / 2)]
    pad = lambda ref, poly, l: [ref, '1', 'N', 0, 0, [[[l], [[poly]]]], None, '']
    r = rho(T_CU)
    for w in (1.0, .25):
        for ang in (0, 30, 45):
            a, x1, y1 = math.radians(ang), 10.02, 10.03
            c, s = math.cos(a), math.sin(a)
            b = synthetic([['N', 0, x1, y1, x1 + 40 * c, y1 + 40 * s, w]], pads=[pad('A', box(x1, y1, .2, .2), 0), pad('B', box(x1 + 40 * c, y1 + 40 * s, .2, .2), 0)])
            F = dc(b, 'N', [('A', [0], 1.0, 0), ('B', [1], None, 0)], g=.1)
            show(f'track 40 x {w} mm, 35 um, {ang} degrees', 1e3 * F.vt[0], 1e3 * r * 40 / (w * .035), 'mohm', .08 if w < 1 else .04)
    v = [['N', 10 + 2 * i, 10 + 2 * j, .6, .3, 0, 1, [0, 1]] for i in range(5) for j in range(2)]
    b = synthetic(vias=v, pads=[pad('A', box(14, 11, 12, 6), 0), pad('B', box(14, 11, 12, 6), 1)])
    F = dc(b, 'N', [('A', [0], 1.0, 0), ('B', [1], None, 0)], g=.1)
    show('ten vias 0.3 mm in parallel between two solid pads', 1e6 * F.vt[0], 1e6 * r * 1.565 / (10 * math.pi * .3 * .025), 'uohm', .001)
    v = [['N', 25 + 8 * math.cos(k * math.pi / 4), 25 + 8 * math.sin(k * math.pi / 4), .6, .3, 0, 1, [0, 1]] for k in range(8)]
    b = synthetic(vias=v, fills=[['N', 0, [ring(25, 25, 15)]], ['N', 1, [ring(25, 25, 15)]]], pads=[pad('A', ring(25, 25, 1), 0), pad('B', ring(25, 25, 1), 1)])
    F = dc(b, 'N', [('A', [0], 8.0, 0), ('B', [1], None, 0)], g=.1)
    i = [q[0] for q in F.vias]
    show('ring of eight vias, current of the busiest one at 8 A', max(i), 1.0, 'A', .03)
    n = 180
    b = synthetic(fills=[['N', 0, [ring(25, 25, 20.2, 360)]]], pads=[pad('A', ring(25, 25, 2), 0)] + [pad('B', box(*p, .4, .4), 0) for p in ring(25, 25, 20.2, n)])
    F = dc(b, 'N', [('A', [0], 1.0, 0), ('B', list(range(1, n + 1)), None, 0)], g=.1)
    show('disc, contact radius 2 mm to rim radius 20 mm', 1e3 * F.vt[0], 1e3 * r / (2 * math.pi * .035) * math.log(10), 'mohm', .02)
    # heat model
    b = synthetic(box=(0, 0, 100, 10), fills=[['N', l, [box(50, 5, 100, 10)]] for l in (0, 1)], vias=[['N', .25 + .5 * i, .25 + .5 * j, .4, .2, 0, 1, [0, 1]] for i in range(200) for j in range(20)])
    q = np.full((2, 20, 200), 1 / 8000.)
    t, _ = heat(b, [((0, 0, 200, 20), .5, q)])
    show('heat: 1 W spread over a 100 x 10 mm board', t.mean(), 1 / (2 * H_AIR * 1000), 'K', .001)
    q[:] = 0; q[:, :, 0] = 1 / 40
    t, _ = heat(b, [((0, 0, 200, 20), .5, q)])
    kt = 2 * K_CU * .035 + K_FR4_IN * 1.565; m = math.sqrt(2 * H_AIR / kt)
    show('heat: 1 W into the end of the same board (fin)', t[:, :, 0].mean(), 1 / (kt * 10 * m * math.tanh(m * 100)), 'K', .02)
    # the older program of the same folder tree
    f = os.path.join(CACHE, 'check_copper.json')
    folder = os.path.join(ELEC, 'rk-pwr')
    stamp = hashlib.sha1(open(os.path.join(folder, 'rk-pwr.kicad_pcb'), 'rb').read()).hexdigest()
    if not os.path.exists(f) or json.load(open(f))['stamp'] != stamp:
        subprocess.run([sys.executable, 'check_copper.py', '--json', f], cwd=folder, stdout=subprocess.DEVNULL, check=False)
        json.dump(dict(stamp=stamp, rows=json.load(open(f))), open(f, 'w'))
    old = {x['path']: x for x in json.load(open(f))['rows']}
    b = Board('rk-pwr'); I = 33.6
    # the same terms as in PATHS of check_copper.py
    for path, net, terms, tol in (('Q4 to L2, on all the time', 'SW1_A', (('L2', None), ('Q4', 16.3)), .15), ('L2 to Q6, charge', 'SW2_A', (('L2', None), ('Q6', -16.3 * .61 ** .5)), .15), ('L2 to Q7, deliver', 'SW2_A', (('L2', None), ('Q7', -16.3 * .39 ** .5)), .15),
                                  ('Q6 to R202, charge', 'CS_A', (('R202', None), ('Q6', 16.3 * .61 ** .5)), .15), ('Q1, Q2 to Q3', 'VSRC', (('Q3', None), ('Q1', I / 2), ('Q2', I / 2)), .1), ('R201 to L1', 'VPROT', (('R201', None), ('L1', -I)), .15),
                                  ('L1 to both phases', 'VIN_PWR', (('L1', None), ('Q4', -I / 2), ('Q8', -I / 2)), .1), ('Q19 to J2', 'VCAR', (('Q19', None), ('J2', -11.)), .1),
                                  ('Shunts back to J101', 'GND', (('J101', None), ('R202', I / 2), ('R203', I / 2)), .1)):
        F = dc(b, net, [(str(p), [i for q in ((p,) if isinstance(p, str) else p) for i in b.pins(net, q, None)], a, 0) for p, a in terms], g=.25 if net == 'GND' else .1, temp=75)
        show(f'rk-pwr {path}: this solver against check_copper.py', 1e3 * max(abs(x) for x in F.vt), old[path]['drop_mv'], 'mV', tol)
    json.dump(out, open(os.path.join(CACHE, 'res', 'check.json'), 'w'), indent=1)
    if not all(x['ok'] for x in out):
        raise SystemExit('a check failed')


# ---------------------------------------------------------------- decoupling
# group: (count, farad nominal, share left at bias and tolerance, ohm ESR, henry with pads and vias); assumed values, see power_integrity.md
RAILS = [
    dict(name='SYS_VIN_HV, T5000', volt=15.9, step=12.6, sag=15.9 - 14.31, fc=30e3, r_cu=4.0e-3, r0=1e-3, why='130 W to 330 W, power good falls at 14.31 V',
         caps=[(17, 22e-6, .20, 3e-3, 1.2e-9), (4, 1e-6, .25, 15e-3, 1.0e-9), (3, 1e-3, .80, 8e-3, 6e-9)]),
    dict(name='SYS_VIN_HV, T5000, 440 W', volt=15.9, step=19.5, sag=15.9 - 14.31, fc=30e3, r_cu=4.0e-3, r0=1e-3, why='130 W to 440 W for less than 6 us',
         caps=[(17, 22e-6, .20, 3e-3, 1.2e-9), (4, 1e-6, .25, 15e-3, 1.0e-9), (3, 1e-3, .80, 8e-3, 6e-9)]),
    dict(name='SYS_VIN_MV', volt=5.0, step=3.0, sag=.25, fc=50e3, r_cu=3.0e-3, r0=1e-3, why='half of 6 A, 5 % of 5 V, both assumed',
         caps=[(4, 22e-6, .55, 3e-3, 1.2e-9), (8, 22e-6, .35, 3e-3, 1.1e-9), (8, 10e-6, .25, 5e-3, 1.0e-9), (2, .1e-6, .9, 20e-3, 1.0e-9)]),
    dict(name='RK-NET +1V2 core', volt=1.2, step=.45, sag=.030, fc=100e3, r_cu=1.5e-3, r0=2e-3, why='half of the 0.90 A core current, 2.5 % of 1.2 V, both assumed',
         caps=[(3, 22e-6, .75, 3e-3, 1.2e-9), (2, 10e-6, .8, 5e-3, 1.2e-9), (9, .1e-6, .9, 20e-3, 1.0e-9)]),
    dict(name='RK-CAM4 1.2 V', volt=1.2, step=.15, sag=.030, fc=100e3, r_cu=5e-3, r0=5e-3, why='step of 0.15 A and 2.5 % of 1.2 V, both assumed',
         caps=[(2, 22e-6, .55, 5e-3, 1.0e-9), (1, 10e-6, .6, 5e-3, 1.0e-9), (2, .1e-6, .9, 20e-3, 1.0e-9), (2, 10e-9, .9, 50e-3, 1.0e-9)]),
    dict(name='RK-CAR 1.15 V hub core', volt=1.15, step=.5, sag=.029, fc=100e3, r_cu=5e-3, r0=5e-3, why='half of 1.0 A and 2.5 % of 1.15 V, both assumed',
         caps=[(3, 22e-6, .8, 3e-3, 1.1e-9), (10, .1e-6, .9, 20e-3, 1.0e-9)])]


def impedance(r, f):
    w = 2j * np.pi * f
    c = sum(n * cn * s for n, cn, s, _, _ in r['caps'])
    le = 1 / ((2 * math.pi * r['fc']) ** 2 * c)                  # a control loop that crosses over at fc looks like this inductance ...
    rd = .7 * math.sqrt(le / c)                                  # ... with this damping
    y = 1 / (r['r0'] + rd * (w * le / rd) / (1 + w * le / rd))
    for n, cn, s, esr, l in r['caps']:
        y = y + n / (esr + w * l + 1 / (w * cn * s))
    return np.abs(1 / y + r['r_cu'])


def do_decoupling():
    f = np.logspace(3, 7, 2000)
    out = []
    for r in RAILS:
        z, t = impedance(r, f), r['sag'] / r['step']
        over, low = f[z > t], f[f < 1e6]
        half, slow = impedance({**r, 'caps': [(n, c, s / 2, e, l) for n, c, s, e, l in r['caps']]}, low).max(), impedance({**r, 'fc': r['fc'] / 3}, low).max()
        out.append(dict(rail=r['name'], step_a=r['step'], sag_mv=1e3 * r['sag'], target_mohm=1e3 * t, why=r['why'], farad_uf=1e6 * sum(n * c * s for n, c, s, _, _ in r['caps']), peak_mohm=float(1e3 * z[f < 1e6].max()),
                        at_khz=float(f[f < 1e6][z[f < 1e6].argmax()] / 1e3), at_10mhz_mohm=float(1e3 * z[-1]), half_caps_mohm=float(1e3 * half), third_bandwidth_mohm=float(1e3 * slow), crosses_mhz=float(over[0] / 1e6) if len(over) else None))
        print(out[-1])
    json.dump(out, open(os.path.join(CACHE, 'res', 'decoupling.json'), 'w'), indent=1)


# ---------------------------------------------------------------- the SPICE cases of the two boards, run again
SPICE = {'rk-pwr': [('sim/run_sims.py', 'results.json')], 'rk-car': [('sim/peak_load.py', 'peak-load.json'), ('sim/start_chain.py', 'start-chain.json')]}


def do_spice(name):
    """runs a copy of the scripts of rk-pwr/sim or rk-car/sim and compares every number with the stored result files"""
    import shutil
    import time

    def flat(o, p=''):
        for k, v in o.items() if isinstance(o, dict) else enumerate(o):
            yield from flat(v, f'{p}/{k}') if isinstance(v, (dict, list)) else [(f'{p}/{k}', v)]
    src, dst, out = os.path.join(ELEC, name), os.path.join(CACHE, 'spice', name), []
    shutil.rmtree(dst, ignore_errors=True); shutil.copytree(src, dst, ignore=shutil.ignore_patterns('fab', 'lib', '*.kicad_*', '*.jpg', '*.pdf', '*.ses', 'verification', '__pycache__'))
    for script, js in SPICE[name]:
        t, j = time.time(), os.path.join(dst, 'sim', js)
        os.remove(j)                                                 # a run that writes nothing must not look like a match
        r = subprocess.run([sys.executable, os.path.join(dst, script), os.path.join(dst, 'work')], capture_output=True, text=True)
        open(os.path.join(dst, js + '.log'), 'w').write(r.stdout + r.stderr)
        if r.returncode or not os.path.exists(j):
            raise SystemExit(f'{script} failed: ' + (r.stdout + r.stderr)[-1500:])
        a, b = dict(flat(json.load(open(os.path.join(src, 'sim', js))))), dict(flat(json.load(open(j))))
        num = [k for k in a if k in b and isinstance(a[k], (int, float)) and not isinstance(a[k], bool)]
        d = max([abs(a[k] - b[k]) / max(abs(a[k]), abs(b[k]), 1e-9) for k in num] or [0])
        bad = sorted(set(a) ^ set(b)) + [k for k in a if k in b and k not in num and a[k] != b[k]]
        out.append(dict(board=name, script=script, seconds=round(time.time() - t), values=len(a), largest_difference_pct=100 * d, other=len(bad), checks_ok=r.stdout.count('  ok '), checks_failed=r.stdout.count('  FAIL')))
        print(out[-1], bad[:5], flush=True)
    json.dump(out, open(os.path.join(CACHE, 'res', f'spice-{name}.json'), 'w'), indent=1)
    shutil.rmtree(os.path.join(dst, 'work'), ignore_errors=True)        # several hundred MB of curves


def do_spice_copper():
    """module_peak.cir of rk-pwr with the copper of the board: R201 reads 0.752 instead of 0.75 mOhm (--sense), 1.3 mOhm more between battery and converters"""
    sim, work, out = os.path.join(ELEC, 'rk-pwr', 'sim'), os.path.join(CACHE, 'spice', 'copper'), []
    os.makedirs(work, exist_ok=True)
    text = open(os.path.join(sim, 'module_peak.cir')).read(); first = re.search(r'^\.param .*$', text, re.M).group(0)
    t5, copper, low, lim = dict(P0=172, P1=383), dict(R1S='0.752m', RB='16.3m'), dict(VCSA='100m', VCSB='100m'), dict(U1L='45m', VCSA='140m', VCSB='140m')      # cases of run_sims.py
    names = 'bus car vin raw ila ilb ss run cnt comp en limb vprot'.split()

    def one(j):
        i, title, par, what, extra, vb = j
        v = dict(re.findall(r'(\w+)=(\S+)', first)); v.update({k: str(x) for k, x in {**t5, **par, **extra, 'VB': vb}.items()})
        dat, cir = os.path.join(work, f'{i}.dat'), os.path.join(work, f'{i}.cir')
        open(cir, 'w').write(text.replace(first, '.param ' + ' '.join(f'{k}={x}' for k, x in v.items()), 1).replace('OUTFILE', dat).replace('TENDVAL', v.get('TEND', '72m')))
        subprocess.run(['ngspice', '-b', cir], capture_output=True, timeout=300)
        d = np.loadtxt(dat); os.remove(dat); a = d[:, 0] > 59.9e-3; q = {n: d[a, i + 1] for i, n in enumerate(names)}
        return dict(case=title, model=what, battery_v=vb, bus_min=float(q['bus'].min()), bus_max=float(q['bus'].max()), rides_through=bool(min(q['bus'].min(), q['car'].min()) > 17.8 and q['run'].min() > .5))      # test of run_sims.py
    jobs = [(title, par, what, extra, vb) for title, par in (('T5000, typical', {}), ('T5000, LM5176 peak limit 100 mV', low), ('T5000, U1 limit 45 mV, peak limit 140 mV', lim), ('T5000, slope ramp lowers a 100 mV limit, overvoltage trip 24.08 V', {**low, 'SLP': 1, 'VOV': 24.08})) for what, extra in (('as stored', {}), ('with board copper', copper)) for vb in (9.5, 10, 10.5, 11, 12, 13.5)]
    with ThreadPoolExecutor(2) as ex:
        for x in ex.map(one, [(i, *j) for i, j in enumerate(jobs)]):
            out.append(x); print(x, flush=True)
    json.dump(out, open(os.path.join(CACHE, 'res', 'spice-copper.json'), 'w'), indent=1)


# ---------------------------------------------------------------- pictures
INK, SUB, GRID, SURF, SERIES = '#191919', '#666666', '#dddddd', '#ffffff', ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17']
BLUES = ['#e8f1fc', '#b7d4f6', '#7fb2ee', '#4a92e6', '#257de0', '#1a5fae', '#103f76', '#08254a']


def do_figures():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    plt.rcParams.update({'font.size': 9, 'text.color': INK, 'axes.labelcolor': SUB, 'xtick.color': SUB, 'ytick.color': SUB, 'axes.edgecolor': GRID, 'font.family': 'DejaVu Sans'})
    fig_dir = os.path.join(HERE, 'figures'); os.makedirs(fig_dir, exist_ok=True)
    cm = LinearSegmentedColormap.from_list('b', BLUES); cm.set_bad((1, 1, 1, 0))

    def density(ax, b, Fs, l, top):
        x0, y0, w, h = b.box
        o = coverage(b, None, .25, (x0, y0, int(w / .25), int(h / .25)))[l][0]
        ax.imshow(np.where(o > .5, 1.0, np.nan), extent=(0, int(w / .25) * .25, int(h / .25) * .25, 0), cmap=LinearSegmentedColormap.from_list('g', ['#f1f1ef', '#f1f1ef']), interpolation='nearest')
        nets = {}
        for F in Fs:
            if F.cov[l] is not None:
                nets.setdefault(F.net, []).append(F)
        for G in nets.values():                                      # two states of one net follow each other in time, so their squares add up
            F = G[0]; wx, wy, mx, my = F.win
            j = np.sqrt(sum(q.jx[l].astype(float) ** 2 + q.jy[l].astype(float) ** 2 for q in G)) / b.thick[l]
            im = ax.imshow(np.where(F.cov[l] > .5, j, np.nan), extent=(wx - x0, wx - x0 + mx * F.g, wy - y0 + my * F.g, wy - y0), cmap=cm, vmin=0, vmax=top, interpolation='nearest')
        ax.set_aspect('equal'); ax.tick_params(length=0)
        for s in ax.spines.values():
            s.set_visible(False)
        return im
    # 1 module supply of RK-CAR
    b = Board('rk-car')
    F = run_case(b, next(c for c in cases('rk-car') if c['title'] == 'Module supply, R65 to J1, T5000 at 130 W'))
    fig, ax = plt.subplots(2, 1, figsize=(8.2, 7.6), sharex=True)
    for a, l in zip(ax, (0, 4)):
        im = density(a, b, [F], l, 80); a.set_xlim(20, 125); a.set_ylim(66, 14); a.set_ylabel('mm'); a.set_title(b.layers[l], loc='left', fontsize=9, color=SUB)
        seen = set()
        for v in F.vias[:60]:
            p = (v[1] - b.box[0], v[2] - b.box[1])
            if v[0] > .4 and p not in seen:
                seen.add(p); a.plot(*p, 'o', ms=7, mfc='none', mec=SERIES[1], mew=1.4)
    p = lambda ref: next((q[3] - b.box[0], q[4] - b.box[1]) for q in b.pads if q[0] == ref and q[2] == 'SYS_VIN_HV')
    left = sum(abs(v[2]) for k, v in F.pads.items() if k[0] == 'J1' and int(k[1][1:]) < 10); right = sum(abs(v[2]) for k, v in F.pads.items() if k[0] == 'J1') - left
    for t, xy, d in ((f'J1, 19 pins, {left:.1f} A', (27, 18), (1, -2)), (f'J1, 20 pins, {right:.1f} A', (86, 19), (3.5, 1)), ('R65, 8.2 A in', p('R65'), (3, -3)), (f'two vias of {F.vias[0][3]:.1f} mm\ncarry {F.vias[0][0] + next(v[0] for v in F.vias if v[1:3] != F.vias[0][1:3]):.1f} A', (87.1, 27.4), (4, 1))):
        ax[0].text(xy[0] + d[0], xy[1] + d[1], t, fontsize=8.5, color=INK, va='center')
    ax[1].set_xlabel('mm'); fig.suptitle('RK-CAR, SYS_VIN_HV with 8.2 A to the module (T5000 at 130 W). Circles: vias above 0.4 A', x=.02, ha='left', fontsize=10.5)
    fig.colorbar(im, ax=ax, shrink=.6, label='A per mm² of copper', pad=.02, extend='max').outline.set_visible(False)
    fig.savefig(os.path.join(fig_dir, 'pi_rk-car_module_supply.png'), dpi=130, facecolor=SURF, bbox_inches='tight'); plt.close(fig)
    # 2 battery path of RK-PWR
    b = Board('rk-pwr')
    names = ('Battery stud to Q1, Q2', 'Q1, Q2 to Q3', 'Q3 to R201', 'R201 to L1, protected battery', 'L1 to both phases', 'Phase A, switch node 1, Q4 to L2', 'Phase A, switch node 2, L2 to Q6 (rms)', 'Phase A, switch node 2, L2 to Q7 (rms)', 'Phase A, Q6 to R202 (rms)', 'Phase B, switch node 1, Q8 to L3', 'Phase B, switch node 2, L3 to Q10 (rms)', 'Phase B, switch node 2, L3 to Q11 (rms)', 'Phase B, Q10 to R203 (rms)',
             'Phase A, Q7 to R204', 'Phase B, Q11 to R205', 'Bus at 300 W, 11 A to the carrier', 'Carrier output, R206 to Q19', 'Carrier output, Q19 to J2', '12 V converter to L5', '12 V bus, L5 to the camera switches')
    Fs = [run_case(b, next(c for c in cases('rk-pwr') if c['title'] == n)) for n in names]
    fig, ax = plt.subplots(figsize=(9.4, 5.6)); im = density(ax, b, Fs, 0, 120)
    ax.set_xlim(0, 160); ax.set_ylim(90, 0); ax.set_xlabel('mm'); ax.set_ylabel('mm')
    for ref in ('J101', 'J1', 'Q1', 'Q2', 'Q3', 'R201', 'L1', 'L2', 'L3', 'Q4', 'Q8', 'Q7', 'Q11', 'R204', 'R205', 'R206', 'Q19', 'J2', 'U13', 'L5'):
        if ref in b.parts:
            x, y = b.parts[ref][1] - b.box[0], b.parts[ref][2] - b.box[1]
            ax.text(x, y, ref, fontsize=8, ha='center', va='center', color=INK, bbox=dict(boxstyle='round,pad=.15', fc='#ffffffcc', ec='none'))
    ax.set_title('RK-PWR, F.Cu at 300 W and 9.5 V (33.6 A from the battery)', loc='left', fontsize=10.5)
    fig.colorbar(im, ax=ax, shrink=.6, label='A per mm² of copper', pad=.02, extend='max').outline.set_visible(False)
    fig.savefig(os.path.join(fig_dir, 'pi_rk-pwr_power_path.png'), dpi=130, facecolor=SURF, bbox_inches='tight'); plt.close(fig)
    # 3 the tight spots of phase A
    Fs = [run_case(b, dict(next(c for c in cases('rk-pwr') if c['title'] == n), g=.05)) for n in names if n.startswith('Phase A')]
    fig, ax = plt.subplots(figsize=(9.4, 5.0)); im = density(ax, b, Fs, 0, 200)
    ax.set_xlim(59.5, 92); ax.set_ylim(32, 14.5); ax.set_xlabel('mm'); ax.set_ylabel('mm')
    for ref, dx, dy in (('Q4', 0, -1.6), ('Q5', 0, 0), ('Q6', 0, 0), ('Q7', 0, -1.6), ('L2', -5, -4.4), ('L2', 5.5, -4.4), ('R202', 0, 0)):
        x, y = b.parts[ref][1] - b.box[0], b.parts[ref][2] - b.box[1]
        ax.text(x + dx, y + dy, ref, fontsize=8.5, ha='center', va='center', color=INK, bbox=dict(boxstyle='round,pad=.15', fc='#ffffffcc', ec='none'))
    for t, xy, at in (('0.42 mm', (65.4, 24.2), (66.3, 17.4)), ('0.45 mm', (67.0, 27.52), (64.6, 30.6)), ('1.5 mm', (72.6, 19.2), (74.8, 15.4))):
        ax.annotate(t, xy, at, fontsize=8.5, color=INK, ha='center', va='center', arrowprops=dict(arrowstyle='-', color=SERIES[1], lw=1.3, shrinkB=2), bbox=dict(boxstyle='round,pad=.15', fc='#ffffffcc', ec='none'))
    ax.set_title('RK-PWR, phase A on F.Cu, rms current density at 300 W and 9.5 V', loc='left', fontsize=10.5)
    fig.colorbar(im, ax=ax, shrink=.7, label='A per mm² of copper', pad=.02, extend='max').outline.set_visible(False)
    fig.savefig(os.path.join(fig_dir, 'pi_rk-pwr_phase_a.png'), dpi=130, facecolor=SURF, bbox_inches='tight'); plt.close(fig)
    # 4 temperature rise
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    for a, n in zip(ax, ('rk-pwr', 'rk-car')):
        t = np.load(os.path.join(CACHE, 'res', n + '-heat.npz'))['t'][0]
        im = a.imshow(t, extent=(0, t.shape[1] / 2, t.shape[0] / 2, 0), cmap=cm, vmin=0, vmax=12); a.set_xlabel('mm'); a.tick_params(length=0)
        i, j = np.unravel_index(t.argmax(), t.shape); a.plot(j / 2 + .25, i / 2 + .25, 'o', ms=7, mfc='none', mec=SERIES[1], mew=1.6)
        a.text(j / 2 + 3, i / 2 - 3, f'{t.max():.1f} K', fontsize=9, color='#ffffff' if t.max() > 6 else INK); a.set_title(f'{n.upper()}, {json.load(open(os.path.join(CACHE, "res", n + "-heat.json")))["loss_w"]:.1f} W in the copper', loc='left', fontsize=9.5)
        for s in a.spines.values():
            s.set_visible(False)
    fig.colorbar(im, ax=ax, shrink=.8, label='K above the air, copper loss only', pad=.02).outline.set_visible(False)
    fig.savefig(os.path.join(fig_dir, 'pi_temperature_rise.png'), dpi=130, facecolor=SURF, bbox_inches='tight'); plt.close(fig)
    # 5 impedance
    f = np.logspace(3, 7, 1500)
    pick = [r for r in RAILS if '440' not in r['name']]
    fig, ax = plt.subplots(1, len(pick), figsize=(12.5, 3.1), sharey=True)
    for a, r in zip(ax, pick):
        a.loglog(f, 1e3 * impedance(r, f), color=SERIES[0], lw=2); t = 1e3 * r['sag'] / r['step']
        a.axhline(t, color=SUB, lw=1, ls=(0, (4, 3))); a.text(1.2e3, t * 1.12, f'target {t:.0f} mΩ', fontsize=8, color=SUB); a.set_title(r['name'], loc='left', fontsize=9); a.set_xlabel('Hz')
        a.grid(True, which='major', color=GRID, lw=.6); a.set_axisbelow(True); a.tick_params(which='both', length=0); a.set_ylim(1, 1000); a.set_xlim(1e3, 1e7)
        for s in a.spines.values():
            s.set_visible(False)
    ax[0].set_ylabel('impedance at the load, mΩ'); fig.tight_layout()
    fig.savefig(os.path.join(fig_dir, 'pi_impedance.png'), dpi=130, facecolor=SURF, bbox_inches='tight'); plt.close(fig)


# ---------------------------------------------------------------- tables for power_integrity.md
def do_report():
    res = lambda n: json.load(open(os.path.join(CACHE, 'res', n + '.json')))
    blocks = {}
    for n in ('rk-pwr', 'rk-car', 'rk-cam4', 'rk-net'):
        t = ['| Path | A | Worst drop, mV | Part of the rail | Loss, W | Most loaded copper | Alone in free air (IPC-2221), K | Busiest via | Middle of the barrel, K |', '|---|---|---|---|---|---|---|---|---|']
        for c in cases(n):
            s = res(key(n, c['title'])); h, v = s['hot'], s['via']
            worst = max(s['drops_mv'], key=s['drops_mv'].get); d = s['drops_mv'][worst]
            t.append(f"| {s['title']}{' (1 ms or limit case)' if s['peak'] else ''} | {s['amps']:.1f} | {d:.1f} at {worst} | {d / 10 / s['volt']:.2f} % | {s['loss_w']:.3f} | "
                     + (f"{h['a_per_mm2']:.0f} A/mm², {h['layer']} ({h['x']:.0f}, {h['y']:.0f}), neck {h['neck_mm']:.1f} mm with {h['neck_a']:.1f} A | {'not valid for 1 ms' if s['peak'] else format(h['ipc_rise'], '.0f')} | " if h else '- | - | ')
                     + (f"{v['amps']:.2f} A, {v['drill']:.2f} mm ({v['x']:.0f}, {v['y']:.0f}) | {v['barrel_rise']:.1f} |" if v and v['amps'] > .02 else 'no via in the path | - |'))
        blocks[n] = '\n'.join(t)
        p = ['| Path | Connector | Pins | Mean, A | Highest | Lowest |', '|---|---|---|---|---|---|']
        for c in cases(n):
            s = res(key(n, c['title']))
            for k, q in s['pins'].items():
                p.append(f"| {s['title']} | {k} | {q['pins']} | {q['mean']:.3f} | {q['most'][1]:.3f} A in {q['most'][0]} | {q['least'][1]:.3f} A in {q['least'][0]} |")
        if len(p) > 2:
            blocks[n + '-pins'] = '\n'.join(p)
    blocks['heat'] = '\n'.join(['| Board | Copper loss, W | Mean rise, K | Highest rise, K | Where |', '|---|---|---|---|---|'] + [f"| {h['board']} | {h['loss_w']:.2f} | {h['mean_rise']:.1f} | {h['max_rise']:.1f} | {h['layer']} ({h['x']:.0f}, {h['y']:.0f}) |" for h in (res(n + '-heat') for n in ('rk-pwr', 'rk-car', 'rk-cam4', 'rk-net'))])
    blocks['check'] = '\n'.join(['| Case | This solver | Expected | Difference | Limit |', '|---|---|---|---|---|'] + [f"| {c['case']} | {c['solver']:.3f} {c['unit']} | {c['expected']:.3f} {c['unit']} | {c['error_pct']:+.1f} % | {c['limit_pct']:.1f} % |" for c in res('check')])
    blocks['sense'] = '\n'.join(['| Shunt | Reads | A | Shunt voltage, mV | Added by copper, mV | Reads too high by |', '|---|---|---|---|---|---|'] + [f"| {c['board']} {c['shunt']} | {c['use']} | {c['amps']:.1f} | {c['shunt_mv']:.1f} | {c['tap_error_mv']:+.3f} | {c['error_pct']:+.1f} % |" for c in res('sense')])
    blocks['decoupling'] = '\n'.join(['| Rail | Step | Allowed dip | Target | Capacitance left | Highest impedance below 1 MHz | Same, half the capacitance left | Same, a third of the bandwidth |', '|---|---|---|---|---|---|---|---|'] + [f"| {c['rail']} | {c['step_a']:.2f} A ({c['why']}) | {c['sag_mv']:.0f} mV | {c['target_mohm']:.0f} mΩ | {c['farad_uf']:.0f} µF | {c['peak_mohm']:.1f} mΩ at {c['at_khz']:.0f} kHz | {c['half_caps_mohm']:.1f} mΩ | {c['third_bandwidth_mohm']:.1f} mΩ{' (over)' if c['third_bandwidth_mohm'] > c['target_mohm'] else ''} |" for c in res('decoupling')])
    blocks['spice'] = '\n'.join(['| Script | Values compared | Largest difference | Built-in checks | Time, s |', '|---|---|---|---|---|'] + [f"| {c['board']}/{c['script']} | {c['values']} | {c['largest_difference_pct']:.3f} % | {str(c['checks_ok']) + ' pass, ' + str(c['checks_failed']) + ' fail' if c['checks_ok'] + c['checks_failed'] else 'none in the script'} | {c['seconds']} |" for n in ('rk-pwr', 'rk-car') for c in res('spice-' + n)])
    p, t = json.load(open(os.path.join(CACHE, 'spice', 'rk-pwr', 'sim', 'results.json'))), []
    for k, c in p.items():
        if 'vprot_max' in c:
            t.append(f"| {c['title']} | VPROT {c['vprot_max']:.1f} V, Q1 and Q2 {c['fet_vds_max']:.0f} V and {c['fet_peak_w']:.0f} W for {c['fet_linear_ms']:.1f} ms | below 40 V, 120 V and {c['fet_soa_w']:.0f} W | {'bus rides through' if c['main_bus_rides_through'] else format(c['converters_off_ms'], '.0f') + ' ms without the bus, as designed'} |")
        elif 'dip' in c:
            t.append(f"| Step 4.7 to 11 A, {c['title']} | bus {c['before']:.2f} V, dip {1e3 * c['dip']:.0f} mV, highest {max(c['peak_after_release'], c['startup_max']):.2f} V, phases {1e3 * c['share_error_step_a']:.0f} mA apart | dip below 4 %, below 24.08 V, below 300 mA | holds |")
        elif 'stable_up_to_uh' in c:
            t.append(f"| Loop of the battery cable, {c['title']} | stable up to {c['stable_up_to_uh']} µH, swings from {c['swings_from_uh']} µH | 4 µH at 300 W | see PWR-1 in the audit |")
        elif 'rides_from_v' in c and 'before the review' not in c['title']:
            g = next(x for x in c['rows'] if x['battery_v'] == c['rides_from_v'])
            t.append(f"| 1 ms peak, {c['title']} | bus {g['bus_min']:.1f} to {g['bus_max']:.2f} V, converter input {g['vin_min']:.1f} V | from 12 V or lower | rides through from {c['rides_from_v']} V battery |")
    blocks['spice-pwr'] = '\n'.join(['| Case | Result | Limit in the script | Outcome |', '|---|---|---|---|'] + t)
    q, t = json.load(open(os.path.join(CACHE, 'spice', 'rk-car', 'sim', 'peak-load.json'))), []
    for c in q['peak_load']:
        if c['added_capacitors'] and 'ECO-03' in c['r41']:
            t.append(f"| {c['module']}, {c['base_w']} to {c['peak_w']} W for 1 ms, U11 limit {c['average_limit_a']:.1f} A, 3 x 1 mF at {100 * c['capacitance_tolerance']:.0f} % | lowest {c['min_v']:.2f} V, inductor {c['peak_inductor_a']:.1f} A | 14.31 V | {'holds' if c['power_good_holds'] else 'power good falls for ' + str(c['time_below_pgood_us']) + ' µs'} |")
    c = [x for x in json.load(open(os.path.join(CACHE, 'spice', 'rk-car', 'sim', 'start-chain.json')))['press'] if x['parts'] == 'released']
    t.append(f"| Automatic start after a gap of 0 to 30 s | press of {min(x['press_low_ms'] for x in c)} to {max(x['press_high_ms'] for x in c)} ms, released after at most {max(x['longest_until_released_ms'] for x in c)} ms | longer than 60 ms, shorter than 4800 ms | {'starts in every corner' if all(x['start_guaranteed'] for x in c) else 'does not start in every corner'} |")
    blocks['spice-car'] = '\n'.join(['| Case | Result | Limit | Outcome |', '|---|---|---|---|'] + t)
    c = res('spice-copper'); lo = lambda n, m: min((x['battery_v'] for x in c if x['case'] == n and x['model'] == m and all(y['rides_through'] for y in c if y['case'] == n and y['model'] == m and y['battery_v'] >= x['battery_v'])))
    blocks['spice-copper'] = '\n'.join(['| Case | Lowest battery voltage, as stored | With the copper of the board |', '|---|---|---|'] + [f"| {n} | {lo(n, 'as stored')} V | {lo(n, 'with board copper')} V |" for n in dict.fromkeys(x['case'] for x in c)])
    blocks['sweep'] = '\n'.join(['| Change | Drop, mV | Busiest pin of J1 | Busiest via | Middle of the barrel, K |', '|---|---|---|---|---|'] + [f"| {c['case'].replace('mOhm', 'mΩ').replace(' um ', ' µm ')} | {c['drop_mv']:.1f} | {c['pin']}, {c['pin_a']:.2f} A | {c['via_a']:.2f} A at ({c['via_at'][0]:.0f}, {c['via_at'][1]:.0f}) | {c['barrel_rise']:.1f} |" for c in res('sweep')])
    f = os.path.join(HERE, 'power_integrity.md')
    s = open(f, encoding='utf-8').read()
    for k, v in blocks.items():
        s = re.sub(rf'(<!-- {k} -->\n).*?(<!-- end {k} -->)', lambda m: m[1] + v + '\n' + m[2], s, flags=re.S)
    open(f, 'w', encoding='utf-8').write(s)


if __name__ == '__main__':
    a = sys.argv[1:]
    todo = {'--sense': do_sense, '--sweep': do_sweep, '--check': do_check, '--decoupling': do_decoupling, '--spice-copper': do_spice_copper, '--figures': do_figures, '--report': do_report}
    if a[:1] == ['--extract']:
        extract(a[1])
    elif a[:1] == ['--run']:
        do_run(a[1], ' '.join(a[2:]))
    elif a[:1] == ['--heat']:
        do_heat(a[1])
    elif a[:1] == ['--spice']:
        os.makedirs(os.path.join(CACHE, 'res'), exist_ok=True)
        do_spice(a[1])
    elif a[:1] and a[0] in todo:
        os.makedirs(os.path.join(CACHE, 'res'), exist_ok=True)
        todo[a[0]]()
    else:
        print(__doc__)
