"""Wind loads, foot loads, beam finite element model, mast, bolts, vibration, shock and tether of the RK1 kit."""
import csv
import math

import numpy as np
from scipy.optimize import brentq
from scipy.signal import lfilter
from scipy.sparse import csc_matrix, diags
from scipy.sparse.linalg import eigsh, spsolve

import common as c
from common import G, plt

spec = c.load_spec()
L, EN, F, M, ENV, XB = spec['loads'], spec['enclosure'], spec['enclosure']['frame'], spec['mass'], spec['envelope'], spec['crossbars']

# ---------------------------------------------------------------- assumptions
RHO_AIR = 1.225
V_ROOF = 1.20                          # local speed over the roof divided by road speed
CD, CL = 0.80, 0.40                    # on frontal area and on plan area; no CFD or wind tunnel exists
E_AL, NU, RHO_AL = 69e9, 0.33, 2700.0
FY = {'6061-T6 parent': 240e6, '6061-T6 weld zone': 115e6}       # EN 1999-1-1 class values, from memory. The CAD joins the frame with bolted plates, so parent metal governs
Q_FACTOR = 10.0
WALL_MAST = 4.0                        # mm
# Values marked CAD were read from mechanical/cad/params.py and frame.py on 2026-12-23.
Z_FOOT = 0.150                         # m, top of the bridge plate that carries the mast over the fin duct (CAD; the spec has 0.094)
BRIDGE = dict(t=10.0, x=200.0, y=400.0, post_x=78.0, post_y=181.0, foot_r=70.0)        # mm, plate, posts, clamped mast flange (CAD, plate size estimated)
CROSS_X, BEAM_X, BOX_Y = (0.188, -0.204), 0.447, 0.130                                 # m, cross members, folded end beams, box brackets (CAD)
BAR_I = 4.0e-8                         # m4, aluminium wing bar about 80 x 30 mm
BAR_SPAN = 1.00                        # m between the rack feet
K_RACK = 1.0e6                         # N/m, each rack foot with the roof edge
FEET_Y = F['longeron_y'] / 1e3
TORQUE, K_NUT, MU = 6.0, 0.20, 0.20    # Nm, nut factor, friction foot to bar
BOLT_AS = 36.6e-6                      # m2, M8
LIP = dict(t=2.0, arm=3.0, width=30.0) # mm, crossbar T-slot lip and bolt head length
MASS_PARTS = {                          # kg, from spec geometry and part data; the last line closes the gap to the total
    'compute box shell': 3.1, 'heat sink': 2.25, 'module, boards, wiring in the box': 1.9, 'two fans': 0.35,
    'mast with lidar plate': 1.7, 'lidar': 0.58, 'skin': 5.0, 'radars, cameras, antennas': 1.9}


def read_mass():
    """Total mass from mechanical/mass.csv when it exists."""
    p = c.ROOT / 'mechanical' / 'mass.csv'
    if not p.exists():
        return float(M['target_kg']), 'mass target in spec.yaml, mechanical/mass.csv did not exist'
    tot, total_row = 0.0, None
    with open(p, newline='') as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        low = {str(k).strip().lower(): v for k, v in r.items() if k}
        name = ' '.join(str(v) for v in list(low.values())[:2]).lower()
        val = None
        for k in ('total_kg', 'mass_total_kg', 'total_mass_kg'):
            if low.get(k) not in (None, ''):
                val = float(low[k])
        if val is None:
            for k in ('mass_kg', 'kg', 'mass'):
                if low.get(k) not in (None, ''):
                    q = low.get('qty') or low.get('quantity') or 1
                    val = float(low[k]) * float(q)
                    break
        if val is None:
            continue
        if 'total' in name:
            total_row = val
        else:
            tot += val
    return (total_row or tot), 'mechanical/mass.csv'


MASS_EST, MASS_SRC = read_mass()
MASS_DES = float(M['limit_kg'])


# ---------------------------------------------------------------- sections and frame elements
def box_section(b, h, t):
    """Rectangular tube, h vertical, mm in, SI out."""
    A = b * h - (b - 2 * t) * (h - 2 * t)
    Iy = (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12          # bending in the vertical plane
    Iz = (h * b ** 3 - (h - 2 * t) * (b - 2 * t) ** 3) / 12
    am = (b - t) * (h - t)
    J = 4 * am ** 2 * t / (2 * (b + h - 2 * t))
    return dict(A=A * 1e-6, Iy=Iy * 1e-12, Iz=Iz * 1e-12, J=J * 1e-12, Zy=Iy / (h / 2) * 1e-9, Zz=Iz / (b / 2) * 1e-9)


def tube(d, t):
    di = d - 2 * t
    I = math.pi * (d ** 4 - di ** 4) / 64
    return dict(A=math.pi * (d ** 2 - di ** 2) / 4e6, Iy=I * 1e-12, Iz=I * 1e-12, J=2 * I * 1e-12, Zy=I / (d / 2) * 1e-9, Zz=I / (d / 2) * 1e-9)


class Frame:
    """Small 3D beam model, 6 degrees of freedom per node."""

    def __init__(s):
        s.x, s.el, s.m, s.spr, s.fix = [], [], {}, [], set()

    def node(s, x, y, z):
        for i, p in enumerate(s.x):
            if max(abs(p[0] - x), abs(p[1] - y), abs(p[2] - z)) < 1e-6:
                return i
        s.x.append((x, y, z))
        return len(s.x) - 1

    def line(s, a, b, sec, n=1, rho=RHO_AL, E=E_AL, extra=0.0, tag=''):
        a, b = np.array(a, float), np.array(b, float)
        ids = [s.node(*(a + (b - a) * k / n)) for k in range(n + 1)]
        for i, j in zip(ids[:-1], ids[1:]):
            s.el.append((i, j, sec, rho, E, extra, tag))
        return ids

    def path(s, pts, sec, **kw):
        for a, b in zip(pts[:-1], pts[1:]):
            s.line(a, b, sec, **kw)

    def mass(s, i, m, inertia=(0, 0, 0)):
        v = s.m.setdefault(i, np.zeros(6))
        v[:3] += m
        v[3:] += inertia

    @staticmethod
    def ke(sec, E, le):
        A, Iy, Iz, J = sec['A'], sec['Iy'], sec['Iz'], sec['J']
        Gm = E / 2 / (1 + NU)
        k = np.zeros((12, 12))
        a = E * A / le
        t = Gm * J / le
        for p, q, v in ((0, 6, a), (3, 9, t)):
            k[p, p] = k[q, q] = v
            k[p, q] = k[q, p] = -v
        for (v1, r1, v2, r2, I, sg) in ((1, 5, 7, 11, Iz, 1), (2, 4, 8, 10, Iy, -1)):
            e = E * I / le ** 3
            idx = [v1, r1, v2, r2]
            kb = e * np.array([[12, 6 * le * sg, -12, 6 * le * sg], [6 * le * sg, 4 * le ** 2, -6 * le * sg, 2 * le ** 2],
                               [-12, -6 * le * sg, 12, -6 * le * sg], [6 * le * sg, 2 * le ** 2, -6 * le * sg, 4 * le ** 2]])
            k[np.ix_(idx, idx)] += kb
        return k

    def rot(s, i, j):
        d = np.subtract(s.x[j], s.x[i])
        le = np.linalg.norm(d)
        ex = d / le
        up = np.array([0, 0, 1.0]) if abs(ex[2]) < .99 else np.array([1.0, 0, 0])
        ey = np.cross(up, ex)
        ey /= np.linalg.norm(ey)
        return np.array([ex, ey, np.cross(ex, ey)]), le

    def assemble(s):
        n = 6 * len(s.x)
        K, Mm = np.zeros((n, n)), np.zeros(n)
        for i, j, sec, rho, E, extra, _ in s.el:
            R, le = s.rot(i, j)
            T = np.kron(np.eye(4), R)
            k = T.T @ s.ke(sec, E, le) @ T
            d = np.r_[6 * i:6 * i + 6, 6 * j:6 * j + 6]
            K[np.ix_(d, d)] += k
            me = (rho * sec['A'] + extra) * le / 2
            for q in (i, j):
                Mm[6 * q:6 * q + 3] += me
                Mm[6 * q + 3:6 * q + 6] += me * le ** 2 / 12 + 1e-9
        for i, m in s.m.items():
            Mm[6 * i:6 * i + 6] += m
        for i, dof, k in s.spr:
            K[6 * i + dof, 6 * i + dof] += k
        for i, j, dof, k in getattr(s, 'link', []):
            a, b = 6 * i + dof, 6 * j + dof
            K[a, a] += k
            K[b, b] += k
            K[a, b] -= k
            K[b, a] -= k
        s.K, s.Mm = K, np.maximum(Mm, 1e-7)
        s.free = np.array([d for d in range(n) if d not in s.fix])
        return s

    def modes(s, n=6):
        f = s.free
        w, v = eigsh(csc_matrix(s.K[np.ix_(f, f)]), k=n, M=diags(s.Mm[f]).tocsc(), sigma=0.0, v0=np.ones(len(f)))
        o = np.argsort(w)
        w, v = w[o], v[:, o]
        full = np.zeros((len(s.Mm), n))
        full[f] = v
        return np.sqrt(np.maximum(w, 0)) / 2 / math.pi, full

    def static(s, acc=(0, 0, 0), loads=()):
        """Displacements for an acceleration field (m/s2) and nodal loads."""
        p = np.zeros(len(s.Mm))
        for d in range(3):
            p[d::6] += s.Mm[d::6] * acc[d]
        for i, vec in loads:
            p[6 * i:6 * i + 3] += vec
        u = np.zeros_like(p)
        u[s.free] = spsolve(csc_matrix(s.K[np.ix_(s.free, s.free)]), p[s.free])
        return u, s.K @ u - p

    def stress(s, u, tag):
        """Largest normal stress in elements with a tag."""
        best = 0.0
        for i, j, sec, rho, E, extra, t in s.el:
            if t != tag:
                continue
            R, le = s.rot(i, j)
            T = np.kron(np.eye(4), R)
            q = s.ke(sec, E, le) @ T @ u[np.r_[6 * i:6 * i + 6, 6 * j:6 * j + 6]]
            for o in (0, 6):
                best = max(best, abs(q[o]) / sec['A'] + abs(q[o + 4]) / sec['Zy'] + abs(q[o + 5]) / sec['Zz'])
        return best


def bridge_stiffness(t=BRIDGE['t'], rib=None, h=.0195):
    """Tilt stiffness of the mast foot on the bridge plate: grillage on four posts. Returns Nm/rad about x and about y."""
    fr = Frame()
    T_, lx, ly = t / 1e3, BRIDGE['x'] / 1e3, BRIDGE['y'] / 1e3
    xs = np.linspace(-lx / 2, lx / 2, 2 * round(lx / 2 / h) + 1)
    ys = np.linspace(-ly / 2, ly / 2, 2 * round(ly / 2 / h) + 1)
    dx, dy = xs[1] - xs[0], ys[1] - ys[0]

    def strip(w):
        I = w * T_ ** 3 / 12 / (1 - NU ** 2)
        return dict(A=w * T_, Iy=I, Iz=w ** 3 * T_ / 12, J=w * T_ ** 3 / 6, Zy=1, Zz=1)
    ids = {}
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            fr.x.append((x, y, 0.0))
            ids[i, j] = len(fr.x) - 1
    near = lambda v, a: int(np.argmin(np.abs(v - a)))
    px, py = BRIDGE['post_x'] / 1e3, BRIDGE['post_y'] / 1e3
    for (i, j), n in ids.items():
        if i + 1 < len(xs):
            fr.el.append((n, ids[i + 1, j], strip(dy if 0 < j < len(ys) - 1 else dy / 2), RHO_AL, E_AL, 0.0, 'p'))
        if j + 1 < len(ys):
            fr.el.append((n, ids[i, j + 1], strip(dx if 0 < i < len(xs) - 1 else dx / 2), RHO_AL, E_AL, 0.0, 'p'))
            if rib and i in (near(xs, px), near(xs, -px)):
                b, hh = rib[0] / 1e3, rib[1] / 1e3
                I = b * hh ** 3 / 12 + .6 * b * hh * ((hh + T_) / 2) ** 2
                fr.el.append((n, ids[i, j + 1], dict(A=b * hh, Iy=I, Iz=hh * b ** 3 / 12, J=hh * b ** 3 / 3, Zy=1, Zz=1), RHO_AL, E_AL, 0.0, 'p'))
    c0 = ids[near(xs, 0), near(ys, 0)]
    for (i, j), n in ids.items():
        if n != c0 and math.hypot(xs[i], ys[j]) <= BRIDGE['foot_r'] / 1e3:
            fr.el.append((c0, n, RIGID, 0.0, E_AL, 0.0, 'rigid'))
    for sx in (1, -1):
        for sy in (1, -1):
            n = ids[near(xs, sx * px), near(ys, sy * py)]
            fr.fix |= {6 * n + d for d in range(3)}
    fr.assemble()
    out = []
    for d in (3, 4):
        p = np.zeros(len(fr.Mm))
        p[6 * c0 + d] = 1.0
        u = np.zeros_like(p)
        u[fr.free] = spsolve(csc_matrix(fr.K[np.ix_(fr.free, fr.free)]), p[fr.free])
        out.append(float(1 / u[6 * c0 + d]))
    return out


RIGID = dict(A=1e-2, Iy=1e-5, Iz=1e-5, J=1e-5, Zy=1, Zz=1)
Z_FR = 0.032                                        # frame centre line above the bars (CAD)
BOXC = np.array(EN['compute_box']['centre']) / 1e3
HL = F['longeron_length'] / 2e3
CROSS = [-BEAM_X, CROSS_X[1], CROSS_X[0], BEAM_X]
END_BEAM = dict(A=3.3e-4, Iy=9.0e-8, Iz=1.2e-7, J=6.8e-10, Zy=3.0e-6, Zz=4.0e-6)        # folded 2.5 mm 5052 sheet, open section, hand estimate
ZM0, ZM1 = Z_FOOT, EN['mast']['height_z'][1] / 1e3
D0, D1 = EN['mast']['base_diameter'], EN['mast']['top_diameter']
LID = spec['sensors']['lidar']['units'][0]


K_BRIDGE = bridge_stiffness()
K_RIB = bridge_stiffness(rib=(8, 20))
K_PLATE = K_BRIDGE


def add_mast(fr, base_xyz, k_plate):
    """Mast on a tilt spring, lidar on top. Returns the ids of foot and lidar."""
    x, y, z = base_xyz
    a = fr.node(x, y, z)
    fr.x.append((x, y, z + 1e-9))
    b = len(fr.x) - 1
    fr.link = getattr(fr, 'link', [])
    for d in range(3):
        fr.link.append((a, b, d, 1e9))
    kx, ky = k_plate if isinstance(k_plate, (list, tuple)) else (k_plate, k_plate)
    for d, k in ((3, kx), (4, ky), (5, 1e6)):
        fr.link.append((a, b, d, k))
    zs = np.linspace(z, ZM1, 7)
    ids = [b]
    for k in range(6):
        d = D0 + (D1 - D0) * (k + .5) / 6
        fr.x.append((x, y, zs[k + 1]))
        ids.append(len(fr.x) - 1)
        fr.el.append((ids[-2], ids[-1], tube(d, WALL_MAST), RHO_AL, E_AL, 0.0, 'mast'))
    top = ids[-1]
    fr.mass(top, 0.45, (4e-4, 4e-4, 8e-4))                                # top plate and RK-NAV
    fr.x.append((x, y, LID['pos'][2] / 1e3))
    li = len(fr.x) - 1
    fr.el.append((top, li, RIGID, 0.0, E_AL, 0.0, 'rigid'))
    r, h = LID['body']['diameter'] / 2e3, LID['body']['height'] / 1e3
    it = LID['mass_kg'] * (3 * r * r + h * h) / 12
    fr.mass(li, LID['mass_kg'], (it, it, LID['mass_kg'] * r * r / 2))
    return a, li


def kit(total=MASS_DES, spread=XB['spread_nominal'], sec=None, bars=None, k_plate=K_PLATE):
    """Frame, box, mast and masses. bars=None: rigid crossbars; else second moment of area of the bar."""
    sec = sec or box_section(40, 40, 3)
    fr = Frame()
    foot_x = [-spread / 2e3, spread / 2e3]
    xs = sorted(set([-HL, HL] + CROSS + foot_x))
    for y in (-FEET_Y, FEET_Y):
        for a, b in zip(xs[:-1], xs[1:]):
            fr.line((a, y, Z_FR), (b, y, Z_FR), sec, n=max(1, round((b - a) / .06)), tag='frame')
    ym = BOX_Y
    for x in CROSS:
        end = abs(x) == BEAM_X
        for a, b in ((-FEET_Y, -ym), (-ym, ym), (ym, FEET_Y)):
            fr.line((x, a, Z_FR), (x, b, Z_FR), END_BEAM if end else sec, n=3, tag='end beam' if end else 'frame')
    frame_kg = sum(rho * e['A'] * fr.rot(i, j)[1] for i, j, e, rho, *_ in fr.el)
    bz = (EN['compute_box']['position_z_bottom'] + EN['compute_box']['outer'][2] / 2) / 1e3
    cb = fr.node(BOXC[0], BOXC[1], bz)
    for x in CROSS[1:3]:
        for y in (-ym, ym):
            fr.line((x, y, Z_FR), (BOXC[0], BOXC[1], bz), RIGID, rho=0.0)
    mast_foot = fr.node(0, 0, ZM0)
    fr.line((BOXC[0], BOXC[1], bz), (0, 0, ZM0), RIGID, rho=0.0)
    n_before = sum(v[0] for v in fr.m.values())
    _, lid = add_mast(fr, (0, 0, ZM0), k_plate)
    mast_kg = sum(rho * e['A'] * np.linalg.norm(np.subtract(fr.x[j], fr.x[i])) for i, j, e, rho, _, _, t in fr.el if t == 'mast') + .45 + LID['mass_kg']
    p = MASS_PARTS
    box_kg = p['compute box shell'] + p['heat sink'] + p['module, boards, wiring in the box'] + p['two fans']
    a, b, h = (v / 1e3 for v in EN['compute_box']['outer'])
    rest = total - frame_kg - mast_kg - box_kg                             # skin, sensors, brackets, cables on the outer frame
    fr.mass(cb, box_kg, (box_kg * (b * b + h * h) / 12, box_kg * (a * a + h * h) / 12, box_kg * (a * a + b * b) / 12))
    outer = [i for i, q in enumerate(fr.x) if abs(q[2] - Z_FR) < 1e-9 and (abs(abs(q[1]) - FEET_Y) < 1e-6 or abs(abs(q[0]) - BEAM_X) < 1e-6)]
    for i in outer:
        fr.mass(i, rest / len(outer))
    fr.feet = []
    for x in foot_x:
        for y in (-FEET_Y, FEET_Y):
            i = fr.node(x, y, Z_FR)
            fr.feet.append(i)
    if bars is None:
        for i in fr.feet:
            fr.fix |= {6 * i, 6 * i + 1, 6 * i + 2}
    else:
        bsec = dict(A=4.4e-4, Iy=bars, Iz=bars * 5, J=bars * 1.5, Zy=bars / .015, Zz=1)
        for x in foot_x:
            pts = [-BAR_SPAN / 2, -FEET_Y, FEET_Y, BAR_SPAN / 2]
            ids = []
            for a_, b_, n in zip(pts[:-1], pts[1:], (2, 6, 2)):
                ids += fr.line((x, a_, -.015), (x, b_, -.015), bsec, n=n, tag='bar')
            for y in (-FEET_Y, FEET_Y):
                fr.line((x, y, -.015), (x, y, Z_FR), RIGID, rho=0.0)
            for i in (ids[0], ids[-1]):
                fr.spr.append((i, 2, K_RACK))
                fr.fix |= {6 * i, 6 * i + 1, 6 * i + 5}
    fr.info = dict(frame_kg=frame_kg, box_kg=box_kg, mast_and_lidar_kg=mast_kg, distributed_kg=rest)
    fr.lid = lid
    fr.assemble()
    m = fr.Mm[0::6]
    fr.total = m.sum()
    fr.cg = [float((m * np.array([q[k] for q in fr.x])).sum() / m.sum()) for k in range(3)]
    return fr


def kinds(fr, f, v):
    """Describe each mode by the part that moves and by its direction."""
    out = []
    for k in range(len(f)):
        u = v[:, k]
        e = [float((fr.Mm[d::6] * u[d::6] ** 2).sum()) for d in range(3)]
        lid = float(np.abs(u[6 * fr.lid:6 * fr.lid + 3]).max() / np.abs(u.reshape(-1, 6)[:, :3]).max())
        out.append(dict(hz=float(f[k]), direction='xyz'[int(np.argmax(e))], mast_share=lid))
    return out


# ---------------------------------------------------------------- wind
def wind(kmh):
    q = .5 * RHO_AIR * (kmh / 3.6 * V_ROOF) ** 2
    body = ENV['width_y'] * (ENV['body_height'] - ENV['skin_bottom_z']) / 1e6
    upper = (D0 + D1) / 2e3 * (EN['mast']['height_z'][1] - ENV['body_height']) / 1e3 + LID['body']['diameter'] * LID['body']['height'] / 1e6
    plan = ENV['length_x'] * ENV['width_y'] / 1e6
    z = (body * (ENV['body_height'] + ENV['skin_bottom_z']) / 2e3 + upper * .27) / (body + upper)
    return dict(q_pa=q, frontal_m2=body + upper, plan_m2=plan, drag_n=CD * q * (body + upper), lift_n=CL * q * plan, height_m=z,
                power_kw=CD * q * (body + upper) * kmh / 3.6 / 1e3)


V1, V2 = L['speed_limit_kmh'], L['speed_ultimate_kmh']
W1, W2 = wind(V1), wind(V2)
k0 = kit()
cg = k0.cg
F_PRE = TORQUE / (K_NUT * 8e-3)


def feet(ax, ay, w, spread, m=MASS_DES, down=1.0):
    """Vertical force on each foot (up positive on the kit) and slip check. ax, ay: inertia force in g on the kit."""
    s, b = spread / 1e3, 2 * FEET_Y
    fx, fy = m * G * ax - (w['drag_n'] if w else 0), m * G * ay
    fz = -m * G * down + (w['lift_n'] if w else 0)
    my = m * G * ax * cg[2] - (w['drag_n'] * w['height_m'] if w else 0)     # tips forward when positive
    mx = m * G * ay * cg[2]
    out = {}
    for ix, x in ((1, s / 2), (-1, -s / 2)):
        for iy, y in ((1, b / 2), (-1, -b / 2)):
            share = .25 + ix * (cg[0] / s) / 2
            out[f"{'front' if ix > 0 else 'rear'} {'left' if iy > 0 else 'right'}"] = -fz * share + ix * my / s / 2 + iy * mx / b / 2
    lo, hi = min(out.values()), max(out.values())
    h = math.hypot(fx, fy)
    cap = MU * (8 * F_PRE - fz)
    return dict(foot_n=out, lowest_n=lo, highest_n=hi, uplift_per_bolt_n=max(0, -lo) / 2, horizontal_n=h, slip_capacity_n=cap, slip_safety=cap / h if h else None,
                bolt_force_n=F_PRE + .25 * max(0, -lo) / 2, separation_safety=8 * F_PRE / max(fz, 1) if fz > 0 else None)


sp = XB['spread_min']
cases = {
    f"Braking {L['braking_g']} g": feet(L['braking_g'], 0, None, sp),
    f"Braking {L['braking_g']} g with lift at {V1} km/h": feet(L['braking_g'], 0, {**W1, 'drag_n': 0}, sp),
    f"Acceleration {L['accel_g']} g and wind at {V1} km/h": feet(-L['accel_g'], 0, W1, sp),
    f"Lateral {L['lateral_g']} g and wind at {V1} km/h": feet(0, L['lateral_g'], W1, sp),
    f"Wind at {V2} km/h": feet(0, 0, W2, sp),
    f"Braking and lateral with wind at {V2} km/h": feet(L['braking_g'], L['lateral_g'], {**W2, 'drag_n': 0}, sp),
}

# ---------------------------------------------------------------- frame stiffness and strength
sections = {'40 x 40 x 3 (spec)': box_section(40, 40, 3), '40 x 60 x 3': box_section(40, 60, 3), '40 x 80 x 3': box_section(40, 80, 3)}
modes = {}
for n, sec in sections.items():
    for m in (MASS_EST, MASS_DES):
        for s in (XB['spread_min'], XB['spread_nominal'], XB['spread_max']):
            fr = kit(m, s, sec)
            f, v = fr.modes(4)
            modes[f'{n}, {m:g} kg, spread {s}'] = kinds(fr, f, v)
spread_limit = {}
for n in (list(sections)[0], list(sections)[1]):
    g_ = lambda s_: kit(MASS_DES, s_, sections[n]).modes(1)[0][0] - L['first_mode_min_hz']
    spread_limit[n] = brentq(g_, XB['spread_min'], XB['spread_max'], xtol=1) if g_(XB['spread_max']) < 0 else float(XB['spread_max'])
bar_i = [1.5e-8, 2.5e-8, 4.0e-8, 6.0e-8, 9.0e-8]
assembly = {f'{m:g} kg': [(i * 1e12, float(kit(m, bars=i).modes(1)[0][0])) for i in bar_i] for m in (MASS_EST, MASS_DES)}
asm = {f'{m:g} kg': kinds(fr, *fr.modes(4)) for m in (MASS_EST, MASS_DES) for fr in [kit(m, bars=BAR_I)]}

SPEC_SEC, REC_SEC = '40 x 40 x 3 (spec)', '40 x 60 x 3'


def strength(sec, spread=XB['spread_max']):
    """Largest frame stress in the spec load cases, 30 kg, wide bar spread."""
    fr = kit(MASS_DES, spread, sec)
    out = {}
    nodes = [i for i, q in enumerate(fr.x) if abs(q[2] - Z_FR) < 1e-9]
    for n, acc, w in (('1 g down', (0, 0, -1), None), (f"braking {L['braking_g']} g", (L['braking_g'], 0, -1), None), (f"lateral {L['lateral_g']} g", (0, L['lateral_g'], -1), W1),
                      (f'wind {V2} km/h', (0, 0, -1), W2), ('3 g down', (0, 0, -3), None)):
        loads = [(i, np.array([-w['drag_n'], 0, w['lift_n']]) / len(nodes)) for i in nodes] if w else []
        u, _ = fr.static([a * G for a in acc], loads)
        out[n] = dict(stress_mpa=fr.stress(u, 'frame') / 1e6, sag_mm=float(-u[2::6].min() * 1e3))
    return fr, out


fr0, st = strength(sections[SPEC_SEC])
fr1, st1 = strength(sections[REC_SEC])
sig1g = st['1 g down']['stress_mpa']


# ---------------------------------------------------------------- mast alone on a rigid box
def mast_model(k_plate):
    fr = Frame()
    a, li = add_mast(fr, (0, 0, ZM0), k_plate)
    fr.fix = set(range(6 * a, 6 * a + 6))
    fr.assemble()
    fr.lid = li
    return fr


mast = {}
for n, k in (('10 kNm/rad', 1e4), ('20 kNm/rad', 2e4), ('bridge plate 10 mm', K_BRIDGE), ('bridge plate with two 8 x 20 mm ribs', K_RIB), ('rigid', 1e9)):
    fr = mast_model(k)
    f, _ = fr.modes(1)
    mast[n] = float(f[0])
fm = mast_model(K_PLATE)
mast_kg = fm.Mm[0::6].sum()
drag_up = CD * W2['q_pa'] * (W2['frontal_m2'] - ENV['width_y'] * (ENV['body_height'] - ENV['skin_bottom_z']) / 1e6)
u, _ = fm.static((-L['braking_g'] * G, 0, -G), [(fm.lid, np.array([-drag_up, 0, 0]))])
mast_static = dict(tip_mm=float(abs(u[6 * fm.lid]) * 1e3), tilt_deg=float(abs(math.degrees(u[6 * fm.lid + 4]))), stress_mpa=fm.stress(u, 'mast') / 1e6)

# ---------------------------------------------------------------- random vibration and shock
PSD_F, PSD_A = np.array([10.0, 400.0, 1000.0]), np.array([30.0, 0.2, 0.2])         # ISO 16750-3:2012 Test IV, search excerpt ME-24


def psd(f):
    return np.exp(np.interp(np.log(f), np.log(PSD_F), np.log(PSD_A)))


ff = np.logspace(1, 3, 20001)
rms_check = math.sqrt(np.trapezoid(psd(ff), ff))


def miles(f):
    return math.sqrt(math.pi / 2 * f * Q_FACTOR * float(psd(max(f, 10.0)))) if f >= 10 else 0.0


A_S, T_S = 500.0, 6e-3


def shock(f):
    """Largest absolute acceleration of a damped single mass for the half-sine pulse, ramp-invariant filter (ISO 18431-4 form)."""
    w, z = 2 * math.pi * f, 1 / (2 * Q_FACTOR)
    dt = min(T_S / 200, 1 / f / 100)
    t = np.arange(0, T_S + 1.0 / f, dt)
    a = np.where(t < T_S, A_S * np.sin(math.pi * t / T_S), 0.0)
    wd = w * math.sqrt(1 - z * z)
    A, B = w * dt * z, wd * dt
    e, si, co = math.exp(-A), math.sin(B) / B, math.cos(B)
    num = [1 - e * si, 2 * e * (si - co), e * e - e * si]
    return float(np.abs(lfilter(num, [1, -2 * e * co, e * e], a)).max())


f_frame = next(m['hz'] for m in modes[f"{SPEC_SEC}, {MASS_DES:g} kg, spread {XB['spread_nominal']}"])
f_rec = next(m['hz'] for m in modes[f"{REC_SEC}, {MASS_DES:g} kg, spread {XB['spread_nominal']}"])
f_asm = asm[f'{MASS_DES:g} kg'][0]['hz']
f_mast = mast['bridge plate 10 mm']
dyn = {}
for n, f, sg in (('kit on its crossbars', f_asm, sig1g), ('frame on rigid bars, spec tube', f_frame, sig1g), ('frame on rigid bars, 40 x 60 x 3', f_rec, st1['1 g down']['stress_mpa']),
                 ('mast and lidar', f_mast, None)):
    r, sh = miles(f), shock(f)
    d = dict(hz=f, rms_g=r / G, three_sigma_g=3 * r / G, shock_g=sh / G, displacement_3s_mm=3 * r / (2 * math.pi * f) ** 2 * 1e3)
    if sg:
        fy = FY['6061-T6 parent'] / 1e6
        d.update(stress_3s_mpa=3 * r / G * sg, stress_shock_mpa=sh / G * sg, safety_3s=fy / (3 * r / G * sg), safety_shock=fy / (sh / G * sg),
                 safety_shock_if_welded=FY['6061-T6 weld zone'] / 1e6 / (sh / G * sg), total_force_3s_n=3 * r * MASS_DES, total_force_shock_n=sh * MASS_DES)
    else:
        acc = max(3 * r, sh)
        u, _ = fm.static((acc, 0, 0))
        d.update(stress_mpa=fm.stress(u, 'mast') / 1e6, tip_mm=float(abs(u[6 * fm.lid]) * 1e3), foot_moment_nm=float(acc * (fm.Mm[0::6] * (np.array([q[2] for q in fm.x]) - ZM0)).sum()))
    dyn[n] = d

# ---------------------------------------------------------------- bolts
lip_load = F_PRE / 2
wl = LIP['width'] + 2 * LIP['arm']
lip_mpa = lip_load * LIP['arm'] / (wl * LIP['t'] ** 2 / 6)
bolts = dict(torque_nm=TORQUE, preload_n=F_PRE, bolt_stress_mpa=F_PRE / BOLT_AS / 1e6, slot_lip_stress_mpa=lip_mpa, torque_for_160mpa_in_lip_nm=TORQUE * 160 / lip_mpa, lip=LIP)

# ---------------------------------------------------------------- tether
ROPE = {'4 mm steel rope': dict(k=60e9 * 7.0e-6 / .5, mbl=8.9e3), '6 mm steel rope': dict(k=60e9 * 15.8e-6 / .5, mbl=20e3), '25 mm polyester sling, 0.5 m': dict(k=8e3 / (.06 * .5), mbl=20e3)}
net_up = W1['lift_n'] - MASS_EST * G
f_tear = math.hypot(W1['drag_n'], max(net_up, 0))
slack = np.array([0, 10, 20, 30, 50, 75, 100, 150])
tether = {}
for n, r in ROPE.items():
    pk = [(f_tear + math.sqrt(f_tear ** 2 + 2 * r['k'] * f_tear * s / 1e3)) for s in slack]
    tether[n] = dict(peak_n=dict(zip(map(str, slack), pk)), break_n=r['mbl'], safety_at_20mm=r['mbl'] / pk[2], safety_at_100mm=r['mbl'] / pk[6])

# ---------------------------------------------------------------- crossbars
bars = dict(kit_kg=MASS_DES, rating_kg=XB['min_bar_load_rating_kg'], share_pct=100 * MASS_DES / XB['min_bar_load_rating_kg'],
            worst_down_n=max(x['highest_n'] for x in cases.values()), worst_net_up_160_n=W2['lift_n'] - MASS_DES * G,
            roof_limit_kg={'68 kg roof, rack included': 68 - 8 - MASS_DES, '75 kg roof, rack included': 75 - 8 - MASS_DES}, rack_kg_assumed=8,
            weight_with_two_g_kg=2 * MASS_DES)

# ---------------------------------------------------------------- checks of the beam code against closed formulas
sc = sections[SPEC_SEC]
bm = Frame()
ids = bm.line((0, 0, 0), (.9, 0, 0), sc, n=16, tag='frame')
bm.fix = {6 * ids[0] + d for d in (0, 1, 2, 3)} | {6 * ids[-1] + d for d in (1, 2)}
bm.assemble()
f_fe = float(bm.modes(1)[0][0])
f_th = math.pi / 2 * math.sqrt(E_AL * sc['Iy'] / (RHO_AL * sc['A'] * .9 ** 4))
u, _ = bm.static((0, 0, 0), [(ids[8], np.array([0, 0, -1000.0]))])
checks = dict(beam_mode_fe_hz=f_fe, beam_mode_formula_hz=f_th, beam_sag_fe_mm=float(-u[6 * ids[8] + 2] * 1e3), beam_sag_formula_mm=1000 * .9 ** 3 / 48 / E_AL / sc['Iy'] * 1e3,
              beam_stress_fe_mpa=bm.stress(u, 'frame') / 1e6, beam_stress_formula_mpa=1000 * .9 / 4 / sc['Zy'] / 1e6, kit_model_mass_kg=k0.total, psd_rms_m_s2=rms_check)

out = dict(checks=checks, assumptions=dict(cd=CD, cl=CL, roof_speed_factor=V_ROOF, q_factor=Q_FACTOR, mast_wall_mm=WALL_MAST, mast_foot_z_m=Z_FOOT, bridge=BRIDGE, bar_i_mm4=BAR_I * 1e12, bar_span_m=BAR_SPAN,
                            rack_foot_n_per_m=K_RACK, friction=MU, nut_factor=K_NUT, yield_mpa={k: v / 1e6 for k, v in FY.items()}, mass_parts_kg=MASS_PARTS, cross_members_x_mm=[x * 1e3 for x in CROSS]),
           mass=dict(estimate_kg=MASS_EST, source=MASS_SRC, design_kg=MASS_DES, split=k0.info, cg_mm=[x * 1e3 for x in cg]), wind={str(V1): W1, str(V2): W2}, feet=cases,
           frame_modes=modes, widest_spread_for_first_mode_mm=spread_limit, assembly_mode_vs_bar_i_mm4=assembly, assembly_modes=asm, strength={SPEC_SEC: st, REC_SEC: st1}, sections=sections, mast=dict(first_mode_hz=mast, bridge_nm_per_rad=dict(plain=K_BRIDGE, ribs=K_RIB), mass_kg=mast_kg, static=mast_static, drag_160_n=drag_up),
           psd_rms_check=rms_check, dynamics=dyn, bolts=bolts, tether=dict(force_n=f_tear, ropes=tether), crossbars=bars)
c.write_results('structure', out)

# ---------------------------------------------------------------- figures
fig, axs = plt.subplots(1, 2, figsize=(11, 4.2))
ax = axs[0]
v = np.linspace(0, 170, 100)
ax.plot(v, [wind(x)['lift_n'] for x in v], color=c.BLUE, label='Lift')
ax.plot(v, [wind(x)['drag_n'] for x in v], color=c.ORANGE, label='Drag')
for x in (V1, V2):
    w = wind(x)
    for y, col in ((w['lift_n'], c.BLUE), (w['drag_n'], c.ORANGE)):
        ax.plot(x, y, 'o', color=col, ms=8, mec='white', mew=1.6, zorder=4)
        up = col == c.BLUE or x == V2
        ax.annotate(f'{y:.0f} N', (x, y), xytext=(-8, 9) if up else (4, -13), textcoords='offset points', ha='right' if up else 'left', fontsize=9.5)
c.refline(ax, MASS_EST * G, f'weight at {MASS_EST:.0f} kg, {MASS_EST * G:.0f} N')
ax.set_xlabel('Road speed (km/h)')
ax.set_ylabel('Force (N)')
ax.set_xlim(0, 184)
ax.set_ylim(0, None)
ax.set_title(f'Wind loads, Cd {CD:.1f} and CL {CL:.1f} assumed')
ax.legend(loc='upper left')
ax = axs[1]
ss = np.arange(600, 941, 20)
for n, col in zip(sections, (c.BLUE, c.ORANGE, c.AQUA)):
    y = [kit(MASS_DES, s, sections[n]).modes(1)[0][0] for s in ss]
    ax.plot(ss, y, color=col, label=n.replace('(spec)', 'mm, spec') if 'spec' in n else n + ' mm')
c.refline(ax, L['first_mode_min_hz'], f"{L['first_mode_min_hz']} Hz required")
ax.set_xlabel('Crossbar spread (mm)')
ax.set_ylabel('First mode, 30 kg, rigid bars (Hz)')
ax.set_ylim(0, None)
ax.set_xlim(600, 940)
ax.set_title('Frame stiffness, width x height x wall')
ax.legend(loc='lower left')
c.save(fig, 'structure_wind_modes')


def iso(p, az=math.radians(-58), el=math.radians(24)):
    p = np.asarray(p)
    x = p[:, 0] * math.cos(az) - p[:, 1] * math.sin(az)
    y = p[:, 0] * math.sin(az) + p[:, 1] * math.cos(az)
    return x, p[:, 2] * math.cos(el) + y * math.sin(el)


fig, axs = plt.subplots(1, 2, figsize=(11, 3.9))
for ax, (fr, nm) in zip(axs, ((kit(MASS_DES), 'Rigid crossbars'), (kit(MASS_DES, bars=BAR_I), 'Flexible crossbars'))):
    f, vv = fr.modes(1)
    P = np.array(fr.x)
    d = vv[:, 0].reshape(-1, 6)[:, :3]
    d = d / np.abs(d).max() * .07 * (1 if d[np.abs(d).max(axis=1).argmax()].sum() > 0 else -1)
    for lab, q, col, lw, z in (('at rest', P, c.AXIS, 1.6, 1), ('first mode, enlarged', P + d, c.BLUE, 2.2, 3)):
        first = True
        for i, j, *_, t in fr.el:
            x, y = iso(q[[i, j]])
            ax.plot(x * 1e3, y * 1e3, color=(c.ORANGE if t == 'bar' and col == c.BLUE else col), lw=lw if t != 'rigid' and t != '' else lw * .6, zorder=z,
                    label=(lab if first and t == 'frame' else None))
            if t == 'frame':
                first = False
    x, y = iso((P + d)[fr.feet])
    ax.plot(x * 1e3, y * 1e3, 'o', color=c.INK, ms=6, mec='white', mew=1.4, zorder=5, label='feet')
    if nm.startswith('Flex'):
        ax.plot([], [], color=c.ORANGE, lw=2.2, label='crossbars')
    ax.set_aspect('equal')
    ax.axis('off')
    ax.set_title(f'{nm}: {f[0]:.0f} Hz')
    fig.legend(*axs[1].get_legend_handles_labels(), loc='outside upper left', ncols=4)
c.save(fig, 'structure_mode_shapes')

fig, axs = plt.subplots(1, 2, figsize=(11, 4.3))
fx = np.logspace(1, np.log10(400), 160)
SPOT = {axs[0]: ((6, 12, 'left'), (-6, -13, 'right'), (6, 12, 'left')), axs[1]: ((-10, 5, 'right'), (-10, 5, 'right'), (0, 9, 'center'))}
for ax, fn, yl, tt in ((axs[0], lambda f: 3 * miles(f) / G, '3 sigma response (g)', 'Random vibration, ISO 16750-3 Test IV'), (axs[1], lambda f: shock(f) / G, 'Peak response (g)', 'Shock, 500 m/s², 6 ms half sine')):
    ax.plot(fx, [fn(f) for f in fx], color=c.BLUE)
    for n, f, dx, dy, ha in (('kit on crossbars', f_asm, *SPOT[ax][0]), ('frame', f_frame, *SPOT[ax][1]), ('mast', f_mast, *SPOT[ax][2])):
        ax.plot(f, fn(f), 'o', color=c.ORANGE, ms=9, mec='white', mew=1.6, zorder=4)
        ax.annotate(f'{n}: {fn(f):.0f} g', (f, fn(f)), xytext=(dx, dy), textcoords='offset points', ha=ha, va='center', fontsize=9.5)
    ax.set_xscale('log')
    ax.set_xticks([10, 20, 50, 100, 200, 400], ['10', '20', '50', '100', '200', '400'])
    ax.minorticks_off()
    ax.set_xlabel('Natural frequency (Hz)')
    ax.set_ylabel(yl)
    ax.set_title(tt)
axs[0].set_ylim(0, 26)
axs[1].set_ylim(0, 105)
c.save(fig, 'structure_vibration_shock')

fig, axs = plt.subplots(1, 2, figsize=(11, 4.2))
ax = axs[0]
s = np.linspace(0, 150, 200)
for (n, r), col in zip(ROPE.items(), (c.BLUE, c.ORANGE, c.AQUA)):
    ax.plot(s, [(f_tear + math.sqrt(f_tear ** 2 + 2 * r['k'] * f_tear * x / 1e3)) / 1e3 for x in s], color=col, label=n)
c.refline(ax, 8.9, '8.9 kN, 4 mm rope breaks', where=.655, ha='center')
c.refline(ax, 20, '20 kN, 6 mm rope and sling break', where=.99, ha='right')
ax.set_xlabel('Slack (mm)')
ax.set_ylabel('Peak tether force (kN)')
ax.set_ylim(0, 30)
ax.set_xlim(0, 150)
ax.set_title(f'Tether, all bolts lost at {V1} km/h')
ax.legend(loc='upper left')
ax = axs[1]
for (n, a), col in zip(assembly.items(), (c.BLUE, c.ORANGE)):
    a = np.array(a)
    ax.plot(a[:, 0] / 1e4, a[:, 1], color=col, label=n)
c.refline(ax, L['assembly_mode_min_hz'], f"{L['assembly_mode_min_hz']} Hz required", where=.99, ha='right')
ax.set_xlabel('Second moment of area of one crossbar (10⁴ mm⁴)')
ax.set_ylabel('First mode of the kit on the car (Hz)')
ax.set_ylim(0, None)
ax.set_title('Kit on flexible crossbars')
ax.legend(loc='upper left')
c.save(fig, 'structure_tether_bars')

if __name__ == '__main__':
    print(f'structure: first mode {f_frame:.0f} Hz (spec tube) / {f_rec:.0f} Hz (40 x 60), on crossbars {f_asm:.0f} Hz, mast {f_mast:.0f} Hz, lift {W1["lift_n"]:.0f} N at {V1} km/h')
