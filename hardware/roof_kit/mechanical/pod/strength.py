"""Strength and stiffness estimate of the compact pod on its two rails: wind, driving, potholes, vibration, shock, crash, open lever, tether.

    /opt/avkit/venv/bin/python strength.py          loads, forces, modes; prints tables, writes strength.json (about 15 s)
    /opt/avkit/venv/bin/python strength.py --cad    also measures mass, inertia and silhouettes in pod.py again (about 30 s)

Hand formulas and a small beam model. No finite element model of the housing, no wind tunnel, no test. Method and limits: strength.md.
Units inside: N, m, kg, s. Kit frame: x forward, y left, z up, z = 0 on top of the crossbars.
"""
import ast
import json
import math
import os
import sys
from pathlib import Path

sys.dont_write_bytecode = True
for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS'):          # small matrices: several threads only wait for each other on a busy machine
    os.environ.setdefault(_v, '1')
import numpy as np
import yaml
from scipy.linalg import eigh
from scipy.optimize import brentq
from scipy.signal import lfilter

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SPEC = yaml.safe_load((ROOT / 'spec' / 'spec.yaml').read_text())
L = SPEC['loads']
G = 9.80665

# ---------------------------------------------------------------- geometry, read from pod.py so that both files stay together
_want = {'A', 'B', 'CH', 'Z0', 'ZR', 'LIDAR_Z', 'RAIL', 'ZRAD', 'PAD'}
_ns = dict(math=math)
for _n in ast.parse((HERE / 'pod.py').read_text()).body:
    if isinstance(_n, ast.Assign):
        t = _n.targets[0]
        names = {getattr(e, 'id', None) for e in t.elts} if isinstance(t, ast.Tuple) else {getattr(t, 'id', None)}
        if names & _want:
            exec(compile(ast.Module([_n], []), 'pod.py', 'exec'), _ns)
Z0, LIDAR_Z, RAIL = (_ns[k] for k in ('Z0', 'LIDAR_Z', 'RAIL'))
XH = .197                                    # m, middle of the overlap of body and hook, and of body and lever block (CAD)
YR = RAIL['y'] / 1e3

# Measured in the CAD model on 2026-12-23. "--cad" measures them again and compares.
CAD = dict(pod_kg=13.36, cg=(.0013, .0040, .0783), inertia=(.172, .239, .352), front_m2=.0643, front_z=.104, side_m2=.0671, side_z=.103, plan_m2=.1564,
           upper_m2=.0065, rail_a=404.6, rail_iy=7993., rail_iz=34297., rail_zc=7.22, rails_hooks_levers_kg=2.07)

# ---------------------------------------------------------------- assumptions
M_POD = 17.0            # kg, design mass: 13.4 kg CAD, 0.3 metal lidar support, 1.3 screws, seal, inside cables, pads, 2.0 thicker lid, closer fins and air sheets of cooling.md (estimates)
M_FIX = 1.6             # kg, beyond the bare rails: 8 T-bolts .3, 4 clamp feet .5, 2 hooks .15, 2 levers .4, rear catch and sling .25 (estimate)
RHO, V_ROOF = 1.225, 1.20        # as in analysis/structure.py: air speed over the roof divided by road speed
CD, CL, CS = .80, .40, 1.0       # drag on frontal area, lift on plan area (both from structure.py), side force on side area with the full pressure (24 degrees of yaw). No CFD
CD_FLAT = 1.2           # plan area across the wind: a pod that has come loose and tumbles on its tether
CD_HI, CL_HI = 1.2, .8           # upper guesses for the sensitivity case
GUST = 20.0             # m/s, 72 km/h, head-on or from the side, added to the road speed before the roof factor
X_LIFT = .05            # m, the lift may act this far in front of or behind the middle
E_AL, NU, RHO_AL = 69e9, .33, 2700.
FY = {'6063-T5': 130e6, '6063-T6': 170e6, '6061-T6': 240e6}      # general knowledge, EN 755-2 class values. pod.py says 6063 without a temper
FY_ASA, E_ASA = 45e6, 2.4e9      # ASA sheet at 23 C (modulus: research note ME-57, yield: general knowledge), roughly half at 80 C
BAR_I, BAR_SPAN, K_RACK, BAR_C = 4.0e-8, 1.00, 1.0e6, .015       # crossbar 80 x 30 wing section, rack feet, as in structure.py
BAR_KG = 1.2            # kg/m
K_CORNER = 5e6          # N/m, one hook or lever with its pad (estimate)
Q = 10.0                # resonance gain, as in structure.py
MU = .20                # aluminium on aluminium or on painted bar, wet
UNEQUAL = 1.3           # the four corners never share evenly
LIP = dict(t=2.0, arm=3.0, width=30.0)       # mm, lip of the crossbar slot, as in structure.py
END = .020              # m, rail that must stand past the clamp bolt
RACK_KG = 8.0           # crossbars and feet, as in structure.py
CRASH_G, CRASH_PEAK = 10.0, 1.5  # city crash at 30 km/h, about 10 g on the load (magazine test, search excerpt), times 1.5 for the peak (assumed)


# ---------------------------------------------------------------- sections, mm in, SI out
def tube(b, h, t):
    a = b * h - (b - 2 * t) * (h - 2 * t)
    iy = (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12
    iz = (h * b ** 3 - (h - 2 * t) * (b - 2 * t) ** 3) / 12
    am = (b - t) * (h - t)
    return dict(h=h / 1e3, zc=h / 2e3, A=a * 1e-6, Iy=iy * 1e-12, Iz=iz * 1e-12, J=2 * am ** 2 * t / (b + h - 2 * t) * 1e-12, Zy=iy / (h / 2) * 1e-9, Zz=iz / (b / 2) * 1e-9)


CADRAIL = dict(h=RAIL['h'] / 1e3, zc=CAD['rail_zc'] / 1e3, A=CAD['rail_a'] * 1e-6, Iy=CAD['rail_iy'] * 1e-12, Iz=CAD['rail_iz'] * 1e-12, J=8e-9,
               Zy=CAD['rail_iy'] / (RAIL['h'] - CAD['rail_zc']) * 1e-9, Zz=CAD['rail_iz'] / 15 * 1e-9)
RAILS = {'30 x 16 slotted (CAD)': CADRAIL, '30 x 30 x 3 tube': tube(30, 30, 3), '40 x 40 x 3 tube': tube(40, 40, 3), '40 x 50 x 3 tube': tube(40, 50, 3), '50 x 50 x 3 tube': tube(50, 50, 3)}
NOW, REC = '30 x 16 slotted (CAD)', '40 x 40 x 3 tube'
ALLOY = {NOW: '6063-T6'}                                 # pod.py says 6063. All other rails: 6061-T6, as the frame in spec.yaml (6082-T6 is equal)
fy_rail = lambda n: FY[ALLOY.get(n, '6061-T6')]
RIGID = dict(A=1e-2, Iy=1e-5, Iz=1e-5, J=1e-5, Zy=1, Zz=1)
REACH = RAIL['l'] / 1e3 - 2 * END                        # widest bar distance that the rail can bridge


# ---------------------------------------------------------------- beam model
class Beams:
    """3D beams, six degrees of freedom per node, dense matrices."""

    def __init__(s):
        s.x, s.el, s.m, s.link, s.fix = [], [], {}, [], set()

    def node(s, *p):
        s.x.append(np.array(p, float))
        return len(s.x) - 1

    def line(s, a, b, sec, xs=(), tag='', kg_m=None):
        """Straight beam from a to b with extra nodes at the given fractions. Returns the node ids."""
        a, b = np.array(a, float), np.array(b, float)
        ids = [s.node(*(a + (b - a) * t)) for t in sorted({0., 1., *xs})]
        s.el += [(i, j, sec, RHO_AL * sec['A'] if kg_m is None else kg_m, tag) for i, j in zip(ids[:-1], ids[1:])]
        return ids

    def rigid(s, i, j):
        s.el.append((i, j, RIGID, 0., 'rigid'))

    def ke(s, i, j, sec):
        d = s.x[j] - s.x[i]
        le = np.linalg.norm(d)
        ex = d / le
        ey = np.cross((0, 0, 1.) if abs(ex[2]) < .99 else (1., 0, 0), ex)
        ey /= np.linalg.norm(ey)
        T = np.kron(np.eye(4), np.array([ex, ey, np.cross(ex, ey)]))
        k = np.zeros((12, 12))
        for p, q, v in ((0, 6, E_AL * sec['A'] / le), (3, 9, E_AL / 2 / (1 + NU) * sec['J'] / le)):
            k[p, p] = k[q, q] = v
            k[p, q] = k[q, p] = -v
        for ix, I, g in (([1, 5, 7, 11], sec['Iz'], 1), ([2, 4, 8, 10], sec['Iy'], -1)):
            a, b = 6 * le * g, le ** 2
            k[np.ix_(ix, ix)] += E_AL * I / le ** 3 * np.array([[12, a, -12, a], [a, 4 * b, -a, 2 * b], [-12, -a, 12, -a], [a, 2 * b, -a, 4 * b]])
        return k, T, le

    def build(s):
        n = 6 * len(s.x)
        K, M = np.zeros((n, n)), np.zeros(n)
        for i, j, sec, kg_m, _ in s.el:
            k, T, le = s.ke(i, j, sec)
            d = np.r_[6 * i:6 * i + 6, 6 * j:6 * j + 6]
            K[np.ix_(d, d)] += T.T @ k @ T
            for q in (i, j):
                M[6 * q:6 * q + 3] += kg_m * le / 2
                M[6 * q + 3:6 * q + 6] += kg_m * le ** 3 / 24
        for i, m in s.m.items():
            M[6 * i:6 * i + 6] += m
        for i, j, dof, k in s.link:                      # j = None: spring to ground
            a = 6 * i + dof
            K[a, a] += k
            if j is not None:
                b = 6 * j + dof
                K[b, b] += k
                K[a, b] -= k
                K[b, a] -= k
        s.K, s.M = K, np.maximum(M, 1e-7)
        s.free = np.array([d for d in range(n) if d not in s.fix])
        return s

    def modes(s, n=6):
        f = s.free
        r = np.sqrt(s.M[f])                              # largest flexibility modes; exact also with the stiff links
        c = np.linalg.solve(s.K[np.ix_(f, f)], np.diag(r)) * r[:, None]
        w, v = eigh((c + c.T) / 2, subset_by_index=[len(f) - n, len(f) - 1])
        w, v = 1 / w[::-1], v[:, ::-1]
        full = np.zeros((len(s.M), n))
        full[f] = v / r[:, None]
        out = []
        for k in range(n):                               # share of the pod mass that moves along x, y, z in this mode
            eff = [float((s.M[d::6] @ full[d::6, k]) ** 2 / s.M[d::6].sum()) for d in range(3)]
            out.append(dict(hz=float(math.sqrt(max(w[k], 0)) / 2 / math.pi), x=eff[0], y=eff[1], z=eff[2]))
        return out

    def response(s, axis, spectrum, n=20):
        """Response spectrum method: every mode answers with its own frequency and its own share of the mass, combined as root of the sum of squares.
        Returns one displacement vector per mode."""
        f = s.free
        r = np.sqrt(s.M[f])
        c = np.linalg.solve(s.K[np.ix_(f, f)], np.diag(r)) * r[:, None]
        w, v = eigh((c + c.T) / 2, subset_by_index=[len(f) - n, len(f) - 1])
        full = np.zeros((len(s.M), n))
        full[f] = v / r[:, None]
        push = np.array([(s.M[axis::6] @ full[axis::6, k]) * spectrum(1 / math.sqrt(x) / 2 / math.pi) * x for k, x in enumerate(w)])
        return full * push

    def stress_modal(s, U, tag):
        best = 0.
        for i, j, sec, _, t in s.el:
            if t == tag:
                k, T, _ = s.ke(i, j, sec)
                q = np.sqrt(((k @ T @ U[np.r_[6 * i:6 * i + 6, 6 * j:6 * j + 6]]) ** 2).sum(1))
                best = max(best, *(q[o] / sec['A'] + q[o + 4] / sec['Zy'] + q[o + 5] / sec['Zz'] for o in (0, 6)))
        return best

    def corner_modal(s, U):
        """Largest force of one corner along x, y, z, N."""
        return [max(math.sqrt((((U[6 * a + d] - U[6 * b + d]) * s.k_corner) ** 2).sum()) for a, b in s.corner) for d in range(3)]

    def static(s, acc=(0, 0, 0), loads=()):
        """acc: inertia force per mass, m/s2. loads: (node, six component vector)."""
        p = np.zeros(len(s.M))
        for d in range(3):
            p[d::6] += s.M[d::6] * acc[d]
        for i, v in loads:
            p[6 * i:6 * i + 6] += v
        u = np.zeros_like(p)
        u[s.free] = np.linalg.solve(s.K[np.ix_(s.free, s.free)], p[s.free])
        return u

    def stress(s, u, tag):
        best = 0.
        for i, j, sec, _, t in s.el:
            if t == tag:
                k, T, _ = s.ke(i, j, sec)
                q = k @ T @ u[np.r_[6 * i:6 * i + 6, 6 * j:6 * j + 6]]
                best = max(best, *(abs(q[o]) / sec['A'] + abs(q[o + 4]) / sec['Zy'] + abs(q[o + 5]) / sec['Zz'] for o in (0, 6)))
        return best


def assembly(sec, dist, bars=True, pod_kg=M_POD, y=YR, bar_i=BAR_I, k_corner=K_CORNER):
    """Pod as a rigid body on four corners, two rails, two crossbars or rigid supports. dist: distance of the crossbars, m."""
    s = Beams()
    lift = sec['h'] - RAIL['h'] / 1e3                    # a higher rail raises the pod
    cg = (CAD['cg'][0], CAD['cg'][1], CAD['cg'][2] + lift)
    c = s.node(*cg)
    s.m[c] = np.r_[[pod_kg] * 3, np.array(CAD['inertia']) * pod_kg / CAD['pod_kg']]
    half = max(RAIL['l'] / 2e3, dist / 2 + END)
    tr = lambda x: (x + half) / 2 / half
    s.pod, s.lift, s.corner, s.k_corner = c, lift, [], k_corner
    ends = {}
    for sy in (1, -1):
        pts = sorted({tr(v) for v in (-dist / 2, dist / 2, -XH, XH, 0)} | set(np.linspace(0, 1, 17)))
        ids = s.line((-half, sy * y, sec['zc']), (half, sy * y, sec['zc']), sec, pts, 'rail')
        near = lambda x: min(ids, key=lambda i: abs(s.x[i][0] - x))
        for x in (XH, -XH):
            p, t = s.node(x, sy * y, sec['h']), s.node(x, sy * y, sec['h'])
            s.rigid(c, p)
            s.rigid(near(x), t)
            s.link += [(p, t, d, k_corner) for d in ((0, 1, 2) if x > 0 else (1, 2))]          # along the car only the front hooks hold: a rigid pod tied at both ends would stiffen the rail
            s.corner.append((p, t))
        for x in (dist / 2, -dist / 2):
            ends[x, sy] = near(x)
    for x in (dist / 2, -dist / 2):
        if not bars:
            for sy in (1, -1):
                s.fix |= {6 * ends[x, sy] + d for d in range(4)}         # held in x, y, z and against roll, free to bend
            continue
        b = dict(A=4.4e-4, Iy=bar_i, Iz=5 * bar_i, J=1.5 * bar_i, Zy=bar_i / BAR_C, Zz=5 * bar_i / .04)
        t = [.5 + v / BAR_SPAN for v in (-y, y, -y / 2, y / 2, 0, -(BAR_SPAN / 2 + y) / 2, (BAR_SPAN / 2 + y) / 2)]
        ids = s.line((x, -BAR_SPAN / 2, -BAR_C), (x, BAR_SPAN / 2, -BAR_C), b, t, 'bar', BAR_KG)
        for sy in (1, -1):
            i = min(ids, key=lambda i: abs(s.x[i][1] - sy * y))
            top = s.node(x, sy * y, sec['zc'])
            s.rigid(i, top)
            s.link += [(top, ends[x, sy], d, 1e9) for d in range(3)] + [(top, ends[x, sy], 3, 1e6)]
        for i in (ids[0], ids[-1]):
            s.link.append((i, None, 2, K_RACK))
            s.fix |= {6 * i + d for d in (0, 1, 4, 5)}                   # the rack foot stops the bar from sliding and twisting
    return s.build()


def main_mode(modes, d):
    """Frequency of the mode that carries most mass along d."""
    return max(modes, key=lambda m: m[d])['hz']


# ---------------------------------------------------------------- wind
def wind(kmh, head=0., side=0., cd=CD, cl=CL):
    """Forces on the pod. Drag acts rearward, lift upward, side force along y."""
    u, s = (kmh / 3.6 + head) * V_ROOF, side * V_ROOF
    q = .5 * RHO * (u * u + s * s)
    return dict(q_pa=q, drag_n=cd * q * CAD['front_m2'], lift_n=cl * q * CAD['plan_m2'], side_n=CS * q * CAD['side_m2'] if side else 0.)


V1, V2 = L['speed_limit_kmh'], L['speed_ultimate_kmh']
WIND = {f'{V1} km/h': wind(V1), f'{V1} km/h, head gust': wind(V1, GUST), f'{V1} km/h, side gust': wind(V1, 0, GUST),
        f'{V2} km/h': wind(V2), f'{V2} km/h, head gust': wind(V2, GUST), f'{V2} km/h, side gust': wind(V2, 0, GUST),
        f'{V2} km/h, head gust, high coefficients': wind(V2, GUST, 0, CD_HI, CL_HI)}
Wh1, Ws1, Wh2, Ws2, Whi = (WIND[k] for k in (f'{V1} km/h, head gust', f'{V1} km/h, side gust', f'{V2} km/h, head gust', f'{V2} km/h, side gust', f'{V2} km/h, head gust, high coefficients'))

# ---------------------------------------------------------------- response formulas
PSD_F, PSD_A = np.array([10., 400., 1000.]), np.array([30., .2, .2])      # ISO 16750-3:2012 Test IV, from structure.py (search excerpt ME-24)


def psd(f):
    return np.exp(np.interp(np.log(f), np.log(PSD_F), np.log(PSD_A)))


def miles(f):
    return math.sqrt(math.pi / 2 * f * Q * float(psd(max(f, 10.))))


def sdof(a, dt, f, q=Q):
    """Absolute acceleration of a mass on a spring for the base acceleration a (ISO 18431-4 form, from structure.py)."""
    w, z = 2 * math.pi * f, 1 / (2 * q)
    A_, B_ = w * dt * z, w * dt * math.sqrt(1 - z * z)
    e, si, co = math.exp(-A_), math.sin(B_) / B_, math.cos(B_)
    return lfilter([1 - e * si, 2 * e * (si - co), e * e - e * si], [1, -2 * e * co, e * e], a)


def shock(f, amp=500., dur=6e-3):
    dt = min(dur / 200, 1 / f / 100)
    t = np.arange(0, dur + 1 / f, dt)
    return float(np.abs(sdof(np.where(t < dur, amp * np.sin(math.pi * t / dur), 0.), dt, f)).max())


# ---------------------------------------------------------------- pothole: quarter car, tyre may leave the ground, bump stops
CARP = dict(ms=420., mu=45., ks=28e3, cs=2000., kt=220e3, travel=.07, kstop=4e5)      # typical mid-size SUV corner, general knowledge
HOLE = dict(depth=.06, length=.60, patch=.12)


def pothole(kmh, dt=2e-4, t_end=1.2):
    p, v = CARP, kmh / 3.6
    x = np.arange(0, t_end, dt) * v
    y = np.where((x > .3) & (x < .3 + HOLE['length']), -HOLE['depth'], 0.)
    n = max(1, int(HOLE['patch'] / v / dt))
    y = np.convolve(y, np.ones(n) / n, 'same')
    preload = (p['ms'] + p['mu']) * G
    zs = zu = vs = vu = 0.
    acc = np.zeros(len(x))
    for i, r in enumerate(y):
        d = zu - zs
        fs = p['ks'] * d + p['cs'] * (vu - vs) + p['kstop'] * (max(d - p['travel'], 0) + min(d + p['travel'], 0))
        ft = max(p['kt'] * (r - zu) + preload, 0) - preload
        a = fs / p['ms']
        vs += a * dt
        vu += (ft - fs) / p['mu'] * dt
        zs += vs * dt
        zu += vu * dt
        acc[i] = a
    return acc, dt


ACC = {v: pothole(v) for v in (20, 30, 40, 50, 60, 80, 100)}


def hole_response(f):
    """Largest upward pull and downward load on a pod with natural frequency f, in g, gravity not included."""
    r = [sdof(a, dt, f) for a, dt in ACC.values()]
    return max(-x.min() for x in r) / G, max(x.max() for x in r) / G


def road_rms(f, kmh=80., gd=64e-6):
    """Rms acceleration of the pod in g on a road of ISO 8608 class C (class D is twice as much), linear quarter car."""
    p, v = CARP, kmh / 3.6
    fr = np.linspace(.3, 80, 20000)
    w = 2 * math.pi * fr
    sr = gd * (fr / v / .1) ** -2. / v                                     # m2/Hz
    k = p['ks'] + 1j * w * p['cs']
    hs = k * p['kt'] / ((k - p['ms'] * w ** 2) * (k + p['kt'] - p['mu'] * w ** 2) - k * k)
    r, z = fr / f, 1 / (2 * Q)
    hp = (1 + 2j * z * r) / (1 - r * r + 2j * z * r)
    return math.sqrt(np.trapezoid(np.abs(hs * hp * w * w) ** 2 * sr, fr)) / G


# ---------------------------------------------------------------- forces at the four corners
CORNERS = {'front left hook': (XH, YR), 'front right hook': (XH, -YR), 'rear left lever': (-XH, YR), 'rear right lever': (-XH, -YR)}


def corners(w=None, ax=0., ay=0., az=0., open_=(), m=M_POD, x_lift=0.):
    """Vertical force on each corner, N, positive pulls the pod up and loads hook or lever.

    ax, ay, az: inertia force in g on the pod, forward, left, up. Gravity is added. Corners in open_ can push but not pull.
    """
    w = w or dict(drag_n=0., lift_n=0., side_n=0.)
    zf = Z0 / 1e3
    cx, cy, cz = CAD['cg'][0], CAD['cg'][1], CAD['cg'][2] - zf
    fz = m * G * (az - 1) + w['lift_n']
    # moment about the middle of the four corners, as the uplift that it makes: My > 0 lifts the front, Mx > 0 lifts the left side
    My = m * G * (az - 1) * cx + w['lift_n'] * x_lift - m * G * ax * cz + w['drag_n'] * (CAD['front_z'] - zf)
    Mx = m * G * (az - 1) * cy - m * G * ay * cz - w['side_n'] * (CAD['side_z'] - zf)
    P = np.array(list(CORNERS.values()))
    on = np.ones(4, bool)
    R = None
    for _ in range(8):
        B_ = np.c_[np.ones(4), P[:, 0], P[:, 1]] * on[:, None]
        k = B_.T @ B_
        if np.linalg.matrix_rank(k) < 3:
            return None                                                     # the pod is free to turn
        R = B_ @ np.linalg.solve(k, [fz, My, Mx])
        bad = [i for i, n in enumerate(CORNERS) if n in open_ and on[i] and R[i] > 1e-6]
        if not bad:
            break
        on[bad] = False
    return dict(zip(CORNERS, map(float, R)))


def worst(**k):
    """Both positions of the lift and both signs of the side load, largest pull per corner."""
    w = k.pop('w', None)
    rs = []
    for xl in ((X_LIFT, -X_LIFT) if w else (0.,)):
        for s in (1, -1):
            w2 = {**w, 'side_n': s * w['side_n']} if w else None
            rs.append(corners(w=w2, x_lift=xl, **{**k, 'ay': s * k.get('ay', 0.)}))
    if any(r is None for r in rs):
        return None
    return {n: max(r[n] for r in rs) for n in CORNERS}


# ================================================================ run
SPACINGS = (.60, .70, .76, .82, .90)
table_modes = {}
for n, sec in RAILS.items():
    for d in SPACINGS:
        row = {}
        for kind, b in (('rigid bars', False), ('wing bars', True)):
            m = assembly(sec, d, b).modes()
            row[kind] = dict(first_hz=m[0]['hz'], vertical_hz=main_mode(m, 'z'), lateral_hz=main_mode(m, 'y'), fore_aft_hz=main_mode(m, 'x'))
        table_modes[f'{n}, {d * 1e3:.0f} mm'] = row
modes_at = lambda n, d, kind='wing bars': table_modes[f'{n}, {d * 1e3:.0f} mm'][kind]
sens = {}
for n, k in {'design case': {}, 'pod 13.4 kg': dict(pod_kg=13.4), 'pod 15 kg': dict(pod_kg=15.), 'pod 19 kg': dict(pod_kg=19.), 'rails at y 170 mm': dict(y=.17), 'rails at y 250 mm': dict(y=.25),
             'soft bar, 25,000 mm4': dict(bar_i=2.5e-8), 'stiff bar, 60,000 mm4': dict(bar_i=6e-8), 'soft corners, 1 kN/mm': dict(k_corner=1e6)}.items():
    sens[n] = {r: main_mode(assembly(RAILS[r], .76, True, **k).modes(), 'z') for r in (NOW, REC)}

bar_for_25 = brentq(lambda i: main_mode(assembly(RAILS[REC], .76, True, bar_i=i * 1e-8).modes(), 'z') - L['assembly_mode_min_hz'], 3, 60) * 1e4

rigid_60 = brentq(lambda d: assembly(RAILS[REC], d, False).modes()[0]['hz'] - L['first_mode_min_hz'], .6, .9) * 1e3

curve = {f: dict(zip(('pull_up_g', 'push_down_g'), hole_response(f)), road_rms_g=road_rms(f)) for f in (8, 10, 12, 14, 16, 18, 20, 22, 25, 30, 40, 60)}


def dyn(n, d):
    """Accelerations of the pod, in g, for one rail and one bar distance, on wing bars and on rigid bars."""
    m = modes_at(n, d)
    f = m['vertical_hz']
    fr = modes_at(n, d, 'rigid bars')['vertical_hz']
    up, down = hole_response(f)
    return dict(vertical_hz=f, pothole_up=up, pothole_down=down, road_c_80_rms=road_rms(f), vib_3s=3 * miles(f) / G, shock=shock(f) / G, vib_3s_rigid=3 * miles(fr) / G, shock_rigid=shock(fr) / G,
                shock_x=shock(m['fore_aft_hz']) / G, shock_y=shock(m['lateral_hz']) / G, vib_move_mm=3 * miles(f) / (2 * math.pi * f) ** 2 * 1e3)


DYN = {f'{n}, {d * 1e3:.0f} mm': dyn(n, d) for n in (NOW, REC) for d in (.60, .76, .90)}
D = {k: max(DYN[f'{REC}, {d} mm'][k] for d in (600, 760, 900)) for k in ('vib_3s', 'shock')}         # hook and lever forces are quoted for the stiff rail, worst of three distances
G_FIX, HZ_FIX = max((shock(f) / G, f) for f in range(20, 400, 5))                                   # pod bolted straight to a test fixture: its frequency is not known, so take the top of the shock spectrum
SIDE = {}                                                                                           # sideways shock from all modes: force of one corner along y and z
for b_ in (True, False):
    q_ = [(lambda m: m.corner_modal(m.response(1, shock)))(assembly(RAILS[REC], d, b_)) for d in (.60, .76, .90)]
    SIDE['wing bars' if b_ else 'rigid bars'] = dict(sideways_n=max(q[1] for q in q_) * UNEQUAL, vertical_n=max(q[2] for q in q_) * UNEQUAL)
PH_UP, PH_DN = (max(v[k] for v in curve.values()) for k in ('pull_up_g', 'push_down_g'))         # worst own frequency, so that they do not hang on the bar
BR, AC, LA = L['braking_g'], L['accel_g'], L['lateral_g']
crash = CRASH_G * CRASH_PEAK
CASES = {   # name: (loads, group)
    f'Braking {BR} g': (dict(ax=BR), 'service'),
    f'Acceleration {AC} g, {V1} km/h, head gust': (dict(w=Wh1, ax=-AC), 'service'),
    f'Lateral {LA} g, {V1} km/h, side gust': (dict(w=Ws1, ay=LA), 'service'),
    f'{V2} km/h, head gust': (dict(w=Wh2), 'service'),
    f'{V2} km/h, head gust, high coefficients': (dict(w=Whi), 'service'),
    f'Pothole rebound {PH_UP:.1f} g': (dict(az=PH_UP), 'service'),
    f'Combined: braking, lateral, pothole, {V2} km/h, side gust': (dict(w=Ws2, ax=BR, ay=LA, az=PH_UP), 'service'),
    f'Combined: acceleration, pothole, {V2} km/h, head gust, high coefficients': (dict(w=Whi, ax=-AC, az=PH_UP), 'service'),
    f'Vibration, 3 sigma, up, {D["vib_3s"]:.0f} g': (dict(az=D['vib_3s']), 'qualification'),
    f'Shock up, on wing bars, {D["shock"]:.0f} g': (dict(az=D['shock']), 'qualification'),
    f'Shock up, pod on a rigid fixture, {G_FIX:.0f} g': (dict(az=G_FIX), 'qualification'),
    f'Shock sideways, pod on a rigid fixture, {G_FIX:.0f} g': (dict(ay=G_FIX), 'qualification'),
    f'City crash forward, {crash:.0f} g': (dict(ax=crash), 'crash'),
    f'Hit from behind, {crash:.0f} g': (dict(ax=-crash), 'crash'),
}
forces = {}
for n, (k, g) in CASES.items():
    w = k.get('w') or dict(drag_n=0., lift_n=0., side_n=0.)
    both = lambda **o: [worst(**k, **o, m=m) for m in (M_POD, CAD['pod_kg'])]                  # heavy for inertia, light for wind
    r = {c: max(q[c] for q in both()) for c in CORNERS}
    r1 = both(open_=('rear left lever',)) + both(open_=('rear right lever',))
    fx, fy = M_POD * G * k.get('ax', 0) - w['drag_n'], M_POD * G * abs(k.get('ay', 0)) + w['side_n']
    net = M_POD * G * (k.get('az', 0) - 1) + w['lift_n']
    forces[n] = dict(group=g, hook_n=max(0, r['front left hook'], r['front right hook']) * UNEQUAL, lever_n=max(0, r['rear left lever'], r['rear right lever']) * UNEQUAL,
                     one_open_hook_n=max(0, *(q[c] for q in r1 for c in list(CORNERS)[:2])) * UNEQUAL, one_open_lever_n=max(0, *(q[c] for q in r1 for c in list(CORNERS)[2:])) * UNEQUAL,
                     net_up_n=net, forward_n=fx, sideways_n=fy)
both_open = {}
for n, (k, g) in CASES.items():
    q = worst(**k)
    both_open[n] = bool(max(q['rear left lever'], q['rear right lever']) > 0)

top = lambda key, *g: max(v[key] for v in forces.values() if v['group'] in g)
service_lever, service_open = top('lever_n', 'service'), top('one_open_lever_n', 'service')
qual = max(top('lever_n', 'qualification'), top('hook_n', 'qualification'))
lever = dict(service_pull_n=service_lever, one_open_pull_n=service_open, vibration_pull_n=next(v['lever_n'] for n, v in forces.items() if n.startswith('Vibration')),
             shock_wing_bar_pull_n=next(v['lever_n'] for n, v in forces.items() if n.startswith('Shock up, on wing')), shock_rigid_pull_n=qual,
             preload_needed_n=1.5 * service_open, rear_catch_pull_n=2 * service_lever / UNEQUAL)
# the front hooks get their preload through a taper: forward pull H per side, angle a, friction MU: N = H / tan(a + atan(MU))
PRE, TAPER = 1200., 15.
fwd = PRE * math.tan(math.radians(TAPER) + math.atan(MU)) + MU * PRE            # second term: the rear pads rub when the pod moves forward
lean = math.atan2(fwd, PRE)                       # the lever is a tie: it can only pull along its own line, so a vertical load V needs V / cos(lean)
back = max(abs(v['forward_n']) for v in forces.values() if v['group'] == 'crash') / 2 * UNEQUAL                 # per side; forward on the hook stop, rearward on the rear stop
fix_x = M_POD * G * G_FIX / 2 * UNEQUAL
lever['proposal'] = dict(preload_down_n=PRE, hook_taper_deg=TAPER, pull_forward_n=fwd, lever_force_n=math.hypot(PRE, fwd), from_vertical_deg=math.degrees(lean),
                         one_open_line_n=service_open / math.cos(lean), shock_line_n=qual / math.cos(lean), crash_line_without_rear_stop_n=back / math.sin(lean),
                         capacity_road_n=3 * service_open / math.cos(lean), capacity_shock_test_n=1.5 * qual / math.cos(lean))
stops = dict(crash_per_side_n=back, shock_fixture_along_per_side_n=fix_x, shock_fixture_sideways_per_corner_n=M_POD * G * G_FIX / 4 * UNEQUAL, on_rails=SIDE)

# lift-off speed without any hold-down, head gust included
lift_off = {n: brentq(lambda v: wind(v, g, 0, CD, cl)['lift_n'] - m * G, 20, 900) for n, g, cl, m in
            (('CL 0.4, no gust', 0, CL, CAD['pod_kg']), ('CL 0.4, gust 20 m/s', GUST, CL, CAD['pod_kg']), ('CL 0.8, gust 20 m/s', GUST, CL_HI, CAD['pod_kg']))}


def rear_gap(w, f):
    """Both levers open, front hooks still engaged: the pod turns about the front hooks. Largest gap at the rear in the pothole, mm."""
    zf, m = Z0 / 1e3, CAD['pod_kg']                          # the light pod is the worse one here
    io = CAD['inertia'][1] + m * (XH ** 2 + (CAD['cg'][2] - zf) ** 2)
    hold = (m * G - w['lift_n']) * XH + w['drag_n'] * (CAD['front_z'] - zf)                    # weight and drag keep the rear down, lift raises it
    if hold <= 0:
        return math.inf
    best, k = 0., (2 * math.pi * f) ** 2
    for a, dt in ACC.values():
        z, v = -hold / io / k, 0.
        for ai in a:
            v += (max(0., -k * z - 2 * math.pi * f / Q * v) * (z < 0) - (hold + m * ai * XH) / io) * dt
            z += v * dt
            best = max(best, z)
    return best * 2 * XH * 1e3


gap = {f'{n}, {k}': rear_gap(w, modes_at(n, .76)['vertical_hz']) for n in (NOW, REC) for k, w in
       (('no wind', dict(lift_n=0., drag_n=0.)), (f'{V1} km/h', WIND[f'{V1} km/h']), (f'{V1} km/h and head gust', Wh1), (f'{V1} km/h, head gust, high coefficients', wind(V1, GUST, 0, CD_HI, CL_HI)))}

# ---------------------------------------------------------------- rails and crossbars: stress and sag
RCASES = {'1 g': (dict(), 'static'), f'Pothole, {PH_DN:.1f} g down': (dict(az=-PH_DN), 'service'),
          f'Combined down: braking, lateral, pothole, {V1} km/h, side gust': (dict(ax=BR, ay=LA, az=-PH_DN, w=Ws1), 'service')}


AXES = (('along the car', 0), ('sideways', 1), ('up', 2))
SN = dict(category_mpa=56., cycles=2e6, slope=4.)                # aluminium member with holes, stress range (EN 1999-1-3 class value, general knowledge)


def fatigue(rms_mpa, hz, hours=8.):
    """Damage of narrow-band random stress, 1 = expected crack."""
    return hz * 3600 * hours / SN['cycles'] * (2 * math.sqrt(2) * rms_mpa / SN['category_mpa']) ** SN['slope'] * math.gamma(1 + SN['slope'] / 2)


def rail_stress(n, d, bar_i=BAR_I):
    fy, out, dam = fy_rail(n), {}, {}
    s, rig = assembly(RAILS[n], d, True, bar_i=bar_i), assembly(RAILS[n], d, False)
    cases = dict(RCASES)
    cases[f'City crash, {crash:.0f} g'] = (dict(ax=crash), 'crash')
    for c, (k, g) in cases.items():
        w = k.get('w')
        lo = [(s.pod, np.array([-w['drag_n'], w['side_n'], w['lift_n'], -w['side_n'] * (CAD['side_z'] - CAD['cg'][2]), 0, 0]))] if w else []
        u = s.static([v * G for v in (k.get('ax', 0), k.get('ay', 0), k.get('az', 0) - 1)], lo)
        sg = s.stress(u, 'rail')
        out[c] = dict(group=g, rail_mpa=sg / 1e6, safety=fy / sg, bar_mpa=s.stress(u, 'bar') / 1e6, sag_mm=float(-u[6 * s.pod + 2] * 1e3))
    for where, m in (('wing bars', s), ('rigid bars', rig)):
        g1 = m.static((0, 0, -G))
        r1, b1 = m.stress(g1, 'rail'), m.stress(g1, 'bar')
        hz = m.modes()
        for c, spec in (('Vibration, 3 sigma', lambda f: 3 * miles(f)), ('Shock', shock)):
            for an, ax in AXES:
                U = m.response(ax, spec)
                sg, sb = m.stress_modal(U, 'rail') + r1, m.stress_modal(U, 'bar') + b1
                out[f'{c} {an}, {where}'] = dict(group='qualification', rail_mpa=sg / 1e6, safety=fy / sg, bar_mpa=sb / 1e6 if m is s else None)
                if c.startswith('Vib'):
                    f = hz[0]['hz'] if ax == 2 and m is s else main_mode(hz, 'xyz'[ax])
                    dam[f'rail, {an}, {where}'] = fatigue((sg - r1) / 3e6, f)
                    if m is s:
                        dam[f'crossbar, {an}'] = fatigue((sb - b1) / 3e6, f)
    out['fatigue_damage_8h_per_axis'] = {**dam, 'rail, all axes, wing bars': sum(v for k, v in dam.items() if k.startswith('rail') and k.endswith('wing bars')),
                                         'rail, all axes, rigid bars': sum(v for k, v in dam.items() if k.startswith('rail') and k.endswith('rigid bars')), 'crossbar, all axes': sum(v for k, v in dam.items() if k.startswith('crossbar'))}
    return out


rail = {f'{n}, {d * 1e3:.0f} mm': rail_stress(n, d) for n in (NOW, '30 x 30 x 3 tube', REC, '50 x 50 x 3 tube') for d in (.60, .76, .90)}


def tilt(n, d, **k):
    """Change of pitch and roll of the pod against rest, from rail and crossbar bending."""
    s, w = assembly(RAILS[n], d), k.get('w') or dict(drag_n=0., side_n=0., lift_n=0.)
    ld = np.array([-w['drag_n'], w['side_n'], w['lift_n'], -w['side_n'] * (CAD['side_z'] - CAD['cg'][2]), -w['drag_n'] * (CAD['front_z'] - CAD['cg'][2]), 0])
    u = s.static([k.get('ax', 0) * G, k.get('ay', 0) * G, 0], [(s.pod, ld)])
    return dict(pitch=abs(math.degrees(u[6 * s.pod + 4])), roll=abs(math.degrees(u[6 * s.pod + 3])))


pointing = {f'{n}, {c}': tilt(n, .76, **k) for n in (NOW, REC) for c, k in ((f'acceleration {AC} g, {V1} km/h, head gust', dict(ax=-AC, w=Wh1)), (f'braking {BR} g', dict(ax=BR)), (f'lateral {LA} g, {V1} km/h, side gust', dict(ay=LA, w=Ws1)))}
low = lambda r, c, where='': min(v['safety'] for k, v in r.items() if k.startswith(c) and where in k)
rail_bar_range = {f'{b * 1e12:,.0f} mm4': {c: min(low(rail_stress(REC, d, b), c, 'wing bars') for d in (.60, .76, .90)) for c in ('Vibration', 'Shock')} for b in (2.5e-8, 4e-8, 6e-8)}
# hook or lever block screwed only to the 3 mm top wall of the tube: clamped strip, 34 mm inside width, 60 mm of tube length
WALLB = dict(span=34., length=60., t=3.)
wall_mpa_per_n = WALLB['span'] / 8 / (WALLB['length'] * WALLB['t'] ** 2 / 6)

# ---------------------------------------------------------------- hand check of the beam model
s0 = assembly(CADRAIL, .76, False, k_corner=1e10)
P_, a_, L_ = M_POD * G / 4, .38 - XH, .76
sag_hand = P_ * a_ ** 2 * (3 * L_ - 4 * a_) / (6 * E_AL * CADRAIL['Iy'])
sag_fe = float(-(s0.static((0, 0, -G)) - assembly(CADRAIL, .76, False, 1e-6, k_corner=1e10).static((0, 0, -G)))[6 * s0.pod + 2])
f_hand, f_fe = math.sqrt(G / sag_hand) / 2 / math.pi, main_mode(s0.modes(), 'z')
ff = np.logspace(1, 3, 20001)
check = dict(sag_hand_mm=sag_hand * 1e3, sag_model_mm=sag_fe * 1e3, mode_hand_hz=f_hand, mode_model_hz=f_fe, psd_rms_m_s2=math.sqrt(np.trapezoid(psd(ff), ff)))

# ---------------------------------------------------------------- rail clamps on the crossbars
m_all = M_POD + M_FIX + 2 * RHO_AL * RAILS[REC]['A'] * 1.0
clamp = dict(moving_mass_kg=m_all)
for torque in (4., 6.):
    pre = torque / (.20 * 8e-3)
    wl = LIP['width'] + 2 * LIP['arm']
    clamp[f'{torque:.0f} Nm'] = dict(preload_n=pre, slot_lip_mpa=pre / 2 * LIP['arm'] / (wl * LIP['t'] ** 2 / 6), slip_n={f'{n} bolts': MU * n * pre for n in (4, 8)})
LONG_NUT = 60.
clamp['slot_lip_mpa_4_nm_with_60_mm_nut'] = 2500. / 2 * LIP['arm'] / ((LONG_NUT + 2 * LIP['arm']) * LIP['t'] ** 2 / 6)
h_need = {'service, sideways': max(v['sideways_n'] for v in forces.values() if v['group'] == 'service') * m_all / M_POD,
          'service, along the car': max(abs(v['forward_n']) for v in forces.values() if v['group'] == 'service') * m_all / M_POD,
          'crash, forward': m_all * G * crash, 'shock sideways on wing bars': 4 * SIDE['wing bars']['sideways_n'] / UNEQUAL * m_all / M_POD, 'vibration sideways, 3 sigma': m_all * 3 * miles(modes_at(REC, .76)['lateral_hz'])}
net_up = max(v['net_up_n'] for v in forces.values() if v['group'] == 'service')
clamp['demand_n'] = h_need
clamp['safety'] = {f'{b} bolts at {t:.0f} Nm': {k: MU * (b * t / (.2 * 8e-3) - net_up) / v for k, v in h_need.items()} for b in (4, 8) for t in (4., 6.)}

# hook lip and M6 screws of a hook, for the largest pull
lip = dict(arm=8., width=26., thick=11.)
lip['stress_mpa'] = qual * lip['arm'] / (lip['width'] * lip['thick'] ** 2 / 6)
lip['safety_6061'] = FY['6061-T6'] / 1e6 / lip['stress_mpa']
wall = dict(**WALLB, preload_mpa=PRE * wall_mpa_per_n, one_lever_open_mpa=service_open * wall_mpa_per_n, shock_fixture_mpa=qual * wall_mpa_per_n, shock_safety_6061=FY['6061-T6'] / 1e6 / (qual * wall_mpa_per_n))
dome_fix = dict(suction_n=Whi['lift_n'], driving_n=Whi['lift_n'] + .65 * G * (PH_UP - 1), design_n=3 * (Whi['lift_n'] + .65 * G * (PH_UP - 1)), shock_n=.65 * G * G_FIX)      # dome 0.65 kg (CAD) without the lidar


# ---------------------------------------------------------------- lidar on its neck
def deck(b, a, t, E, nu=.35):
    """Flat ring plate, clamped at radius a, rigid hub of radius b. Tilt stiffness (Nm/rad), vertical stiffness (N/m), largest bending moments per unit load."""
    Dp = E * t ** 3 / 12 / (1 - nu * nu)
    # tilt: w = (A r + B r^3 + C / r + D r ln r) cos(th), hub moment = 4 pi Dp D
    f = [lambda r: (r, r ** 3, 1 / r, r * math.log(r)), lambda r: (1, 3 * r * r, -1 / r ** 2, math.log(r) + 1), lambda r: (0, 6 * r, 2 / r ** 3, 1 / r)]
    k = np.linalg.solve([f[0](a), f[1](a), f[0](b), f[1](b)], [0, 0, b, 1])
    kt = abs(4 * math.pi * Dp * k[3])
    mt = max(abs(Dp * (np.dot(f[2](r), k) + nu * (np.dot(f[1](r), k) / r - np.dot(f[0](r), k) / r ** 2))) for r in np.linspace(b, a, 50)) / kt
    # vertical: w = A + B r^2 + C ln r + D r^2 ln r, hub force = 8 pi Dp D
    g = [lambda r: (1, r * r, math.log(r), r * r * math.log(r)), lambda r: (0, 2 * r, 1 / r, 2 * r * math.log(r) + r), lambda r: (0, 2, -1 / r ** 2, 2 * math.log(r) + 3)]
    k = np.linalg.solve([g[0](a), g[1](a), g[0](b), g[1](b)], [0, 0, 1, 0])
    kz = abs(8 * math.pi * Dp * k[3])
    mz = max(abs(Dp * (np.dot(g[2](r), k) + nu * np.dot(g[1](r), k) / r)) for r in np.linspace(b, a, 50)) / kz
    return dict(tilt=kt, vert=kz, m_tilt=mt, m_vert=mz)


LID = SPEC['sensors']['lidar']['units'][0]
ml, zl = LID['mass_kg'], (LIDAR_Z - 151.) / 1e3                # the flat part of the dome lies at z 151
r_, h_ = LID['body']['diameter'] / 2e3, LID['body']['height'] / 1e3
m_top = ml + .06 + .15                                          # lidar, RK-NAV, neck part of the dome (estimate)
i_top = ml * (zl ** 2 + (3 * r_ ** 2 + h_ ** 2) / 12) + .21 * .020 ** 2
drag_l = CD * Wh2['q_pa'] * CAD['upper_m2']


def neck(kt, kz, mt, mz, t, fy, mass=m_top, inertia=i_top):
    ft, fz = math.sqrt(kt / inertia) / 2 / math.pi, math.sqrt(kz / mass) / 2 / math.pi
    out = dict(tilt_nm_per_rad=kt, tilt_hz=ft, vertical_hz=fz, tilt_wind_brake_deg=math.degrees((drag_l + ml * G * BR) * zl / kt))
    for n, at, az in (('vib_3s', 3 * miles(ft), 3 * miles(fz)), ('shock', shock(ft), shock(fz))):
        st = 6 * ml * at * zl * mt / t ** 2, 6 * mass * az * mz / t ** 2
        out[n] = dict(g_tilt=at / G, g_vertical=az / G, stress_mpa=max(st) / 1e6, safety=fy / max(st))
    return out


pl = deck(.085, .175, .003, E_ASA)
plh = deck(.085, .175, .003, E_ASA / 2)
pl2 = deck(.085, .175, .002, E_ASA)
lidar = {'dome only, 3 mm ASA (CAD)': neck(pl['tilt'], pl['vert'], pl['m_tilt'], pl['m_vert'], .003, FY_ASA),
         'dome only, sun-heated to about 80 C': neck(plh['tilt'], plh['vert'], plh['m_tilt'], plh['m_vert'], .003, FY_ASA / 2),
         'dome only, thinned to 2 mm by forming': neck(pl2['tilt'], pl2['vert'], pl2['m_tilt'], pl2['m_vert'], .002, FY_ASA)}
# proposal: four aluminium posts of 12 mm from the lid to a metal lidar plate. The gap between two fins is 4.4 mm, so the fins need cut-outs. The dome then only covers
POST = dict(d=.012, r=.040, z0=.079, z1=.183, plate_kg=.12)
lid_plate = deck(.045, .175, .007, E_AL, NU)                     # lid without the help of the fins, clamped at the box walls: x -160 and 163, y +-196, mean 0.175 m


def posts():
    s, i = Beams(), math.pi * POST['d'] ** 4 / 64
    sec = dict(A=math.pi * POST['d'] ** 2 / 4, Iy=i, Iz=i, J=2 * i, Zy=i / POST['d'] * 2, Zz=i / POST['d'] * 2)
    hub, li = s.node(0, 0, POST['z0'] - .003), s.node(0, 0, LIDAR_Z / 1e3)
    it = ml * (3 * r_ ** 2 + h_ ** 2) / 12
    s.m[li] = np.array([ml, ml, ml, it, it, ml * r_ ** 2 / 2])
    top = s.node(0, 0, POST['z1'])
    s.m[top] = np.array([POST['plate_kg'] + .06 + .10] * 3 + [1e-4] * 3)                  # plate, RK-NAV, part of the dome neck
    s.rigid(top, li)
    for k in range(4):
        x, y = POST['r'] * math.cos(k * math.pi / 2), POST['r'] * math.sin(k * math.pi / 2)
        ids = s.line((x, y, POST['z0']), (x, y, POST['z1']), sec, (.25, .5, .75), 'post')
        s.rigid(hub, ids[0])
        s.rigid(ids[-1], top)
    s.link = [(hub, None, 2, lid_plate['vert']), (hub, None, 3, lid_plate['tilt']), (hub, None, 4, lid_plate['tilt'])]
    s.fix = {6 * hub, 6 * hub + 1, 6 * hub + 5}
    return s.build(), li


ps, li = posts()
pm = ps.modes(6)
fh, fv = main_mode(pm, 'x'), main_mode(pm, 'z')
u = ps.static((0, 0, 0), [(li, np.array([-(drag_l + ml * G * BR), 0, 0, 0, 0, 0]))])
fin_cut = 4 * math.ceil((POST['d'] * 1e3 + 2 + 1.6) / 6) * (POST['d'] * 1e3 + 2)         # mm of fin length lost, 1 mm of air around each post
ah = max(3 * miles(fh), shock(fh))
lidar['four 12 mm posts on the lid'] = dict(sideways_hz=fh, vertical_hz=fv, fin_length_cut_mm=fin_cut, added_kg=4 * RHO_AL * math.pi / 4 * POST['d'] ** 2 * (POST['z1'] - POST['z0']) + POST['plate_kg'],
    tilt_wind_brake_deg=math.degrees(abs(float(u[6 * li + 4]))), vib_3s_g=3 * miles(fh) / G, shock_g=shock(fh) / G, shock_vertical_g=shock(fv) / G, stress_mpa=ps.stress(ps.static((ah, 0, 0)), 'post') / 1e6)
lidar['four 12 mm posts on the lid']['safety'] = FY['6061-T6'] / 1e6 / lidar['four 12 mm posts on the lid']['stress_mpa']

# ---------------------------------------------------------------- tether, formula from structure.py: F^2 / 2k = F0 (slack + F / k)
ROPE = {'4 mm steel rope, 0.5 m': dict(k=60e9 * 7.0e-6 / .5, mbl=8.9e3), '6 mm steel rope, 0.5 m': dict(k=60e9 * 15.8e-6 / .5, mbl=20e3), '25 mm polyester sling, 0.5 m': dict(k=8e3 / (.06 * .5), mbl=20e3)}
f0 = math.hypot(Wh2['drag_n'], max(Wh2['lift_n'] - CAD['pod_kg'] * G, 0))
f0_hi = max(math.hypot(Whi['drag_n'], max(Whi['lift_n'] - CAD['pod_kg'] * G, 0)), CD_FLAT * Wh2['q_pa'] * CAD['plan_m2'])        # a loose pod turns its large face into the wind
tether = dict(pull_n=f0, pull_tumbling_n=f0_hi)
for n, r in ROPE.items():
    pk = lambda F, sl: F + math.sqrt(F * F + 2 * r['k'] * F * sl)
    tether[n] = {f'slack {sl * 1e3:.0f} mm': dict(peak_n=pk(f0_hi, sl), safety=r['mbl'] / pk(f0_hi, sl)) for sl in (.02, .05, .10)}

# ---------------------------------------------------------------- roof load
kit_cad = CAD['pod_kg'] + CAD['rails_hooks_levers_kg']
kit_des = m_all
cable = .6
roof = dict(kit_cad_kg=kit_cad, kit_design_kg=kit_des, rack_kg=RACK_KG, on_roof_design_kg=kit_des + RACK_KG + cable,
            free_kg={f'{k} kg limit': k - kit_des - RACK_KG - cable for k in (34, 50, 68, 75)}, share_of_65kg_bars=kit_des / SPEC['crossbars']['min_bar_load_rating_kg'],
            worst_down_n=(m_all * (1 + PH_DN)) * G)

geometry = dict(rail_reach_mm=REACH * 1e3, rail_length_for_900_mm=900 + 2 * END * 1e3, rail_length_for_940_mm=SPEC['crossbars']['spread_max'] + 2 * END * 1e3,
                hook_overlap_mm3=8221, lever_block_overlap_mm3=4964, right_lever_hits_plug_from_deg=20,
                metal_between_underside_and_corner_radar_pocket_mm=_ns['ZRAD'] - min(SPEC['sensors']['radar']['units'][1]['size'][:2]) / 2 - _ns['PAD'] - Z0, rear_stop_height_mm=RAIL['h'] + 11 - Z0,
                height_above_crossbar_with_new_rail_mm=263 + (RAILS[REC]['h'] * 1e3 - RAIL['h']), gap_between_fins_mm=4.4)


# ================================================================ optional: measure the CAD model
def measure():
    os.environ.setdefault('RK1_WORK', '/tmp/rk1_mech_work')
    sys.path.insert(0, str(HERE))
    import cadquery as cq
    import pod
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from PIL import Image, ImageDraw
    pod.build(ctx=False)
    M, S, I = 0., np.zeros(3), np.zeros((3, 3))
    tri = []
    vol = lambda w: sum(q.Volume() for q in w.solids().vals())
    part = {p.name: p.shape.val() if isinstance(p.shape, cq.Workplane) else p.shape for p in pod.REG}
    for p in pod.REG:
        kg, sh = p.kg(), part[p.name]
        if p.group in ('rails', 'cabling'):
            continue
        if kg > 0:
            g = GProp_GProps()
            BRepGProp.VolumeProperties_s(sh.wrapped, g)
            c = g.CentreOfMass()
            c, mi = np.array([c.X(), c.Y(), c.Z()]), g.MatrixOfInertia()
            I += np.array([[mi.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]) * kg / g.Mass() + kg * (c @ c * np.eye(3) - np.outer(c, c))
            M, S = M + kg, S + kg * c
        if p.group in ('box', 'skin', 'mounts') or p.name.startswith(('lidar', 'radar')):
            vs, ts = sh.tessellate(.5)
            tri.append(np.array([[v.x, v.y, v.z] for v in vs])[np.array(ts)])
    cg = S / M
    I = (I - M * (cg @ cg * np.eye(3) - np.outer(cg, cg))) * 1e-6
    out = dict(pod_kg=M, cg_mm=cg.tolist(), inertia=np.diag(I).tolist())
    for n, ax in (('front', 0), ('side', 1), ('plan', 2)):
        im = Image.new('1', (700, 700))
        dr = ImageDraw.Draw(im)
        for t in tri:
            for q in np.delete(t, ax, 2) + 340:
                dr.polygon([tuple(v) for v in q], fill=1)
        a = np.array(im)
        out[f'{n}_m2'], out[f'{n}_centre_mm'] = a.sum() / 1e6, float(np.nonzero(a)[0].mean() - 340)
    body = cq.Workplane(obj=part['pod_body'])
    out['overlap_mm3'] = {n: vol(body.intersect(cq.Workplane(obj=part[n]))) for n in ('hook_0', 'clamp_0')}
    plug = cq.Workplane(obj=part['cable_plug'])
    out['right_lever_hits_plug_mm3'] = {a: vol(cq.Workplane(obj=part['lever_1']).rotate((-224, 0, 28), (-224, 1, 28), a).intersect(plug)) for a in (0, 10, 20, 40, 60, 90)}
    return out


def tidy(o):
    if isinstance(o, dict):
        return {str(k): tidy(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [tidy(v) for v in o]
    if isinstance(o, (bool, np.bool_)):
        return bool(o)
    if isinstance(o, (float, np.floating)):
        return float(f'{float(o):.4g}') if math.isfinite(o) else None               # None: no finite value, for example a pod that the wind lifts without a pothole
    return o


out = dict(status='estimate by hand formulas and a beam model, nothing was built or tested', check=check,
           assumptions=dict(pod_design_kg=M_POD, cad=CAD, cd=CD, cl=CL, cs=CS, roof_speed_factor=V_ROOF, gust_m_s=GUST, friction=MU, q_factor=Q, bar_i_mm4=BAR_I * 1e12, bar_span_m=BAR_SPAN, rack_foot_n_per_m=K_RACK,
                            corner_n_per_m=K_CORNER, rail_alloy={n: ALLOY.get(n, '6061-T6') for n in RAILS}, cd_tumbling=CD_FLAT, unequal_share=UNEQUAL, yield_mpa={k: v / 1e6 for k, v in FY.items()}, asa_yield_mpa=FY_ASA / 1e6, car=CARP, pothole=HOLE, crash_g=CRASH_G, crash_peak_factor=CRASH_PEAK),
           sections_mm={n: dict(kg_per_m=s['A'] * RHO_AL, iy_mm4=s['Iy'] * 1e12, zy_mm3=s['Zy'] * 1e9) for n, s in RAILS.items()},
           wind=WIND, modes=table_modes, mode_sensitivity_760mm_vertical_hz=sens, bar_i_for_25hz_mm4=bar_for_25, widest_distance_for_60hz_on_rigid_bars_mm=rigid_60, road_response_by_mode_hz=curve, dynamics_g=DYN, corner_forces=forces, both_levers_open_rear_lifts=both_open, unheld_pod_gap_mm=gap,
           lift_off_kmh=lift_off, lever=lever, stops=stops, hook_lip=lip, tube_top_wall=wall, dome_fixing=dome_fix, rail_lowest_safety_by_crossbar=rail_bar_range, fatigue_assumption=SN, shock_top=dict(g=G_FIX, hz=HZ_FIX), rail_stress=rail, pod_tilt_deg=pointing, rail_clamp=clamp, lidar=lidar, tether=tether, roof=roof, geometry=geometry)
if '--cad' in sys.argv:
    out['cad_measured'] = measure()
(HERE / 'strength.json').write_text(json.dumps(tidy(out), indent=1) + '\n')

if __name__ == '__main__':
    print(f"Check: sag {check['sag_hand_mm']:.3f} mm by hand, {check['sag_model_mm']:.3f} mm in the model; mode {f_hand:.1f} and {f_fe:.1f} Hz; PSD {check['psd_rms_m_s2']:.1f} m/s2 rms\n")
    print('Wind on the pod (N)                                   drag   lift   side')
    for n, w in WIND.items():
        print(f"  {n:50s}{w['drag_n']:6.0f} {w['lift_n']:6.0f} {w['side_n']:6.0f}")
    print(f"\nFirst mode / vertical mode (Hz), pod {M_POD:g} kg       rigid bars        wing bars")
    for n, r in table_modes.items():
        a, b = r['rigid bars'], r['wing bars']
        print(f"  {n:42s}{a['first_hz']:9.0f} /{a['vertical_hz']:4.0f} {b['first_hz']:9.0f} /{b['vertical_hz']:4.0f}")
    print('  Sensitivity at 760 mm on wing bars (vertical, Hz):')
    for n, r in sens.items():
        print(f"    {n:30s} CAD rail {r[NOW]:5.1f}   40 x 40 {r[REC]:5.1f}")
    print(f"    crossbar for {L['assembly_mode_min_hz']} Hz with the 40 x 40 rail: {bar_for_25:,.0f} mm4, wing bar has {BAR_I * 1e12:,.0f} mm4; on rigid bars {L['first_mode_min_hz']} Hz up to {rigid_60:.0f} mm")
    print('\nPod response by its own vertical mode (g)')
    print('  Hz      ' + ''.join(f'{f:7d}' for f in curve))
    for k, n in (('pull_up_g', 'hole up'), ('push_down_g', 'hole dn'), ('road_rms_g', 'road rms')):
        print(f'  {n:8s}' + ''.join(f'{v[k]:7.2f}' for v in curve.values()))
    print('\nForces per corner (N), spread factor 1.3 included       hook  lever | one lever open: hook  lever | net up  forward  side')
    for n, v in forces.items():
        print(f"  {n:72s}{v['hook_n']:6.0f} {v['lever_n']:6.0f} |{v['one_open_hook_n']:7.0f} {v['one_open_lever_n']:6.0f} |{v['net_up_n']:7.0f} {v['forward_n']:7.0f} {v['sideways_n']:6.0f}")
    print(f"  Both levers open, gap at the rear mm {tidy(gap)}, lift-off speed km/h {({k: round(v) for k, v in lift_off.items()})}")
    print('\nRail stress (MPa), safety against yield (CAD rail 6063-T6 170 MPa, others 6061-T6 240 MPa), crossbar stress (MPa), sag (mm)')
    for n, r in rail.items():
        print(f'  {n}')
        for c, v in r.items():
            if 'rail_mpa' in v:
                print(f"    {c:62s}{v['rail_mpa']:7.1f} {v['safety']:6.1f} " + (f"{v['bar_mpa']:7.1f}" if v['bar_mpa'] else '      -') + (f"{v['sag_mm']:7.1f}" if 'sag_mm' in v else ''))
        print('    fatigue damage in the vibration test, 1 = crack:', {k: float(f'{q:.2g}') for k, q in r['fatigue_damage_8h_per_axis'].items() if 'all axes' in k})
    print('  Lowest safety of the new rail by crossbar', json.dumps(tidy(rail_bar_range)))
    print('  Tilt of the pod on the crossbars (degrees)', json.dumps(tidy(pointing)))
    print('\nRail clamps, slip safety')
    print('  demand (N)', {k: round(float(v)) for k, v in h_need.items()}, 'moving mass', round(m_all, 1))
    for n, r in clamp['safety'].items():
        print(f'  {n:20s}', {k: round(float(v), 1) for k, v in r.items()})
    print('\nLidar support')
    for n, r in lidar.items():
        print(f'  {n}:', json.dumps(tidy(r)))
    print('\nLever', json.dumps(tidy(lever)), '\nStops', json.dumps(tidy(stops)), '\nHook lip', json.dumps(tidy(lip)), '\nTop wall of the tube', json.dumps(tidy(wall)), '\nDome fixing', json.dumps(tidy(dome_fix)), '\nSlot lip', json.dumps(tidy({k: clamp[k] for k in ('4 Nm', '6 Nm', 'slot_lip_mpa_4_nm_with_60_mm_nut')})), '\nTether', json.dumps(tidy(tether)), '\nRoof', json.dumps(tidy(roof)), '\nGeometry', json.dumps(tidy(geometry)))
    if 'cad_measured' in out:
        print('\nCAD', json.dumps(tidy(out['cad_measured'])))
