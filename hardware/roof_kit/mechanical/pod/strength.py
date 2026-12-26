"""Strength and stiffness estimate of the pod on its two rails: wind, driving, potholes, crash, open lever, sling, vibration and shock on a fixture, drop, body around the lugs, screws, dome.

Run: python strength.py            everything, writes strength.json next to this file (about 8 minutes)
     python strength.py --quick    without the block models of the body and the dome (about 1.5 minutes), writes nothing

Hand formulas, a small beam model of rails, crossbars and lidar posts, and block models (cubes of 1 to 1.5 mm cut from pod.py) of single places.
No wind tunnel, no test, nothing was built. Method and limits: strength.md.
Units: N, m, kg, s in the beam model; N, mm, MPa in the block models and in the hand formulas marked mm. Kit frame: x forward, y left, z up, z = 0 on top of the crossbars.
"""
import itertools
import json
import math
import os
import sys
import time
from pathlib import Path

sys.dont_write_bytecode = True
os.environ.setdefault('OMP_NUM_THREADS', '2')
import numpy as np
from scipy import ndimage
from scipy.linalg import eigh
from scipy.optimize import brentq
from scipy.signal import lfilter
from scipy.sparse import csr_matrix
from scipy.sparse.linalg import LinearOperator, cg, splu

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'cad')]
import cadquery as cq
import hold as H
import params as P
import pod as D
from cooling import cut, filled
from util import bx, cyl

SPEC, L, G = P.SPEC, P.SPEC['loads'], 9.80665
Z0, RAIL = D.Z0, D.RAIL
LEN, YR = RAIL['l'] / 1e3, RAIL['y'] / 1e3

# ---------------------------------------------------------------- where the pod touches the rails, m, from pod.body_lugs(), hook(), lever()
HOOK = (.190, .082)                          # middle of the tapered face of the front lugs, inner side of the rail
TOE = (D.CAMP[0] / 1e3 + D.CAMR / 1e3 * math.sin(D.PULL), .153, D.CAMP[1] / 1e3 - D.CAMR / 1e3 * math.cos(D.PULL))      # where the cam presses on the toe, outer side of the rail
PADS = (.175, .120)                          # pads on top of the rails
TIES = {'front left hook': HOOK, 'front right hook': (HOOK[0], -HOOK[1]), 'rear left lever': TOE[:2], 'rear right lever': (TOE[0], -TOE[1])}

# ---------------------------------------------------------------- assumptions
M_POD = 18.0            # kg, design mass. The target of the specification is 17 kg, the CAD is at 17.1 kg, see cad in strength.json. Wires inside, thread lock and coats come on top
M_FIX = .2              # kg, beside the rail group of the CAD: sling (estimate)
RHO, V_ROOF = 1.225, 1.20        # air speed over the roof divided by road speed (A)
CD, CL, CS = .80, .40, 1.0       # drag on frontal area, lift on plan area, side force on side area with the full pressure (24 degrees of yaw) (A). No CFD
CD_FLAT = 1.2           # plan area across the wind: a pod that has come loose and tumbles on its sling
CD_HI, CL_HI = 1.2, .8           # upper guesses
GUST = 20.0             # m/s, 72 km/h, head-on or from the side, added to the road speed before the roof factor
X_LIFT = .05            # m, the lift may act this far in front of or behind the middle
E_AL, NU, RHO_AL = 69e9, .33, 2700.
FY = {'6063-T5': 130., '6061-T6': 240., 'A2-70 screw': 450., '10.9 pin': 900., '8.8 screw': 640.}      # MPa, class values, general knowledge
FY_ASA, E_ASA, RHO_ASA = 45., 2400., 1070.       # ASA at 23 C, MPa and kg/m3, roughly half of both at 80 C (general knowledge)
BAR_I, BAR_SPAN, K_RACK, BAR_C, BAR_KG = 4.0e-8, 1.00, 1.0e6, .015, 1.2       # crossbar 80 x 30 wing section, distance of the feet, stiffness of a foot, kg/m (A)
K_CORNER = 5e6          # N/m, one hook or lever with its pad (A)
Q = 10.0                # resonance gain (A)
MU = .20                # aluminium on aluminium or on a painted bar, wet
UNEQUAL = 1.3           # four corners never share evenly
END = .020              # m, rail that must stand past the clamp bolt
RACK_KG = 8.0           # crossbars and feet (A)
CRASH = L['crash_g']
PRE, TAPER = 1200., 15. # N, preload that every hook and lever puts on its pad, and the taper of the front hook in degrees


# ---------------------------------------------------------------- sections, mm in, SI out
def tube(b, h, t):
    a = b * h - (b - 2 * t) * (h - 2 * t)
    iy = (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12
    iz = (h * b ** 3 - (h - 2 * t) * (b - 2 * t) ** 3) / 12
    am = (b - t) * (h - t)
    return dict(h=h / 1e3, zc=h / 2e3, A=a * 1e-6, Iy=iy * 1e-12, Iz=iz * 1e-12, J=2 * am ** 2 * t / (b + h - 2 * t) * 1e-12, Zy=iy / (h / 2) * 1e-9, Zz=iz / (b / 2) * 1e-9, wt=2 * am * t * 1e-9)


RSEC = tube(RAIL['w'], RAIL['h'], RAIL['t'])
RIGID = dict(A=1e-2, Iy=1e-5, Iz=1e-5, J=1e-5, Zy=1, Zz=1)


# ---------------------------------------------------------------- mass, area and lugs of the CAD
OFF_POD = ('cable', 'cable_plug', 'sling', 'sling_hook')                            # stay on the car, as in pod.py


def measure():
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from PIL import Image, ImageDraw
    if not D.REG:
        D.build(ctx=False)
    M, S, I, tri, rails = 0., np.zeros(3), np.zeros((3, 3)), [], 0.
    for p in D.REG:
        kg, sh = p.kg(), p.shape.val() if isinstance(p.shape, cq.Workplane) else p.shape
        if p.group == 'rails':
            rails += kg
        if p.group == 'rails' or p.name in OFF_POD:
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
    cg_ = S / M
    I = (I - M * (cg_ @ cg_ * np.eye(3) - np.outer(cg_, cg_))) * 1e-6
    out = dict(pod_kg=M, rails_kg=rails, cg=(cg_ / 1e3).tolist(), inertia=np.diag(I).tolist())
    for n, ax in (('front', 0), ('side', 1), ('plan', 2)):
        im = Image.new('1', (700, 700))
        dr = ImageDraw.Draw(im)
        for t in tri:
            for q in np.delete(t, ax, 2) + 340:
                dr.polygon([tuple(v) for v in q], fill=1)
        a = np.array(im)
        out[f'{n}_m2'], out[f'{n}_z'] = a.sum() / 1e6, float(np.nonzero(a)[0].mean() - 340) / 1e3
    return out


t_start = time.time()
CAD = measure()
part = {p.name: p for p in D.REG}
KG = lambda *n: sum(part[q].kg() for q in n)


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


def assembly(dist, bars=True, pod_kg=M_POD, bar_i=BAR_I, k_corner=K_CORNER):
    """Pod as a rigid body on four pads, two rails, two crossbars or rigid supports. dist: distance of the crossbars, m. The preload keeps the pads closed."""
    s, sec = Beams(), RSEC
    c = s.node(*CAD['cg'])
    s.m[c] = np.r_[[pod_kg] * 3, np.array(CAD['inertia']) * pod_kg / CAD['pod_kg']]
    half = max(LEN / 2, dist / 2 + END)
    tr = lambda x: (x + half) / 2 / half
    s.pod, s.corner, s.k_corner = c, [], k_corner
    ends = {}
    for sy in (1, -1):
        pts = sorted({tr(v) for v in (-dist / 2, dist / 2, -PADS[0], PADS[0], 0)} | set(np.linspace(0, 1, 17)))
        ids = s.line((-half, sy * YR, sec['zc']), (half, sy * YR, sec['zc']), sec, pts, 'rail')
        near = lambda x: min(ids, key=lambda i: abs(s.x[i][0] - x))
        for x in (PADS[0], -PADS[0]):
            p, t = s.node(x, sy * YR, sec['h']), s.node(x, sy * YR, sec['h'])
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
        t = [.5 + v / BAR_SPAN for v in (-YR, YR, -YR / 2, YR / 2, 0, -(BAR_SPAN / 2 + YR) / 2, (BAR_SPAN / 2 + YR) / 2)]
        ids = s.line((x, -BAR_SPAN / 2, -BAR_C), (x, BAR_SPAN / 2, -BAR_C), b, t, 'bar', BAR_KG)
        for sy in (1, -1):
            i = min(ids, key=lambda i: abs(s.x[i][1] - sy * YR))
            top = s.node(x, sy * YR, sec['zc'])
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


# ---------------------------------------------------------------- forces of the hooks and levers
def holds(w=None, ax=0., ay=0., az=0., open_=(), m=M_POD, x_lift=0.):
    """Pull of each hook and lever that the loads ask for, without preload, N. Rigid pod on springs that can only pull (ties) or only push (pads).

    ax, ay, az: inertia force in g on the pod, forward, left, up. Gravity is added. Ties in open_ are gone. None: the pod comes off.
    """
    w = w or dict(drag_n=0., lift_n=0., side_n=0.)
    zf = Z0 / 1e3
    cx, cy, cz = CAD['cg'][0], CAD['cg'][1], CAD['cg'][2] - zf
    fz = m * G * (az - 1) + w['lift_n']
    My = m * G * (az - 1) * cx + w['lift_n'] * x_lift - m * G * ax * cz + w['drag_n'] * (CAD['front_z'] - zf)          # as uplift: > 0 lifts the front
    Mx = m * G * (az - 1) * cy - m * G * ay * cz - w['side_n'] * (CAD['side_z'] - zf)
    pts = [(p, 1) for n, p in TIES.items() if n not in open_] + [((sx * PADS[0], sy * PADS[1]), -1) for sx in (1, -1) for sy in (1, -1)]
    B = np.array([(1., p[0], p[1]) for p, _ in pts])
    sg = np.array([s for _, s in pts])
    d = np.array([1., 0, 0]) if fz > 0 else np.array([-1., 0, 0])
    for _ in range(100):                             # Newton steps on the set of closed contacts
        on = (B @ d) * sg > 0
        k = B[on].T @ B[on]
        if on.sum() < 3 or np.linalg.matrix_rank(k) < 3:
            on = (B @ d) * sg > -1e-3 * abs(B @ d).max()
            k = B[on].T @ B[on] + 1e-6 * np.eye(3)
        n_ = np.linalg.solve(k, [fz, My, Mx])
        if np.allclose(n_, d, rtol=1e-9, atol=1e-9):
            break
        d = .5 * d + .5 * n_ if _ > 30 else n_
    r = B @ d
    if abs(d).max() > 1e4 * (abs(fz) + abs(My) + abs(Mx)):
        return None
    out = dict.fromkeys(TIES, 0.)
    out.update({n: max(0., float(r[i])) for i, n in enumerate([n for n in TIES if n not in open_])})
    return out


def worst(**k):
    """Both positions of the lift, both signs of the side load, heavy pod for inertia and light pod for wind: largest pull of hook and lever."""
    w, out = k.pop('w', None), [0., 0.]
    for m in (M_POD, CAD['pod_kg']):
        for xl in ((X_LIFT, -X_LIFT) if w else (0.,)):
            for s in (1, -1):
                r = holds(w={**w, 'side_n': s * w['side_n']} if w else None, x_lift=xl, m=m, **{**k, 'ay': s * k.get('ay', 0.)})
                if r is None:
                    return None
                v = list(r.values())
                out = [max(out[0], *v[:2]), max(out[1], *v[2:])]
    return out


# ================================================================ run
SPACINGS = (.60, .76, .90, .94)
modes = {}
for d in SPACINGS:
    modes[f'{d * 1e3:.0f} mm'] = row = {}
    for kind, b in (('rigid bars', False), ('wing bars', True)):
        m = assembly(d, b).modes()
        row[kind] = dict(first_hz=m[0]['hz'], vertical_hz=main_mode(m, 'z'), lateral_hz=main_mode(m, 'y'), fore_aft_hz=main_mode(m, 'x'))
sens = {n: main_mode(assembly(.76, True, **k).modes(), 'z') for n, k in {'pod 17 kg': dict(pod_kg=17.), 'pod 19 kg': dict(pod_kg=19.), 'soft bar, 25,000 mm4': dict(bar_i=2.5e-8), 'stiff bar, 60,000 mm4': dict(bar_i=6e-8), 'soft corners, 1 kN/mm': dict(k_corner=1e6)}.items()}
bar_min = brentq(lambda i: main_mode(assembly(.76, True, bar_i=i * 1e-8).modes(), 'z') - L['assembly_mode_min_hz'], 1, 60) * 1e4

curve = {f: dict(zip(('pull_up_g', 'push_down_g'), hole_response(f)), road_rms_g=road_rms(f)) for f in (12, 14, 16, 18, 20, 22, 25, 30)}
PH_UP, PH_DN = (max(v[k] for v in curve.values()) for k in ('pull_up_g', 'push_down_g'))         # worst own frequency, so that they do not hang on the bar
G_FIX, HZ_FIX = max((shock(f) / G, f) for f in range(20, 400, 5))                                # pod alone on a test fixture: its frequency is not known, so take the top of the shock spectrum
VIB = {f: 3 * miles(f) / G for f in (60, 100, 200, 300)}
G_VIB = VIB[60]                                                                                  # 3 sigma on the fixture, softest pod that the fixture may show
BR, AC, LA = L['braking_g'], L['accel_g'], L['lateral_g']
CASES = {   # name: (loads, group)
    f'braking {BR} g': (dict(ax=BR), 'service'),
    f'acceleration {AC} g, {V1} km/h, head gust': (dict(w=Wh1, ax=-AC), 'service'),
    f'lateral {LA} g, {V1} km/h, side gust': (dict(w=Ws1, ay=LA), 'service'),
    f'{V2} km/h, head gust': (dict(w=Wh2), 'service'),
    f'{V2} km/h, head gust, high coefficients': (dict(w=Whi), 'service'),
    f'pothole rebound {PH_UP:.1f} g': (dict(az=PH_UP), 'service'),
    f'braking, lateral, pothole, {V2} km/h, side gust': (dict(w=Ws2, ax=BR, ay=LA, az=PH_UP), 'service'),
    f'acceleration, pothole, {V2} km/h, head gust, high coefficients': (dict(w=Whi, ax=-AC, az=PH_UP), 'service'),
    f'city crash forward, {CRASH:.0f} g': (dict(ax=CRASH), 'crash'),
    f'hit from behind, {CRASH:.0f} g': (dict(ax=-CRASH), 'crash'),
    f'fixture: vibration up, 3 sigma, {G_VIB:.0f} g': (dict(az=G_VIB), 'fixture'),
    f'fixture: shock up, {G_FIX:.0f} g': (dict(az=G_FIX), 'fixture'),
    f'fixture: shock sideways, {G_FIX:.0f} g': (dict(ay=G_FIX), 'fixture'),
}
forces = {}
for n, (k, g) in CASES.items():
    w = k.get('w') or dict(drag_n=0., lift_n=0., side_n=0.)
    a, b = worst(**k), worst(**k, open_=('rear left lever',))
    c = worst(**k, open_=('rear left lever', 'rear right lever'))
    forces[n] = dict(group=g, hook_n=a[0] * UNEQUAL, lever_n=a[1] * UNEQUAL, one_open_hook_n=b[0] * UNEQUAL if b else None, one_open_lever_n=b[1] * UNEQUAL if b else None, both_open_pod_stays=c is not None,
                     net_up_n=M_POD * G * (k.get('az', 0) - 1) + w['lift_n'], forward_n=M_POD * G * k.get('ax', 0) - w['drag_n'], sideways_n=M_POD * G * abs(k.get('ay', 0)) + w['side_n'])
top = lambda key, *g: max(v[key] or 0 for v in forces.values() if v['group'] in g)
FH, FL = top('hook_n', 'service'), top('lever_n', 'service')
FH1, FL1 = top('one_open_hook_n', 'service'), top('one_open_lever_n', 'service')
FXH, FXL = top('hook_n', 'fixture'), top('lever_n', 'fixture')
crash_n = CRASH * M_POD * G / 2 * UNEQUAL                                          # per side, forward on the hook stop, rearward on the rear stop
fric = math.atan(MU)
hook_fwd = lambda v: v * math.tan(math.radians(TAPER) + fric)                      # force along the car that belongs to the pull v on the taper, while the pod is drawn in
pull_fwd = hook_fwd(PRE) + MU * PRE                                                # what each lever has to pull forward: taper and friction of the rear pads
lean = D.PULL
line_n = max(PRE / math.cos(lean), pull_fwd / math.sin(lean))
levers = dict(preload_each_n=PRE, forward_needed_n=pull_fwd, line_force_n=line_n, from_vertical_deg=math.degrees(lean), preload_down_n=line_n * math.cos(lean), preload_forward_n=line_n * math.sin(lean),
              pull_in_driving_n=FL, pull_in_driving_other_lever_open_n=FL1, margin_of_preload=line_n * math.cos(lean) / FL1, needed_capacity_n=3 * FL1 / math.cos(lean))

# lift-off speed without any hold-down, and gap at the rear with both levers open
lift_off = {n: brentq(lambda v: wind(v, g, 0, CD, cl)['lift_n'] - CAD['pod_kg'] * G, 20, 900) for n, g, cl in (('lift 0.4, no gust', 0, CL), ('lift 0.4, gust 20 m/s', GUST, CL), ('lift 0.8, gust 20 m/s', GUST, CL_HI))}


def rear_gap(w, f):
    """Both levers open, front hooks still engaged: the pod turns about the front hooks. Largest gap at the rear in the pothole, mm."""
    zf, m, arm = Z0 / 1e3, CAD['pod_kg'], PADS[0]
    io = CAD['inertia'][1] + m * (arm ** 2 + (CAD['cg'][2] - zf) ** 2)
    hold = (m * G - w['lift_n']) * arm + w['drag_n'] * (CAD['front_z'] - zf)
    if hold <= 0:
        return math.inf
    best, k = 0., (2 * math.pi * f) ** 2
    for a, dt in ACC.values():
        z, v = -hold / io / k, 0.
        for ai in a:
            v += (max(0., -k * z - 2 * math.pi * f / Q * v) * (z < 0) - (hold + m * ai * arm) / io) * dt
            z += v * dt
            best = max(best, z)
    return best * 2 * arm * 1e3


gap = {k: rear_gap(w, modes['760 mm']['wing bars']['vertical_hz']) for k, w in (('no wind', dict(lift_n=0., drag_n=0.)), (f'{V1} km/h', WIND[f'{V1} km/h']), (f'{V1} km/h, head gust', Wh1))}
catch = dict(service_n=2 * FL, design_n=3 * 2 * FL)                                # one catch in the middle does the work of both levers


# ---------------------------------------------------------------- rails and crossbars. On the car: driving loads, pothole, crash
def rail_stress(d, bar_i=BAR_I):
    s, out = assembly(d, True, bar_i=bar_i), {}
    for c, k in {'1 g': {}, f'pothole, {PH_DN:.1f} g down': dict(az=-PH_DN), f'braking, lateral, pothole, {V1} km/h, side gust': dict(ax=BR, ay=LA, az=-PH_DN, w=Ws1), f'crash, {CRASH:.0f} g': dict(ax=CRASH)}.items():
        w = k.get('w')
        lo = [(s.pod, np.array([-w['drag_n'], w['side_n'], w['lift_n'], -w['side_n'] * (CAD['side_z'] - CAD['cg'][2]), 0, 0]))] if w else []
        u = s.static([v * G for v in (k.get('ax', 0), k.get('ay', 0), k.get('az', 0) - 1)], lo)
        sg = s.stress(u, 'rail') / 1e6
        out[c] = dict(rail_mpa=sg, safety=FY['6061-T6'] / sg, bar_mpa=s.stress(u, 'bar') / 1e6, sag_mm=float(-u[6 * s.pod + 2] * 1e3))
    return out


def tilt(d, **k):
    """Change of pitch and roll of the pod against rest, from rail and crossbar bending, degrees."""
    s, w = assembly(d), k.get('w') or dict(drag_n=0., side_n=0., lift_n=0.)
    ld = np.array([-w['drag_n'], w['side_n'], w['lift_n'], -w['side_n'] * (CAD['side_z'] - CAD['cg'][2]), -w['drag_n'] * (CAD['front_z'] - CAD['cg'][2]), 0])
    u = s.static([k.get('ax', 0) * G, k.get('ay', 0) * G, 0], [(s.pod, ld)])
    return dict(pitch=abs(math.degrees(u[6 * s.pod + 4])), roll=abs(math.degrees(u[6 * s.pod + 3])))


rail = {f'{d * 1e3:.0f} mm': rail_stress(d) for d in SPACINGS}
pointing = {c: tilt(.76, **k) for c, k in ((f'acceleration {AC} g, {V1} km/h, head gust', dict(ax=-AC, w=Wh1)), (f'braking {BR} g', dict(ax=BR)), (f'lateral {LA} g, {V1} km/h, side gust', dict(ay=LA, w=Ws1)))}
# hooks pull 38 mm inside the middle of the rail, levers 33 mm outside: twist of the tube, and the side walls that carry the blocks
off = dict(hook_mm=(YR - HOOK[1]) * 1e3, lever_mm=(TOE[1] - YR) * 1e3)
twist_nm = max(FH1 * off['hook_mm'], FL1 * off['lever_mm']) / 1e3
rail_twist = dict(**off, moment_nm=twist_nm, shear_mpa=twist_nm / RSEC['wt'] / 1e6, angle_mrad=twist_nm * .2 / (E_AL / 2 / (1 + NU) * RSEC['J']) * 1e3)
M6 = dict(area=20.1, proof=450 * 20.1)                                             # mm2, N at yield, A2-70
wall_in = RAIL['h'] - 2 * RAIL['t']


def block(force, arm, rows=22., bolts=2):
    """Hook or lever block on a side wall of the tube: the pull acts 'arm' mm outside the wall. Two bolts above, two below, 'rows' mm apart. Bolt tension and bending of the 3 mm wall."""
    t = force * arm / rows
    return dict(bolt_n=t / bolts, bolt_safety=M6['proof'] / (t / bolts), wall_mpa=t * wall_in / 8 / (60 * RAIL['t'] ** 2 / 6), wall_safety=FY['6061-T6'] / (t * wall_in / 8 / (60 * RAIL['t'] ** 2 / 6)))


fix_hook = {n: block(f, 18.) for n, f in (('preload', PRE), ('preload plus one lever open', PRE + FH1))}
fix_lever = {n: block(f, 13. + 4) for n, f in (('preload', line_n), ('three times the pull with the other lever open', levers['needed_capacity_n']))}
pin = {f'pin {d} mm': {n: dict(mpa=f * 13. / (math.pi * d ** 3 / 32), safety_10_9=FY['10.9 pin'] / (f * 13. / (math.pi * d ** 3 / 32))) for n, f in (('preload', line_n), ('three times the pull with the other lever open', levers['needed_capacity_n']))} for d in (9., 10.)}

# ---------------------------------------------------------------- rail clamps on the crossbars: eight M8 T-bolts, nuts 60 mm long
m_all = M_POD + CAD['rails_kg'] + M_FIX
LIP = dict(t=2.0, arm=3.0, nut=60.0)                                               # mm, lip of the crossbar slot (A)
need = {'driving, sideways': top('sideways_n', 'service') * m_all / M_POD, 'driving, along the car': max(abs(v['forward_n']) for v in forces.values() if v['group'] == 'service') * m_all / M_POD, 'crash': m_all * G * CRASH}
net_up = top('net_up_n', 'service')
clamp = dict(moving_mass_kg=m_all, demand_n=need)
for t in (4., 6.):
    pre = t / (.20 * 8e-3)
    clamp[f'8 bolts at {t:.0f} Nm'] = dict(preload_n=pre, slot_lip_mpa=pre / 2 * LIP['arm'] / ((LIP['nut'] + 2 * LIP['arm']) * LIP['t'] ** 2 / 6), slip_safety={k: MU * (8 * pre - net_up) / v for k, v in need.items()})

# the clamp over the rail: each flange is a short beam from the side wall to the bolt. All of the bolt force presses the rail on the bar, the flanges end above it
_f = H.FOOT
clamp['clamp over the rail'] = {f'{t:.0f} Nm': dict(flange_bending_mpa=q, web_and_roof_mpa=q + pre / (_f['w'] * _f['t']), safety=FY['6061-T6'] / (q + pre / (_f['w'] * _f['t'])), rail_roof_mpa=pre * 2 / (2 * RAIL['t'] * _f['w']))
                                for t in (4., 6.) for pre in [t / (.20 * 8e-3)] for q in [pre * (_f['bolt'] - _f['play'] - _f['t'] / 2) / (_f['w'] * _f['t'] ** 2 / 6)]}

# ---------------------------------------------------------------- lidar on four posts
LID = SPEC['sensors']['lidar']['units'][0]
ml, r_, h_ = LID['mass_kg'], LID['body']['diameter'] / 2e3, LID['body']['height'] / 1e3
plate_kg = KG('lidar_plate') + sum(p.kg() for p in D.REG if p.name.startswith(('rk_nav', 'nav_')))
z_li = D.NECK_Z / 1e3 + h_ / 2
drag_l = CD * Wh2['q_pa'] * (2 * r_ * h_ + .132 * .025)


def ring(b, a, t, E, nu):
    """Flat plate, clamped at radius a, rigid hub of radius b: tilt stiffness Nm/rad and vertical stiffness N/m."""
    Dp = E * t ** 3 / 12 / (1 - nu * nu)
    f = [lambda r: (r, r ** 3, 1 / r, r * math.log(r)), lambda r: (1, 3 * r * r, -1 / r ** 2, math.log(r) + 1)]
    k = np.linalg.solve([f[0](a), f[1](a), f[0](b), f[1](b)], [0, 0, b, 1])
    g = [lambda r: (1, r * r, math.log(r), r * r * math.log(r)), lambda r: (0, 2 * r, 1 / r, 2 * r * math.log(r) + r)]
    q = np.linalg.solve([g[0](a), g[1](a), g[0](b), g[1](b)], [0, 0, 1, 0])
    return abs(4 * math.pi * Dp * k[3]), abs(8 * math.pi * Dp * q[3])


def lidar_support(d=D.POST_D / 1e3):
    s, i = Beams(), math.pi * d ** 4 / 64
    sec = dict(A=math.pi * d ** 2 / 4, Iy=i, Iz=i, J=2 * i, Zy=i / d * 2, Zz=i / d * 2)
    z0, z1 = D.ZL / 1e3, (D.NECK_Z - D.PLATE) / 1e3
    hub, li, tp = s.node(0, 0, z0 - .005), s.node(0, 0, z_li), s.node(0, 0, z1)
    it = ml * (3 * r_ ** 2 + h_ ** 2) / 12
    s.m[li] = np.array([ml, ml, ml, it, it, ml * r_ ** 2 / 2])
    s.m[tp] = np.array([plate_kg] * 3 + [plate_kg * .06 ** 2 / 4] * 2 + [plate_kg * .06 ** 2 / 2])
    s.rigid(tp, li)
    for x, y in D.POSTS:
        ids = s.line((x / 1e3, y / 1e3, z0), (x / 1e3, y / 1e3, z1), sec, (.25, .5, .75), 'post')
        s.rigid(hub, ids[0])
        s.rigid(ids[-1], tp)
    kt, kz = ring(.043, .175, (D.ZL - D.ZS) / 1e3, E_AL, NU)                       # lid without the help of the fins, clamped at the edge
    s.link = [(hub, None, 2, kz), (hub, None, 3, kt), (hub, None, 4, kt)]
    s.fix = {6 * hub, 6 * hub + 1, 6 * hub + 5}
    s.build()
    m = s.modes(6)
    fh, fy, fv = main_mode(m, 'x'), main_mode(m, 'y'), main_mode(m, 'z')
    u = s.static((0, 0, 0), [(li, np.array([-(drag_l + ml * G * BR), 0, 0, 0, 0, 0]))])
    out = dict(along_hz=fh, sideways_hz=fy, vertical_hz=fv, plate_and_nav_kg=plate_kg, posts_kg=4 * RHO_AL * sec['A'] * (z1 - z0), tilt_wind_and_braking_deg=math.degrees(abs(float(u[6 * li + 4]))))
    foot_n = 0.
    for n, ax, f in (('along', 0, fh), ('sideways', 1, fy)):
        for c, a in (('vibration 3 sigma', 3 * miles(f)), ('shock', shock(f))):
            v = s.stress(s.static([a if q == ax else 0 for q in range(3)]), 'post') / 1e6
            out[f'{c} {n}'] = dict(g=a / G, mpa=v, safety=FY['6061-T6'] / v)
            foot_n = max(foot_n, a * (ml * (z_li - z0) + plate_kg * (z1 - z0)) / (4 * abs(D.POSTS[0][0 if ax == 0 else 1]) / 1e3))
    foot_m = max(v['mpa'] for v in out.values() if isinstance(v, dict)) * math.pi * (d * 1e3) ** 3 / 32 / 1e3
    out['foot'] = dict(pull_n=foot_n, bending_nm=foot_m)
    return out


lidar = lidar_support()
crash_li = CRASH * G * (ml * (z_li - D.ZL / 1e3) + plate_kg * (D.NECK_Z - D.PLATE - D.ZL) / 1e3)

# ---------------------------------------------------------------- sling: peak force F from F^2 / 2k = F0 (slack + F / k)
sling = dict(ea_n=8e3 / .06, breaks_at_n=20e3)                                     # 25 mm polyester, 6 % longer at 8 kN (A), breaking load from a search excerpt
f0 = max(math.hypot(Whi['drag_n'], max(Whi['lift_n'] - CAD['pod_kg'] * G, 0)), CD_FLAT * Wh2['q_pa'] * CAD['plan_m2'])        # a loose pod turns its large face into the wind
tether = dict(steady_n=f0)
for d in H.SPREADS:                                                                # the sling is as long as the way to the rear crossbar. Half of the loop round the bar stretches with it
    free, loop = H.sling_length(d)
    k = sling['ea_n'] / ((free + loop / 4) / 1e3)
    tether[f'crossbars {d:.0f} mm apart'] = dict(free_mm=free, loop_mm=loop, k_n_per_m=k, **{f'slack {sl * 1e3:.0f} mm': dict(peak_n=pk, safety=sling['breaks_at_n'] / pk) for sl in (0., .005, .01, .02) for pk in [f0 + math.sqrt(f0 * f0 + 2 * k * f0 * sl)]})
SLACK = .020                                                                       # m, the most that the slide buckle may leave
LUG = dict(x=(-206., -182.), y=(-56., -44.), z=(12., 42.), hole=14., hole_at=(-194., 29.), t=12.)       # mm, as in the CAD: under the solid rear edge, beside the catch, hole along y
F_S = max(v[f'slack {SLACK * 1e3:.0f} mm']['peak_n'] for v in tether.values() if isinstance(v, dict))
L_ = LUG['x'][1] - LUG['x'][0]
e_ = LUG['hole_at'][1] - LUG['z'][0] - LUG['hole'] / 2                              # metal below the hole
arm = LUG['z'][1] - LUG['hole_at'][1]
lug = dict(**LUG, pull_n=F_S, bearing_mpa=F_S / (LUG['t'] * 10), tear_out_mpa=F_S / (2 * LUG['t'] * (LUG['hole_at'][0] - LUG['x'][0] - 4)), root_bending_along_mpa=F_S * arm / (LUG['t'] * L_ ** 2 / 6),
           root_bending_sideways_mpa=F_S * arm / (L_ * LUG['t'] ** 2 / 6), beside_hole_mpa=F_S / (LUG['t'] * (L_ - LUG['hole'])), below_hole_mpa=F_S * (LUG['hole'] + e_) / 8 / (LUG['t'] * e_ ** 2 / 6))
lug['safety'] = FY['6061-T6'] / max(v for k, v in lug.items() if k.endswith('_mpa'))

# ---------------------------------------------------------------- lifting: two grips, or a hoist on the four shackle holes. Twice the weight for a jerk (A), 1.3 for uneven hands
side = M_POD * G / 2 * 2 * UNEQUAL
g_out, g_arm, tab = 5. + 46., 9., 20.                                              # mm, bar of the handle outside of the wall, screws below the upper edge of the pad that rests on the wall, width of the plate at a screw
lifting = dict(each_side_n=side, screw_pull_n=side * g_out / g_arm / 2, plate_bending_mpa=side * g_out / 2 / (tab * 5. ** 2 / 6), plate_yield_mpa=FY['6061-T6'], handle_bending_mpa=side / 2 * 14. / (math.pi * 12. ** 3 / 32),
               shackle_hole_each_n=M_POD * G * 2 * UNEQUAL / 2, shackle_hole_mpa=M_POD * G * 2 * UNEQUAL / 2 / ((24. - 13.) * 5.))      # hoist: two of the four holes carry
lifting['screw_safety'] = 16.5e3 / math.hypot(lifting['screw_pull_n'], side / 2)
lifting['plate_safety'] = lifting['plate_yield_mpa'] / max(lifting['plate_bending_mpa'], lifting['shackle_hole_mpa'])

# ---------------------------------------------------------------- lid screws
lid = D.lid()[0]
lp = cut(lid, 2, D.ZL - 1)[0]
lid_line, lid_area = lp.length, lp.area                                            # mm, mm2: every edge of the lid, pockets included
inner_kg = KG('pod_lid', 'pod_fins', 'pod_lid_cover', 'lidar_plate') + ml + sum(p.kg() for p in D.REG if p.name.startswith(('pod_lid_side', 'lidar_post', 'rk_nav', 'nav_', 'jetson_', 'gnss_')))
dp_hot = 101.3 * (85 - 20) / 293                                                   # kPa, sealed at 20 C, air inside at 85 C
dp_alt = dp_hot + 101.3 - 79.5
SEAL = 3.0                                                                         # N/mm, silicone cord of 3 mm, 50 Shore, squeezed by 20 to 25 % (A)
lid_need = dict(seal_n=SEAL * lid_line, pressure_no_vent_n=dp_alt * lid_area / 1e3, shock_n=inner_kg * G * G_FIX, gel_n=60.)
M4 = dict(area=8.78, root=3.24)


def screws(n, torque, load, k=.2, d=4., area=M4['area'], fy=FY['A2-70 screw']):
    pre = torque / k / d * 1e3
    return dict(count=n, torque_nm=torque, preload_each_n=pre, preload_stress_share=pre / area / fy, load_each_n=load / n, clamp_safety=pre * n / load)


N_LID = 22
lid_screw = dict(edge_length_mm=lid_line, area_m2=lid_area / 1e6, spacing_mm=lid_line / N_LID, demand_n=lid_need, moving_with_the_lid_kg=inner_kg, pressure_kpa=dict(hot=dp_hot, hot_at_2000_m=dp_alt),
                 with_vent=screws(N_LID, 2.0, lid_need['seal_n'] + lid_need['shock_n'] + lid_need['gel_n']), without_vent=screws(N_LID, 2.0, sum(lid_need.values())),
                 plate_bulge_without_vent_mm=.0040 * dp_alt / 1e3 * 330 ** 4 / (69e3 * 10 ** 3 / 12 / (1 - NU ** 2)))
strip = lambda d, le, tau: math.pi * d * .75 * le * tau                            # N, thread in the body: 75 % of the cylinder carries (A)
thread = {f'M{d:.0f}, {le:.0f} mm in 6061-T6': dict(strips_at_n=strip(d, le, .58 * 240), screw_yields_at_n=450. * a) for d, le, a in ((3, 6, 5.03), (4, 8, 8.78), (5, 10, 14.2), (6, 12, 20.1), (8, 16, 36.6))}

# ---------------------------------------------------------------- dome
dome_kg = part['pod_dome'].kg()
dome_area = CAD['plan_m2']
dome_need = dict(suction_n=Whi['lift_n'], with_pothole_n=Whi['lift_n'] + dome_kg * G * (PH_UP - 1), fixture_shock_n=dome_kg * G * G_FIX)
dome_need['design_n'] = 3 * dome_need['with_pothole_n']
dome_screw = dict(demand_n=dome_need, per_screw_design_n=dome_need['design_n'] / 8 * UNEQUAL, per_screw_shock_n=dome_need['fixture_shock_n'] / 8 * UNEQUAL,
                  washer_mm=12., bearing_mpa=dome_need['design_n'] / 8 * UNEQUAL / (math.pi / 4 * (12 ** 2 - 5.5 ** 2)), shear_through_dome_mpa=dome_need['design_n'] / 8 * UNEQUAL / (math.pi * 12 * 3), asa_hot_yield_mpa=FY_ASA / 2,
                  heat_growth_mm=(95e-6 - 23e-6) * 60 * 200)


# ---------------------------------------------------------------- insulation between pod and rails, and the cam on the toe
SHOE = dict(steel=3.0, plastic=2.0, width=14.0)                                    # mm: hard steel cap on a glass fibre laminate plate, let into the face of the toe
SUNK = SHOE['steel'] + SHOE['plastic']


def line_contact(n, r, width, *pair):
    """Largest pressure under a cylinder of radius r mm on a flat, MPa. pair: modulus in GPa and Poisson's ratio of both sides."""
    e = 1 / sum((1 - nu ** 2) / (E * 1e3) for E, nu in pair)
    return math.sqrt(n / width * e / (math.pi * r))


def insulation():
    """The pod must not touch the metal of the car. Pressure on the plastic between pod and rail at every holding point, and what plastic below the clamp feet would do."""
    al, st = (69., .33), (200., .30)
    loads = {'preload': line_n, 'other lever open': (PRE + FL1) / math.cos(lean)}
    cam = {k: {n: dict(mpa=q, yields_below_the_surface_at_mpa=1.67 * fy, safety=1.67 * fy / q) for n, r, pair, fy in (('nose 5 mm, aluminium on aluminium, without the cap', 5., (al, al), 240.), ('nose 16 mm, aluminium on aluminium', 16., (al, al), 240.), ('nose 5 mm, steel on steel cap, yield 1,000 MPa', 5., (st, st), 1000.))
               for q in [line_contact(v, r, SHOE['width'], *pair)]} for k, v in loads.items()}
    # foot of the toe with the shoe let in: section at the leg, x = -162
    x0, z0 = D.CAMP[0] + D.CAMR * math.sin(lean), D.CAMP[1] - D.CAMR * math.cos(lean)
    top = z0 + (-162. - x0) * math.tan(lean) - SUNK / math.cos(lean)
    foot = {k: dict(mpa=m / (14. * h ** 2 / 6), safety=240. * 14. * h ** 2 / 6 / m) for k, v in loads.items() for h in [top - 3.] for m in [v * math.cos(lean) * (-162. - x0) + v * math.sin(lean) * (z0 - 3. - h / 2)]}
    taper = 26. * 20. / math.cos(math.radians(TAPER))
    p = {'hook, tapered face, preload and one lever open': (PRE + FH1, taper), 'hook, flat stop, crash': (crash_n, 26. * 10.6), 'rear stop, hit from behind': (crash_n, 26. * 16.5),
         'toe shoe below the steel cap, preload': (line_n, SHOE['width'] * 2 * SHOE['steel']), 'toe shoe below the steel cap, other lever open': (loads['other lever open'], SHOE['width'] * 2 * SHOE['steel']),
         'rear catch, design load': (catch['design_n'], 22. * 5.5)}
    out = dict(cam_contact=cam, toe_foot_behind_the_shoe=foot, foot_height_at_the_leg_mm=top - 3., pressure={n: dict(load_n=f, area_mm2=a, mpa=f / a) for n, (f, a) in p.items()})
    keep = .75                                                                     # A  share of the bolt preload that is left after creep of a plastic washer
    out['plastic below the clamp feet'] = {f'{t:.0f} Nm': dict(washer_mpa=t / (.20 * 8e-3) / (math.pi / 4 * (20 ** 2 - 9 ** 2)), slip_safety_in_the_crash=MU * (8 * keep * t / (.20 * 8e-3) - net_up) / need['crash']) for t in (4., 6.)}
    return out


# ---------------------------------------------------------------- pads and pedestal press on the boards
PAD_E = {'soft pads, 0.2 MPa': .2, 'ultra soft pads or gel, 0.06 MPa': .06}        # modulus. G, both kinds are sold with 3 W/mK
PAD_TOL = {'rk-pwr': .15}                                                          # mm, height tolerance that presses the pads more (A): RK-PWR stands on the machined floor, all others get .3
FREE = {1.0: 1.5, 1.5: 2.0, 2.0: 2.5, 3.0: 4.0, 4.0: 5.0}                          # mm, pressed thickness: thickness to buy
E_FR4, NU_FR4, STRAIN_OK = 22e3, .15, 500e-6                                       # MPa, and strain on the surface that ceramic capacitors and solder balls take for years (G, usual limit for assembly)
SCREWS = {'rk-car': [(80.43, 63.71), (216.93, 63.71), (222.43, 143.71), (152.43, 63.71), (152.43, 143.71)], 'rk-net': [(3.3, 3.3), (60.7, 3.3), (3.1, 146.8), (60.9, 146.8)], 'rk-pwr': [(x, y) for x in (4., 49.6, 102.4, 156.) for y in (4.2, 86.)],
          'rk-cam4': [(68.88, 53.91), (68.88, 6.91), (5., 5.), (7.88, 53.91)]}       # board coordinates of board_temperatures.py, read from the board files
MIDDLE = {'rk-car': (75.80, 135.21), 'rk-net': (29.8, 63.21)}                      # 10 mm standoff between RK-CAR and RK-NET. Held if a post from the floor stands below it
MEZZ = {'rk-car': (54.7, 100.7, 97.7, 109.7), 'rk-net': (8.7, 54.7, 25.7, 37.7)}   # connector between both boards, x0, x1, y0, y1
MODULE = [(76.93, 57.71), (76.93, 149.71), (155.93, 57.71), (155.93, 149.71)]      # spacers of the module. Module and plate are one stiff body, the pedestal of the lid presses on its middle


class Sheet:
    """Thin plate of rectangular elements with 12 degrees of freedom, on point supports and on soft pads that push but do not pull."""

    def __init__(s, box, t, step=2.5):
        x0, x1, y0, y1 = s.box = box
        nx, ny = round((x1 - x0) / step), round((y1 - y0) / step)
        s.t, s.hx, s.hy = t, (x1 - x0) / nx, (y1 - y0) / ny
        s.x, s.y = (v.ravel() for v in np.meshgrid(np.linspace(x0, x1, nx + 1), np.linspace(y0, y1, ny + 1), indexing='ij'))
        a = (np.arange(nx)[:, None] * (ny + 1) + np.arange(ny)).ravel()
        s.con = np.c_[a, a + ny + 1, a + ny + 2, a + 1]
        px = lambda x, y: np.array([1, x, y, x * x, x * y, y * y, x ** 3, x * x * y, x * y * y, y ** 3, x ** 3 * y, x * y ** 3])
        dx = lambda x, y: np.array([0, 1, 0, 2 * x, y, 0, 3 * x * x, 2 * x * y, y * y, 0, 3 * x * x * y, y ** 3])
        dy = lambda x, y: np.array([0, 0, 1, 0, x, 2 * y, 0, x * x, 2 * x * y, 3 * y * y, x ** 3, 3 * x * y * y])
        cu = lambda x, y: np.array([[0, 0, 0, 2, 0, 0, 6 * x, 2 * y, 0, 0, 6 * x * y, 0], [0, 0, 0, 0, 0, 2, 0, 0, 2 * x, 6 * y, 0, 6 * x * y], [0, 0, 0, 0, 2, 0, 0, 4 * x, 4 * y, 0, 6 * x * x, 6 * y * y]])
        A_ = np.array([f(x, y) for x, y in ((0, 0), (s.hx, 0), (s.hx, s.hy), (0, s.hy)) for f in (px, dx, dy)], float)
        inv = np.linalg.inv(A_)
        D_ = E_FR4 * t ** 3 / 12 / (1 - NU_FR4 ** 2) * np.array([[1, NU_FR4, 0], [NU_FR4, 1, 0], [0, 0, (1 - NU_FR4) / 2]])
        g, k = np.array([-1, 0, 1]) * math.sqrt(.6) / 2 + .5, np.zeros((12, 12))
        for u, wu in zip(g, (5, 8, 5)):
            for v, wv in zip(g, (5, 8, 5)):
                q = cu(u * s.hx, v * s.hy) @ inv
                k += q.T @ D_ @ q * wu * wv / 324 * s.hx * s.hy
        s.mid = cu(s.hx / 2, s.hy / 2) @ inv
        e = (3 * s.con[:, :, None] + np.arange(3)).reshape(len(s.con), 12)
        s.K = csr_matrix((np.tile(k.ravel(), len(e)), (np.repeat(e, 12, 1).ravel(), np.tile(e, 12).ravel())), shape=(3 * len(s.x),) * 2)
        s.e, s.held, s.f, s.pads, s.stiff = e, {}, np.zeros(3 * len(s.x)), [], []

    def near(s, x, y):
        return int(np.argmin((s.x - x) ** 2 + (s.y - y) ** 2))

    def pad(s, name, box, free, pressed, e, sign):
        """sign: +1 pushes the board up (away from the floor), -1 down."""
        x0, x1, y0, y1 = box
        cx, cy = s.x[s.con].mean(1), s.y[s.con].mean(1)
        m = (cx > x0) & (cx < x1) & (cy > y0) & (cy < y1)
        if not m.any():
            m[np.argmin((cx - (x0 + x1) / 2) ** 2 + (cy - (y0 + y1) / 2) ** 2)] = True
        a = np.zeros(len(s.x))
        np.add.at(a, s.con[m].ravel(), (x1 - x0) * (y1 - y0) / m.sum() / 4)
        s.pads.append((name, a * e / free, free - pressed, sign))

    def body(s, points, load):
        """Stiff body on the given points, pushed down in its middle: keeps the points in one plane."""
        q = s.stiff = [s.near(*p) for p in points]
        x, y = s.x[q] - s.x[q].mean(), s.y[q] - s.y[q].mean()
        T = np.eye(len(q)) - (M := np.c_[np.ones(len(q)), x, y]) @ np.linalg.pinv(M)      # part of the movement that is not a plane
        i = 3 * np.array(q)
        s.K = s.K + csr_matrix((1e4 * T.ravel(), (np.repeat(i, len(q)), np.tile(i, len(q)))), shape=s.K.shape)
        s.f[i] -= load / len(q)

    def solve(s):
        n = 3 * len(s.x)
        ok = np.ones(n, bool)
        ok[list(s.held)] = False
        on = [np.ones(len(s.x), bool) for _ in s.pads]
        for _ in range(20):
            d, f = np.zeros(n), s.f.copy()
            for (_, k, c, g), o in zip(s.pads, on):
                d[::3] += k * o
                f[::3] += g * k * o * c
            M = (s.K + csr_matrix((d, (np.arange(n), np.arange(n))), shape=(n, n)))[ok][:, ok].tocsc()
            u = np.zeros(n)
            u[ok] = splu(M).solve(f[ok])
            new = [c - g * u[::3] > 0 for _, _, c, g in s.pads]
            if all((a == b).all() for a, b in zip(new, on)):
                break
            on = new
        w = u[::3]
        kx, ky, kxy = s.mid @ u[s.e].T
        eps = s.t / 2 * (np.abs(kx + ky) / 2 + np.hypot((kx - ky) / 2, kxy / 2))
        cx, cy = s.x[s.con].mean(1), s.y[s.con].mean(1)
        far = np.ones(len(cx), bool)
        for q in [*(q // 3 for q in s.held), *s.stiff]:                            # below the flange of a spacer the plate model says nothing
            far &= np.hypot(cx - s.x[q], cy - s.y[q]) > 5.
        i = int(np.argmax(np.where(far, eps, 0)))
        s.back = {q: float((s.K @ u - f + d * u)[q]) for q in s.held}                # force of each support on the board, N
        return dict(board_moves_mm=float(w[np.argmax(np.abs(w))]), strain_1e_6=float(eps[i] * 1e6), at_mm=[float(cx[i]), float(cy[i])], safety=STRAIN_OK / max(float(eps[i]), 1e-9),
                    pads={n_: dict(force_n=float((k * o * (c - g * w)).sum()), pressed_mm=float(((c - g * w) * k).sum() / k.sum())) for (n_, k, c, g), o in zip(s.pads, on)})


def pads_on_boards():
    """Bending of the boards by gap pads, bosses and module. All height tolerances press the pads more."""
    import board_temperatures as BT
    out = {}
    pads = BT.PADS + [dict(n='P14', b='rk-car', at=(177.7, 181.7, 88.5, 92.5), side='T', t=1.0)]

    def board(b, e, post=False, lid_n=0., lift=0., foam=0.):                       # post: from the floor to the middle standoff below RK-NET, not in the CAD
        s = Sheet(BT.B[b]['box'], BT.B[b]['t'])
        for x, y in SCREWS[b] + ([MIDDLE[b]] if b == 'rk-net' or b in MIDDLE and post else []):
            s.held[3 * s.near(x, y)] = 0
        m = MEZZ.get(b)
        inside = np.flatnonzero((s.x > m[0]) & (s.x < m[1]) & (s.y > m[2]) & (s.y < m[3])) if m else []
        if b == 'rk-net':                                                          # the connector passes the push of the pads on to RK-CAR
            s.held.update({3 * int(i): 0 for i in inside})
        if b == 'rk-car':
            s.body(MODULE, lid_n)
            s.f[3 * np.array(inside)] += lift / len(inside)
            q = np.flatnonzero((s.x > 125) & (s.x < 196) & (s.y > 93) & (s.y < 116))      # above the NVMe drive
            s.f[3 * q] += foam / len(q)
        for p in pads:
            if p['b'] == b:
                s.pad(p['n'], p['at'], FREE[p['t']], p['t'] - PAD_TOL.get(b, .3), e, 1 if p['side'] == 'B' else -1)
        r = s.solve()
        return r, -sum(s.back[3 * int(i)] for i in inside) if b == 'rk-net' else 0.
    for name, e in PAD_E.items():
        out[name] = o = {}
        for b in ('rk-net', 'rk-cam4', 'rk-pwr'):
            o[b], q = board(b, e)
            lift = q if b == 'rk-net' else lift
        o['rk-net']['push_on_rk_car_n'] = lift
        o['rk-car, no foam above the drive'] = board('rk-car', e, lift=lift)[0]
        for back in (False, True):                                                 # NVMe drive 80 x 22 x 0.8 mm: socket at one end, one screw at the other
            s = Sheet((0., 80., 0., 22.), .8, 2.)
            for i in range(len(s.x)):
                if s.x[i] < 4.1 or (s.x[i] > 79 and abs(s.y[i] - 11) < 3):
                    s.held[3 * i] = 0
            s.pad('drive', (6., 76., 0., 22.), FREE[2.0], 2.0 - .3, e, 1)
            if back:
                s.pad('foam on top', (6., 76., 0., 22.), FREE[2.0], 2.0, e, -1)
            o['NVMe drive' + (', foam between drive and RK-CAR' if back else '')] = s.solve()
        foam = o['NVMe drive, foam between drive and RK-CAR']['pads']['foam on top']['force_n']
        for n, q in (('', 0.), (', pedestal pushes with 300 N', 300.)):
            for post in (False, True):
                o['rk-car' + (', floor post below RK-NET' if post else '') + n] = board('rk-car', e, post, q, lift, foam)[0]
        over = lambda f: board('rk-car', e, post, f, lift, foam)[0]['strain_1e_6'] - STRAIN_OK * 1e6
        out['largest push of the pedestal on the module, N, ' + name] = {}
        for post in (False, True):
            out['largest push of the pedestal on the module, N, ' + name]['with floor post' if post else 'as drawn'] = brentq(over, 0., 300., xtol=.5) if over(0.) < 0 else 0.
    v, h, half = 1.7e-6, .6e-3, 5e-3                                               # m/s (0.1 mm per minute), m, and half the width of one bead when it is pressed flat
    out['gel being pressed, 0.1 mm per minute, N'] = {'one patch': 1.5 * math.pi * 300. * .051 ** 4 / h ** 3 * v, 'beads that end 10 mm wide': 300. * v / h ** 3 * (2 * half) ** 2 * .098 * .084}      # 300 Pa s (A), slow flow between two plates
    return out


# ---------------------------------------------------------------- roof load
roof = dict(pod_cad_kg=CAD['pod_kg'], pod_design_kg=M_POD, rails_and_fixing_kg=CAD['rails_kg'] + M_FIX, on_the_crossbars_kg=m_all, rack_kg=RACK_KG, cable_kg=.6, on_the_roof_kg=m_all + RACK_KG + .6,
            left_kg={f'{k} kg limit': k - m_all - RACK_KG - .6 for k in (34, 50, 68, 75)}, rail_reach_mm=(LEN - 2 * END) * 1e3)

# hand check of the beam model
s0 = assembly(.76, False, k_corner=1e10)
a_, l_ = .38 - PADS[0], .76
sag = M_POD * G / 4 * a_ ** 2 * (3 * l_ - 4 * a_) / (6 * E_AL * RSEC['Iy'])
sag_m = float(-(s0.static((0, 0, -G)) - assembly(.76, False, 1e-6, k_corner=1e10).static((0, 0, -G)))[6 * s0.pod + 2])
ff = np.logspace(1, 3, 20001)
check = dict(sag_hand_mm=sag * 1e3, sag_model_mm=sag_m * 1e3, psd_rms_m_s2=math.sqrt(np.trapezoid(psd(ff), ff)))


# ================================================================ local stress: cube elements cut from the CAD
class Cubes:
    """Linear elastic block model of a piece of the CAD. Eight-node cubes of edge h (mm), solved with conjugate gradients. N, mm, MPa."""

    def __init__(s, shape, box, h, e=E_AL / 1e6, nu=NU):
        s.h, s.box = h, box
        n = [int(round((box[2 * a + 1] - box[2 * a]) / h)) for a in range(3)]
        s.c = [box[2 * a] + (np.arange(n[a]) + .5) * h for a in range(3)]
        s.on = np.moveaxis(filled(shape, s.c[2], s.c[0], s.c[1]), 0, 2)
        lab, k = ndimage.label(s.on)                 # only the largest connected piece
        if k > 1:
            s.on = lab == 1 + np.argmax(np.bincount(lab.ravel())[1:])
        s.ijk = np.argwhere(s.on)
        nn = [q + 1 for q in n]
        corner = np.array([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)])
        num = lambda p: (p[..., 0] * nn[1] + p[..., 1]) * nn[2] + p[..., 2]
        con = num(s.ijk[:, None] + corner[None])
        ids, con = np.unique(con, return_inverse=True)
        s.con = con.reshape(-1, 8)
        s.xyz = np.c_[ids // nn[2] // nn[1], ids // nn[2] % nn[1], ids % nn[2]] * h + np.array(box[::2])
        s.C = np.zeros((6, 6))
        s.C[:3, :3] = nu
        s.C[range(3), range(3)] = 1 - nu
        s.C[range(3, 6), range(3, 6)] = (1 - 2 * nu) / 2
        s.C *= e / (1 + nu) / (1 - 2 * nu)
        sg = corner * 2. - 1

        def bmat(p):
            d = np.array([[sg[i, a] * np.prod([(1 + sg[i, b] * p[b]) for b in range(3) if b != a]) / 8 for i in range(8)] for a in range(3)]) * 2 / h
            B = np.zeros((6, 24))
            for i in range(8):
                x, y, z = d[:, i]
                B[:, 3 * i:3 * i + 3] = [[x, 0, 0], [0, y, 0], [0, 0, z], [y, x, 0], [0, z, y], [z, 0, x]]
            return B
        g = 1 / math.sqrt(3)
        s.ke = sum(bmat(p).T @ s.C @ bmat(p) for p in itertools.product((-g, g), repeat=3)) * h ** 3 / 8
        # bending modes of the cube without parasitic shear (Wilson modes, condensed)
        xi = lambda p: np.array([-2 * p[a] for a in range(3)]) * 2 / h
        kuu, kua, kaa = np.zeros((24, 24)), np.zeros((24, 9)), np.zeros((9, 9))
        for p in itertools.product((-g, g), repeat=3):
            B, d = bmat(p), xi(p)
            Ba = np.zeros((6, 9))
            for a in range(3):
                D_ = np.zeros(3); D_[a] = d[a]
                x, y, z = D_
                Ba[:, 3 * a:3 * a + 3] = [[x, 0, 0], [0, y, 0], [0, 0, z], [y, x, 0], [0, z, y], [z, 0, x]]
            kuu += B.T @ s.C @ B * h ** 3 / 8; kua += B.T @ s.C @ Ba * h ** 3 / 8; kaa += Ba.T @ s.C @ Ba * h ** 3 / 8
        s.ke = kuu - kua @ np.linalg.solve(kaa, kua.T)
        s.B0 = bmat((0, 0, 0))
        dof = (3 * s.con[:, :, None] + np.arange(3)).reshape(-1, 24)
        m = 3 * len(ids)
        s.K = csr_matrix((np.broadcast_to(s.ke, (len(dof), 24, 24)).ravel(), (np.repeat(dof, 24, 1).ravel(), np.tile(dof, 24).ravel())), shape=(m, m))
        s.dof, s.fixed = dof, np.zeros(m, bool)

    def fix(s, f, axes=(0, 1, 2)):
        """f(x, y, z) picks the nodes."""
        for a in axes:
            s.fixed[3 * np.where(f(*s.xyz.T))[0] + a] = True

    def push(s, axis, where, mpa, side=1):
        """Nodal forces of a pressure on the outermost cubes seen along an axis, projected area."""
        p = np.zeros(len(s.fixed))
        o = [a for a in range(3) if a != axis]
        k = s.ijk[:, o[0]] * 100000 + s.ijk[:, o[1]]
        i = np.lexsort((side * -s.ijk[:, axis], k))
        i = i[np.r_[True, np.diff(k[i]) > 0]]
        at = s.ijk[i] * s.h + np.array(s.box[::2]) + s.h / 2
        i = i[where(*at.T)]
        np.add.at(p, 3 * s.con[i].ravel() + axis, mpa * s.h ** 2 / 8)
        return p

    def weight(s, axis, rho, g):
        """Nodal forces of the own mass at g, kg/m3 and m/s2."""
        p = np.zeros(len(s.fixed))
        np.add.at(p, 3 * s.con.ravel() + axis, rho * 1e-9 * g * s.h ** 3 / 8)
        return p

    def solve(s, loads=(), extra=0., tol=1e-6, thin=False):
        """loads: list of (picker of nodes, force vector N), spread evenly over the nodes. extra: nodal forces."""
        p = np.zeros(len(s.fixed)) + extra
        for f, v in loads:
            i = np.where(f(*s.xyz.T))[0]
            assert len(i), 'load finds no node'
            for a in range(3):
                p[3 * i + a] += v[a] / len(i)
        q = ~s.fixed
        if thin:                                     # shells: direct solution, factors are kept while the supports stay
            if getattr(s, 'lu', None) is None:
                s.lu = splu(s.K[q][:, q].tocsc(), permc_spec='MMD_AT_PLUS_A', diag_pivot_thresh=0.0, options=dict(SymmetricMode=True))
            u = s.lu.solve(p[q])
        else:
            K = s.K[q][:, q]
            D_ = 1 / K.diagonal()
            u, info = cg(K, p[q], rtol=tol, maxiter=20000, M=LinearOperator(K.shape, lambda r: D_ * r, dtype=float))
            assert info == 0, 'no convergence'
        s.u, s.p = np.zeros(len(p)), p
        s.u[q] = u
        t = s.u[s.dof] @ s.B0.T @ s.C.T
        s.vm = np.sqrt(.5 * ((t[:, 0] - t[:, 1]) ** 2 + (t[:, 1] - t[:, 2]) ** 2 + (t[:, 2] - t[:, 0]) ** 2) + 3 * (t[:, 3:] ** 2).sum(1))
        s.at = s.ijk * s.h + np.array(s.box[::2]) + s.h / 2
        return s

    def peak(s, where=None):
        """Largest stress, and the stress that 0.1 % of the cubes pass: a single cube in a sharp inside corner says nothing."""
        m = np.ones(len(s.vm), bool) if where is None else where(*s.at.T)
        i = np.where(m)[0][np.argmax(s.vm[m])]
        return dict(peak_mpa=float(s.vm[i]), at_mm=s.at[i].tolist(), upper_mpa=float(np.sort(s.vm[m])[-max(3, int(m.sum() * 1e-3))]))


TOE_NEW = 'rear toe with its shoe'


def grab(solid, box):
    return cq.Workplane(obj=solid if isinstance(solid, cq.Shape) else solid.val()).intersect(bx(*box)).val()


def blocks():
    out, body = {}, D.body()
    sf = lambda v, fy=FY['6061-T6']: fy / v
    y_ = lambda q: dict(q, safety=sf(q['upper_mpa']))
    scaled = lambda q, k: y_(dict(peak_mpa=q['peak_mpa'] * k, at_mm=q['at_mm'], upper_mpa=q['upper_mpa'] * k))
    # front lug: the hook presses down and rearward on the tapered face, in a crash on the tip
    b = (132, 204, 56, 108, 12, 62)
    face = lambda x, y, z: (x > 185) & (x < 199.1) & (y > 68.9) & (y < 95.1) & (z > 20) & (z < 27) & (abs(z - (28 - (x - 180) * .27)) < 1.05)
    tip = lambda x, y, z: (x > 199.9) & (z < 22.6)
    for n, solid, m in (('front lug, left, 26 mm wide', body, 1), ('front lug, right, 24 mm wide', body.mirror('XZ'), -1)):
        c = Cubes(grab(solid, b), b, 1.0)
        c.fix(lambda x, y, z: (x < 132.1) | (y < 56.1) | (y > 107.9) | (z > 61.9))
        up, out[n] = c.solve([(face, (-hook_fwd(1000.), 0, -1000.))]).peak(), {}
        for k, v in (('preload and one lever open', PRE + FH1), ('fixture shock up', FXH)):
            out[n][f'{k}, {v:.0f} N'] = scaled(up, v / 1e3)
        out[n][f'crash, {crash_n:.0f} N on the tip'] = y_(c.solve([(tip, (-crash_n, 0, 0))]).peak())
    # rear toe and rear stop lug
    b = (-210, -102, 92, 200, 3, 111)                  # large enough for the thin floor under the corner radar
    x0 = TOE[0] * 1e3
    fz = lambda x: TOE[2] * 1e3 + (x - x0) * math.tan(lean)
    for n, solid, dz in ((TOE_NEW, body, SUNK / math.cos(lean)),):
        a_, b_ = (x0 + SUNK * math.sin(lean) - 3, x0 + SUNK * math.sin(lean) + 3) if dz else (-175.6, x0 + 3)      # below the shoe the load has moved along its line
        face = lambda x, y, z: (x < b_) & (x > a_) & (abs(z + dz - fz(x)) < 1.6) & (y > 145.4) & (y < 160.6)
        c = Cubes(grab(solid, b), b, 1.5)
        c.fix(lambda x, y, z: (x > -102.1) | (y < 92.1) | (z > 110.9))
        c.solve([(face, (1000 * math.sin(lean), 0, -1000 * math.cos(lean)))])
        leg = lambda x, y, z: z < Z0
        up, floor_, out[n] = c.peak(leg), c.peak(lambda x, y, z: z > Z0), {}
        for k, v in (('preload', line_n), ('preload and other lever open', (PRE + FL1) / math.cos(lean)), ('fixture shock up', FXL / math.cos(lean))):
            out[n][f'{k}, {v:.0f} N along the lever'] = dict(leg=scaled(up, v / 1e3), body_above=scaled(floor_, v / 1e3))
        c.solve([(lambda x, y, z: z < 3.1, (0, 0, 1000.))])
        out[n]['pushed up from below, 1 kN'] = dict(y_(c.peak()), deflection_mm=float(c.u[2::3][c.xyz[:, 2] < 3.1].mean()))
    b = (-200, -150, 56, 108, 14, 60)
    c = Cubes(grab(body, b), b, 1.0)
    c.fix(lambda x, y, z: (x > -150.1) | (y < 56.1) | (y > 107.9) | (z > 59.9))
    out['rear stop lug'] = {f'hit from behind, {crash_n:.0f} N': y_(c.solve([(lambda x, y, z: (x < -185.9) & (x > -186.6) & (z < 39) & (y > 68.9) & (y < 95.1), (crash_n, 0, 0))]).peak())}
    # right wall with the car connector, 200 N on the cable 80 mm outside the wall
    (cx, _, cz), w4 = D.CONN, 38.1 / 2
    bolts = [(cx + a * w4, cz + e * w4) for a in (1, -1) for e in (1, -1)]
    b = (-130, -30, -200, -176, 42, 146)
    c = Cubes(grab(body, b), b, 1.0)
    c.fix(lambda x, y, z: (x < -129.9) | (x > -30.1) | (y > -176.1))
    F, H = 200., 80.
    near = lambda p: (lambda x, y, z: (abs(np.hypot(x - p[0], z - p[1])) < 2.6) & (y > -199) & (y < -191.9))
    con = {}
    for n, v in (('up or down', (0, 0, F)), ('fore or aft', (F, 0, 0)), ('straight out', (0, -F, 0))):
        l = []
        for p in bolts:
            t = F * H / (4 * w4) * ((1 if p[1] > cz else -1) if v[2] else (1 if p[0] > cx else -1) if v[0] else 0)      # pull and push of the screw rows
            l.append((near(p), (v[0] / 4, v[1] / 4 + t, v[2] / 4)))
        con[n] = dict(y_(c.solve(l).peak()), wall_moves_mm=float(abs(c.u[1::3]).max()))
    out['wall at the car connector, 200 N on the cable'] = dict(con, screw_pull_n=F * H / (4 * w4) + F / 4, hole_edge_to_boss_mm=math.hypot(w4, w4) - 20.1 - 4.5)
    return out


def drop(b, height=.100):
    """Pod falls flat. The toes stand 9 mm lower than the front lugs and hit first, then the front. Energy per end, linear springs."""
    n = TOE_NEW
    k = 1e6 / b[n]['pushed up from below, 1 kN']['deflection_mm']                    # N/m of one toe
    e = M_POD * G * height
    out = dict(energy_j=e, toe_stiffness_n_per_m=k)
    for c, m in (('flat, all on the two toes', M_POD), ('on one toe', M_POD)):
        kk = k * (2 if c.startswith('flat') else 1)
        F = math.sqrt(2 * e * kk)
        t = F / (2 if c.startswith('flat') else 1)
        out[c] = dict(force_per_toe_n=t, g=F / M_POD / G, toe_mpa=t / 1e3 * b[n]['pushed up from below, 1 kN']['upper_mpa'], safety=FY['6061-T6'] / (t / 1e3 * b[n]['pushed up from below, 1 kN']['upper_mpa']))
    e1 = (FY['6061-T6'] / b[n]['pushed up from below, 1 kN']['upper_mpa'] * 1e3) ** 2 / k                       # energy of both toes at yield
    out['height_that_reaches_yield_mm'] = e1 / M_POD / G * 1e3
    for lim in (50., 100.):
        out[f'travel for {lim:.0f} g mm'] = 2 * height / lim * 1e3                    # linear spring, foam needs about twice the thickness
    return out


def dome_block():
    """Front of the dome, left half. ASA 3 mm. Held at its screws, on the seam beside the intake, and at the cut 50 mm in front of the axis."""
    h = 1.5
    z0 = D.ZR + D.SEAM
    b = (50, 212, 0, 201, z0, z0 + 54)
    out = {}
    cols = [(x, y) for x, y, _ in D.dome_columns() if x > 0 and y > 0]
    d0 = D.dome()
    for n, mid in (('as drawn, 192 mm free', False), ('with a ninth screw at y = 0', True)):
        c = Cubes(grab(d0, b), b, h, E_ASA, .35)
        X, Y, Z = c.xyz.T
        c.fix(lambda x, y, z: (x < 50.1) | (z < z0 + .1))
        pts = cols + ([(D.A - 9., 0.)] if mid else [])
        for x, y in pts:
            c.fix(lambda x_, y_, z_: np.hypot(x_ - x, y_ - y) < 5.)
            assert c.fixed.any()
        c.fix(lambda x, y, z: y < .1, (1,))                                              # symmetry
        edge = (X > 190) & (Y < 96) & (Z < D.ZD + 2.1)
        q = Wh2['q_pa'] * 1e-6
        front = lambda x, y, z: x > 140
        r = {}
        for m, p in (('lift, net coefficient 2 over the front 70 mm', c.push(2, front, 2 * q, 1)), ('ram pressure on the front, coefficient 1', c.push(0, front, -q, 1))):
            c.solve(extra=p, thin=True)
            r[m] = dict(edge_mm=float(np.linalg.norm(c.u.reshape(-1, 3)[edge], axis=1).max()), edge_up_mm=float(np.abs(c.u[2::3][edge]).max()), **{k: v for k, v in c.peak().items() if k != 'peak_mpa'})
        up = r['lift, net coefficient 2 over the front 70 mm']
        r['lift, net coefficient 2 over the front 70 mm']['safety_cold'] = FY_ASA / up['upper_mpa']
        hz = {}
        for a, ax in ((0, 'along'), (2, 'up')):
            w = c.weight(a, RHO_ASA, G)
            c.solve(extra=w, thin=True)
            m = np.zeros(len(c.fixed)); np.add.at(m, (3 * c.con[:, :, None] + np.arange(3)).ravel(), RHO_ASA * 1e-9 * c.h ** 3 / 8)
            hz[ax] = math.sqrt((w @ c.u) / (m @ (c.u * 1e-3) ** 2) * 1e-3) / 2 / math.pi       # Rayleigh quotient
        r['frequency_hz'] = hz
        # static divergence: the edge strip of 60 mm turns by w / 60 mm, a turn makes more lift with slope 2 pi per rad on the strip
        chord = 60.
        turn = up['edge_up_mm'] / (2 * q) / chord                                        # rad per MPa of net pressure
        qd = 1 / (2 * math.pi * turn) * 1e6
        U = math.sqrt(2 * Wh2['q_pa'] / RHO)
        r['divergence'] = dict(q_pa=qd, safety_on_pressure=qd / Wh2['q_pa'], hot_half_stiffness=qd / 2 / Wh2['q_pa'])
        r['reduced_speed'] = dict(air_m_s=U, value=U / (min(hz.values()) * chord / 1e3), hot=U / (min(hz.values()) / math.sqrt(2) * chord / 1e3))
        r['screw_nodes'] = [int((np.hypot(X - x, Y - y) < 5.).sum()) for x, y in pts]
        out[n] = r
    return out


def tidy(o):
    if isinstance(o, dict):
        return {str(k): tidy(v) for k, v in o.items()}
    if isinstance(o, (list, tuple, np.ndarray)):
        return [tidy(v) for v in o]
    if isinstance(o, (bool, np.bool_)):
        return bool(o)
    if isinstance(o, (float, np.floating)):
        return float(f'{float(o):.4g}') if math.isfinite(o) else None               # None: no finite value, for example a pod that the wind lifts without a pothole
    return o


def for_report(out):
    """analysis/report.py reads the first mode and the corner forces under these older names."""
    out['modes']['40 x 40 x 3 tube, 760 mm'] = out['modes']['760 mm']
    out['corner_forces'] = {n: {k: v[k] for k in ('group', 'hook_n', 'lever_n')} for n, v in out['holding_forces'].items()}
    return out


def main():
    quick = '--quick' in sys.argv
    out = dict(status='estimate by hand formulas, a beam model and block models of single places. Nothing was built or tested', check=check,
               assumptions=dict(pod_design_kg=M_POD, cd=CD, cl=CL, cs=CS, cd_high=CD_HI, cl_high=CL_HI, roof_speed_factor=V_ROOF, gust_m_s=GUST, friction=MU, q_factor=Q, bar_i_mm4=BAR_I * 1e12, bar_span_m=BAR_SPAN, rack_foot_n_per_m=K_RACK, corner_n_per_m=K_CORNER, unequal_share=UNEQUAL,
                                yield_mpa=FY, asa_yield_mpa=FY_ASA, asa_e_mpa=E_ASA, car=CARP, pothole=HOLE, crash_g=CRASH, seal_n_per_mm=SEAL),
               cad=CAD, contact_points_m=dict(hook=HOOK, toe=TOE, pads=PADS), rail_section=RSEC, wind=WIND, modes=modes, mode_sensitivity_760mm_vertical_hz=sens, bar_i_for_required_mode_mm4=bar_min, road_response_by_mode_hz=curve,
               shock_top=dict(g=G_FIX, hz=HZ_FIX), vibration_3_sigma_g=VIB, holding_forces=forces, crash_per_side_n=crash_n, levers=levers, lift_off_kmh=lift_off, both_levers_open_gap_mm=gap, rear_catch=catch, rail_stress=rail, pod_tilt_deg=pointing, rail_twist=rail_twist,
               hook_block=fix_hook, lever_block=fix_lever, lever_pin=pin, rail_clamp=clamp, lidar=dict(lidar, crash_moment_nm=crash_li), sling=tether, sling_lug=lug, lifting=lifting, lid_screws=lid_screw, thread=thread, dome_screws=dome_screw, insulation=insulation(), pads_on_boards=pads_on_boards(), roof=roof)
    print(f"CAD {CAD['pod_kg']:.2f} kg, rails {CAD['rails_kg']:.2f} kg. Sag {check['sag_hand_mm']:.4f} mm by hand, {check['sag_model_mm']:.4f} mm in the model, PSD {check['psd_rms_m_s2']:.1f} m/s2 rms")
    print('\nWind (N)', {n: [round(w[k]) for k in ('drag_n', 'lift_n', 'side_n')] for n, w in WIND.items()})
    print('First mode, rigid and wing bars (Hz)', {n: [round(r[k]['first_hz']) for k in ('rigid bars', 'wing bars')] for n, r in modes.items()}, '| crossbar for the required mode, mm4:', round(bar_min), '|', tidy(sens))
    print('\nPull that the loads ask for, N, factor 1.3 included        hook  lever | one lever open: hook  lever | net up  forward  side')
    for n, v in forces.items():
        print(f"  {n:64s}{v['hook_n']:6.0f} {v['lever_n']:6.0f} |{v['one_open_hook_n']:7.0f} {v['one_open_lever_n']:6.0f} |{v['net_up_n']:7.0f} {v['forward_n']:7.0f} {v['sideways_n']:6.0f}")
    for n in ('levers', 'lift_off_kmh', 'both_levers_open_gap_mm', 'rear_catch', 'rail_stress', 'pod_tilt_deg', 'rail_twist', 'hook_block', 'lever_block', 'lever_pin', 'rail_clamp', 'lidar', 'sling', 'sling_lug', 'lifting', 'lid_screws', 'thread', 'dome_screws', 'insulation', 'pads_on_boards', 'roof'):
        print(f'\n{n}')
        for k, v in out[n].items():
            print('   ', k, json.dumps(tidy(v)))
    if quick:
        return
    out['blocks'] = blocks()
    out['drop_100_mm'] = drop(out['blocks'])
    out['dome'] = dome_block()
    for n in ('blocks', 'drop_100_mm', 'dome'):
        print(f'\n{n}')
        for k, v in out[n].items():
            print('   ', k, json.dumps(tidy(v)))
    out['run_seconds'] = time.time() - t_start
    (HERE / 'strength.json').write_text(json.dumps(tidy(for_report(out)), indent=1) + '\n')
    print('run time', round(out['run_seconds']), 's')


if __name__ == '__main__':
    main()
