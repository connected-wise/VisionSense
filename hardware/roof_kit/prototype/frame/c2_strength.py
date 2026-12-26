"""Strength of the metal frame of C2 at the speed that C2 is allowed. The load cases, wind, potholes and the block solver come from ../../mechanical/pod/strength.py.

    python c2_strength.py      some minutes, writes strength.json next to this file

Hand formulas and linear block models, nothing was built or tested. N, mm, MPa. Units of the values from strength.py: N, m, kg.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

import c2_frame as F                                     # sets the search path
from shape import *                                      # noqa: F401
import hold as HO
import strength as T
from scipy import sparse
from scipy.sparse.linalg import LinearOperator, cg, splu

HERE = Path(__file__).resolve().parent
KMH = 30.0                                               # proposed limit for C2: private ground, tether on
M_C2 = 18.0                                              # kg. The model gives about 17.5 kg with printed walls, harness, glue and foam (c2_check.py)
G = T.G
MU = .20                                                 # aluminium on aluminium, dry or with paste, low value (A)
PRE_M = {'M6': (8.0, 6.0), 'M5': (4.0, 5.0), 'M4': (2.5, 4.0)}          # torque in Nm, diameter
pre = lambda m: PRE_M[m][0] / .2 / PRE_M[m][1] * 1e3     # N, friction .2
CARRY = {'milled': 5.1, 'poor': 4.5}                      # mm of M6 thread that carries, of the 5.9 mm that the screw goes in: 0.3 go at the mouth, 0.5 at the tip of the screw. Poor: 0.6 mm more is missing at the bottom
YIELD = {'M6': 450 * 20.1, 'M5': 450 * 14.2, 'M4': 450 * 8.78}          # N, A2-70
FY = T.FY['6061-T6']
OUT = {}


# ------------------------------------------------------------------ loads at the lower speed
def loads():
    T.M_POD = M_C2
    T.ACC = {v: a for v, a in T.ACC.items() if v <= KMH}
    r = [T.hole_response(f) for f in range(12, 31, 2)]
    up, dn = max(x[0] for x in r), max(x[1] for x in r)
    head, side = T.wind(KMH, T.GUST, 0, T.CD_HI, T.CL_HI), T.wind(KMH, 0, T.GUST)
    BR, AC, LA = T.BR, T.AC, T.LA
    cases = {f'braking {BR} g': dict(ax=BR), f'acceleration {AC} g, head gust': dict(w=head, ax=-AC), f'lateral {LA} g, side gust': dict(w=side, ay=LA), f'pothole rebound {up:.1f} g': dict(az=up),
             'braking, lateral, pothole, side gust': dict(w=side, ax=BR, ay=LA, az=up), 'acceleration, pothole, head gust': dict(w=head, ax=-AC, az=up)}
    f = {}
    for n, k in cases.items():
        a, b = T.worst(**k), T.worst(**k, open_=('rear left lever',))
        f[n] = dict(hook_n=a[0] * T.UNEQUAL, lever_n=a[1] * T.UNEQUAL, one_open_hook_n=b[0] * T.UNEQUAL, one_open_lever_n=b[1] * T.UNEQUAL)
    m = {k: max(v[k] for v in f.values()) for k in next(iter(f.values()))}
    crash = T.CRASH * M_C2 * G / 2 * T.UNEQUAL
    f0 = max(math.hypot(head['drag_n'], max(head['lift_n'] - M_C2 * G, 0)), T.CD_FLAT * head['q_pa'] * T.CAD['plan_m2'])
    pull = lambda slack: max(f0 + math.sqrt(f0 * f0 + 2 * v['k_n_per_m'] * f0 * slack) for v in T.tether.values() if isinstance(v, dict))      # shortest sling
    peak = pull(T.SLACK)                                 # largest slack that is allowed
    dome = dict(lift_n=head['lift_n'], drag_n=head['drag_n'], side_n=side['side_n'], dome_pothole_n=T.dome_kg * G * up)
    return dict(speed_kmh=KMH, gust_m_s=T.GUST, pod_kg=M_C2, pothole_up_g=up, pothole_down_g=dn, cases=f, largest=m, in_the_real_pod=dict(hook_n=T.FH, lever_n=T.FL, one_open_hook_n=T.FH1, one_open_lever_n=T.FL1), crash_per_side_n=crash, sling_peak_n=peak, sling_peak_with_10_mm_slack_n=pull(.01), sling_peak_in_the_real_pod_n=T.F_S, wind_on_walls_and_dome=dome)


OUT['m6_thread'] = {k: dict(carries_mm=v, strips_at_n=T.strip(6.0, v, .58 * 240), safety_at_8_nm=T.strip(6.0, v, .58 * 240) / pre('M6'), safety_at_10_nm=T.strip(6.0, v, .58 * 240) / pre('M6') * .8) for k, v in CARRY.items()}      # 10 Nm: trial in a piece of the same plate
OUT['loads'] = LO = loads()
SLING = LO['sling_peak_n']                                # the frame is only for this speed: it is not made for the pull of the road pod
FH1, FL1, CR = LO['largest']['one_open_hook_n'], LO['largest']['one_open_lever_n'], LO['crash_per_side_n']
hook = lambda pull: np.array([-T.hook_fwd(pull), 0, -pull])                  # on the tapered face
toe = lambda pull: np.array([pull * math.tan(T.lean), 0, -pull])             # along the lever
P_HOOK, P_TOE = np.array([190.0, 82.0, 25.0]), np.array([T.TOE[0] * 1e3, 153.5, T.TOE[2] * 1e3])


# ------------------------------------------------------------------ joints of the lugs: does the flange stay closed, do the screws slip
def joint(kind, force, at, rect, m='M6'):
    """Flange rect (x0, x1, y0, y1) on the underside of the plate, held by the screws of the lug. force acts on the lug at the point 'at'. None: no load in this direction."""
    x0, x1, y0, y1 = rect
    p = np.array(F.LUG_X[kind], float)
    n, c, at = pre(m), p.mean(0), np.array(at, float)
    # lift about each edge of the flange: moment of the preload against the moment of the load
    lift = []
    for axis, edge, sign in ((0, x0, 1), (0, x1, -1), (1, y0, 1), (1, y1, -1)):
        hold = (sign * (p[:, axis] - edge)).sum() * n
        load = -force[2] * sign * (at[axis] - edge) + sign * force[axis] * (at[2] - F.PB)      # pull down beyond the edge, and push below the joint
        lift.append(hold / load if load > 0 else 1e9)
    q = p - c
    j = (q ** 2).sum()
    ms = (at[0] - c[0]) * force[1] - (at[1] - c[1]) * force[0]                                # twist in the plane of the joint
    shear = max(math.hypot(force[0] / len(p) - ms * qy / j, force[1] / len(p) + ms * qx / j) for qx, qy in q)
    grip = MU * (n + min(force[2], 0) / len(p))
    cap = lambda v: round(float(v), 2) if v < 99 else None
    return dict(force_n=[round(float(v)) for v in force], screws=f'{len(p)} x {m}', preload_each_n=n, lift_safety=cap(min(lift)), slip_safety=cap(grip / max(shear, 1e-9)), shear_in_a_screw_if_it_slips_n=shear, shear_safety_if_it_slips=cap(.58 * YIELD[m] / max(shear, 1e-9)),
                screw_preload_share_of_yield=n / YIELD[m], thread_strip_safety=T.strip(float(m[1:]), CARRY['milled'], .58 * 240) / n)


def joints():
    H, L_ = F.YH, F.YT
    w = F.FW
    up = lambda v: {'preload': T.PRE, 'preload and one lever open': T.PRE + v}
    out = {}
    for k, v in up(FH1).items():
        out[f'front lug, {k}'] = joint('front', hook(v), P_HOOK, (116, 180, H - w, H + w))
    out['front lug, crash on the flat stop'] = joint('front', np.array([-CR, 0, 0]) + hook(T.PRE), P_HOOK - (0, 0, 7), (116, 180, H - w, H + w))
    for k, v in up(FL1).items():
        out[f'toe, {k}'] = joint('toe', toe(v), P_TOE, (-162, -100, L_ - 11, L_ + 11))
    out['rear stop, hit from behind'] = joint('stop', np.array([CR, 0, 0]), (-186, H, 34), (-183, -139, H - 9, H + 9))
    out['striker, both levers open, one lever pull times 2 and 3'] = joint('striker', np.array([0, 0, -6 * LO['largest']['lever_n']]), (-172, 0, 28), (-177, -122, -11.5, 11.5))
    for k, d in (('along the car', (1, 0, 0)), ('sideways', (0, 1, 0)), ('down', (0, 0, -1))):
        out[f'sling lug, {SLING:.0f} N {k}'] = joint('sling', SLING * np.array(d, float), (-194, -50, 29), (-206, -139, -50 - w, -50 + w))
    return out


OUT['joints of the lugs'] = joints()


# ------------------------------------------------------------------ block model of plate and lugs
class Blocks(T.Cubes):
    def spring(s, where, k):
        """Spring of k N/mm in every direction, spread over the picked nodes."""
        i = np.where(where(*s.xyz.T))[0]
        d = np.zeros(len(s.fixed))
        d[(3 * i[:, None] + np.arange(3)).ravel()] = k / len(i)
        s.K = (s.K + sparse.diags(d)).tocsr()
        return i

    def solve(s, *a, **k):
        """The solver of strength.py with a coarse grid: stiff blocks of 16 mm with six motions each. A wide plate on soft pads needs many thousand steps without it."""
        old, T.cg = T.cg, lambda K, b, rtol, maxiter, M: cg(K, b, rtol=rtol, maxiter=maxiter, M=s.coarse(K))
        try:
            return super().solve(*a, **k)
        finally:
            T.cg = old

    def coarse(s, K, size=16.0):
        q = ~s.fixed
        if getattr(s, 'grid', None) is None or s.grid[0] != K.nnz or s.grid[1] != K.shape:
            _, b = np.unique(np.floor((s.xyz - s.xyz.min(0) + .1) / size).astype(int), axis=0, return_inverse=True)
            b = b.ravel()
            m, n = len(s.xyz), b.max() + 1
            mid = np.stack([np.bincount(b, s.xyz[:, a]) for a in range(3)], 1) / np.bincount(b)[:, None]
            r = (s.xyz - mid[b]) / size
            i = np.arange(m)
            c = [(3 * i + a, 6 * b + a, np.ones(m)) for a in range(3)]
            for a, u, v in ((0, 1, 2), (1, 2, 0), (2, 0, 1)):                            # turn about axis a
                c += [(3 * i + v, 6 * b + 3 + a, r[:, u]), (3 * i + u, 6 * b + 3 + a, -r[:, v])]
            row, col, val = (np.concatenate(w) for w in zip(*c))
            Z = sparse.csr_matrix((val, (row, col)), shape=(3 * m, 6 * n))[q]
            A = (Z.T @ K @ Z).tocsc()
            d = A.diagonal()
            A = A + sparse.diags(1e-7 * d + 1e-6 * d.max())
            s.grid = K.nnz, K.shape, Z, splu(A.tocsc()), 1 / K.diagonal()
        _, _, Z, lu, D_ = s.grid
        return LinearOperator(K.shape, lambda r: D_ * r + Z @ lu.solve(Z.T @ r), dtype=float)

    def tilt(s, x0, x1, y0, y1, z):
        """Pitch and roll in degrees of the top of the plate below a sensor."""
        x, y, h = s.xyz.T
        i = np.where((x > x0) & (x < x1) & (y > y0) & (y < y1) & (abs(h - z) < .1))[0]
        c = np.linalg.lstsq(np.c_[np.ones(len(i)), x[i], y[i]], s.u[3 * i + 2], rcond=None)[0]
        return math.degrees(-c[1]), math.degrees(c[2])


near = lambda p, r: (lambda x, y, z: (abs(x - p[0]) < r) & (abs(y - p[1]) < r) & (abs(z - p[2]) < r))
PAD = [((x, sy * 120.0), x) for x in HO.PAD_X for sy in (1, -1)]                  # rubber pads on the rails
K_PAD = 5000.0                                           # N/mm, a corner of the pod on its rubber pad, as K_CORNER of strength.py


def whole(h=2.0, lid=False):
    """Plate with its lugs, or the whole frame with posts, ring and lid."""
    s = [F.plate(), *(mirror(F.lug(k), sy) for k in F.PAIRS for sy in (1, -1)), F.lug('striker'), F.lug('sling')]
    top_ = F.PT
    if lid:
        s += [F.lid_ring(), *(F.post(i) for i in range(len(F.POST_AT))), wp(T.lid)]
        top_ = ZL
    n = math.ceil((F.PB - 2) / h)
    m = 212
    b = (-m, m, -m, m, F.PB - n * h, F.PB + math.ceil((top_ - F.PB) / h) * h)
    m = round(2 * m / h) * h / 2
    b = (-m, m, -m, m, *b[4:])
    c = Blocks(comp([q.val() if isinstance(q, cq.Workplane) else q for q in s]), b, h)
    for (x, y), _ in PAD:
        c.spring(lambda a, b_, z: (abs(a - x) < 16.1) & (abs(b_ - y) < 14.1) & (abs(z - F.PB) < .1), K_PAD)
    return c


def forces(c, hooks, toes, az=0., ax=0., mass=M_C2, crash=0.):
    """Pulls in N of the hooks and levers, left and right. Mass of the pod evenly over the plate, at 1 g down plus az up and ax forward."""
    l = []
    r = 1.05 * c.h + 2
    for sy, f, t in zip((1, -1), hooks, toes):
        if f:
            l.append((lambda x, y, z, sy=sy: (x > 185) & (x < 197) & (abs(y - 82 * sy) < 13.1) & (z > 20) & (z < 28), hook(f)))
        if t:
            l.append((lambda x, y, z, sy=sy: (abs(x - P_TOE[0]) < 4) & (abs(y - 153.5 * sy) < 7.6) & (abs(z - P_TOE[2]) < 6), toe(t)))
        if crash:
            l.append((lambda x, y, z, sy=sy: (x > 199) & (abs(y - 82 * sy) < 13.1) & (z < 23), np.array([-crash, 0, 0])))
    flat = (c.ijk[:, 2] * c.h + c.box[4] + c.h / 2 > F.PB) & (c.ijk[:, 2] * c.h + c.box[4] + c.h / 2 < F.PT)
    e = np.zeros(len(c.fixed))
    for a, g in ((2, az - 1), (0, ax)):
        if g:
            np.add.at(e, 3 * c.con[flat].ravel() + a, mass * G * g / flat.sum() / 8)
    return l, e


def plate_model():
    c = whole(2.0)
    say = lambda *a: print(f'  [{time.time() - T.t_start:.0f} s]', *a, flush=True)
    say(f'{len(c.ijk)} cubes')
    P0 = T.PRE
    up = LO['pothole_up_g']
    runs = {'clamped on the rails, 1 g': dict(hooks=(P0, P0), toes=(P0, P0)), 'one lever open, pothole, wind': dict(hooks=(P0 + FH1, P0), toes=(0, P0 + FL1), az=up), 'crash forward': dict(hooks=(P0, P0), toes=(P0, P0), ax=T.CRASH, crash=CR)}
    in_plate = lambda x, y, z: z > F.PB
    lugs_ = lambda x, y, z: z < F.PB
    out, ref = {}, None
    for n, k in runs.items():
        l, e = forces(c, **k)
        c.solve(l, e, tol=1e-5)
        q = {w: c.peak(f) for w, f in (('plate', in_plate), ('lugs', lugs_))}
        for v in q.values():
            v['safety'] = FY / v['upper_mpa']
        q['lift_mm'] = [float(c.u[2::3].min()), float(c.u[2::3].max())]
        if n.startswith('clamped'):
            q['tilt_below_the_cameras_deg'] = {s: dict(zip(('pitch', 'roll'), c.tilt(*boxes(s), F.PT))) for s in CAM}
        out[n] = q
        say(n, {w: round(q[w]['upper_mpa']) for w in ('plate', 'lugs')})
    l, e = forces(c, (0, 0), (0, 0), az=1 - 1.0)
    c.solve(l, e, tol=1e-5)
    out['1 g'] = dict(tilt_below_the_cameras_deg={s: dict(zip(('pitch', 'roll'), c.tilt(*boxes(s), F.PT))) for s in CAM}, plate_mpa=c.peak(in_plate)['upper_mpa'])
    say('1 g')
    return out


def boxes(q):
    p = [spot(q, x) for x in F.CAM_X]
    x, y = np.mean(p, 0)
    return x - 9, x + 9, y - 9, y + 9


def sling_model():
    """Piece of the plate around the lug for the sling, held at its cut edges."""
    b = (-207, -110, -110, 10, 12, 50)
    c = Blocks(T.grab(comp([F.plate().val(), F.lug('sling').val()]), b), b, 1.0)
    c.fix(lambda x, y, z: (x > -110.1) | (y < -109.9) | (y > 9.9))
    out = {}
    for k, d in (('along the car', (1, 0, 0)), ('sideways', (0, 1, 0)), ('down', (0, 0, -1))):
        c.solve([(lambda x, y, z: (np.hypot(x + 194, z - 29) < 8.2) & (np.hypot(x + 194, z - 29) > 6.4), SLING * np.array(d, float))], tol=1e-5)
        out[k] = {w: dict(q, safety=FY / q['upper_mpa']) for w, q in (('plate', c.peak(lambda x, y, z: z > F.PB)), ('lug', c.peak(lambda x, y, z: z < F.PB)))}
    return out


# ------------------------------------------------------------------ posts and lid
def lid_on_posts():
    """Lid, lidar and all that hangs on them: overturning and shear at the posts. The lid is stiff against the posts."""
    m, zc = T.inner_kg, (T.LID['mass_kg'] * T.z_li * 1e3 + (T.inner_kg - T.LID['mass_kg']) * 112.) / T.inner_kg           # 112 mm: middle of lid and fins
    p = np.array([q for q, _ in F.POST_AT])
    c = p.mean(0)
    q = p - c
    ix, iy = (q[:, 0] ** 2).sum(), (q[:, 1] ** 2).sum()
    out = dict(mass_kg=m, height_mm=zc, middle_of_the_posts_mm=c.tolist())
    n, L_ = 2 * pre('M4'), F.POST_L
    w, t, e, _ = F.BAR
    for k, (ax, ay, az) in {'crash 15 g forward': (T.CRASH, 0, -1), 'crash 15 g sideways': (0, T.CRASH, -1), 'pothole up': (0, 0, LO['pothole_up_g']), 'braking and lateral': (T.BR, T.LA, -1)}.items():
        f = m * G * np.array([ax, ay, az])
        mz = f[0] * (zc - F.PT), f[1] * (zc - F.PT)
        pull = f[2] / len(p) + abs(mz[0]) * np.abs(q[:, 0]).max() / ix + abs(mz[1]) * np.abs(q[:, 1]).max() / iy
        h = math.hypot(f[0], f[1]) / len(p) * T.UNEQUAL
        mom = h * L_ / 2                                 # both ends held
        out[k] = dict(pull_n=float(pull), shear_n=h, slip_safety=min(999, MU * (n - max(pull, 0)) / max(h, 1e-9)), lift_safety=min(999, (n - max(pull, 0)) * e / max(mom, 1e-9)), bending_mpa=mom / (w * t * t / 6))
    out['preload of the screws of one post, N'] = n
    out['screw stress from the preload, share of yield'] = pre('M4') / YIELD['M4']
    out['thread in the plate, 4.8 mm, strip safety'] = T.strip(4, 4.8, .58 * 240) / pre('M4')
    return out


def frequencies():
    """Whole frame as one block model: how the lid with the lidar moves against the rails. Mass of lid and lidar on the lid, the rest on the plate."""
    c = whole(8 / 3, lid=True)
    z = c.ijk[:, 2] * c.h + c.box[4] + c.h / 2
    on_lid, on_plate = z > ZL - 3, (z > F.PB) & (z < F.PT)
    ml, mp = T.inner_kg, M_C2 - T.inner_kg
    mass = np.zeros(len(c.fixed))
    for sel, m in ((on_lid, ml), (on_plate, mp)):
        for a in range(3):
            np.add.at(mass, 3 * c.con[sel].ravel() + a, m / sel.sum() / 8)
    arm = (T.LID['mass_kg'] * T.z_li * 1e3 + (ml - T.LID['mass_kg']) * 112.) / ml - ZL                                    # centre of mass above the lid
    out = {}
    x, y, zz = c.xyz.T
    top_ = np.where(abs(zz - c.xyz[:, 2].max()) < .1)[0]
    for n, a in (('along', 0), ('sideways', 1), ('up', 2)):
        p = np.zeros(len(mass))
        p[a::3] = mass[a::3] * G
        if a < 2:                                        # moment of the mass above the lid as a couple of vertical forces
            q = (x if a == 0 else y)[top_]
            q = q - q.mean()
            p[3 * top_ + 2] += -ml * G * arm * q / (q ** 2).sum()
        c.solve(extra=p, tol=1e-5)
        move = c.u[3 * top_ + a].mean()
        s = np.linalg.lstsq(np.c_[np.ones(len(top_)), x[top_], y[top_]], c.u[3 * top_ + 2], rcond=None)[0]
        turn = -s[1] if a == 0 else -s[2]
        w2 = (p @ c.u) / (mass @ (c.u * 1e-3) ** 2 + (ml * (move + turn * arm) ** 2 - ml * move ** 2) * 1e-6) * 1e-3
        out[n] = dict(first_mode_hz=math.sqrt(w2) / 2 / math.pi, lid_moves_at_1g_mm=float(move), lid_turns_at_1g_deg=math.degrees(turn), largest_mpa=c.peak()['upper_mpa'])
    # the preload of hooks and levers bends the frame: turn below each camera and of the lid below the lidar
    l, e = forces(c, (T.PRE, T.PRE), (T.PRE, T.PRE))
    c.solve(l, e, tol=1e-5)
    out['clamped on the rails, 1 g'] = dict(tilt_below_the_cameras_deg={s: dict(zip(('pitch', 'roll'), c.tilt(*boxes(s), F.PT))) for s in CAM}, tilt_of_the_lid_deg=dict(zip(('pitch', 'roll'), c.tilt(-90, 90, -90, 90, c.xyz[:, 2].max()))),
                                            largest_mpa=c.peak()['upper_mpa'], lift_mm=[float(c.u[2::3].min()), float(c.u[2::3].max())])
    return out


# ------------------------------------------------------------------ holder of the connector
def connector_(f=200.):
    """Somebody pulls at the cable with 200 N, the value of strength.md. Hand formulas for the sheet between the hole and the bend."""
    w, t, z, edge = 47., F.T_SHEET, CONN[2], F.PB + 4
    arm = 45.                                            # mm from the sheet to the middle of the plug (E)
    b1 = f * (z - edge) / (w * t * t / 6)                # pulled away from the pod
    b2, tau = f * (z - edge) / (t * w * w / 6), f * arm * t / (w * t ** 3 / 3)          # pulled along the car: bending in the plane, twist
    y = [p[1] for p in F.CONN_X][0]
    pull = f * (z - F.PB) / (abs(CONN[1]) - F.EDGE - abs(y))
    fy = 210.                                            # stainless steel 1.4301, class value, from memory
    return dict(pulled_away_mpa=b1, pulled_along_mpa=math.sqrt(b2 ** 2 + 3 * tau ** 2), safety=fy / max(b1, math.sqrt(b2 ** 2 + 3 * tau ** 2)), pull_on_both_screws_n=pull, preload_of_both_screws_n=2 * pre('M4'), slip_safety=MU * (2 * pre('M4') - pull) / f,
                thread_m3_in_the_sheet_strip_safety=T.strip(3, 3.0, .58 * fy) / (.5 / .2 / 3 * 1e3))


# ------------------------------------------------------------------ camera post and radar feet
def sensors_():
    out = {}
    c = Blocks(F.cam_post().val(), (-48, 0, -14, 14, F.PT, F.PT + 54), 1.0)
    c.fix(lambda x, y, z: z < F.PT + .1)
    m = .12                                              # kg, camera, holder, cap and head of the post (A)
    on = lambda x, y, z: (z > LEDGE - .1) & (x > -14)
    r = {n: (c.solve([(on, m * G * np.array(d, float))], tol=1e-5), float(np.abs(c.u.reshape(-1, 3)[on(*c.xyz.T)] @ np.array(d, float)).mean()), c.peak()['upper_mpa'])[1:] for n, d in (('along', (1, 0, 0)), ('sideways', (0, 1, 0)), ('up', (0, 0, 1)))}
    out['camera post'] = dict(mass_kg=m, first_mode_hz={k: math.sqrt(G / v[0] * 1e3) / 2 / math.pi for k, v in r.items()}, stress_at_15_g_mpa={k: 15 * v[1] for k, v in r.items()})
    for q in ('R0', 'R1'):
        d, h, zc = P.SENS[q]['size'][2], min(P.SENS[q]['size'][:2]) / 2, P.SENS[q]['pos'][2]
        s = wp(F.radar_foot(q).val().translate(cq.Vector(*(-v for v in P.SENS[q]['pos'])))) if q == 'R0' else yaw_back(F.radar_foot(q), q)
        w = 66 if q == 'R0' else 34
        z0 = F.PT - zc
        b = (-d - 15, -d + 1, -w, w, z0, z0 + math.ceil(h - 1 - z0))
        c = Blocks(s.val() if isinstance(s, cq.Workplane) else s, b, 1.0)
        c.fix(lambda x, y, z: (z < z0 + .1) & (np.min([np.hypot(x + d + F.FOOT_D, y - v) for v in F.FOOT_Y[q]], 0) < 5.0))
        kg = T.D.P.SPEC['sensors']['radar']['mass_kg'] if 'mass_kg' in P.SPEC['sensors'].get('radar', {}) else {'R0': .455, 'R1': .186}[q]
        rim = lambda x, y, z: (x > -d - .1) & (z > z0 + 6)
        res = {}
        for n, v in (('along', (1, 0, 0)), ('sideways', (0, 1, 0)), ('up', (0, 0, 1))):
            i = np.where(rim(*c.xyz.T))[0]
            e = np.zeros(len(c.fixed))
            for a in range(3):
                e[3 * i + a] = kg * G * v[a] / len(i)
            if v[0] == 0:                                # the radar stands half its depth in front of the sheet: moment as forces along x
                k = c.xyz[i][:, 1 if v[1] else 2]
                k = k - k.mean()
                e[3 * i] += -kg * G * d / 2 * k / (k ** 2).sum() * (1 if v[2] else 1)
            c.solve(extra=e, tol=1e-5)
            U = c.u.reshape(-1, 3)[i]
            res[n] = float(e @ c.u / (kg * G)), c.peak()['upper_mpa']
        turn = math.degrees(np.polyfit(c.xyz[i][:, 2], U[:, 0], 1)[0])
        out[f'foot of radar {q}'] = dict(mass_kg=kg, first_mode_hz={k: math.sqrt(G / v[0] * 1e3) / 2 / math.pi for k, v in res.items()}, stress_at_15_g_mpa={k: 15 * v[1] for k, v in res.items()}, pitch_at_1g_deg=abs(turn))
    return out


def yaw_back(s, q):
    R = P.rot((0, 0, P.SENS[q]['rpy'][2])).T
    v = s.val().translate(cq.Vector(*(-a for a in P.SENS[q]['pos'])))
    return wp(v.moved(cq.Location(cq.Plane(origin=(0, 0, 0), xDir=tuple(R[:, 0]), normal=tuple(R[:, 2])))))


def main():
    for n, f in (('posts and lid', lid_on_posts), ('holder of the connector', connector_), ('camera post and radar feet', sensors_), ('sling lug', sling_model), ('plate and lugs', plate_model), ('whole frame', frequencies)):
        if len(sys.argv) > 1 and not any(a in n for a in sys.argv[1:]):
            continue
        OUT[n] = f()
        print(n, f'[{time.time() - T.t_start:.0f} s]', json.dumps(T.tidy(OUT[n]), indent=1), flush=True)
    out = HERE / 'strength.json'
    old = json.loads(out.read_text()) if len(sys.argv) > 1 and out.exists() else {}        # single blocks go into the file that is there
    out.write_text(json.dumps({**old, **T.tidy(OUT)}, indent=1) + '\n')


if __name__ == '__main__':
    print(json.dumps(T.tidy(OUT), indent=1), flush=True)
    main()
