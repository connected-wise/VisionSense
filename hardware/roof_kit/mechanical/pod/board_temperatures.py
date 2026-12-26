"""Temperatures of the board parts in the closed space of the pod, with and without gap pads.

    python board_temperatures.py            writes board_temperatures.csv, prints the tables used in board-temperatures.md
    python board_temperatures.py --checks   grid, heat balance and sensitivity

Method: each board is a thin plate on a 1 mm grid. Copper spreads the heat, both sides give it to the air or to near metal, gap pads lead it to
floor, lid or shelf. Every part with a loss is a node above its footprint. The floor under the pads is a second plate.
Nobody has built the kit. Every number marked A below is an assumption.
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
AIR = 70.0                                  # design air temperature in the closed space at 45 C ambient, the second column is 75 C
CU, FR4 = 390.0, 0.35                       # W/mK
# metal near the boards against the air in the closed space, K. From cooling.json, gap pads and an internal fan, T5000, 50 C ambient:
# air 73.9, body 73.7, lid 68.0, lidar housing 76.3 with 300 cm2 in the open air. All minus 5 K at 45 C ambient
METAL = dict(floor=-0.2, lid=-4.5, lid_near=-2.0, shelf=1.5, plate=2.5, air=0.0)     # A: lid 1.4 K above its mean 60 mm from the module, 4 K beside it
H_AIR = 15.0                                # A  W/m2K per side with a small internal fan, 9 by air and 6 by radiation

# ------------------------------------------------------------------ boards
# o = board origin in the placement file, box = outline in board coordinates, cu = copper thickness in mm (stackup), cover = share of copper left (A)
# top, bot = kit height of both sides. h = (top, bottom) W/m2K, sink = what the two sides see. kit = board to kit coordinates
B = {
    'rk-car': dict(o=(0, 0), box=(59.9, 239.9, 53.7, 153.7), cu=.035 * 3 + .018 * 7, cover=.6, t=1.71, top=67.31, bot=65.60, h=(H_AIR, H_AIR), sink=('air', 'air'),
                   kit=lambda x, y: (97 - y, 157 - x),
                   regions=[('T', 66.4, 166.4, 60.2, 147.2, 10.0, 8.0),       # A  below the module: 5.5 mm gap, underside of the module 8 K above the air
                            ('B', 119, 199, 93.5, 115.5, 8.0, 10.0)]),       # A  above the NVMe drive: drive 10 K above the air
    'rk-net': dict(o=(100, 60), box=(0, 64, 0, 150), cu=.035 * 2 + .0152 * 4, cover=.6, t=1.6, top=55.60, bot=54.00, h=(12.0, 9.0), sink=('air', 'floor'),
                   kit=lambda x, y: (25 - y, 111 - x), regions=[]),          # bottom: 8 mm of air to the floor
    'rk-cam4': dict(o=(115.496, 39.162), box=(0, 75, 0, 60), cu=.035 * 4, cover=.6, t=1.6, top=67.31, bot=65.71, h=(H_AIR, 12.0), sink=('air', 'shelf'),
                    kit=lambda x, y: (27.3 - y, 181 - x), regions=[]),       # position A. Position B: x = 126 - xb, y = -83 + yb
    'rk-pwr': dict(o=(100, 60), box=(0, 160, 0, 90), cu=.07 * 4, cover=.7, t=1.6, top=53.60, bot=52.00, h=(H_AIR, 10.0), sink=('air', 'floor'),
                   kit=lambda x, y: (-60 - y, 37 - x),
                   regions=[('B', 50, 110, 5, 85, 20.0, METAL['floor']), ('B', 110, 146, 38, 62, 20.0, METAL['floor'])]),      # 2 mm of air above the raised floor
    'rk-nav': dict(o=(100, 60), box=(0, 60, 0, 60), cu=.035 * 2 + .0152 * 2, cover=.6, t=1.6, top=198.0, bot=196.4, h=(5.0, 8.0), sink=('air', 'air'),
                   kit=lambda x, y: (33 - y, 30 - x), regions=[], posts=[(4, 4), (56, 4), (4, 56), (56, 56)], g_post=.15)}      # A  W/K per standoff to the lidar plate


def phase(p_bus, vin):
    """Losses of one converter phase of RK-PWR, formulas of electronics/rk-pwr/calc.py. Boost, input below 23.5 V."""
    vout, fsw, L = 23.5, 260e3, 4.7e-6
    rds, qg, qx, tsw = 2.2e-3 * 1.12 * 1.5, 32e-9, 183e-9, 22e-9
    io = p_bus / vout / 2
    d = 1 - vin * .97 / vout
    il = io / (1 - d)
    ich = io * math.sqrt(d / (1 - d))
    dt = il * .8 * 2 * 40e-9 * fsw
    return dict(q_in=il ** 2 * rds, q_sw=il ** 2 * d * rds + .5 * vout * il * 2 * tsw * fsw + vout * qx * fsw, q_sync=il ** 2 * (1 - d) * rds + dt,
                choke=il ** 2 * 3.8e-3 * 1.25 + .7, sense=il ** 2 * d * 4e-3, rout=io ** 2 * 6e-3, cap=(ich / 2) ** 2 * 11e-3, drive=2 * qg * 12 * fsw, i_in=2 * il, i_cap=ich / 2)


def losses(module='T5000', vin=13.5):
    """Losses per part: watt, footprint mm x mm, resistance from the hot spot to the copper below K/W, free surface cm2. Resistances are A, unless noted."""
    t5 = module == 'T5000'
    p = phase(265.0 if t5 else 223.0, vin)          # W on the main bus, worst case. A little above the 256 / 214 W of analysis/results/power.json
    i2 = p['i_in'] ** 2
    fet = 3.0
    d = {'rk-car': {
        # U11 stage 5 / 7 W, DESIGN.md. L3: 8.6 mOhm at the output current of the stage plus core loss (A)
        'U11': (5.7 if t5 else 3.9, 4, 4, 5.0, 0), 'L3': (1.1 if t5 else .8, 7.5, 7.2, 6.0, 2.5),
        # U13 gives about 13 W at 3.3 V (NVMe 8 W, SFP+ 2.5 W, RK-NET and hub), 90 % (A)
        'U13': (1.3, 4, 4, 5.0, 0), 'L2': (.2, 5.2, 5, 8.0, 0), 'U12': (.4, 4, 4, 5.0, 0), 'L1': (.1, 6.6, 6.4, 8.0, 0), 'U8': (.6, 4, 4, 5.0, 0), 'L6': (.15, 5, 5, 8.0, 0),
        'U75': (.3, 4, 4, 5.0, 0), 'L8': (.05, 7, 7, 8.0, 0), 'U79': (.25, 3, 3, 15.0, 0), 'U7': (.2, 1.6, 1.6, 40.0, 0), 'U69': (.15, 1.6, 1.6, 40.0, 0),
        'U21': (.8, 12, 12, 5.0, 0), 'Q32': (.25, 3.3, 3.3, 5.0, 0), 'Q33': (.25, 3.3, 3.3, 5.0, 0), 'Q41': (.25, 3.3, 3.3, 5.0, 0), 'Q42': (.25, 3.3, 3.3, 5.0, 0),
        'Q9': (.05, 3.3, 3.3, 5.0, 0), 'Y1': (.1, 3.2, 2.5, 30.0, 0), 'Y5': (.13, 3.2, 2.5, 30.0, 0), 'U14': (.1, 5, 5, 15.0, 0), 'U56': (.05, 4, 4, 20.0, 0),
        'SFP': (2.5, 43, 14, 5.0, 25)},             # SFP+ module with 10GBASE-T: 2.5 W (search), case to board through the cage
        'rk-net': {
        'U2': (1.6, 10, 10, 6.0, 0), 'U1': (.81, 5, 5, 8.0, 0), 'U6': (.33, 2, 2, 15.0, 0), 'U3': (.25, 3, 3, 10.0, 0), 'L1': (.12, 4, 4, 15.0, 0), 'U4': (.12, 3, 3, 10.0, 0),
        'L2': (.04, 4, 4, 15.0, 0), 'U5': (.27, 3, 3, 10.0, 0), 'L3': (.1, 4, 4, 15.0, 0), 'Y3': (.05, 2.5, 2, 30.0, 0), 'U15': (.07, 5, 4.4, 40.0, 0),
        **{f'U{i}': (.4, 4, 4, 10.0, 0) for i in range(10, 15)}},
        'rk-cam4': {
        'U7': (1.46, 6, 6, 6.0, 0), 'U4': (.15, 2, 2, 40.0, 0), 'U5': (.08, 2, 2, 40.0, 0), 'U9': (.12, 3, 3, 10.0, 0), 'L1': (.03, 6, 6, 15.0, 0), 'L2': (.03, 6, 6, 15.0, 0),
        'L3': (.03, 6, 6, 15.0, 0), 'L4': (.03, 6, 6, 15.0, 0), 'F1': (.04, 3.2, 1.6, 30.0, 0)},
        'rk-pwr': {
        **{q: (w, 5.5, 6, fet, 0) for a, b in ((4, 4), (8, 8)) for q, w in ((f'Q{a}', p['q_in']), (f'Q{a + 1}', .05), (f'Q{a + 2}', p['q_sw']), (f'Q{a + 3}', p['q_sync']))},
        'L2': (p['choke'], 15.5, 16, 3.0, 8), 'L3': (p['choke'], 15.5, 16, 3.0, 8), 'R202': (p['sense'], 6.3, 3.2, 6.0, 0), 'R203': (p['sense'], 6.3, 3.2, 6.0, 0),
        'R204': (p['rout'], 6.3, 3.2, 6.0, 0), 'R205': (p['rout'], 6.3, 3.2, 6.0, 0), 'U3': (p['drive'] + .1, 4.4, 9.7, 8.0, 0), 'U4': (p['drive'] + .1, 4.4, 9.7, 8.0, 0),
        'Q1': (i2 * 4.8e-3 / 4 * 1.6, 10, 9, 1.5, 0), 'Q2': (i2 * 4.8e-3 / 4 * 1.6, 10, 9, 1.5, 0), 'Q3': (i2 * 2.0e-3 * 1.6, 10, 9, 1.5, 0),
        'R201': (i2 * .75e-3, 6.3, 3.2, 6.0, 0), 'L1': (i2 * .95e-3, 10, 11, 4.0, 5),
        'Q19': ((.9 if t5 else .6) * .72, 10, 9, 1.5, 0), 'R206': ((.9 if t5 else .6) * .28, 6.3, 3.2, 6.0, 0),       # 1.1 W at 11 A in DESIGN.md
        'U13': (.95, 3, 3, 8.0, 0), 'L5': (.35, 10, 11, 5.0, 5), 'U10': (.3, 3.5, 3.5, 10.0, 0), 'L4': (.05, 5.4, 5.4, 10.0, 0), 'U33': (.15, 7, 7, 25.0, 0),
        **{c: (p['cap'], 10.3, 10.3, 15.0, 0) for c in ('C24', 'C25', 'C52', 'C53')}, **{c: (.03, 10.3, 10.3, 15.0, 0) for c in ('C22', 'C23', 'C50', 'C51')}},
        'rk-nav': {
        'U4': (.785, 22.8, 16.4, 3.0, 0), 'U1': (.21, 1.6, 2.1, 40.0, 0), 'L2': (.07, 4, 4, 15.0, 0), 'U3': (.19, 2, 2, 20.0, 0), 'U2': (.09, 1.6, 2.9, 80.0, 0),
        'D2': (.07, 1.7, 1.25, 40.0, 0), 'U6': (.15, 7, 7, 25.0, 0), 'U10': (.08, 3.9, 4.9, 30.0, 0), 'U11': (.08, 3.9, 4.9, 30.0, 0), 'U12': (.08, 3.9, 4.9, 30.0, 0)}}
    return d, p


EXTRA = {'rk-car': {'SFP': (217.1, 143.7, 'T')}}     # the module sits in the cage J19, middle of the cage in board coordinates

# ------------------------------------------------------------------ gap pads. x0, x1, y0, y1 in board coordinates
# t mm and k W/mK of the pad, boss mm of aluminium below or above it. 'part' = the pad sits on top of this part, not on the board, rin = K/W inside it (A)
# kz = conductivity through the board under the pad: laminate plus half of the vias counted in the board file, 0.3 mm with 25 um of copper
PADS = [
    dict(n='P1', b='rk-car', at=(167, 193, 66, 92), side='B', t=1.5, k=6.0, boss=18.1, kz=1.2, to='floor', why='U11 and the ceramic capacitors beside it'),
    dict(n='P2', b='rk-car', at=(186.5, 215, 117, 136), side='B', t=3.0, k=3.0, boss=16.6, kz=1.1, to='floor', why='U13, U12, U21'),
    dict(n='P3', b='rk-car', at=(160, 186.5, 139.5, 151), side='B', t=2.0, k=3.0, boss=17.6, kz=.9, to='floor', why='U8, U13, C407'),
    dict(n='P4', b='rk-car', at=(200, 235, 138, 149), side='T', t=2.0, k=3.0, boss=16.7, to='lid', part='SFP', rin=4.0, why='SFP+ module, on top of its cage'),
    dict(n='P5', b='rk-car', at=(176.4, 183.6, 94, 101), side='T', t=2.0, k=3.0, boss=19.7, to='lid_near', part='L3', rin=5.0, why='L3, takes heat of U11 through the copper between them'),
    dict(n='P6', b='rk-net', at=(30, 56, 71, 97), side='B', t=3.0, k=3.0, boss=5.0, kz=1.5, to='floor', why='U2'),
    dict(n='P7', b='rk-net', at=(36, 62, 36, 60), side='B', t=3.0, k=3.0, boss=5.0, kz=1.1, to='floor', why='U1'),
    dict(n='P8', b='rk-net', at=(1, 18, 7.5, 38), side='B', t=2.0, k=3.0, boss=6.0, kz=2.3, to='floor', why='five CAN chips, U15, Y3'),
    dict(n='P9', b='rk-cam4', at=(18, 44, 34, 52), side='B', t=4.0, k=3.0, boss=0.0, kz=1.0, to='shelf', why='U7, on both camera boards'),
    dict(n='P10', b='rk-pwr', at=(50, 110, 5, 85), side='B', t=2.0, k=3.0, boss=0.0, kz=.9, to='floor', why='both converter phases'),
    dict(n='P11', b='rk-pwr', at=(110, 146, 38, 62), side='B', t=2.0, k=3.0, boss=0.0, kz=.9, to='floor', why='Q1, Q2, Q3'),
    dict(n='P12', b='rk-pwr', at=(2, 26, 28.5, 43.5), side='B', t=2.0, k=3.0, boss=4.0, kz=1.1, to='floor', why='U13, L5, U28, U29'),
    dict(n='P13', b='rk-nav', at=(22.2, 45, 11.6, 28), side='T', t=2.0, k=3.0, boss=10.0, to='plate', part='U4', rin=2.0, why='receiver, through the metal cover'),
]
SSD = dict(kit=(-18.5, 3.5, -42, 28), w=8.0)         # drive below RK-CAR, its pad to the floor


# ------------------------------------------------------------------ solver
class Plate:
    def __init__(s, name, loss, pads=(), h=None, rise=None, step=1.0, cover=None, rth=1.0, cond=None):
        b = s.b = B[name]
        x0, x1, y0, y1 = b['box']
        s.nx, s.ny = round((x1 - x0) / step), round((y1 - y0) / step)
        s.x, s.y = x0 + (np.arange(s.nx) + .5) * step, y0 + (np.arange(s.ny) + .5) * step
        s.a = a = step * step * 1e-6
        kt = CU * b['cu'] * 1e-3 * (cover or b['cover']) + FR4 * b['t'] * 1e-3 * 1.0
        n = s.nx * s.ny
        idx = np.arange(n).reshape(s.nx, s.ny)
        I, J, V = [], [], []

        def con(i, j, g):
            I.extend([i, j, i, j]); J.extend([i, j, j, i]); V.extend([g, g, -g, -g])
        for p, q in ((idx[:-1], idx[1:]), (idx[:, :-1], idx[:, 1:])):
            p, q = p.ravel(), q.ravel()
            g = np.full(p.size, kt)
            I += [*p, *q, *p, *q]; J += [*p, *q, *q, *p]; V += [*g, *g, *-g, *-g]
        gnd = np.zeros((s.nx, s.ny)); src = np.zeros((s.nx, s.ny))      # conductance to and temperature of the surroundings, K above the air
        s.names = list(loss)
        s.np = len(s.names)
        P_ = np.zeros(n + s.np)
        diag = np.zeros(n + s.np)
        hh = [v if h is None else v * h / H_AIR for v in b['h']]
        sides = {}
        for sd, hv, sk in zip('TB', hh, b['sink']):
            sides[sd] = [np.full((s.nx, s.ny), hv), np.full((s.nx, s.ny), METAL[sk])]
        for sd, a0, a1, c0, c1, hv, dt in b['regions']:
            m = s.mask(a0, a1, c0, c1)
            sides[sd][0][m] = hv; sides[sd][1][m] = dt
        s.pads = []
        for p in pads:
            tm = METAL[p['to']] + (rise or {}).get(p['n'], 0.0)
            area = (p['at'][1] - p['at'][0]) * (p['at'][3] - p['at'][2]) * 1e-6
            r = p['t'] * 1e-3 / p['k'] + p['boss'] * 1e-3 / 167.0
            if 'part' in p:
                k = n + s.names.index(p['part'])
                g = 1 / (r / area + p['rin'])
                diag[k] += g; P_[k] += g * tm
                s.pads.append((p, k, g, tm))
            else:                                    # through half the board thickness (A)
                m = s.mask(*p['at'])
                gg = 1 / (r + b['t'] * .5e-3 / p['kz'])
                sides[p['side']][0][m] = gg; sides[p['side']][1][m] = tm
                s.pads.append((p, m, gg * a, tm))
        for hv, dt in sides.values():
            gnd += hv * a; src += hv * a * dt
        s.gnd = gnd; s.src = src
        for x, y in b.get('posts', ()):
            i, j = np.abs(s.x - x).argmin(), np.abs(s.y - y).argmin()
            gnd[i, j] += b['g_post']; src[i, j] += b['g_post'] * METAL['plate']
        diag[:n] += gnd.ravel(); P_[:n] += src.ravel()
        s.fp = []
        for k, (ref, (w, lx, ly, rj, cm2)) in enumerate(loss.items()):
            x, y, _ = s.pos(name, ref)
            m = np.flatnonzero(s.mask(x - lx / 2, x + lx / 2, y - ly / 2, y + ly / 2).ravel())
            s.fp.append(m)
            g = 1 / (rj * rth) / len(m)
            for c in m:
                con(n + k, int(c), g)
            P_[n + k] += w
            diag[n + k] += cm2 * 1e-4 * H_AIR
        I += list(range(n + s.np)); J += list(range(n + s.np)); V += list(diag)
        s.diag = diag
        s.lu = splu(coo_matrix((V, (I, J)), shape=(n + s.np,) * 2).tocsc())
        s.n = n
        u = s.lu.solve(P_)
        s.T = u[:n].reshape(s.nx, s.ny)              # K above the air
        s.Tp = dict(zip(s.names, u[n:]))
        s.w = [v[0] for v in loss.values()]
        s.balance = sum(s.w) - (float((gnd * s.T - src).sum()) + sum(diag[n + k] * u[n + k] for k in range(s.np)) - (P_[n:].sum() - sum(s.w)))

    def mask(s, x0, x1, y0, y1):
        m = np.zeros((s.nx, s.ny), bool)
        i = np.flatnonzero((s.x > x0) & (s.x < x1)); j = np.flatnonzero((s.y > y0) & (s.y < y1))
        if not len(i): i = [np.abs(s.x - (x0 + x1) / 2).argmin()]
        if not len(j): j = [np.abs(s.y - (y0 + y1) / 2).argmin()]
        m[np.ix_(i, j)] = True
        return m

    @staticmethod
    def pos(name, ref):
        e = EXTRA.get(name, {}).get(ref)
        if e: return e
        q = PLACE[name][ref]
        return q['x'], q['y'], q['side']

    def board(s, x, y):
        i, j = np.clip(np.abs(s.x - x).argmin(), 0, s.nx - 1), np.clip(np.abs(s.y - y).argmin(), 0, s.ny - 1)
        return float(s.T[i, j])

    def own(s, ref):
        """Rise of the board under a part that comes from the part itself, K. The rest is its local ambient temperature."""
        k = s.names.index(ref)
        q = np.zeros(s.n + s.np); q[s.n + k] = s.w[k]
        return float(s.lu.solve(q)[s.fp[k]].mean())

    def under(s, ref):
        return float(s.T.ravel()[s.fp[s.names.index(ref)]].mean())

    def pad_heat(s):
        out = {}
        for p, m, g, tm in s.pads:
            out[p['n']] = float(((s.Tp[p['part']] - tm) * g) if 'part' in p else ((s.T[m] - tm) * g).sum())
        return out


def floor(heat, step=2.0):
    """Local rise of the 4 mm floor under the pads against the mean body temperature, K. The mean already holds all heat (cooling.py).
    The floor loses the same heat everywhere (A). Raised floor of RK-PWR 8 mm thick."""
    x0, x1, y0, y1 = -160, 163, -196, 196
    nx, ny = round((x1 - x0) / step), round((y1 - y0) / step)
    x, y = x0 + (np.arange(nx) + .5) * step, y0 + (np.arange(ny) + .5) * step
    t = np.full((nx, ny), 4e-3)
    t[np.ix_((x > -145) & (x < -65), (y > -65) & (y < -5))] = 8e-3
    t[np.ix_((x > -122) & (x < -98), (y > -101) & (y < -65))] = 8e-3
    idx = np.arange(nx * ny).reshape(nx, ny)
    I, J, V = [], [], []
    for p, q, tt in ((idx[:-1], idx[1:], (t[:-1] + t[1:]) / 2), (idx[:, :-1], idx[:, 1:], (t[:, :-1] + t[:, 1:]) / 2)):
        p, q, g = p.ravel(), q.ravel(), 167 * tt.ravel()
        I += [*p, *q, *p, *q]; J += [*p, *q, *q, *p]; V += [*g, *g, *-g, *-g]
    I += list(range(nx * ny)); J += list(range(nx * ny)); V += [1e-7] * (nx * ny)
    P = np.zeros((nx, ny)); ms = {}
    for n, (box, w) in heat.items():
        ms[n] = m = np.ix_((x > box[0]) & (x < box[1]), (y > box[2]) & (y < box[3]))
        P[m] += w / P[m].size
    u = splu(coo_matrix((V, (I, J)), shape=(nx * ny,) * 2).tocsc()).solve((P - P.mean()).ravel()).reshape(nx, ny)
    u -= u.mean()
    return {n: float(u[m].mean()) for n, m in ms.items()}


def kit_box(p):
    f = B[p['b']]['kit']
    (a, b), (c, d) = f(p['at'][0], p['at'][2]), f(p['at'][1], p['at'][3])
    return min(a, c), max(a, c), min(b, d), max(b, d)


def solve(module='T5000', vin=13.5, pads=True, **kw):
    L, _ = losses(module, vin)
    if not pads:
        return {n: Plate(n, L[n], **kw) for n in B}, {}, {}
    rise = {}
    for _ in range(4):
        r = {n: Plate(n, L[n], [p for p in PADS if p['b'] == n], rise=rise, **kw) for n in B}
        q = {k: v for s in r.values() for k, v in s.pad_heat().items()}
        heat = {p['n']: (kit_box(p), q[p['n']]) for p in PADS if p['to'] == 'floor'}
        heat['SSD'] = (SSD['kit'], SSD['w'])
        rise = floor(heat)
    return r, q, rise


# ------------------------------------------------------------------ parts
def load():
    place, bom = {}, {}
    for n, b in B.items():
        place[n], bom[n] = {}, {}
        for r in csv.DictReader(open(ROOT / f'electronics/{n}/fab/{n}-placement.csv')):
            place[n][r['Ref']] = dict(x=float(r['PosX']) - b['o'][0], y=-float(r['PosY']) - b['o'][1], side=r['Side'][0].upper(), pkg=r['Package'])
        for r in csv.DictReader(open(ROOT / f'electronics/{n}/fab/{n}-bom.csv')):
            if (r.get('Fitted') or r.get('Fitted RK1')) == 'yes':
                for ref in r['References'].split():
                    bom[n][ref] = (r['MPN'].strip() or r['Value'].strip(), r['Value'] + ' ' + r['Description'])
    return place, bom


PLACE, BOM = load()

# ------------------------------------------------------------------ ratings: start of the order code: (limit around the part, limit of the part itself, origin)
# Around the part = board temperature at its place without its own loss, compared with ambient ratings. Of the part itself = junction, hot spot or body.
# Origin: BOM = text of the parts list, code = order code or dielectric code, search = search excerpt of a data sheet or shop page, not opened,
# DESIGN = design file of the board, memory = general knowledge, not looked up. None = no limit of this kind known or needed.
X5R = (None, 85, 'code: X5R')
X6S = (None, 105, 'code: X6S')
RATE = {
    # ceramic capacitors
    'GRM155R61H104KE14D': X5R, 'CC0402KRX5R6BB224': X5R, 'GRM155C61E475ME15J': (None, 85, 'BOM: X5S'), 'CL21A226MAYNNNE': X5R, 'CC0402MRX5R5BB106': X5R, 'C1608X5R': X5R,
    'CL10A226MO7JZNC': X5R, 'GRM155R61E105KE11J': X5R, 'GRM21BR61A226ME44L': X5R, '2.2u 10V X5R': X5R, '10u 50V X5R': X5R, 'C1005X6S': X6S, 'GRM158R60J226ME01D': (None, 85, 'code: R6 = X5R, the BOM text says X6S'),
    # hybrid capacitors
    'EEHZU1E102UP': (None, 135, 'search'), 'EEHZU1V471UP': (None, 135, 'search'), 'EEHZC1J560P': (None, 125, 'search'),
    # power parts
    'SIC437AED': (None, 125, 'search, 150 is the absolute limit'), 'XAL': (None, 125, 'memory'), 'XFL': (None, 125, 'memory'), 'SRP': (None, 125, 'memory'), 'MPL-AL': (None, 125, 'memory'), '7443': (None, 125, 'memory'),
    'MSS6132T': (None, 125, 'memory'), 'SISS05DN': (None, 150, 'memory'), 'CSD18540Q5B': (None, 150, 'memory'), 'IPB0': (None, 150, 'memory'), 'WSLP': (None, 170, 'memory'),
    'LMR51460': (None, 150, 'memory'), 'LMR36510': (None, 125, 'memory'), 'LM5176': (None, 125, 'memory'), 'TPS564247': (None, 125, 'memory'), 'TPS62130': (None, 125, 'memory'), 'TPS62933': (None, 150, 'DESIGN'),
    'AP62301WU': (85, 125, 'memory'), 'LD39100PUR': (None, 125, 'memory'), 'TLV75': (None, 125, 'memory'), 'TPS7A9101': (None, 125, 'memory'), 'LT1616ES6': (85, 125, 'code: E grade, memory'),
    'PMEG3010CEJ': (None, 150, 'memory'),
    # signal parts with 85 C or less
    'LTC6994CDCB-1': (70, None, 'code C, search: 0 to 70'), 'TPS65988DHRSHR': (75, 125, 'search: -10 to 75'), 'SLB9673AU20': (105, None, 'search'), 'AP22615AWU': (85, 125, 'memory'), 'AT24CS0': (85, None, 'memory'),
    'USB7252CT-I': (85, 125, 'code I, search'), 'W25Q': (85, None, 'code I'), 'FT230XQ': (85, None, 'memory'), 'PI4MSD5V9548A': (85, None, 'memory'), 'HD3SS3220I': (85, None, 'BOM'), 'PCAL64': (85, None, 'memory'),
    'TCA9534': (85, None, 'memory'), 'NX3241E': (85, None, 'search'), 'ECS-2016MV': (85, None, 'code N, search on a sister part'), 'ECS-327MVATX': (85, None, 'search'), 'AK3LPHEF1': (85, None, 'search'),
    'ECS-2520MVLC': (85, None, 'BOM'), 'ABM8': (85, None, 'code D'), 'ABM11W': (85, None, 'BOM'), 'WGI210IT': (85, 125, 'BOM, part: memory'), 'KSZ9567S': (85, 125, 'search, part: memory'), '5PB1108PGGI': (85, None, 'code I'),
    'SN74LVC1T45': (85, None, 'memory'), 'AM26LV32E': (85, None, 'code I, memory'), 'PCA9306': (85, None, 'memory'), 'HX5120NL': (85, None, 'memory'), 'MCP251863': (125, 150, 'code E, part: memory'),
    'MAX96724GTN': (105, 125, 'search, part: memory'), 'MAX20087': (125, 150, 'memory'), 'STM32G474CET6': (85, 105, 'code 6, search'), 'CPC1017N': (85, None, 'search'), 'LMV431BIM5': (85, None, 'search on the I grade'),
    'IIM-42652': (105, None, 'DESIGN'), '410502': (None, 85, 'DESIGN'), 'THVD145': (125, 150, 'memory'),
    # connectors, fuses, lights
    'LTST-': (85, None, 'search'), 'SM04B-SRSS': (None, 85, 'search'), 'BM04B-SRSS': (None, 85, 'search'), '68715014522': (None, 85, 'open: search on sister parts gives 85 or 105'),
    '1-2199230-6': (None, 80, 'search on the family'), '2199230-2': (None, 80, 'search on the family'), '09452812561': (None, 85, 'search on a sister part'), 'KUSBX': (None, 85, 'memory'),
    'MF-NSMF050': (85, None, 'search'), '1812L050/30PR': (85, None, 'search'), '0466004': (90, None, 'search'),
    'KMR211': (None, 85, 'memory'),
    'SFP+ module': (None, 85, 'search: industrial grade, -40 to 85 case. Standard grade 70'),
}
SERVICE = ('LTST-', 'TPS65988', 'HD3SS3220', 'FT230XQ', 'KUSBX', 'SM04B', 'BM04B', 'CPC1017N', 'KMR211')      # not needed while driving, or lights only
# parts to change: new order code, limits, origin
CHANGE = {
    'LTC6994CDCB-1': ('LTC6994HDCB-1#TRMPBF', 125, None, 'search'),
    'CL21A226MAYNNNE': ('GRM21BC81E226ME44L', None, 105, 'search: X6S, 22 uF 25 V 0805'),
    'GRM155R61H104KE14D': ('GRM155R71H104KE14D', None, 125, 'search: X7R, 0.1 uF 50 V 0402'),
    'CC0402MRX5R5BB106': ('GRM155C80J106ME11D', None, 105, 'search: X6S, 10 uF 6.3 V 0402'),
    'GRM155C61E475ME15J': ('GRM155D71A475ME15J', None, 125, 'X7T by its code, limit from the 0603 sister part, search. Only 10 V, 4.7 uF 0402: for the VDRV pins of the converters, 5.25 V at most'),
    'CL10A226MO7JZNC': ('GRM188C80J226ME15D', None, 105, 'search: X6S, 22 uF, only 6.3 V, 0603. Fits 3.3 V, little reserve on 5 V'),
    '10u 50V X5R': ('CL31B106KBHNNNE', None, 125, 'search: X7R, 10 uF 50 V 1206'),
    'GRM21BR61A226ME44L': ('GRM21BZ71A226ME15L', None, 125, 'search: X7R, 22 uF 10 V 0805'),
}


def rating(mpn):
    k = max((k for k in RATE if mpn.startswith(k)), key=len, default=None)
    return (k, *RATE[k]) if k else None


def rows(before, after):
    """One row for every part with a loss of 0.15 W or more and for every chip, crystal, fuse and drive slot with a limit below 105 C.
    Capacitors, lights and connectors: one row per order code, the part with the smallest margin after the pads."""
    out = []
    for n in B:
        groups = {}
        for ref, (mpn, text) in BOM[n].items():
            if ref in PLACE[n]:
                groups.setdefault(mpn, []).append(ref)
        if n == 'rk-car':
            groups['SFP+ module'] = ['SFP']
        for mpn, refs in groups.items():
            rt = rating(mpn)
            c = CHANGE.get(rt[0]) if rt else None
            left = []
            for ref in refs:
                x, y, side = Plate.pos(n, ref)
                v = []
                for s in (before[n], after[n]):
                    if ref in s.names:
                        v.append((s.under(ref) - s.own(ref), s.Tp[ref], s.w[s.names.index(ref)]))
                    else:
                        t = s.board(x, y)
                        v.append((t, t, 0.0))
                w = v[0][2]
                if not rt:
                    if w >= .15:
                        raise SystemExit(f'no rating for {n} {ref} {mpn}')
                    continue
                if min(q for q in rt[1:3] if q) >= 105 and w < .15 and mpn[:3] != 'EEH':
                    continue
                m = [min(lim - AIR - q[i] for i, lim in enumerate(rt[1:3]) if lim) for q in v]
                q = dict(board=n, ref=ref, mpn=mpn, count=1, side=side, x=x, y=y, loss=w, lim_a=rt[1], lim_b=rt[2], origin=rt[3], v0=v[0], v1=v[1], m0=m[0], m1=m[1], new='')
                q['m2'] = min(lim - AIR - v[1][i] for i, lim in enumerate(c[1:3]) if lim) if c else m[1]
                q['new'] = f'{c[0]} ({c[3]})' if c else ''
                (out if w >= .15 or ref[0] in 'UYF' or ref in ('J13', 'SFP') else left).append(q)
            if left:
                q = min(left, key=lambda q: q['m1'])
                q['count'] = len(left)
                out.append(q)
    return out


def write(rs, path):
    head = ('board', 'part', 'order_code', 'parts_in_this_row', 'side', 'board_x_mm', 'board_y_mm', 'kit_x_mm', 'kit_y_mm', 'kit_z_mm', 'loss_w', 'limit_around_part_c', 'limit_part_c', 'origin_of_limit',
            'around_no_pads_air70_c', 'part_no_pads_air70_c', 'around_pads_air70_c', 'part_pads_air70_c', 'around_pads_air75_c', 'part_pads_air75_c',
            'margin_no_pads_air70_k', 'margin_pads_air70_k', 'margin_pads_air75_k', 'replacement', 'margin_replacement_air70_k', 'used_while_driving')
    with open(path, 'w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(head)
        for q in rs:
            b = B[q['board']]
            kx, ky = b['kit'](q['x'], q['y'])
            g = lambda t: f'{AIR + t:.0f}'
            w.writerow([q['board'], q['ref'], q['mpn'], q['count'], 'top' if q['side'] == 'T' else 'bottom', f"{q['x']:.1f}", f"{q['y']:.1f}", f'{kx:.1f}', f'{ky:.1f}', b['top'] if q['side'] == 'T' else b['bot'],
                        f"{q['loss']:.2f}" if q['loss'] else '', q['lim_a'] or '', q['lim_b'] or '', q['origin'], g(q['v0'][0]), g(q['v0'][1]), g(q['v1'][0]), g(q['v1'][1]), g(q['v1'][0] + 5), g(q['v1'][1] + 5),
                        f"{q['m0']:.0f}", f"{q['m1']:.0f}", f"{q['m1'] - 5:.0f}", q['new'], f"{q['m2']:.0f}" if q['new'] else '', 'no' if q['mpn'].startswith(SERVICE) else 'yes'])


def highest(rs, n, key, driving=True):
    """Highest air temperature with every part inside its rating. Metal moves with the air."""
    c = [q for q in rs if q['board'] == n and not (driving and q['mpn'].startswith(SERVICE))]
    q = sorted(c, key=lambda q: q[key])
    return AIR + q[0][key], [(p['ref'], round(AIR + p[key])) for p in q[:5]]


def drive(rise, w=8.0, spot=4.0, t=2.0, k=6.0):
    """NVMe drive on a floor boss, K above the air: mean surface, and the controller with 'spot' watt on 15 x 15 mm (A)."""
    a = 22e-3 * 70e-3
    boss = METAL['floor'] + rise + w * 12.8e-3 / 167 / a
    return boss + w * t * 1e-3 / k / a, boss + (w - spot) * t * 1e-3 / k / a + spot * t * 1e-3 / k / 225e-6


def power_limit(limit=125.0):
    """Module power at which U11 reaches its limit with all pads, W. Straight line between 90 and 130 W."""
    t = [AIR + solve(m)[0]['rk-car'].Tp['U11'] for m in ('T4000', 'T5000')]
    return 90 + 40 * (limit - t[0]) / (t[1] - t[0])


def life(t, hours, t_max):
    return hours * 2 ** ((t_max - t) / 10)


def main():
    all_rows = {}
    for mod in ('T4000', 'T5000'):
        r0, _, _ = solve(mod, pads=False)
        r1, q, rise = solve(mod)
        rs = all_rows[mod] = rows(r0, r1)
        print(f'\n== {mod}, air {AIR:.0f} C. Pads: heat W, local rise of the floor K')
        for lab, kw in (('2 mm, 6 W/mK', {}), ('3 mm, 3 W/mK', dict(t=3.0, k=3.0))):
            print(f'  drive, 8 W, pad 22 x 70 x {lab}: mean {AIR + drive(rise["SSD"], **kw)[0]:.0f} C, controller {AIR + drive(rise["SSD"], **kw)[1]:.0f} C')
        print('  ' + ', '.join(f'{k} {v:.1f} W' + (f' {rise[k]:+.1f} K' if k in rise else '') for k, v in q.items()) + f", drive {SSD['w']:.0f} W {rise['SSD']:+.1f} K")
        for n in B:
            print(f'  {n}: loss {sum(r0[n].w):.1f} W, board mean {AIR + r0[n].T.mean():.0f} -> {AIR + r1[n].T.mean():.0f} C, hottest place {AIR + r0[n].T.max():.0f} -> {AIR + r1[n].T.max():.0f} C')
            for lab, key in (('as drawn', 'm0'), ('pads', 'm1'), ('pads and new parts', 'm2')):
                for dr in (True, False):
                    h, w = highest(rs, n, key, dr)
                    print(f"     highest air, {lab}, {'driving parts' if dr else 'all parts'}: {h:.0f} C, limited by {w}")
        for s, lab in ((r0, 'as drawn'), (r1, 'pads')):
            t = {}
            for n, c, hrs, tm in (('rk-car', 'C405 C406 C407', 4000, 135), ('rk-pwr', 'C24 C25 C52 C53', 4000, 135), ('rk-pwr', 'C22 C23 C50 C51', 4000, 125)):
                T = max(AIR + (s[n].Tp[c_] if c_ in s[n].names else s[n].board(PLACE[n][c_]['x'], PLACE[n][c_]['y'])) for c_ in c.split())
                t[c] = f'{T:.0f} C, {life(T, hrs, tm):.0f} h, at 75 C air {life(T + 5, hrs, tm):.0f} h'
            print(f'  capacitors, {lab}:', t)
    print(f'\nU11 reaches 125 C at {power_limit():.0f} W of module power, all pads, air {AIR:.0f} C, or {power_limit(130):.0f} W at 65 C air')
    write(all_rows['T5000'], HERE / 'board_temperatures.csv')
    print('\nboard_temperatures.csv:', len(all_rows['T5000']), 'rows, T5000 at 130 W, 13.5 V supply')


def checks():
    r, q, rise = solve()
    base = {('rk-car', 'U11'): 0, ('rk-car', 'U13'): 0, ('rk-net', 'U2'): 0, ('rk-cam4', 'U7'): 0, ('rk-pwr', 'Q6'): 0, ('rk-nav', 'U4'): 0}
    show = lambda s: ', '.join(f'{k} {AIR + s[n].Tp[k]:.0f}' for n, k in base)
    print('base                     ', show(r))
    print('heat balance W           ', {n: abs(round(float(s.balance), 6)) for n, s in r.items()})
    print('grid 0.5 mm              ', show(solve(step=.5)[0]))
    print('no internal fan, h 10    ', show(solve(h=10.0)[0]))
    print('more air, h 20           ', show(solve(h=20.0)[0]))
    print('copper cover 0.4         ', show(solve(cover=.4)[0]))
    print('copper cover 0.8         ', show(solve(cover=.8)[0]))
    print('part to board x 1.5      ', show(solve(rth=1.5)[0]))
    for a in ('T4000', 'T5000'):
        print(f'{a} at 9.5 V battery   ', show(solve(a, 9.5)[0]))
    U = {k: v for k, v in losses()[0]['rk-car'].items()}
    e = dict(n='X', b='rk-car', at=(177.7, 181.7, 88.5, 92.5), side='T', t=1.0, k=6.0, boss=26.0, to='lid_near', part='U11', rin=20.0)
    s = Plate('rk-car', U, [p for p in PADS if p['b'] == 'rk-car'] + [e], rise=rise)
    print(f"U11 also with a pad on its top, 20 K/W inside the chip (A): {AIR + s.Tp['U11']:.0f} C")
    s = Plate('rk-car', {'U11': (1.0, 4, 4, 5.0, 0)}, h=10.0)
    print(f"U11 alone on the open board, h 10: {s.Tp['U11'] - 0:.1f} K at 1 W above a mean of the surroundings (data sheet 16 K/W, own board)")


if __name__ == '__main__':
    checks() if '--checks' in sys.argv else main()
