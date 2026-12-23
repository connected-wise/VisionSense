"""Direct current check of the RK-NET supply copper, read from the finished rk-net.kicad_pcb.

Run: python ir_drop.py       (needs numpy, scipy, Pillow)
Every rail is drawn on a 0.1 mm grid per layer with the real copper (tracks, pads, filled zones). Vias join the layers.
The converter output pads are held at one voltage and the load pins draw the currents of calc.py. The result is the voltage
drop at the worst pin, the largest via current and the most loaded track compared with the IPC-2221 current for 20 K rise.
Copper is taken at 20 C, 35 um outside and 15.2 um inside, via walls 20 um. Return current in the ground planes is not included.
"""
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from calc import EFF, LOADS, NAV_W, V12, V33, V50, budget
from check_mating import RKNET, SHEET, blocks, kid

G, SS, W, H = 0.1, 4, 64.0, 150.0
NX, NY = int(W / G), int(H / G)
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu']
THICK = [.035, .0152, .0152, .0152, .0152, .035]
RHO = 1.724e-5                                          # ohm mm
WALL = 0.020


def amps(*names):
    return sum(LOADS[n][1] for n in names)


def rails():
    """rail: (source pins, [(load pins, amps)])"""
    a, p, pin = budget()
    can = [f'U1{i}' for i in range(5)]
    misc = LOADS['Clock, buffers, translators, flash'][1]
    return {
        '+3V3': (['L1.1'], [(['U6.4'], amps('KSZ9567S AVDDH and VDDHS')), (['U1.10', 'U1.27', 'U1.41', 'U1.51', 'U1.64'], amps('I210-IT')),
                            (['U2.61', 'U2.68', 'U2.99'], amps('KSZ9567S VDDIO')), ([f'{u}.{q}' for u in can for q in (14, 26)], amps('5 x MCP251863 controller')),
                            (['U15.5', 'U15.14', 'Y3.4', 'U7.8', 'U21.14', 'U22.14', 'U23.14', 'U26.14'], misc), (['U28.16', 'U29.8'], amps('RS-422 driver, receivers, bias'))]),
        '+5V': (['L2.1'], [([f'{u}.13' for u in can], a['5V'])]),
        '+1V2': (['L3.1'], [([f'U2.{q}' for q in (11, 23, 45, 56, 66, 70, 87, 104, 110)], amps('KSZ9567S DVDDL')), (['FB1.1', 'FB2.1'], amps('KSZ9567S AVDDL and VDDLS'))]),
        '+1V2A': (['FB1.2', 'FB2.2'], [([f'U2.{q}' for q in (3, 14, 19, 30, 36, 41, 71, 84, 114, 119, 124)], amps('KSZ9567S AVDDL and VDDLS'))]),
        '+2V5': (['U6.1'], [([f'U2.{q}' for q in (10, 22, 33, 44, 72, 83, 111, 122, 128)], amps('KSZ9567S AVDDH and VDDHS'))]),
        '+12V_FMC': (['J1.C35', 'J1.C37', 'J1.L36', 'J1.L37', 'J1.L40'], [([f'{u}.{q}' for q in (10, 11, 12)], pin[r] / 12) for u, r in (('U3', '3V3'), ('U4', '5V'), ('U5', '1V2'))] + [(['F1.1'], NAV_W / 12)]),
        '+12V_NAV': (['F1.2'], [(['J7.1'], 0.5)]),
    }


def load():
    """tracks, vias, pads and filled zones by net from the board file"""
    text = open(RKNET, encoding='utf-8').read()
    xy = lambda f: (float(f[1]) - SHEET[0], float(f[2]) - SHEET[1])
    tr, vi, pads, fills = [], [], {}, []
    for f in blocks(text, 'segment'):
        tr.append((kid(f, 'net')[-1], LAYERS.index(kid(f, 'layer')[1]), *xy(kid(f, 'start')), *xy(kid(f, 'end')), float(kid(f, 'width')[1])))
    for f in blocks(text, 'via'):
        vi.append((kid(f, 'net')[-1], *xy(kid(f, 'at')), float(kid(f, 'size')[1]), float(kid(f, 'drill')[1])))
    for f in blocks(text, 'zone'):
        if kid(f, 'net') is None:
            continue
        for q in f:
            if isinstance(q, list) and q[0] == 'filled_polygon':
                fills.append((kid(f, 'net')[-1], LAYERS.index(kid(q, 'layer')[1]), [xy(p) for p in kid(q, 'pts')[1:]]))
    for f in blocks(text, 'footprint'):
        ref = next(p[2] for p in f if isinstance(p, list) and p[:2] == ['property', 'Reference'])
        at = [float(v) for v in kid(f, 'at')[1:]] + [0.0]
        a = math.radians(at[2])
        for p in f:
            if not (isinstance(p, list) and p[0] == 'pad' and kid(p, 'net')):
                continue
            q = [float(v) for v in kid(p, 'at')[1:]] + [0.0]
            x, y = at[0] + q[0] * math.cos(a) + q[1] * math.sin(a) - SHEET[0], at[1] - q[0] * math.sin(a) + q[1] * math.cos(a) - SHEET[1]
            w, h = (float(v) for v in kid(p, 'size')[1:3])
            t = math.radians(q[2])
            c = [(x + u * math.cos(t) + v * math.sin(t), y - u * math.sin(t) + v * math.cos(t)) for u, v in ((-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2))]
            ls = kid(p, 'layers')[1:]
            lay = range(6) if '*.Cu' in ls else [LAYERS.index(l) for l in ls if l in LAYERS]
            pads.setdefault(f'{ref}.{p[1]}', []).append((kid(p, 'net')[-1], list(lay), c, x, y, p[2] != 'smd'))
    return tr, vi, pads, fills


def ipc(w, t, outer, dt=20):
    return (0.048 if outer else 0.024) * dt ** .44 * (w * t / 0.0254 ** 2) ** .725


def solve(net, src, loads, tr, vi, pads, fills):
    cov = []
    for l in range(6):
        im = Image.new('L', (NX * SS, NY * SS))
        d = ImageDraw.Draw(im)
        s = SS / G
        hit = False
        for n, q, pts in fills:
            if n == net and q == l:
                d.polygon([(x * s, y * s) for x, y in pts], fill=255); hit = True
        for n, q, x1, y1, x2, y2, w in tr:
            if n == net and q == l:
                d.line([(x1 * s, y1 * s), (x2 * s, y2 * s)], fill=255, width=max(1, round(w * s)))
                for x, y in ((x1, y1), (x2, y2)):
                    d.ellipse([(x - w / 2) * s, (y - w / 2) * s, (x + w / 2) * s, (y + w / 2) * s], fill=255)
                hit = True
        for v in pads.values():
            for n, ls, c, *_ in v:
                if n == net and l in ls:
                    d.polygon([(x * s, y * s) for x, y in c], fill=255); hit = True
        for m, x, y, dia, _ in vi:
            if hit and m == net:
                d.ellipse([(x - dia / 2) * s, (y - dia / 2) * s, (x + dia / 2) * s, (y + dia / 2) * s], fill=255)
        cov.append(np.asarray(im.resize((NX, NY), Image.BOX), float) / 255 if hit else None)
    idx, n = [None] * 6, 0
    for l in range(6):
        if cov[l] is not None:
            m = cov[l] > .05
            idx[l] = np.full((NY, NX), -1); idx[l][m] = np.arange(n, n + m.sum()); n += m.sum()
    I, J, C = [], [], []

    def link(i, j, g):
        I.append(i); J.append(j); C.append(g)
    for l in range(6):
        if idx[l] is None:
            continue
        gs = THICK[l] / RHO
        for a, b in (((slice(None), slice(0, -1)), (slice(None), slice(1, None))), ((slice(0, -1), slice(None)), (slice(1, None), slice(None)))):
            ok = (idx[l][a] >= 0) & (idx[l][b] >= 0)
            link(idx[l][a][ok], idx[l][b][ok], gs * np.minimum(cov[l][a], cov[l][b])[ok])
    zs = [0, .12, .68, .81, 1.37, 1.49]                  # copper depth from the stack-up, only used for the via resistance
    vl = []
    barrels = [(x, y, dr) for m, x, y, _, dr in vi if m == net] + [(x, y, 1.0) for v in pads.values() for m, ls, c, x, y, th in v if m == net and th]
    for x, y, dr in barrels:
        j, i = min(NY - 1, int(y / G)), min(NX - 1, int(x / G))
        has = [l for l in range(6) if idx[l] is not None and idx[l][j, i] >= 0]
        for a, b in zip(has, has[1:]):
            g = math.pi * dr * WALL / (RHO * (zs[b] - zs[a]))
            vl.append((x, y, a, b, int(idx[a][j, i]), int(idx[b][j, i]), g))
    if vl:
        link(np.array([v[4] for v in vl]), np.array([v[5] for v in vl]), np.array([v[6] for v in vl]))
    I, J, C = map(np.concatenate, (I, J, C))

    def cells(pin):
        o = []
        for m, ls, c, *_ in pads[pin]:
            assert m == net, (pin, m, net)
            l = ls[0]
            x0, x1, y0, y1 = min(p[0] for p in c), max(p[0] for p in c), min(p[1] for p in c), max(p[1] for p in c)
            q = idx[l][int(y0 / G + .5):max(int(y0 / G + .5) + 1, int(y1 / G + .5)), int(x0 / G + .5):max(int(x0 / G + .5) + 1, int(x1 / G + .5))].ravel()
            o += [k for k in q if k >= 0]
        return o
    rhs = np.zeros(n)
    fix = np.zeros(n, bool)
    for p in src:
        fix[cells(p)] = True
    for pins, i in loads:
        for p in pins:
            c = cells(p)
            rhs[c] -= i / len(pins) / len(c)
    # keep only cells that reach the source
    from scipy.sparse.csgraph import connected_components
    A = coo_matrix((np.r_[C, C], (np.r_[I, J], np.r_[J, I])), (n, n)).tocsr()
    k, lab = connected_components(A, directed=False)
    good = np.isin(lab, np.unique(lab[fix]))
    lost = [p for pins, _ in loads for p in pins if not good[cells(p)].all()]
    free = good & ~fix
    L = coo_matrix((np.asarray(A.sum(1)).ravel(), (range(n), range(n)))).tocsr() - A
    v = np.zeros(n)
    v[free] = spsolve(L[free][:, free].tocsc(), rhs[free])
    drop = max((-v[cells(p)].mean(), p) for pins, _ in loads for p in pins)
    via = max(((abs(v[a] - v[b]) * g, x, y) for x, y, _, _, a, b, g in vl if x is not None), default=(0, 0, 0))
    worst = (0,)
    for m, l, x1, y1, x2, y2, w in tr:
        if m != net:
            continue
        L_ = math.hypot(x2 - x1, y2 - y1)
        if L_ < .3:
            continue
        # current along the track at its middle, from the voltage slope over 0.2 mm
        ux, uy = (x2 - x1) / L_, (y2 - y1) / L_
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2
        e = min(.3, L_ / 2 - .05)
        p = [idx[l][int((my + s * e * uy) / G), int((mx + s * e * ux) / G)] for s in (-1, 1)]
        i = min(sum(q for _, q in loads), abs(v[p[0]] - v[p[1]]) / (2 * e) * w * THICK[l] / RHO)      # never more than the whole rail
        r = i / ipc(w, THICK[l], l in (0, 5))
        if r > worst[0]:
            worst = (r, i, w, LAYERS[l], round(mx, 1), round(my, 1))
    return drop, via, worst, lost, len(barrels), sum(i for _, i in loads)


def main():
    tr, vi, pads, fills = load()
    volts = {'+3V3': V33[0], '+5V': V50[0], '+1V2': V12[0], '+1V2A': V12[0], '+2V5': 2.5, '+12V_FMC': 12.0, '+12V_NAV': 12.0}
    bad = 0
    for net, (src, loads) in rails().items():
        drop, via, w, lost, nb, amp = solve(net, src, loads, tr, vi, pads, fills)
        ok = not lost and drop[0] < .02 * volts[net] and via[0] < 1.0 and w[0] < 1.0
        bad += not ok
        print(f'{net:9s} {amp:.2f} A  drop {drop[0] * 1000:5.1f} mV at {drop[1]} ({drop[0] / volts[net] * 100:.2f} %)  busiest via {via[0]:.2f} A at ({via[1]:.1f}, {via[2]:.1f})  '
              f'busiest track {w[1] if len(w) > 1 else 0:.2f} A in {w[2] if len(w) > 1 else 0} mm {w[3] if len(w) > 1 else ""} at {w[4:]} = {w[0] * 100:.0f} % of the 20 K current  {"ok" if ok else "CHECK"} {lost or ""}')
    print('limits used: drop 2 %, via 1.0 A, track 100 % of the IPC-2221 current for 20 K rise')
    return bad


if __name__ == '__main__':
    sys.exit(main())
