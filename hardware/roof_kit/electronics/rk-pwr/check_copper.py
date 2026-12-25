"""DC check of the high-current copper on the routed board.

Reads the filled zones, tracks, vias and pads from rk-pwr.kicad_pcb, puts them on a grid and solves the current flow for
each heavy path. Prints the voltage drop, the loss, the current in the busiest via and the highest current per millimetre
of copper width (averaged over 1.5 mm). Exits with an error if a path is not connected or a limit is passed.

    python check_copper.py [board.kicad_pcb] [--json FILE]

Model: 70 um copper at 75 C (0.30 mOhm per square), vias with 25 um plating, component pads held at one potential.
It is a DC model. It says nothing about AC current sharing in the hot loops.
"""
import json
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import uniform_filter
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from kigen.sexp import kid, kids, loads                      # noqa: E402

OX, OY, W, H = 100.0, 60.0, 160.0, 90.0
G = 0.2                                                      # grid, mm, see grid()
RHO = 1.72e-8 * (1 + 0.00393 * 55)                           # ohm m at 75 C
RSQ = RHO / 70e-6
LAYERS = {'F.Cu': 0, 'In1.Cu': 1, 'In2.Cu': 2, 'B.Cu': 3}
GAP = [0.25, 1.0, 0.25]                                      # copper centre to copper centre, mm
VIA_LIMIT, LIN_LIMIT = 2.0, 6.0                              # A per 0.3 mm via, A per mm of width

PCB = next((a for a in sys.argv[1:] if a.endswith('.kicad_pcb')), os.path.join(HERE, 'rk-pwr.kicad_pcb'))
t = loads(open(PCB, encoding='utf-8').read())
NX, NY = int(W / G), int(H / G)


def grid(g):
    """Cell size: 0.2 mm for the pours, 0.1 mm for nets that run in tracks."""
    global G, NX, NY
    G = g; NX, NY = int(W / G), int(H / G)


def netname(x):
    n = kid(x, 'net')
    return str(n[-1]) if n else ''


def px(x, y):
    return (float(x) - OX) / G, (float(y) - OY) / G


pads = []
for fp in kids(t, 'footprint'):
    at = [float(v) for v in kid(fp, 'at')[1:]]
    ref = next(str(p[2]) for p in kids(fp, 'property') if p[1] == 'Reference')
    r = math.radians(at[2] if len(at) > 2 else 0)
    for p in kids(fp, 'pad'):
        a = [float(v) for v in kid(p, 'at')[1:]]
        x, y = at[0] + a[0] * math.cos(r) + a[1] * math.sin(r), at[1] - a[0] * math.sin(r) + a[1] * math.cos(r)
        w, h = [float(v) for v in kid(p, 'size')[1:3]]
        ls = [str(v) for v in kid(p, 'layers')[1:]]
        lay = [0, 1, 2, 3] if '*.Cu' in ls else [LAYERS[v] for v in ls if v in LAYERS]
        pads.append(dict(ref=ref, num=str(p[1]), net=netname(p), x=x, y=y, w=w, h=h, a=math.radians(a[2] if len(a) > 2 else 0), layers=lay, thru=p[2] == 'thru_hole'))


def box(p):
    c, s = math.cos(p['a']), math.sin(p['a'])
    return [px(p['x'] + u * c + v * s, p['y'] - u * s + v * c) for u, v in
            ((-p['w'] / 2, -p['h'] / 2), (p['w'] / 2, -p['h'] / 2), (p['w'] / 2, p['h'] / 2), (-p['w'] / 2, p['h'] / 2))]


def copper(net):
    """Copper masks of one net on the four layers, and its vias."""
    img = [Image.new('1', (NX, NY)) for _ in range(4)]
    dr = [ImageDraw.Draw(i) for i in img]
    for z in kids(t, 'zone'):
        if netname(z) == net:
            for f in kids(z, 'filled_polygon'):
                dr[LAYERS[str(kid(f, 'layer')[1])]].polygon([px(*q[1:3]) for q in kid(f, 'pts')[1:]], fill=1)
    for s in kids(t, 'segment'):
        if netname(s) == net:
            a, b = px(*kid(s, 'start')[1:3]), px(*kid(s, 'end')[1:3])
            dr[LAYERS[str(kid(s, 'layer')[1])]].line([a, b], fill=1, width=max(1, round(float(kid(s, 'width')[1]) / G)))
    for p in pads:
        if p['net'] == net:
            for l in p['layers']:
                dr[l].polygon(box(p), fill=1)
    vs = [(float(kid(v, 'at')[1]) - OX, float(kid(v, 'at')[2]) - OY, float(kid(v, 'drill')[1])) for v in kids(t, 'via') if netname(v) == net]
    for v in kids(t, 'via'):                                 # the ring of a via joins the tracks that end on it
        if netname(v) == net:
            (x, y), r = px(*kid(v, 'at')[1:3]), float(kid(v, 'size')[1]) / 2 / G
            for l in range(4):
                if any(im.getpixel((min(NX - 1, max(0, int(x + a * r * .7))), min(NY - 1, max(0, int(y + b * r * .7))))) for im in (img[l],) for a in (-1, 0, 1) for b in (-1, 0, 1)):
                    dr[l].ellipse([x - r, y - r, x + r, y + r], fill=1)
    vs += [(p['x'] - OX, p['y'] - OY, 1.0) for p in pads if p['net'] == net and p['thru']]
    return np.array([np.array(i) for i in img]), vs


def solve(net, terms):
    """terms: list of (list of refs, current in A); positive flows into the copper. The currents add up to zero."""
    m, vs = copper(net)
    idx = -np.ones(m.shape, int)
    group = np.zeros(m.shape, int)
    for k, (refs, _) in enumerate(terms, 1):
        hit = 0
        for p in pads:
            if p['net'] == net and p['ref'] in refs:
                for l in p['layers']:
                    im = Image.new('1', (NX, NY)); ImageDraw.Draw(im).polygon(box(p), fill=1)
                    group[l][np.array(im)] = k; hit += 1
        if not hit:
            raise SystemExit(f'{net}: no pad of {refs}')
    free = m & (group == 0)
    idx[free] = len(terms) + np.arange(free.sum())
    for k in range(1, len(terms) + 1):
        idx[(group == k) & m] = k - 1
    n = len(terms) + int(free.sum())
    I, J, C = [], [], []
    for ax in (1, 2):
        a, b = (idx[:, :-1, :], idx[:, 1:, :]) if ax == 1 else (idx[:, :, :-1], idx[:, :, 1:])
        ok = (a >= 0) & (b >= 0) & (a != b)
        I.append(a[ok]); J.append(b[ok]); C.append(np.full(ok.sum(), 1 / RSQ))
    vi = []
    for x, y, d in vs:
        i, j = min(NY - 1, int(y / G)), min(NX - 1, int(x / G))
        for l in range(3):
            up = next((q for q in range(l, -1, -1) if idx[q, i, j] >= 0), None)
            if idx[l + 1, i, j] >= 0 and up is not None:
                R = RHO * sum(GAP[up:l + 1]) * 1e-3 / (math.pi * d * 1e-3 * 25e-6)
                if idx[up, i, j] != idx[l + 1, i, j]:
                    vi.append((idx[up, i, j], idx[l + 1, i, j], 1 / R, x, y, d))
    if vi:
        I.append(np.array([v[0] for v in vi])); J.append(np.array([v[1] for v in vi])); C.append(np.array([v[2] for v in vi]))
    I, J, C = np.concatenate(I), np.concatenate(J), np.concatenate(C)
    # keep only what hangs on the first terminal
    from scipy.sparse.csgraph import connected_components
    _, lab = connected_components(coo_matrix((np.ones(len(I)), (I, J)), shape=(n, n)), directed=False)
    if any(lab[k] != lab[0] for k in range(len(terms))):
        return None
    keep = lab == lab[0]
    new = -np.ones(n, int); new[keep] = np.arange(keep.sum())
    s = keep[I]
    I, J, C = new[I[s]], new[J[s]], C[s]
    q = keep.sum()
    A = coo_matrix((np.concatenate([C, C, -C, -C]), (np.concatenate([I, J, I, J]), np.concatenate([I, J, J, I]))), shape=(q, q)).tocsc()
    rhs = np.zeros(q)
    for k, (_, amps) in enumerate(terms):
        rhs[new[k]] = amps
    v = np.zeros(q)
    v[1:] = spsolve(A[1:, 1:], rhs[1:])
    vmap = np.full(m.shape, np.nan)
    on = (idx >= 0)
    nn = new[idx[on]]
    vmap[on] = np.where(nn >= 0, v[np.maximum(nn, 0)], np.nan)
    # current per mm of width, averaged over 1.5 mm, outside the pads
    gx = np.nan_to_num(np.diff(vmap, axis=2, append=np.nan)) / RSQ / G
    gy = np.nan_to_num(np.diff(vmap, axis=1, append=np.nan)) / RSQ / G
    k = int(1.5 / G) | 1
    lin = 0, 0, 0, 0
    for l in range(4):
        w = uniform_filter(m[l].astype(float), k)
        mag = np.hypot(uniform_filter(gx[l], k), uniform_filter(gy[l], k)) / np.maximum(w, .3)
        mag[~free[l] | (uniform_filter((group[l] > 0).astype(float), 5) > 0)] = 0
        j = np.unravel_index(mag.argmax(), mag.shape)
        lin = max(lin, (float(mag[j]), l, j[1] * G, j[0] * G))
    mv = 0, 0, 0
    for a, b, c, x, y, d in vi:
        a, b = new[a], new[b]
        if a >= 0 and b >= 0 and d < .9:
            mv = max(mv, (abs(v[a] - v[b]) * c * .3 / d, x, y))
    vt = [v[new[i]] for i in range(len(terms))]
    loss = sum(a * u for (_, a), u in zip(terms, vt))
    return dict(drop_mv=(max(vt) - min(vt)) * 1e3, loss_w=loss, via_a=mv[0], via_at=mv[1:], a_per_mm=lin[0], at=(list(LAYERS)[lin[1]], round(lin[2], 1), round(lin[3], 1)))


IB = 33.6                                                    # battery current at 9.5 V and 300 W, calc.py
PATHS = [
    ('Battery to Q1, Q2', 'VBAT_RAW', [(['J1'], IB), (['Q1'], -IB / 2), (['Q2'], -IB / 2)]),
    ('Q1, Q2 to Q3', 'VSRC', [(['Q1'], IB / 2), (['Q2'], IB / 2), (['Q3'], -IB)]),
    ('Q3 to R201', 'VSNS_FE', [(['Q3'], IB), (['R201'], -IB)]),
    ('R201 to L1', 'VPROT', [(['R201'], IB), (['L1'], -IB)]),
    ('L1 to both phases', 'VIN_PWR', [(['L1'], IB), (['Q4'], -IB / 2), (['Q8'], -IB / 2)]),
    ('Switch node 1, phase A', 'SW1_A', [(['Q4', 'Q5'], 16.3), (['L2'], -16.3)]),
    ('Switch node 2, phase A', 'SW2_A', [(['L2'], 16.3), (['Q6', 'Q7'], -16.3)]),
    ('Switch node 1, phase B', 'SW1_B', [(['Q8', 'Q9'], 16.3), (['L3'], -16.3)]),
    ('Switch node 2, phase B', 'SW2_B', [(['L3'], 16.3), (['Q10', 'Q11'], -16.3)]),
    ('Phase A output', 'VO_A', [(['Q7'], 6.4), (['R204'], -6.4)]),
    ('Phase B output', 'VO_B', [(['Q11'], 6.4), (['R205'], -6.4)]),
    ('Bus, both phases at their limit', '+23V5', [(['R204'], 8.3), (['R205'], 8.3), (['R206'], -11.0), (['U13'], -2.75), (['U16'], -2.0), (['U19'], -0.85)]),
    ('12 V converter to its inductor', 'SW_12', [(['U13'], 5), (['L5'], -5)]),
    ('R206 to Q19', 'VCAR_S', [(['R206'], 11), (['Q19'], -11)]),
    ('Q19 to J2', 'VCAR', [(['Q19'], 11), (['J2'], -11)]),
    ('12 V inductor to camera switches', '+12V', [(['L5'], 5), (['U26'], -2.5), (['U27'], -2.5)]),
    ('Shunts back to J101', 'GND', [(['J101'], -IB), (['R202'], IB / 2), (['R203'], IB / 2)]),
    # every sensor and fan switch at its current limit at the same time, lidar B and C included
    ('Bus to all output switches', '+23V5', [(['R204'], 7.02), (['R205'], 7.02)] + [([f'U{16 + i}'], -2.14) for i in range(3)] + [([f'U{19 + i}'], -1.09) for i in range(7)] + [(['R206'], .01)]),
]
for i in range(3): PATHS.append((f'Lidar {"ABC"[i]} switch to J{5 + i}', f'+V_LIDAR{i}', [([f'U{16 + i}'], 2.14), ([f'J{5 + i}'], -2.14)]))
for i in range(5): PATHS.append((f'Radar {i} switch to J8', f'+V_RADAR{i}', [([f'U{19 + i}'], 1.09), (['J8'], -1.09)]))
for i in range(2): PATHS.append((f'Fan {i + 1} switch to J{9 + i}', f'+V_FAN{i}', [([f'U{24 + i}'], 1.09), ([f'J{9 + i}'], -1.09)]))
for i in range(2): PATHS.append((f'Camera {"AB"[i]} switch to J{3 + i}', f'+V_CAM{i}', [([f'U{26 + i}'], 2.64), ([f'J{3 + i}'], -2.64)]))

if __name__ == '__main__':
    out, bad = [], []
    print(f'{"path":34s}{"net":10s}{"amps":>6s}{"drop mV":>9s}{"loss W":>8s}{"via A":>7s}{"A/mm":>6s}  busiest copper')
    for name, net, terms in PATHS:
        grid(0.1 if net.startswith('+V_') else 0.2)
        r = solve(net, terms)
        amps = sum(a for _, a in terms if a > 0)
        if r is None:
            print(f'{name:34s}{net:10s}{amps:6.1f}   NOT CONNECTED'); bad.append(name); continue
        print(f'{name:34s}{net:10s}{amps:6.1f}{r["drop_mv"]:9.1f}{r["loss_w"]:8.2f}{r["via_a"]:7.2f}{r["a_per_mm"]:6.1f}  {r["at"][0]} at ({r["at"][1]}, {r["at"][2]})'
              + (f', via at ({r["via_at"][0]:.1f}, {r["via_at"][1]:.1f})' if r['via_a'] else ''))
        if r['via_a'] > VIA_LIMIT or r['a_per_mm'] > LIN_LIMIT:
            bad.append(name)
        out.append(dict(path=name, net=net, amps=amps, **r))
    if '--json' in sys.argv:
        json.dump(out, open(sys.argv[sys.argv.index('--json') + 1], 'w'), indent=1)
    print(f'limits: {VIA_LIMIT} A in a 0.3 mm via, {LIN_LIMIT} A per mm of width')
    if bad:
        raise SystemExit('LIMIT PASSED OR OPEN: ' + ', '.join(bad))
    print('all paths inside the limits')
