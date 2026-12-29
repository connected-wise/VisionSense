"""Router for the RK-PWR board: negotiated congestion on a 0.1 mm grid.

    python route.py placed.kicad_pcb out.ses [--minutes N] [--state FILE]
    python route.py placed.kicad_pcb out.ses --revise old.ses [--minutes N] [--redo NET,NET]

Reads the board (pads, locked vias and tracks, zones, keepouts, net classes; what is not locked is an older route and is left out) and writes a Specctra session file. The build
toolkit imports it like the session of the external autorouter (`kigen.build ... --reuse-route`).

Method: every net is routed as a tree with A* over F.Cu, In2.Cu and B.Cu. Tracks may first cross each other at a price.
The price of every contested cell rises from round to round until no two nets share copper or clearance. Nets with a pour
count as connected where the pour really reaches them. In1.Cu stays a whole ground plane: only GND vias land on it.

--revise is for a board of which only a few parts have moved. It takes the stored session, cuts out the pieces that now touch
foreign copper or holes, closes the gaps and connects the new pads. Every other track and via stays as it is. Then:

1. The nets in AGAIN are routed again with a high price on vias, the pieces in HAND are set as written there.
2. Every single via that carries the current of a net in TWIN gets a second one beside it.
3. The small signals that are in the way are taken out in small windows and put back in another order until nothing touches.
4. The changed small signals are shortened, one with some neighbours at a time.

The end of the output lists what is left: OPEN, CONFLICT, SINGLE VIA. The search is random and stops by the clock, so every run gives
another result. If a signal cuts a pour in two, name it with --redo. Empty AGAIN and HAND before the next revision.
"""
import collections
import fnmatch
import json
import math
import os
import pickle
import random
import sys
import time

import numpy as np
from numba import njit

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.environ.get('KIGEN', os.path.join(HERE, '..', 'tools')))
from kigen.sexp import kid, kids, loads                      # noqa: E402

OX, OY, W, H = 100.0, 60.0, 160.0, 90.0
G = 0.1
NX, NY = int(round(W / G)) + 1, int(round(H / G)) + 1
LN = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
M = 0.012                                                    # grid margin on every clearance, mm
# net class: (wide track, narrow track for tight places, clearance, via pad, via drill)
KEYS = [(.08, .16), (.1, .16), (.125, .16), (.2, .16), (.25, .16), (.125, .5), (.25, .5)]
VKEYS = [(.25, .125, .16), (.3, .15, .16), (.35, .175, .16), (.35, .175, .5)]
RULE = {'Default': (0, 0, 0), 'RAIL': (2, 0, 0), 'GATE': (3, 1, 0), 'POWER': (3, 1, 1), 'OUT': (4, 2, 2), 'HV': (6, 5, 3)}
# pads on a power net that draw milliamperes: dividers, sense pins, test points. Their branch may be thin
LIGHT = {'POWER': (1, 0, 0), 'OUT': (1, 0, 0), 'HV': (5, 5, 3)}
SENSE = {'U26.6', 'U27.6', 'U3.24', 'U4.24', 'U5.4', 'U5.5', 'U6.4', 'U6.5', 'U3.12', 'U4.12', 'U14.9', 'U1.5', 'Q24.2', 'C29.1', 'C57.1'}


def is_light(p):
    r = p['ref']
    return r.startswith(('TP', 'NT')) or (r[0] == 'R' and not r[1:].startswith('20')) or f"{r}.{p['num']}" in SENSE




# ------------------------------------------------------------------------------------------------- raster helpers
@njit(cache=True)
def seg_d2(px, py, ax, ay, bx, by):
    dx = bx - ax; dy = by - ay; q = dx * dx + dy * dy
    t = 0.0
    if q > 0:
        t = ((px - ax) * dx + (py - ay) * dy) / q
        t = 0.0 if t < 0 else 1.0 if t > 1 else t
    ex = px - ax - t * dx; ey = py - ay - t * dy
    return ex * ex + ey * ey


@njit(cache=True)
def stamp_seg(m, ax, ay, bx, by, r, v):
    ny, nx = m.shape
    x0 = max(0, int(math.floor((min(ax, bx) - r) / G))); x1 = min(nx - 1, int(math.ceil((max(ax, bx) + r) / G)))
    y0 = max(0, int(math.floor((min(ay, by) - r) / G))); y1 = min(ny - 1, int(math.ceil((max(ay, by) + r) / G)))
    r2 = r * r
    for j in range(y0, y1 + 1):
        for i in range(x0, x1 + 1):
            if seg_d2(i * G, j * G, ax, ay, bx, by) < r2:
                m[j, i] += v


@njit(cache=True)
def stamp_poly(m, P, r, v):
    ny, nx = m.shape; n = P.shape[0]
    x0 = max(0, int(math.floor((P[:, 0].min() - r) / G))); x1 = min(nx - 1, int(math.ceil((P[:, 0].max() + r) / G)))
    y0 = max(0, int(math.floor((P[:, 1].min() - r) / G))); y1 = min(ny - 1, int(math.ceil((P[:, 1].max() + r) / G)))
    r2 = r * r if r > 0 else 0.0
    for j in range(y0, y1 + 1):
        for i in range(x0, x1 + 1):
            px = i * G; py = j * G; ins = False; near = False; q = n - 1
            for k in range(n):
                xi = P[k, 0]; yi = P[k, 1]; xj = P[q, 0]; yj = P[q, 1]
                if (yi > py) != (yj > py) and px < (xj - xi) * (py - yi) / (yj - yi) + xi:
                    ins = not ins
                if r2 > 0 and seg_d2(px, py, xi, yi, xj, yj) < r2:
                    near = True; break
                q = k
            if ins or near:
                m[j, i] += v


@njit(cache=True)
def label(m, lab, stack):
    ny, nx = m.shape; n = 0
    lab[:] = 0
    for y0 in range(ny):
        for x0 in range(nx):
            if m[y0, x0] == 0 or lab[y0, x0] != 0:
                continue
            n += 1; stack[0] = y0 * nx + x0; sp = 1; lab[y0, x0] = n
            while sp > 0:
                sp -= 1; u = stack[sp]; y = u // nx; x = u - y * nx
                for d in range(4):
                    Y = y + (1 if d == 0 else -1 if d == 1 else 0); X = x + (1 if d == 2 else -1 if d == 3 else 0)
                    if 0 <= Y < ny and 0 <= X < nx and m[Y, X] != 0 and lab[Y, X] == 0:
                        lab[Y, X] = n; stack[sp] = Y * nx + X; sp += 1
    return n


# ------------------------------------------------------------------------------------------------- the search
DX = np.array([1, -1, 0, 0, 1, 1, -1, -1]); DY = np.array([0, 0, 1, -1, 1, -1, 1, -1])
# price per step by layer and direction (E W S N and the diagonals): In2 prefers vertical, B.Cu prefers horizontal
PF = np.array([[1.05] * 8, [9.] * 8, [1.35, 1.35, 1., 1., 1.15, 1.15, 1.15, 1.15], [1., 1., 1.35, 1.35, 1.15, 1.15, 1.15, 1.15]], np.float32)


@njit(cache=True)
def push(hk, hv, hn, f, u):
    i = hn
    while i > 0:
        p = (i - 1) >> 1
        if hk[p] <= f:
            break
        hk[i] = hk[p]; hv[i] = hv[p]; i = p
    hk[i] = f; hv[i] = u


@njit(cache=True)
def astar(src, tm, cid, bb, Sn, Sw, Dn, Dw, Sv, Hv, Dv, lc, hist, vh, K, VC, NP, hard, g, par, mark, gen, hk, hv, DX, DY, PF, maxpop):
    nl, ny, nx = Sn.shape; N = ny * nx; cap = hk.shape[0]
    x0, x1, y0, y1 = bb; hn = 0
    for s in range(src.shape[0]):
        l = src[s, 0]; y = src[s, 1]; x = src[s, 2]
        if Sn[l, y, x] > 0 and l != 1:
            continue
        u = l * N + y * nx + x
        if mark[u] == 2 * gen:
            continue
        mark[u] = 2 * gen; g[u] = 0; par[u] = -1
        ex = max(x0 - x, 0, x - x1); ey = max(y0 - y, 0, y - y1)
        f = max(ex, ey) + 0.4142 * min(ex, ey)
        push(hk, hv, hn, f, u); hn += 1
    pops = 0; end = -1
    while hn > 0:
        u = hv[0]; hn -= 1
        fk = hk[hn]; fv = hv[hn]; i = 0
        while True:
            c = 2 * i + 1
            if c >= hn:
                break
            if c + 1 < hn and hk[c + 1] < hk[c]:
                c += 1
            if hk[c] >= fk:
                break
            hk[i] = hk[c]; hv[i] = hv[c]; i = c
        hk[i] = fk; hv[i] = fv
        if mark[u] == 2 * gen + 1:
            continue
        mark[u] = 2 * gen + 1; pops += 1
        l = u // N; r = u - l * N; y = r // nx; x = r - y * nx
        if tm[l, y, x] != 0 and tm[l, y, x] != cid:
            end = u; break
        if pops > maxpop or hn > cap - 16:
            break
        gu = g[u]; q = par[u]
        for d in range(8 + nl):
            if d < 8:
                if l == 1:
                    break
                X = x + DX[d]; Y = y + DY[d]; L = l
                if Sn[l, y, x] > 0 or X < 0 or X >= nx or Y < 0 or Y >= ny or Sn[l, Y, X] > 0:
                    continue
                a = Dn[l, Y, X]
                if hard and a > 0:
                    continue
                e = K * a
                if Sw[l, Y, X] > 0:
                    e += NP
                else:
                    b = Dw[l, Y, X]
                    e = min(K * b, NP + K * a) if not (hard and b > 0) else NP + K * a
                st = PF[l, d] * (1.0 if d < 4 else 1.41421) * (lc[l, Y, X] + hist[l, Y, X] + e)
                if q >= 0 and q < 8 and q != d:
                    st += 0.4
                    if DX[q] * DX[d] + DY[q] * DY[d] <= 0:
                        st += 5.0
            else:
                L = d - 8; X = x; Y = y
                if L == l or Sv[y, x] > 0 or Hv[y, x] > 0 or (L == 1 and (tm[1, y, x] == 0 or tm[1, y, x] == cid)) or (hard and Dv[y, x] > 0):
                    continue
                st = VC + 2.5 * K * Dv[y, x] + vh[y, x] + 2.0 * (lc[0, y, x] - 1.0)
            v = L * N + Y * nx + X
            if mark[v] == 2 * gen + 1:
                continue
            ng = gu + st
            if mark[v] != 2 * gen or ng < g[v] - 1e-4:
                mark[v] = 2 * gen; g[v] = ng; par[v] = d if d < 8 else 8 + l
                ex = max(x0 - X, 0, X - x1); ey = max(y0 - Y, 0, Y - y1)
                push(hk, hv, hn, ng + max(ex, ey) + 0.4142 * min(ex, ey), v); hn += 1
    out = []
    if end >= 0:
        u = end
        while True:
            l = u // N; r = u - l * N; y = r // nx; x = r - y * nx
            narrow = 0
            if l != 1 and (Sw[l, y, x] > 0 or K * Dw[l, y, x] > NP + K * Dn[l, y, x] or (hard and Dw[l, y, x] > 0)):
                narrow = 1
            out.append((l, y, x, narrow))
            d = par[u]
            if d < 0:
                break
            u = l * N + (y - DY[d]) * nx + (x - DX[d]) if d < 8 else (d - 8) * N + y * nx + x
    return out, pops, (g[end] if end >= 0 else -1.0)


# ------------------------------------------------------------------------------------------------- the board
class Board:
    def __init__(s, pcb):
        t = loads(open(pcb, encoding='utf-8').read())
        pro = json.load(open(pcb.replace('.kicad_pcb', '.kicad_pro')))
        pats = [(p['netclass'], p['pattern']) for p in pro['net_settings']['netclass_patterns']]
        s.cls = {}
        s.klass = lambda n: s.cls[n] if n in s.cls else s.cls.setdefault(n, next((c for c, p in pats if fnmatch.fnmatchcase(n, p)), 'Default'))
        nn = lambda x: str(kid(x, 'net')[-1]) if kid(x, 'net') else ''
        locked = lambda x: kid(x, 'locked') is not None and str(kid(x, 'locked')[1]) == 'yes'
        s.pads, s.npth, gaps, s.ties = [], [], [], []
        for fp in kids(t, 'footprint'):
            at = [float(v) for v in kid(fp, 'at')[1:]]
            ref = next(str(p[2]) for p in kids(fp, 'property') if p[1] == 'Reference')
            r = math.radians(at[2] if len(at) > 2 else 0); mine = []
            for p in kids(fp, 'pad'):
                a = [float(v) for v in kid(p, 'at')[1:]]; pa = math.radians(a[2] if len(a) > 2 else 0)
                x, y = at[0] + a[0] * math.cos(r) + a[1] * math.sin(r) - OX, at[1] - a[0] * math.sin(r) + a[1] * math.cos(r) - OY
                w, h = [float(v) for v in kid(p, 'size')[1:3]]
                dr = kid(p, 'drill'); dr = max(float(v) for v in dr[1:] if isinstance(v, str) and v.replace('.', '').isdigit()) if dr else 0
                if p[2] == 'np_thru_hole':
                    s.npth.append((x, y, dr / 2)); continue
                x0, y0, x1, y1 = -w / 2, -h / 2, w / 2, h / 2
                for g_ in (kid(p, 'primitives') or [])[1:]:
                    if g_[0] == 'gr_poly':
                        for q in kid(g_, 'pts')[1:]:
                            x0, x1, y0, y1 = min(x0, float(q[1])), max(x1, float(q[1])), min(y0, float(q[2])), max(y1, float(q[2]))
                ls = [str(v) for v in kid(p, 'layers')[1:]]
                lay = [0, 1, 2, 3] if '*.Cu' in ls else [LN.index(v) for v in ls if v in LN]
                if not lay:
                    continue
                if p[3] == 'circle' or (p[3] == 'oval' and w == h):
                    P, rad = np.array([[x, y]]), w / 2
                else:
                    c, q = math.cos(pa), math.sin(pa)
                    P, rad = np.array([[x + u * c + v * q, y - u * q + v * c] for u, v in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]), 0.
                d = dict(ref=ref, num=str(p[1]), net=nn(p), x=x, y=y, P=P, rad=rad, layers=lay, drill=dr / 2 if p[2] == 'thru_hole' else 0)
                s.pads.append(d); mine.append(d)
            if ref.startswith('NT'):
                a, b = mine[:2]; u = np.array([b['x'] - a['x'], b['y'] - a['y']]); v = np.array([-u[1], u[0]]) * (a['rad'] or .25) / math.hypot(*u); q = np.array([a['x'], a['y']])
                s.ties.append(((a['net'], b['net']), np.array([q + v, q + u + v, q + u - v, q - v]), a['layers'][0]))
                f = .22 / math.hypot(a['x'] - b['x'], a['y'] - b['y'])
                gaps.append((a['x'] + (b['x'] - a['x']) * (.5 - f), a['y'] + (b['y'] - a['y']) * (.5 - f), a['x'] + (b['x'] - a['x']) * (.5 + f), a['y'] + (b['y'] - a['y']) * (.5 + f), a['layers'][0]))
        s.fixed = [dict(net=nn(v), x=float(kid(v, 'at')[1]) - OX, y=float(kid(v, 'at')[2]) - OY, r=float(kid(v, 'size')[1]) / 2, d=float(kid(v, 'drill')[1]) / 2) for v in kids(t, 'via') if locked(v)]
        s.given = [dict(net=nn(v), l=LN.index(str(kid(v, 'layer')[1])), a=[float(kid(v, e)[q]) - o for e in ('start', 'end') for q, o in ((1, OX), (2, OY))], r=float(kid(v, 'width')[1]) / 2)
                   for v in kids(t, 'segment') if locked(v)]                      # the two sense tracks of R201
        s.zones, s.keep = [], []
        for z in kids(t, 'zone'):
            P = np.array([[float(q[1]) - OX, float(q[2]) - OY] for q in kid(kid(z, 'polygon'), 'pts')[1:]])
            ls = [LN.index(str(v)) for v in (kid(z, 'layers') or kid(z, 'layer'))[1:] if str(v) in LN]
            if kid(z, 'keepout'):
                s.keep.append((ls, P, *[str(kid(kid(z, 'keepout'), q)[1]) == 'not_allowed' for q in ('tracks', 'vias')])); continue
            pr = kid(z, 'priority'); cp = kid(z, 'connect_pads'); cl = kid(cp, 'clearance') if cp else None
            for l in ls:
                s.zones.append(dict(net=nn(z), l=l, P=P, prio=int(pr[1]) if pr else 0, clr=float(cl[1]) if cl else .2))
        s.byp = collections.defaultdict(list); s.byv = collections.defaultdict(list); s.byz = collections.defaultdict(list)
        for i, p in enumerate(s.pads): s.byp[p['net']].append(i)
        for i, v in enumerate(s.fixed): s.byv[v['net']].append(i)
        for i, z in enumerate(s.zones):
            if not (z['net'] == 'GND' and z['prio'] == 0 and z['l'] != 1): s.byz[z['net']].append(i)
        s.nets = sorted(n for n in s.byp if n and not n.startswith('unconnected-') and len(s.byp[n]) > 1)
        s.S = np.zeros((len(KEYS), 4, NY, NX), np.int16); s.D = np.zeros_like(s.S)
        s.SV = np.zeros((len(VKEYS), NY, NX), np.int16); s.DV = np.zeros_like(s.SV); s.HV = np.zeros_like(s.SV)
        s.hist = np.zeros((4, NY, NX), np.float32); s.vhist = np.zeros((NY, NX), np.float32); s.lc = np.ones((4, NY, NX), np.float32)
        s.S[:, 1] += 1
        for k, (h, c) in enumerate(KEYS):
            e = int(math.ceil((.3 + h + M) / G))
            for q in (s.S[k, :, :e], s.S[k, :, -e:], s.S[k, :, :, :e], s.S[k, :, :, -e:]): q += 1
        for k, (h, d, c) in enumerate(VKEYS):
            e = int(math.ceil((.3 + h + M) / G))
            for q in (s.SV[k, :e], s.SV[k, -e:], s.SV[k, :, :e], s.SV[k, :, -e:]): q += 1
        for i in range(len(s.pads)): s.pad(i, 1)
        for i in range(len(s.fixed)): s.fvia(i, 1)
        for i in range(len(s.given)): s.strip(i, 1)
        for p in s.pads:
            for k, (h, d, c) in enumerate(VKEYS):
                if p['drill']: stamp_seg(s.HV[k], p['x'], p['y'], p['x'], p['y'], p['drill'] + d + .25 + M, 1)
                else: s.shape(s.HV[k], p, h + .03, 1)
        for v in s.fixed:
            for k, (h, d, c) in enumerate(VKEYS): stamp_seg(s.HV[k], v['x'], v['y'], v['x'], v['y'], v['d'] + d + .25 + M, 1)
        for x, y, r in s.npth:
            for k, (h, c) in enumerate(KEYS):
                for l in (0, 2, 3): stamp_seg(s.S[k, l], x, y, x, y, r + .25 + h + M, 1)
            for k, (h, d, c) in enumerate(VKEYS): stamp_seg(s.SV[k], x, y, x, y, r + .25 + h + M, 1)
        for ax, ay, bx, by, l in gaps:
            for k, (h, c) in enumerate(KEYS): stamp_seg(s.S[k, l], ax, ay, bx, by, .02, 1); stamp_seg(s.S[k, l], ax, ay, bx, by, h + .1, 1)
        for i in range(len(s.ties)): s.tie(i, 1)
        for n, P, l in s.ties:
            for k, (h, d, c) in enumerate(VKEYS): stamp_poly(s.SV[k], P, max(h + .16, d + .25) + M, 1)
        s.vp = np.zeros((NY, NX), np.float32)                  # price of a via where it cuts a main current pour of In2
        for ls, P, tr, vi in s.keep:
            if vi:
                for k, (h, d, c) in enumerate(VKEYS): stamp_poly(s.SV[k], P, h + M, 1)
            elif 2 in ls:
                m = np.zeros((NY, NX), np.int16); stamp_poly(m, P, 0, 1); s.vp[m > 0] = 12
            if tr:
                for l in ls:
                    for k, (h, c) in enumerate(KEYS): stamp_poly(s.S[k, l], P, h, 1)
        # a foreign track through a power pour costs copper, so it has a price
        for z in s.zones:
            if z['net'] == 'GND': continue
            f = 4.0 if z['net'].startswith('AGND') else 7.0 if z['l'] in (0, 3) else 1.2 if z['net'] == '+23V5' else .5 if z['l'] == 2 else 1.5
            m = np.zeros((NY, NX), np.int16); stamp_poly(m, z['P'], 0, 1); s.lc[z['l']][m > 0] = 1 + f
        s.fillc = {}; s.items = collections.defaultdict(list); s.paths = {}; s.scratch = np.zeros((NY, NX), np.int32); s.stack = np.empty(NX * NY, np.int32)
        n = 4 * NX * NY
        s.g = np.zeros(n, np.float32); s.par = np.zeros(n, np.int8); s.mark = np.zeros(n, np.int32); s.gen = 1
        s.hk = np.empty(12_000_000, np.float32); s.hvv = np.empty(12_000_000, np.int32); s.tm = np.zeros((4, NY, NX), np.int16)
        s.cells = [s.pad_cells(p) for p in s.pads]; s.cellsn = [np.array(c) for c in s.cells]
        s.cells3 = [[(l, j, q) for l in p['layers'] if l != 1 for j, q in c] for p, c in zip(s.pads, s.cells)]
        s.joined = collections.defaultdict(list)               # pads that such a track joins
        for v in s.given:
            on = []
            for i in s.byp[v['net']]:
                a, c = np.zeros((2, NY, NX), np.int16); stamp_seg(a, *v['a'], v['r'], 1); s.shape(c, s.pads[i], 0, 1)
                if v['l'] in s.pads[i]['layers'] and (a * c).any(): on.append(i)
            s.joined[v['net']] += [(on[0], i) for i in on[1:]]

    def tie(s, i, v):
        n, P, l = s.ties[i]
        for k, (h, c) in enumerate(KEYS): stamp_poly(s.S[k, l], P, h + .16 + M, v)

    def hide(s, net, v):
        """take the copper of a net itself out of the maps (v = -1) and put it back"""
        for i in s.byp[net]: s.pad(i, v)
        for i in s.byv[net]: s.fvia(i, v)
        for i, q in enumerate(s.given):
            if q['net'] == net: s.strip(i, v)
        for i, t in enumerate(s.ties):
            if net in t[0]: s.tie(i, v)

    def clr(s, n): return .5 if s.klass(n) == 'HV' else .16

    def shape(s, m, p, r, v):
        if p['rad']: stamp_seg(m, p['x'], p['y'], p['x'], p['y'], p['rad'] + r, v)
        else: stamp_poly(m, p['P'], r, v)

    def pad(s, i, v):
        p = s.pads[i]; ci = s.clr(p['net'])
        for k, (h, c) in enumerate(KEYS):
            for l in p['layers']:
                if l != 1: s.shape(s.S[k, l], p, max(c, ci) + h + M, v)
        for k, (h, d, c) in enumerate(VKEYS): s.shape(s.SV[k], p, max(c, ci) + h + M, v)

    def fvia(s, i, v):
        q = s.fixed[i]; ci = s.clr(q['net'])
        for k, (h, c) in enumerate(KEYS):
            for l in (0, 2, 3): stamp_seg(s.S[k, l], q['x'], q['y'], q['x'], q['y'], q['r'] + max(c, ci) + h + M, v)
        for k, (h, d, c) in enumerate(VKEYS): stamp_seg(s.SV[k], q['x'], q['y'], q['x'], q['y'], q['r'] + max(c, ci) + h + M, v)

    def strip(s, i, v):
        q = s.given[i]; ci = s.clr(q['net'])
        for k, (h, c) in enumerate(KEYS): stamp_seg(s.S[k, q['l']], *q['a'], q['r'] + max(c, ci) + h + M, v)
        for k, (h, d, c) in enumerate(VKEYS): stamp_seg(s.SV[k], *q['a'], q['r'] + max(c, ci) + h + M, v)

    def dyn(s, net, v):
        ci = s.clr(net)
        for t in s.items[net]:
            if t[0] == 't':
                _, l, ax, ay, bx, by, hw = t
                for k, (h, c) in enumerate(KEYS): stamp_seg(s.D[k, l], ax, ay, bx, by, hw + max(c, ci) + h + M, v)
                for k, (h, d, c) in enumerate(VKEYS): stamp_seg(s.DV[k], ax, ay, bx, by, hw + max(c, ci) + h + M, v)
            else:
                _, x, y, r, d_ = t
                for k, (h, c) in enumerate(KEYS):
                    for l in (0, 2, 3): stamp_seg(s.D[k, l], x, y, x, y, r + max(c, ci) + h + M, v)
                for k, (h, d, c) in enumerate(VKEYS): stamp_seg(s.DV[k], x, y, x, y, r + max(c, ci) + h + M, v)

    def pad_cells(s, p):
        m = s.scratch.astype(np.int16) * 0 if False else None
        if p['rad']: x0, x1, y0, y1 = p['x'] - p['rad'], p['x'] + p['rad'], p['y'] - p['rad'], p['y'] + p['rad']
        else: x0, y0 = p['P'].min(0); x1, y1 = p['P'].max(0)
        i0, i1, j0, j1 = int(math.floor(x0 / G)), int(math.ceil(x1 / G)), int(math.floor(y0 / G)), int(math.ceil(y1 / G)); o = []
        cx, cy = p['x'], p['y']
        for j in range(max(j0, 0), min(j1, NY - 1) + 1):
            for i in range(max(i0, 0), min(i1, NX - 1) + 1):
                x, y = i * G, j * G
                if p['rad']: ok = math.hypot(x - cx, y - cy) < p['rad'] - .08
                else:
                    e = [p['P'][q] - p['P'][q - 1] for q in range(4)]; ok = True
                    for q in range(4):
                        L = math.hypot(*e[q]); a = (e[q][0] * (y - p['P'][q - 1][1]) - e[q][1] * (x - p['P'][q - 1][0])) / L
                        cen = (e[q][0] * (p['P'].mean(0)[1] - p['P'][q - 1][1]) - e[q][1] * (p['P'].mean(0)[0] - p['P'][q - 1][0])) / L
                        if a * (1 if cen > 0 else -1) < min(.06, abs(cen) - .055): ok = False; break
                if ok: o.append((j, i))
        if not o: o = [(int(round(cy / G)), int(round(cx / G)))]
        return o

    # ---- pours -------------------------------------------------------------------------------------------------
    def fill(s, zi, dyn):
        """labels of the parts of a pour that a 0.25 mm wide neck can reach"""
        z = s.zones[zi]; l = z['l']; key = (zi, 's')
        if key not in s.fillc:
            m = np.zeros((NY, NX), np.int16); stamp_poly(m, z['P'], 0, 1); m[m > 0] = 1; b = np.zeros((NY, NX), np.int16)
            for a in range(len(z['P'])): stamp_seg(b, *z['P'][a - 1], *z['P'][a], .12, 1)
            for p in s.pads:
                if p['net'] != z['net'] and l in p['layers']: s.shape(b, p, max(z['clr'], s.clr(p['net'])) + .125, 1)
            for v in s.fixed:
                if v['net'] != z['net']: stamp_seg(b, v['x'], v['y'], v['x'], v['y'], v['r'] + max(z['clr'], s.clr(v['net'])) + .125, 1)
            for v in s.given:
                if v['net'] != z['net'] and v['l'] == l: stamp_seg(b, *v['a'], v['r'] + max(z['clr'], s.clr(v['net'])) + .125, 1)
            for x, y, r in s.npth: stamp_seg(b, x, y, x, y, r + .25 + .125, 1)
            for z2 in s.zones:
                if z2['l'] == l and z2['net'] != z['net'] and z2['prio'] > z['prio']: stamp_poly(b, z2['P'], max(z['clr'], z2['clr']) + .125, 1)
            m[b > 0] = 0; s.fillc[key] = m
        m = s.fillc[key]
        if dyn and l != 1:
            b = np.zeros((NY, NX), np.int16)
            for n, it in s.items.items():
                if n == z['net']: continue
                c = max(z['clr'], s.clr(n)) + .125
                for t in it:
                    if t[0] == 't':
                        if t[1] == l: stamp_seg(b, *t[2:6], t[6] + c, 1)
                    else: stamp_seg(b, t[1], t[2], t[1], t[2], t[3] + c, 1)
            m = m.copy(); m[b > 0] = 0
        elif (zi, 'l') in s.fillc: return s.fillc[zi, 'l']
        lab = np.zeros((NY, NX), np.int32); label(m, lab, s.stack)
        if not dyn or l == 1: s.fillc[zi, 'l'] = lab
        return lab

    def comps(s, net, dyn=False, routed=False):
        """clusters of a net: list of dict(cells=[(l, y, x)], zones=[(zone, label)], pads=[...])"""
        par = {}

        def f(a):
            par.setdefault(a, a)
            while par[a] != a: par[a] = par[par[a]]; a = par[a]
            return a

        def u(a, b): par[f(a)] = f(b)
        labs = {zi: s.fill(zi, dyn) for zi in s.byz[net]}
        cells = {}
        for i in s.byp[net]:
            p = s.pads[i]; f(('p', i)); cells['p', i] = s.cells3[i]
            for zi, lab in labs.items():
                if s.zones[zi]['l'] in p['layers']:
                    c = s.cellsn[i]
                    for k in set(lab[c[:, 0], c[:, 1]].tolist()) - {0}: u(('p', i), ('z', zi, k))
                    if s.zones[zi]['l'] == 1:
                        if (zi, 'b') not in s.fillc: s.fillc[zi, 'b'] = int(np.bincount(lab.ravel())[1:].argmax()) + 1
                        u(('p', i), ('z', zi, s.fillc[zi, 'b']))
        for i, k in s.joined[net]: u(('p', i), ('p', k))
        vias = [(v['x'], v['y'], v['r'], ('v', i)) for i in s.byv[net] for v in (s.fixed[i],)]
        if routed: vias += [(t[1], t[2], t[3], ('d', i)) for i, t in enumerate(s.items[net]) if t[0] == 'v']
        for x, y, r, k in vias:
            f(k); j, i = int(round(y / G)), int(round(x / G)); cells[k] = [(l, j, i) for l in (0, 2, 3)]
            for zi, lab in labs.items():
                for q in set(lab[max(j - 2, 0):j + 3:2, max(i - 2, 0):i + 3:2].ravel().tolist()) - {0}: u(k, ('z', zi, q))
        if routed:
            at = collections.defaultdict(list)
            want = {(l, j, i) for q in s.paths[net] for l, j, i, _ in q[1]}
            for k, c in cells.items():
                for q in want.intersection(c): at[q].append(k)
            for i, t in enumerate(s.items[net]):
                if t[0] != 't': continue
                k = ('t', i); f(k); n = max(1, int(round(max(abs(t[4] - t[2]), abs(t[5] - t[3])) / G))); c = []
                for a in range(n + 1):
                    q = (t[1], int(round((t[3] + (t[5] - t[3]) * a / n) / G)), int(round((t[2] + (t[4] - t[2]) * a / n) / G))); c.append(q)
                    for o in at[q]: u(k, o)
                    at[q].append(k)
                    for zi, lab in labs.items():
                        if s.zones[zi]['l'] == t[1] and lab[q[1], q[2]]: u(k, ('z', zi, int(lab[q[1], q[2]])))
                cells[k] = c
        out = collections.defaultdict(lambda: dict(cells=[], zones=[], pads=[]))
        for a in list(par):
            o = out[f(a)]
            if a[0] == 'z': o['zones'].append(a[1:])
            else:
                o['cells'] += cells[a]
                if a[0] == 'p': o['pads'].append(a[1])
        res = [o for o in out.values() if o['pads'] or (net.startswith('AGND') and o['zones'] and o['cells'])]
        if net.startswith('AGND') and not any(o['zones'] for o in res):
            zi, lab = next(iter(labs.items())); k = int(np.bincount(lab.ravel())[1:].argmax()) + 1; j, i = np.argwhere(lab == k)[0]
            res.append(dict(cells=[(s.zones[zi]['l'], int(j), int(i))], zones=[(zi, k)], pads=[]))
        return res, labs

    def own(s, t, v):
        for k, (h, d, c) in enumerate(VKEYS): stamp_seg(s.HV[k], t[1], t[2], t[1], t[2], t[4] + d + .25 + M, v)

    def mark_cl(s, tm, c, labs, q):
        for zi, k in c['zones']:
            l = s.zones[zi]['l']
            if l == 1: tm[1] = q
            else: tm[l][labs[zi] == k] = q
        a = c['cells']; tm[a[:, 0], a[:, 1], a[:, 2]] = q

    # ---- one net ------------------------------------------------------------------------------------------------
    def route_net(s, net, K, hard=False, dyn=False, VC=9.0, keep=False):
        if not keep: s.dyn(net, -1); s.items[net] = []; s.paths[net] = []
        else: s.dyn(net, -1)
        if net.startswith('AGND'): VC = 4.                     # analogue ground: every pin goes to its pour by the shortest way
        s.hide(net, -1)
        for t in s.items[net]:
            if t[0] == 'v': s.own(t, 1)
        cl, labs = s.comps(net, dyn, routed=keep); ok = True
        tm = s.tm; tm[:] = 0; act = {}
        for q, c in enumerate(cl, 1):
            c['cells'] = np.array(c['cells'], np.int64).reshape(-1, 3); act[q] = c; s.mark_cl(tm, c, labs, q)
        for c in cl: c['light'] = s.klass(net) in LIGHT and not c['zones'] and all(is_light(s.pads[i]) for i in c['pads'])
        if not any(not c['light'] for c in cl): cl[0]['light'] = False
        for q, c in act.items():
            if c['light']: s.mark_cl(tm, c, labs, 0)
        rank = lambda q: 1e9 * act[q]['light'] + sum(1e6 * (1 + (s.zones[z[0]]['l'] == 1)) for z in act[q]['zones']) + len(act[q]['cells'])
        box = lambda c: (c['cells'][:, 2].min(), c['cells'][:, 2].max(), c['cells'][:, 1].min(), c['cells'][:, 1].max())
        for c in cl:
            q = [box(c)] + [(int(P[:, 0].min() / G), int(P[:, 0].max() / G) + 1, int(P[:, 1].min() / G), int(P[:, 1].max() / G) + 1) for zi, _ in c['zones'] for P in (s.zones[zi]['P'],)]
            c['bb'] = (min(v[0] for v in q), max(v[1] for v in q), min(v[2] for v in q), max(v[3] for v in q))
        q_ = sorted(act, key=rank); heavy = [q for q in q_ if not act[q]['light']]
        for q in heavy[:-1] + q_[len(heavy):]:                 # heavy branches first, then the thin ones onto them
            c0 = act.pop(q); src = c0['cells']; kw, kn, kv = LIGHT[s.klass(net)] if c0['light'] else RULE[s.klass(net)]
            for zi, k in c0['zones']:
                j, i = np.nonzero(labs[zi] == k); src = np.concatenate([src, np.stack([np.full(len(j[::7]), s.zones[zi]['l']), j[::7], i[::7]], 1)])
            s.gen += 1
            v = [c['bb'] for c in act.values() if not c['light']]; bb = (int(min(a[0] for a in v)), int(max(a[1] for a in v)), int(min(a[2] for a in v)), int(max(a[3] for a in v)))
            p, pops, cost = astar(src, tm, q, bb, s.S[kn], s.S[kw], s.D[kn], s.D[kw], s.SV[kv], s.HV[kv], s.DV[kv], s.lc, s.hist, s.vhist + s.vp, float(K), float(VC),
                                  1.5 if kw != kn else 0.0, hard, s.g, s.par, s.mark, s.gen, s.hk, s.hvv, DX, DY, PF, 20_000_000)
            s.pops += pops
            if not p:
                ok = False; s.fail.append((net, sorted(f"{s.pads[i]['ref']}.{s.pads[i]['num']}" for i in c0['pads'])[:3])); continue
            p = p[::-1]; s.paths[net].append(((kw, kn, kv), p)); l, j, i, _ = p[-1]; h = act[int(tm[l, j, i])]
            new = s.emit(net, p, kw, kn, kv)
            for t in new:
                if t[0] == 'v': s.own(t, 1)
            s.items[net] += new
            add = [e[:3] for e in p if e[0] != 1] + [(o, a[1], a[2]) for a, b_ in zip(p, p[1:]) if a[0] != b_[0] for o in (0, 2, 3)]
            c0['cells'] = np.concatenate([c0['cells'], np.array(add, np.int64).reshape(-1, 3)]); s.mark_cl(tm, c0, labs, int(tm[l, j, i]))
            h['cells'] = np.concatenate([h['cells'], c0['cells']]); h['zones'] = h['zones'] + c0['zones']; h['pads'] = h['pads'] + c0['pads']
            h['bb'] = tuple(f(a, b_) for f, a, b_ in zip((min, max, min, max), h['bb'], c0['bb'])); e = box(c0); h['bb'] = tuple(f(a, int(b_)) for f, a, b_ in zip((min, max, min, max), h['bb'], e))
        for t in s.items[net]:
            if t[0] == 'v': s.own(t, -1)
        s.hide(net, 1)
        s.dyn(net, 1)
        return ok

    def emit(s, net, p, kw, kn, kv):
        out = []; run = None
        for a, b in zip(p, p[1:]):
            if a[0] != b[0]:
                if run: out.append(run); run = None
                out.append(('v', round(a[2] * G, 3), round(a[1] * G, 3), VKEYS[kv][0], VKEYS[kv][1])); continue
            hw = KEYS[kn if a[3] or b[3] else kw][0]; d = (b[2] - a[2], b[1] - a[1])
            if run and run[7] == d and run[6] == hw: run = run[:4] + (round(b[2] * G, 3), round(b[1] * G, 3)) + run[6:]
            else:
                if run: out.append(run)
                run = ('t', a[0], round(a[2] * G, 3), round(a[1] * G, 3), round(b[2] * G, 3), round(b[1] * G, 3), hw, d)
        if run: out.append(run)
        return [t[:7] for t in out]

    def conflicts(s, net, inc=0.0):
        """cells of a net that lie on other nets; raises their price by inc"""
        s.dyn(net, -1); n = 0
        for (kw, kn, kv), p in s.paths[net]:
            for a, b in zip(p, p[1:] + [None]):
                if a[0] == 1: continue
                if s.D[kn if a[3] else kw][a[0], a[1], a[2]] > 0:
                    n += 1
                    if inc: s.hist[a[0], max(a[1] - 1, 0):a[1] + 2, max(a[2] - 1, 0):a[2] + 2] += inc
                if b and a[0] != b[0] and s.DV[kv][a[1], a[2]] > 0:
                    n += 1
                    if inc: s.vhist[max(a[1] - 1, 0):a[1] + 2, max(a[2] - 1, 0):a[2] + 2] += 6 * inc
        s.dyn(net, 1)
        return n


def ccells(b, net):
    """places (x, y) where a net lies on others"""
    b.dyn(net, -1); o = []
    for (kw, kn, kv), p in b.paths[net]:
        for a, c in zip(p, p[1:] + [None]):
            if a[0] != 1 and b.D[kn if a[3] else kw][a[0], a[1], a[2]] > 0: o.append((a[2] * G, a[1] * G))
            if c and a[0] != c[0] and b.DV[kv][a[1], a[2]] > 0: o += [(a[2] * G, a[1] * G)] * 6
    b.dyn(net, 1)
    return o


def rip(b, net, x, y, R):
    """take a net out: all of it, or for a net with many pins only the branches inside the window"""
    b.dyn(net, -1)
    if len(b.byp[net]) <= 10: b.paths[net] = []
    else: b.paths[net] = [q for q in b.paths[net] if not any(abs(c[2] * G - x) < R and abs(c[1] * G - y) < R for c in q[1])]
    b.items[net] = [t for (kw, kn, kv), p in b.paths[net] for t in b.emit(net, p, kw, kn, kv)]
    b.dyn(net, 1)


def repair(b, order, T, st, VC, rnd):
    """last conflicts: take the nets of a small window out, put them back in another order, keep the result if it is not worse"""
    t0 = time.time(); cc = {n: ccells(b, n) for n in b.nets}; n_ = 0; good = 0; hist, vhist = b.hist.copy(), b.vhist.copy(); tries = collections.Counter()
    while any(cc.values()) and time.time() - t0 < T:
        n_ += 1; n0 = rnd.choice([n for n in b.nets if cc[n]]); x, y = rnd.choice(cc[n0]); R = rnd.choice((1.5, 2.5, 4.0)); k = rnd.choice((2, 4, 8, 14))
        near = [n for n in b.nets if any(abs((t[1] if t[0] == 'v' else (t[2] + t[4]) / 2) - x) < R + (0 if t[0] == 'v' else abs(t[2] - t[4]) / 2) and abs((t[2] if t[0] == 'v' else (t[3] + t[5]) / 2) - y) < R + (0 if t[0] == 'v' else abs(t[3] - t[5]) / 2) for t in b.items[n])]
        core = [n for n in near if cc[n] and any(abs(a - x) < R and abs(c - y) < R for a, c in cc[n])]; rest = [n for n in near if n not in core]; rnd.shuffle(rest); ns = core + rest[:k]
        old = {n: (b.items[n], b.paths[n]) for n in ns}; c0 = sum(len(cc[n]) for n in ns)
        f = rnd.choice((0., 0., .3, 1.)); b.hist[:] = hist * f; b.vhist[:] = vhist * f
        for n in ns: rip(b, n, x, y, R)
        rnd.shuffle(ns); b.fail = []; ok = True
        for n in ns: ok &= b.route_net(n, rnd.choice((6., 15., 40.)), dyn=True, VC=VC, keep=True)
        for q in range(2):                                     # once more for those that still touch
            for n in ns:
                if ok and b.conflicts(n): rip(b, n, x, y, R); ok &= b.route_net(n, 40., dyn=True, VC=VC, keep=True)
        new = {n: ccells(b, n) for n in ns}; c1 = sum(map(len, new.values()))
        if ok and c1 <= c0:
            all_ = {n: ccells(b, n) for n in b.nets}; c0, c1 = [sum(map(len, v.values())) for v in (cc, all_)]
        if ok and c1 <= c0:
            cc = all_; good += c1 < c0
            if c1 < c0 and st: pickle.dump((dict(b.items), b.paths, hist, vhist), open(st, 'wb'))
        else:
            for n in ns: b.dyn(n, -1); b.items[n], b.paths[n] = old[n]; b.dyn(n, 1)
        if n_ % 10 == 0: print(f'repair {n_}: {good} steps kept, {sum(bool(v) for v in cc.values())} nets, {sum(map(len, cc.values()))} cells, {time.time() - t0:.0f} s {[n for n in cc if cc[n]][:8]}', flush=True)
    b.hist, b.vhist = hist, vhist
    return [n for n in order if b.conflicts(n)]


CRIT = [('CSF_*', 5), ('CSGF_*', 5), ('FB_*', 4), ('COMP_*', 4), ('XTAL_*', 4), ('VISNS_*', 3), ('AGND_*', 3), ('RT_*', 3), ('SLOPE_*', 3), ('[HL][GD][12]_*', 4),
        ('BT[12]_*', 3), ('SW[12]_*', 3), ('VCC_*', 3), ('*_K', 2), ('CS_*', 2), ('SHARE', 2), ('OV_SNS', 2), ('VREF_OV', 2), ('FE_*', 1.5), ('HGATE', 2), ('DGATE', 2)]


def polish(b, T, st, VC, rnd, size):
    """shorten the sensitive nets: take one out with some neighbours, route it first, keep the result if the weighted length falls"""
    t0 = time.time(); wt = {n: next((w for p, w in CRIT if fnmatch.fnmatchcase(n, p)), 1.) for n in b.nets}; n_ = good = 0
    span = {n: sum(max(b.pads[i][k] for i in b.byp[n]) - min(b.pads[i][k] for i in b.byp[n]) for k in 'xy') for n in b.nets}
    total = lambda: sum(wt[n] * size(n) for n in b.nets); w0 = total(); b.hist[:] = 0; b.vhist[:] = 0; crit = [n for n in b.nets if wt[n] > 1]
    while time.time() - t0 < T:
        n_ += 1; n0 = rnd.choices(crit, [wt[n] * max(.1, size(n) - .8 * span[n]) for n in crit])[0]
        t = [q for q in b.items[n0]]; q = rnd.choice(t); x, y = (q[1], q[2]) if q[0] == 'v' else ((q[2] + q[4]) / 2, (q[3] + q[5]) / 2); R = rnd.choice((1.5, 3., 5.))
        near = [n for n in b.nets if n != n0 and any(abs((t[1] if t[0] == 'v' else (t[2] + t[4]) / 2) - x) < R + (0 if t[0] == 'v' else abs(t[2] - t[4]) / 2) and abs((t[2] if t[0] == 'v' else (t[3] + t[5]) / 2) - y) < R + (0 if t[0] == 'v' else abs(t[3] - t[5]) / 2) for t in b.items[n])]
        rnd.shuffle(near); ns = near[:rnd.choice((1, 2, 4, 7))]; old = {n: (b.items[n], b.paths[n]) for n in [n0] + ns}; c0 = sum(wt[n] * size(n) for n in old)
        for n in ns: rip(b, n, x, y, R)
        b.dyn(n0, -1); b.items[n0] = []; b.paths[n0] = []; b.fail = []; ok = b.route_net(n0, 50., hard=True, dyn=True, VC=VC); rnd.shuffle(ns); ns.sort(key=lambda n: -wt[n])
        for n in ns:
            if ok: ok = b.route_net(n, 50., hard=True, dyn=True, VC=VC, keep=True)
        c1 = sum(wt[n] * size(n) for n in old)
        ok = ok and c1 < c0 - .05 and not any(b.conflicts(n) for n in old)
        if ok: ok = all(len(b.comps(n, True, routed=True)[0]) == 1 for n in b.nets if b.byz[n] or n in old)
        if ok: good += 1
        else:
            for n in old: b.dyn(n, -1); b.items[n], b.paths[n] = old[n]; b.dyn(n, 1)
        if n_ % 50 == 0:
            print(f'polish {n_}: {good} steps kept, weighted length {w0:.0f} to {total():.0f} mm, {time.time() - t0:.0f} s', flush=True)
            if st: pickle.dump((dict(b.items), b.paths, b.hist, b.vhist), open(st, 'wb'))


def join(b, VC):
    """a track may have cut a pour: join its parts again"""
    for r in range(6):
        op = [n for n in b.nets if b.byz[n] and len(b.comps(n, True, routed=True)[0]) > 1]
        print('pours in parts:', op, flush=True)
        if not op: break
        for n in op: b.fail = []; b.route_net(n, 50.0, hard=True, dyn=True, VC=VC, keep=True); print('   ', n, b.fail)


def prune(b, net):
    """cut off ends of tracks that touch nothing"""
    pads = {c for i in b.byp[net] for c in b.cells3[i]}
    fix = {(l, int(round(v['y'] / G)) + a, int(round(v['x'] / G)) + c) for i in b.byv[net] for v in (b.fixed[i],) for l in (0, 2, 3) for a in (-1, 0, 1) for c in (-1, 0, 1)}
    labs = {zi: b.fill(zi, True) for zi in b.byz[net]}; cut = 0
    vias = lambda p: {(l, a[1], a[2]) for a, c in zip(p, p[1:]) if a[0] != c[0] for l in (0, 2, 3)}
    for k in range(len(b.paths[net])):
        key, p = b.paths[net][k]; other = set()
        for m, (_, q) in enumerate(b.paths[net]):
            if m != k: other |= {c[:3] for c in q} | vias(q)
        held = lambda c: c[0] == 1 or c[:3] in pads or c[:3] in fix or c[:3] in other or any(b.zones[z]['l'] == c[0] and lab[c[1], c[2]] for z, lab in labs.items())
        n0 = len(p)
        while p and not held(p[0]): p = p[1:]
        while p and not held(p[-1]): p = p[:-1]
        cut += n0 - len(p); b.paths[net][k] = (key, p)
    if cut:
        b.dyn(net, -1); b.paths[net] = [q for q in b.paths[net] if len(q[1]) > 1]
        b.items[net] = [t for (kw, kn, kv), p in b.paths[net] for t in b.emit(net, p, kw, kn, kv)]; b.dyn(net, 1)
    return cut


def session(b, path):
    """Specctra session file with the routes. Units 0.1 um, y negative."""
    q = lambda n: '"' + n + '"'
    c = lambda v, o: str(int(round((v + o) * 10000)))
    L = ['(session b', '  (base_design b)', '  (routes', '    (resolution um 10)', '    (parser', '      (host_cad "KiCad\'s Pcbnew")', '      (host_version "10")', '    )', '    (library_out']
    for r, d in sorted({(v[0], v[1]) for v in VKEYS}):
        L += [f'      (padstack "Via[0-3]_{r * 2000:.0f}:{d * 2000:.0f}_um"'] + [f'        (shape\n          (circle {l} {r * 20000:.0f} 0 0)\n        )' for l in LN] + ['        (attach off)', '      )']
    L += ['    )', '    (network_out']
    for n in sorted(b.items):
        if not b.items[n]: continue
        L.append(f'      (net {q(n)}')
        for t in b.items[n]:
            if t[0] == 't':
                L.append(f'        (wire\n          (path {LN[t[1]]} {t[6] * 20000:.0f}\n            {c(t[2], OX)} -{c(t[3], OY)}\n            {c(t[4], OX)} -{c(t[5], OY)}\n          )\n        )')
            else:
                L.append(f'        (via "Via[0-3]_{t[3] * 2000:.0f}:{t[4] * 2000:.0f}_um" {c(t[1], OX)} -{c(t[2], OY)}\n        )')
        L.append('      )')
    L += ['    )', '  )', ')', '']
    open(path, 'w').write('\n'.join(L))


# ------------------------------------------------------------------------------------------------- revision of a routed board
TWIN = ['+V_LIDAR*', '+V_RADAR*', '+V_FAN*']
# revision B of the board: supply nets that are routed again with a high price on vias (via price, price of foreign copper), and the places
# that were set by hand: a box to clear on one layer (None: all), then tracks and vias as in Board.items.
# +V_RADAR2 stays on In2.Cu down to its connector pin, so the via between the pin rows is not needed. +V_RADAR3 makes room beside D13 for the
# two vias of +V_RADAR1 (the second one is in rk_pwr.py), +V_RADAR4 for the pins of U23
AGAIN = [('+V_LIDAR1', 60., 50.), ('+V_LIDAR2', 60., 50.), ('+V_RADAR3', 60., 4.), ('+V_RADAR4', 60., 1.5)]
HAND = [('+V_RADAR2', None, (12.8, 54.4, 13.95, 57.6), [('t', 2, 13.0, 54.0, 13.0, 56.7, .125), ('t', 2, 13.0, 56.7, 13.0, 57.0, .25), ('t', 2, 13.0, 57.0, 13.8, 57.8, .25)]),
        ('+V_RADAR1', None, (18.4, 56.9, 18.6, 57.3), [('v', 18.5, 57.0, .35, .175), ('t', 0, 18.5, 57.0, 18.5, 57.6, .25), ('t', 0, 18.5, 57.6, 18.4, 57.7, .25),
                                                       ('t', 0, 18.5, 57.2, 19.2, 57.2, .25), ('t', 2, 18.5, 56.8, 18.5, 57.0, .25), ('t', 3, 18.5, 57.0, 18.5, 57.2, .25),
                                                       ('t', 3, 18.5, 57.2, 18.3, 57.4, .25), ('t', 3, 18.4, 57.3, 18.4, 57.7, .25)]),
        ('+V_RADAR3', 0, (17.2, 57.0, 18.8, 58.9), [('t', 0, 17.2, 57.5, 18.4, 58.7, .125), ('t', 0, 18.4, 58.7, 18.6, 58.5, .125), ('t', 0, 18.6, 58.5, 18.9, 58.5, .125)]),
        ('+V_RADAR4', 0, (28.0, 54.2, 28.6, 56.3), [('t', 0, 28.1, 54.1, 28.1, 55.5, .25), ('t', 0, 28.1, 55.5, 28.4, 55.8, .25), ('t', 0, 28.4, 55.8, 28.4, 56.5, .25)])]


def load_session(path):
    """tracks and vias of a session file, as in Board.items"""
    out = collections.defaultdict(list); u = lambda v, o: round(abs(int(v)) / 10000 - o, 3)
    for n in kids(kid(kid(loads(open(path, encoding='utf-8').read()), 'routes'), 'network_out'), 'net'):
        for w in n[2:]:
            if w[0] == 'wire':
                p = kid(w, 'path'); c = [float(v) for v in p[3:]]
                out[str(n[1])].append(('t', LN.index(str(p[1])), u(c[0], OX), u(c[1], OY), u(c[2], OX), u(c[3], OY), int(p[2]) / 20000))
            else:
                d, q = str(w[1]).split('_')[1].split(':'); out[str(n[1])].append(('v', u(w[2], OX), u(w[3], OY), int(d) / 2000, int(q) / 2000))
    return out


def as_path(b, net, t):
    """one track or via as a path of its own, so that a piece of it can be cut out"""
    c = b.clr(net)
    if t[0] == 'v':
        k = VKEYS.index((t[3], t[4], c)); j, i = int(round(t[2] / G)), int(round(t[1] / G))
        return (0, 0, k), [(0, j, i, 0), (3, j, i, 0)]
    k = KEYS.index((t[6], c)); n = max(1, int(round(max(abs(t[4] - t[2]), abs(t[5] - t[3])) / G)))
    return (k, k, 0), [(t[1], int(round((t[3] + (t[5] - t[3]) * a / n) / G)), int(round((t[2] + (t[4] - t[2]) * a / n) / G)), 0) for a in range(n + 1)]


def put(b, net, paths):
    b.dyn(net, -1); b.paths[net] = paths; b.items[net] = [t for (kw, kn, kv), p in paths for t in b.emit(net, p, kw, kn, kv)]; b.dyn(net, 1)


def split(b, net):
    """routes of the search (they change layers) into one path per track and via"""
    b.paths[net] = [as_path(b, net, t) for t in b.items[net]]


def lock(b, net, v):
    """the copper of a finished net counts as fixed (v = 1), so that no other net can push it away"""
    ci = b.clr(net)
    for t in b.items[net]:
        x0, y0, x1, y1, r, ls = (t[1], t[2], t[1], t[2], t[3], (0, 2, 3)) if t[0] == 'v' else (*t[2:6], t[6], (t[1],))
        for k, (h, c) in enumerate(KEYS):
            for l in ls: stamp_seg(b.S[k, l], x0, y0, x1, y1, r + max(c, ci) + h + M, v)
        for k, (h, d, c) in enumerate(VKEYS): stamp_seg(b.SV[k], x0, y0, x1, y1, r + max(c, ci) + h + M, v)


def cut_out(b, net, grow=2):
    """take out what touches foreign pads, holes, fixed vias or keepouts; returns the places"""
    out, at = [], []; b.hide(net, -1)
    for (kw, kn, kv), p in b.paths[net]:
        if p[0][0] != p[-1][0]:
            c = p[0]
            if b.SV[kv][c[1], c[2]] > 0 or b.HV[kv][c[1], c[2]] > 0: at.append((c[2] * G, c[1] * G))
            else: out.append(((kw, kn, kv), p))
            continue
        bad = {a for a, c in enumerate(p) if b.S[kw][c[0], c[1], c[2]] > 0}
        if not bad: out.append(((kw, kn, kv), p)); continue
        at += [(p[a][2] * G, p[a][1] * G) for a in sorted(bad)[:1]]; run = []
        for a, c in enumerate(p + [None]):
            if c is None or any(a + d in bad for d in range(-grow, grow + 1)):
                if len(run) > 1: out.append(((kw, kn, kv), run))
                run = []
            else: run.append(c)
    b.hide(net, 1)
    if at: put(b, net, out)
    return at


def once(paths):
    """every step of the tracks of a net only once: a route that ran along its own old track leaves double pieces"""
    seen, out = set(), []
    for k, p in sorted(paths, key=lambda q: -KEYS[q[0][0]][0] if q[1][0][0] == q[1][-1][0] else -9):
        if p[0][0] != p[-1][0]:
            if p[0] not in seen: seen.add(p[0]); out.append((k, p))
            continue
        run = []
        for a, c in zip(p, p[1:]):
            e = frozenset((a[:3], c[:3]))
            if e in seen:
                if run: out.append((k, run))
                run = []
            else: seen.add(e); run = (run or [a]) + [c]
        if run: out.append((k, run))
    return out


def loose(b, net):
    """cut off track ends that touch nothing and vias that join fewer than two layers; returns the length in mm"""
    pads = {c for i in b.byp[net] for c in b.cells3[i]}; labs = {zi: b.fill(zi, True) for zi in b.byz[net]}; total = 0
    fix = {(l, int(round(v['y'] / G)) + a, int(round(v['x'] / G)) + c) for i in b.byv[net] for v in (b.fixed[i],) for l in (0, 2, 3) for a in (-1, 0, 1) for c in (-1, 0, 1)}
    pour = lambda c: any(b.zones[z]['l'] == c[0] and lab[c[1], c[2]] for z, lab in labs.items())
    paths = [(k, list(p)) for k, p in once(b.paths[net])]
    while True:
        use = collections.Counter(); cut = 0
        for _, p in paths:
            if p[0][0] != p[-1][0]: use.update((l, p[0][1], p[0][2]) for l in (0, 2, 3))
            else: use.update(c[:3] for c in p)
        keep = []
        for k, p in paths:
            if p[0][0] != p[-1][0]:
                at = [(l, p[0][1], p[0][2]) for l in (0, 2, 3)]
                if sum(use[c] > 1 or c in pads or pour(c) for c in at) + (net == 'GND') >= 2: keep.append((k, p))
                else: cut += 1
                continue
            held = lambda c: use[c[:3]] > 1 or c[:3] in pads or c[:3] in fix or pour(c); n = len(p)
            while p and not held(p[0]): p = p[1:]
            while p and not held(p[-1]): p = p[:-1]
            cut += n - len(p)
            if len(p) > 1: keep.append((k, p))
        paths = keep; total += cut
        if not cut: break
    if total or sum(len(p) for _, p in paths) != sum(len(p) for _, p in b.paths[net]): put(b, net, paths)
    return total * G


def twin(b, net, rip_ok):
    """second via beside every single one of a net; returns the vias without room and the nets that must give way"""
    left, give = [], []; b.dyn(net, -1); b.hide(net, -1); vias = [t for t in b.items[net] if t[0] == 'v']
    for t in vias: b.own(t, 1)
    done = []; b.hide(net, 1); b.dyn(net, 1); alone = single(b, net); b.dyn(net, -1); b.hide(net, -1)
    for t in vias:
        if t[1:3] not in alone: continue
        j, i = int(round(t[2] / G)), int(round(t[1] / G)); kv = VKEYS.index((t[3], t[4], b.clr(net)))
        used = {q[1] for q in b.items[net] if q[0] == 't' and seg_d2(t[1], t[2], *q[2:6]) < 1e-6} | {l for a in b.byp[net] if any(c[1:] == (j, i) for c in b.cells3[a]) for l in b.pads[a]['layers']} - {1}
        best = None
        for dj in range(-13, 14):
            for di in range(-13, 14):
                J, I = j + dj, i + di; d = G * math.hypot(di, dj)
                if not .74 < d < 1.31 or b.SV[kv][J, I] or b.HV[kv][J, I]: continue
                m = max(abs(di), abs(dj)); step = lambda v, a: (1 if v > 0 else -1) * min(a, abs(v))      # diagonal first, then straight
                for k in (4, 3, 2):
                    c = [(l, j + step(dj, a), i + step(di, a), 0) for a in range(m + 1) for l in used]
                    if any(b.S[k][q[:3]] for q in c): continue
                    hit = sum(b.D[k][q[:3]] > 0 for q in c) + 4 * (b.DV[kv][J, I] > 0)
                    if hit and not rip_ok: continue
                    v = hit * 3 + (4 - k) * 1.5 + d + .3 * (min(abs(di), abs(dj)) not in (0, m)) + .2 * b.vp[J, I]
                    if best is None or v < best[0]: best = (v, J, I, k, dj, di, m, hit)
        if best is None: left.append((t[1], t[2])); continue
        _, J, I, k, dj, di, m, hit = best; step = lambda v, a: (1 if v > 0 else -1) * min(a, abs(v))
        new = [((k, k, kv), [(l, j + step(dj, a), i + step(di, a), 0) for a in range(m + 1)]) for l in sorted(used)] + [((k, k, kv), [(0, J, I, 0), (3, J, I, 0)])]
        q = ('v', round(I * G, 3), round(J * G, 3), t[3], t[4]); done.append(q); b.own(q, 1); b.paths[net] += new
        b.items[net] += [e for (kw, kn, k_), p in new for e in b.emit(net, p, kw, kn, k_)]
        if hit: give.append((t[1], t[2]))
        print(f'  {net}: second via at ({q[1]:.1f}, {q[2]:.1f}) beside ({t[1]:.1f}, {t[2]:.1f}), {KEYS[k][0] * 2:.2f} mm link on {[LN[l] for l in sorted(used)]}{", other nets give way" if hit else ""}')
    for t in vias + done: b.own(t, -1)
    b.hide(net, 1); b.dyn(net, 1); split(b, net)
    return left, give


def single(b, net):
    """vias that carry the current of an output alone: without one of them the switch is cut off from the connector"""
    out = []; whole = b.items[net], b.paths[net]
    for t in [t for t in whole[0] if t[0] == 'v']:
        put(b, net, [p for p in whole[1] if p[1][0][0] == p[1][-1][0] or (p[1][0][2], p[1][0][1]) != (int(round(t[1] / G)), int(round(t[2] / G)))])
        if not any({b.pads[i]['ref'][0] for i in c['pads']} >= {'U', 'J'} for c in b.comps(net, True, routed=True)[0]): out.append(t[1:3])
        b.dyn(net, -1); b.items[net], b.paths[net] = whole; b.dyn(net, 1)
    return out


def give_way(b, net):
    """cut the pieces of a net out that lie on another one"""
    b.dyn(net, -1); out = []; n = 0
    for (kw, kn, kv), p in b.paths[net]:
        if p[0][0] != p[-1][0]:
            if b.DV[kv][p[0][1], p[0][2]] > 0: n += 1
            else: out.append(((kw, kn, kv), p))
            continue
        run = []
        for a, c in enumerate(p + [None]):
            if c is None or any(0 <= a + d < len(p) and b.D[kw][p[a + d][:3]] > 0 for d in range(-2, 3)):
                if len(run) > 1: out.append(((kw, kn, kv), run))
                n += c is not None; run = []
            else: run.append(c)
    b.dyn(net, 1)
    if n: put(b, net, out)
    return n


def close(b, todo, VC):
    """route the open nets with all others fixed; where that fails, neighbours give way and are closed after it"""
    key = lambda n: (not any(fnmatch.fnmatchcase(n, p) for p in TWIN), n == 'GND', sum(max(b.pads[i][k] for i in b.byp[n]) - min(b.pads[i][k] for i in b.byp[n]) for k in 'xy'))
    todo = sorted(todo, key=key); tries = collections.Counter(); moved = set()
    while todo and sum(tries.values()) < 400:
        n = todo.pop(0); tries[n] += 1; b.fail = []; old = (b.items[n], b.paths[n])
        if b.route_net(n, 50., hard=True, dyn=True, VC=VC, keep=True):
            split(b, n); c = loose(b, n); print(f'  {n}: closed' + (f', {c:.1f} mm of loose track cut' if c > .15 else '')); continue
        b.dyn(n, -1); b.items[n], b.paths[n] = old; b.dyn(n, 1); b.fail = []
        if not b.route_net(n, 4., dyn=True, VC=VC, keep=True): print(f'  {n}: NO PATH {b.fail}'); continue
        b.conflicts(n, 1. + .5 * tries[n]); split(b, n)
        ns = [m for m in b.nets if m != n and give_way(b, m)]; moved |= set(ns); c = loose(b, n)
        print(f'  {n}: closed, gives way: {ns}'); todo = [m for m in ns if m not in todo] + todo
    if todo: print('  STILL OPEN:', todo)
    return moved


def clear(b, net, layer, x0, y0, x1, y1):
    """take the tracks and vias of a net out of a box"""
    out = []; inside = lambda c: x0 - .01 < c[2] * G < x1 + .01 and y0 - .01 < c[1] * G < y1 + .01
    for k, p in b.paths[net]:
        if p[0][0] != p[-1][0]:
            if not inside(p[0]) or layer is not None: out.append((k, p))
            continue
        run = []
        for c in p + [None]:
            if c is None or (inside(c) and layer in (None, c[0])):
                if len(run) > 1: out.append((k, run))
                run = []
            else: run.append(c)
    put(b, net, out)


def settle(b, T, VC, rnd):
    """last conflicts of a revision: free a small window around one, put the nets back in another order, keep the result if it is not worse"""
    t0 = time.time(); pairs = {n for n in b.nets if any(fnmatch.fnmatchcase(n, p) for p in TWIN)}; n_ = 0
    ends = lambda t: (t[1], t[2], t[1], t[2]) if t[0] == 'v' else t[2:6]
    near = lambda t, x, y, R: (lambda e: min(e[0], e[2]) < x + R and max(e[0], e[2]) > x - R and min(e[1], e[3]) < y + R and max(e[1], e[3]) > y - R)(ends(t))
    free = lambda n, x, y, R: clear(b, n, None, x - R, y - R, x + R, y + R)
    b.hist[:] = 0; b.vhist[:] = 0; cc = {n: ccells(b, n) for n in b.nets}
    while any(cc.values()) and time.time() - t0 < T:
        n_ += 1; n0 = rnd.choice([n for n in b.nets if cc[n]]); x, y = rnd.choice(cc[n0]); R = rnd.choice((1.5, 2.5, 4.0, 6.0, 9.0)); k = rnd.choice((0, 0, 1, 2, 4)); whole = rnd.random() < .35
        x += rnd.uniform(-R / 2, R / 2); y += rnd.uniform(-R / 2, R / 2)
        ns = [n for n in b.nets if n not in pairs and not (b.byz[n] and n != 'GND') and any(near(t, x, y, R) for t in b.items[n])]
        core = [n for n in ns if any(abs(a - x) < R and abs(c - y) < R for a, c in cc[n])]; rest = [n for n in ns if n not in core and n != 'GND']; rnd.shuffle(rest); ns = core + rest[:k]
        if not ns: continue
        old = {n: (b.items[n], b.paths[n]) for n in ns}; was = sum(len(ccells(b, n)) for n in ns)
        for n in ns: free(n, x, y, 200. if whole and n in core and len(b.byp[n]) < 7 else R)
        rnd.shuffle(ns); ns.sort(key=lambda n: n == 'GND'); b.fail = []; ok = True; K = rnd.choice((4., 10., 25.))
        for q in range(3):
            for n in ns:
                if not ok or (q and not b.conflicts(n)): continue
                if q: free(n, x, y, R)
                if not b.route_net(n, 50., hard=True, dyn=True, VC=VC, keep=True): b.fail = []; ok &= b.route_net(n, K, dyn=True, VC=VC, keep=True)
                split(b, n)
        if ok:
            new = {n: ccells(b, n) for n in ns}; ok = sum(map(len, new.values())) <= was
        if ok: cc = {n: ccells(b, n) for n in b.nets if cc[n] or new.get(n)}; cc = {n: cc.get(n, []) for n in b.nets}
        else:
            for n in ns: b.dyn(n, -1); b.items[n], b.paths[n] = old[n]; b.dyn(n, 1)
        if n_ % 20 == 0: print(f'  settle {n_}: {sum(bool(v) for v in cc.values())} nets, {sum(map(len, cc.values()))} cells, {time.time() - t0:.0f} s', [n for n in cc if cc[n]][:9], flush=True)
    return [n for n in b.nets if b.conflicts(n)]


def revise(b, old, out, redo, VC, T, st=''):
    items = load_session(old); b.pops = 0; b.fail = []; b.paths = {n: [] for n in set(b.nets) | set(items)}
    gone = [n for n in items if n not in b.nets]
    if gone: print('nets of the old session that are gone:', gone)
    for n in b.nets: put(b, n, [as_path(b, n, t) for t in items.get(n, []) if n not in redo])
    changed = set()
    for n in b.nets:
        at = cut_out(b, n)
        if at: changed.add(n); print(f'{n}: cut at', sorted({(round(x, 1), round(y, 1)) for x, y in at})[:8])

    opened = [n for n in b.nets if len(b.comps(n, True, routed=True)[0]) > 1]
    print('open after the cut:', opened); close(b, opened, VC)
    for n in changed - set(opened):
        c = loose(b, n)
        if c: print(f'  {n}: {c:.1f} mm of loose track cut')
    if st: pickle.dump((dict(b.items), b.paths, b.hist, b.vhist), open(st, 'wb'))
    second(b, VC, T, st, items); session(b, out)


def shorter(b, old, T, VC, rnd):
    """take one of the changed small signals out with some of its changed neighbours, route them again, keep the result if it is shorter in sum"""
    size = lambda it: sum(math.hypot(t[4] - t[2], t[5] - t[3]) if t[0] == 't' else 1.5 for t in it)
    nets = [n for n in b.nets if set(b.items[n]) != set(old.get(n, [])) and not b.byz[n] and not any(fnmatch.fnmatchcase(n, p) for p in TWIN)]
    want = {n: size(old.get(n, [])) for n in nets}; t0 = time.time(); w0 = sum(size(b.items[n]) for n in nets); k = 0
    mid = lambda t: (t[1], t[2], 0, 0) if t[0] == 'v' else ((t[2] + t[4]) / 2, (t[3] + t[5]) / 2, abs(t[2] - t[4]) / 2, abs(t[3] - t[5]) / 2)
    while nets and time.time() - t0 < T:
        n0 = rnd.choices(nets, [max(.2, size(b.items[n]) - 1.05 * want[n]) for n in nets])[0]; x, y, _, _ = mid(rnd.choice(b.items[n0])); r = rnd.choice((1.5, 3., 5., 8.))
        near = [n for n in nets if n != n0 and any(abs(u - x) < r + p and abs(v - y) < r + q for u, v, p, q in map(mid, b.items[n]))]
        rnd.shuffle(near); near = near[:rnd.choice((0, 1, 2, 4))]; keep = {n: (b.items[n], b.paths[n]) for n in [n0] + near}
        for n in near: rip(b, n, x, y, r)
        put(b, n0, []); b.fail = []; ok = b.route_net(n0, 50., hard=True, dyn=True, VC=9.); rnd.shuffle(near)
        for n in near: ok = ok and b.route_net(n, 50., hard=True, dyn=True, VC=9., keep=True)
        if ok:
            for n in keep: split(b, n)
        ok = ok and sum(size(b.items[n]) for n in keep) < sum(size(i) for i, _ in keep.values()) - .3 and not any(b.conflicts(n) for n in keep)
        if ok and all(len(b.comps(n, True, routed=True)[0]) == 1 for n in b.nets if b.byz[n] or n in keep): k += 1
        else:
            for n in keep: b.dyn(n, -1); b.items[n], b.paths[n] = keep[n]; b.dyn(n, 1)
    print(f'shorter: {len(nets)} changed signals, {k} steps kept, length plus 1.5 mm per via {w0:.0f} to {sum(size(b.items[n]) for n in nets):.0f} mm, {sum(want.values()):.0f} mm before the revision')


def second(b, VC, T, st, old):
    """few vias in the supply nets of the sensors, a second one beside each that is left, then the small signals make room"""
    pairs = [n for n in b.nets if any(fnmatch.fnmatchcase(n, p) for p in TWIN)]
    b.hist[:] = 0; b.vhist[:] = 0
    for n, vc, K in AGAIN:
        put(b, n, []); b.route_net(n, K, dyn=True, VC=vc); split(b, n); loose(b, n)
        print(f'  {n} again: {sum(t[0] == "v" for t in b.items[n])} vias')
    for n, l, box, new in HAND:
        clear(b, n, l, *box); put(b, n, b.paths[n] + [as_path(b, n, t) for t in new]); loose(b, n)
        if len(b.comps(n, True, routed=True)[0]) > 1: print('  hand route leaves a gap:', n)
    for n in pairs:
        left, _ = twin(b, n, False)
        if left: left, _ = twin(b, n, True)
        if left: print('  NO ROOM for a second via:', n, left)
    rnd = random.Random(1)
    for q in range(4):
        for n in pairs: lock(b, n, 1)
        print('settle:', settle(b, T / 4, VC, rnd) or 'no net touches another one')
        for n in pairs: lock(b, n, -1)
        op = [n for n in b.nets if len(b.comps(n, True, routed=True)[0]) > 1]
        if st: pickle.dump((dict(b.items), b.paths, b.hist, b.vhist), open(st, 'wb'))
        if not op: shorter(b, old, T / 2, VC, rnd); break
        print('open:', op); close(b, op, VC)
    for n in b.nets:
        if set(b.items[n]) != set(old.get(n, [])): split(b, n); loose(b, n)
    for n in pairs:
        q = single(b, n)
        if q: print('SINGLE VIA:', n, q)
    for n in b.nets:
        c, _ = b.comps(n, True, routed=True)
        if len(c) > 1: print('OPEN:', n, [sorted({f"{b.pads[i]['ref']}.{b.pads[i]['num']}" for i in q['pads']})[:4] for q in c])
        if b.conflicts(n): print('CONFLICT:', n, ccells(b, n)[:3])


def main():
    arg = lambda n, d: type(d)(sys.argv[sys.argv.index(n) + 1]) if n in sys.argv else d
    t0 = time.time(); b = Board(sys.argv[1]); T = 60 * arg('--minutes', 8.0 if '--revise' in sys.argv else 60.0); b.pops = 0; b.fail = []
    print(f'{len(b.nets)} nets, {len(b.pads)} pads, {len(b.fixed)} fixed vias, read in {time.time() - t0:.1f} s', flush=True)
    if '--revise' in sys.argv: return revise(b, arg('--revise', ''), sys.argv[2], arg('--redo', '').split(','), arg('--via', 13.0), T, arg('--state', ''))
    span = lambda n: sum(max(b.pads[i][k] for i in b.byp[n]) - min(b.pads[i][k] for i in b.byp[n]) for k in 'xy')
    order = sorted(b.nets, key=lambda n: (n == 'GND', span(n)))
    st = arg('--state', '')
    rnd = random.Random(1)
    K, bad, todo, r0 = arg('--k', .6), None, order, arg('--from', 1)
    if '--resume' in sys.argv:
        it, pa, b.hist, b.vhist = pickle.load(open(st, 'rb')); b.paths = pa
        for n in it: b.items[n] = it[n]; b.dyn(n, 1)
        cf = {n: b.conflicts(n) for n in b.nets}; todo = [n for n in order if cf[n]]
        old = []                                               # nets that touch a part that was moved since
        for n in b.nets:
            b.hide(n, -1)
            if n in arg('--redo', '').split(',') or any(c[0] == e[0] != 1 and b.S[kn if q[3] else kw][q[0], q[1], q[2]] > 0 for (kw, kn, kv), p in b.paths[n] for c, e in zip(p, p[1:]) for q in (c, e)) \
                    or any(c[0] != e[0] and b.SV[kv][c[1], c[2]] > 0 for (kw, kn, kv), p in b.paths[n] for c, e in zip(p, p[1:])) or len(b.comps(n, routed=True)[0]) > 1: old.append(n)
            b.hide(n, 1)
        print('taken up again,', len(todo), 'nets in conflict, moved parts:', old, flush=True)
        for n in old: b.route_net(n, 9.0, dyn=True, VC=arg('--via', 13.0))
        todo = todo or old
    for r in range(r0, 400):
        b.fail = []; b.pops = 0; t1 = time.time()
        if r > 12: rnd.shuffle(todo)
        for n in todo: b.route_net(n, K, dyn=r > 8, VC=arg('--via', 13.0))
        cf = {n: b.conflicts(n, arg('--inc', .1) if r < 12 else arg('--inc2', .3)) for n in b.nets}; bad = [n for n in order if cf[n]]
        nv = sum(t[0] == 'v' for i in b.items.values() for t in i)
        print(f'round {r}: K {K:.1f}, {len(todo)} routed, {len(bad)} nets in conflict, {sum(cf.values())} cells, {nv} vias, {b.pops / 1e6:.1f} M steps, {time.time() - t1:.0f} s, no path {b.fail[:4]} {bad[:6] if len(bad) < 12 else ""}', flush=True)
        if st: pickle.dump((dict(b.items), b.paths, b.hist, b.vhist), open(st, 'wb'))
        if not bad and r > 9: break
        if r > 9 and r >= arg('--rounds', 60): break
        if time.time() - t0 > T: break
        K = min(K * arg('--grow', 1.2), arg('--kmax', 9.0)); todo = [n for n in order if cf[n] or n in {f[0] for f in b.fail}] if r > 2 else list(order)
        if r % 9 == 0: todo = [n for n in order if n in todo or b.byz[n]]
    if bad: bad = repair(b, order, T - (time.time() - t0), st, arg('--via', 13.0), rnd)
    if bad and '--force' not in sys.argv:
        raise SystemExit(f'not finished, {len(bad)} nets in conflict: {bad}')
    # shorten: every net once more alone, the others are fixed now
    b.hist[:] = 0; b.vhist[:] = 0
    size = lambda n: sum(math.hypot(t[4] - t[2], t[5] - t[3]) if t[0] == 't' else (.4 if n.startswith('AGND') else 1.5) + .3 * b.vp[int(round(t[2] / G)), int(round(t[1] / G))] for t in b.items[n])
    for r in range(arg('--shorten', 0 if '--polish' in sys.argv else 3)):
        l0 = sum(map(size, b.nets)); t1 = time.time(); k = 0
        for n in order:
            if b.conflicts(n): continue
            old, pa, l = b.items[n], b.paths[n], size(n); b.fail = []
            ok = b.route_net(n, 50.0, hard=True, dyn=True, VC=arg('--via', 13.0))
            if not ok or (size(n) > l + 1e-6 and not (b.byz[n] and len(b.comps(n, True, routed=True)[0]) == 1)):
                b.dyn(n, -1); b.items[n], b.paths[n] = old, pa; b.dyn(n, 1)
            else: k += 1
        print(f'shorten {r + 1}: {k} nets changed, length plus 1.5 mm per via {l0:.0f} to {sum(map(size, b.nets)):.0f} mm, {time.time() - t1:.0f} s', flush=True)
        if st: pickle.dump((dict(b.items), b.paths, b.hist, b.vhist), open(st, 'wb'))
    join(b, arg('--via', 13.0))
    if '--polish' in sys.argv: polish(b, 60 * arg('--polish', 10.0), st, arg('--via', 13.0), rnd, size)
    join(b, arg('--via', 13.0))
    for n in b.nets:
        c = prune(b, n)
        if c: print(f'cut {c * G:.1f} mm of loose track of {n}')
        c, _ = b.comps(n, True, routed=True)
        if len(c) > 1: print('open:', n, [sorted({f"{b.pads[i]['ref']}.{b.pads[i]['num']}" for i in q['pads']})[:4] for q in c])
        if b.conflicts(n): print('conflict:', n)
    if st: pickle.dump((dict(b.items), b.paths, b.hist, b.vhist), open(st, 'wb'))
    session(b, sys.argv[2])


if __name__ == '__main__':
    main()
