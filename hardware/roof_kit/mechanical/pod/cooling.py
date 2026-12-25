"""Cooling estimate for the compact pod: air path, fin heat transfer, spreading, body and dome heat balance.

Run: /opt/avkit/venv/bin/python cooling.py            (110 seconds, writes cooling.json next to this file)
     /opt/avkit/venv/bin/python cooling.py --check    (finer grid, and the old finned lid against analysis/thermal.py)

Geometry is read from pod.py (solids are cut in slices). Formulas for air, fan curve, fin friction and fin heat
transfer are the ones of ../../analysis/thermal.py. That file runs a full study on import, so they are repeated here.
The air model is a flow network in two layers seen from above: the fin layer (lid top to fin tips) and the layer
between the fin tips and the dome. It is not a CFD result.
"""
import json
import math
import os
import sys
import time
from pathlib import Path

os.environ.setdefault('OMP_NUM_THREADS', '1')
import numpy as np
import shapely
from scipy.interpolate import PchipInterpolator
from scipy.optimize import brentq
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.dont_write_bytecode = True
import cadquery as cq
import pod as D
import params as P
from util import bx, fuse

SPEC = P.SPEC
VARS = ('T4000', 'T5000')
LIM = {v: SPEC['compute'][v]['ttp_max_c'] for v in VARS}
QMOD = {v: SPEC['compute'][v]['power_max_w'] for v in VARS}
SIGMA = 5.670374e-8

# ------------------------------------------------------------------ assumptions
# Source marks: C = from CAD or spec, E = search excerpt collected for this project, G = general knowledge, A = judgement.
A = dict(
    fan_q=2.32 / 60, fan_p=210.0,                    # E  Sanyo Denki 9WPA0824P4G001, 25 mm deep, one fan, free flow m3/s and shut-off pressure Pa; its 8.6 W leaves with the exhaust
    fan2_q=96.8 * 4.71947e-4, fan2_p=1.148 * 249.089,                   # E  Delta PFB0824UHEP6, 38 mm deep
    fan_volt=SPEC['power']['main_bus']['v'] / 24.0,
    fan_system=0.90,                                 # A  pressure lost because grille and wall stand close to the rotor
    k_louvre=2.4,                                    # G  sharp slots, on the free area (2.9 for a thin plate, about 2 for a deep slot)
    k_grille=2.0,                                    # G  1.6 for a slotted wall behind a duct with the same open share, more for swirl; on the slots that lie in front of the rotor rings, the gap is 1 mm
    k_bay=3.0,                                       # A  the opening is above the lid only, 55 % of the fan face is below it: turn down through 15 mm, on the area of the opening
    k_slot=1.8,                                      # G  intake slot under the dome edge with mesh, on the free area
    k_path=10.0,                                     # A  velocity heads lost per metre in the open air space
    k_turn=0.8, k_tip=1.5,                           # A  change of level in open space, and into or out of the fin tips
    tip_mix=0.04,                                    # A  turbulent exchange at the fin tips, as a share of the air speed above them
    k_al=200.0,                                      # G  W/mK, 6063-T5, the material named in pod.py
    tim=0.30, tim_gel=0.80,                          # E  C cm2/W, phase change pad (thermal.py) or 0.6 mm gel at 7.5 W/mK
    h_in=8.0,                                        # A  W/m2K, natural convection and radiation inside the sealed space
    h_plate=15.0,                                    # A  W/m2K, lid plate outside the fin field
    h_dome_in=12.0,                                  # A  W/m2K, inside of the dome with fans running
    h_side=(10.0, 40.0), h_floor=(6.0, 25.0),        # G  W/m2K, painted or anodised body, standing and at 100 km/h
    h_dome=(8.0, 40.0),                              # A  as in thermal.py, convection only
    roof_c=10.0,                                     # A  K, the car roof under the pod is this much above ambient when standing in the sun
    g_joint=10.0,                                    # A  W/K, body to lid edge through the bolted joint (thermal.py uses 5 for its box)
    phi=0.5,                                         # A  share of the board heat that reaches floor and walls through gap pads
    radar_own=(0.3, 0.6),                            # A  share of radar heat that leaves through the radar face, standing and driving
    lidar_down=0.5,                                  # A  share of lidar heat that goes down into its mount and from there into the lid
    solar=1000.0, a_new=0.30, a_aged=0.60,           # C and E  W/m2, white dome new and aged
    a_body=0.4, side_sun=150.0,                      # A  body sides: absorptance and mean irradiance, W/m2
    intake_k=2.0,                                    # A  K, warm air layer above the car roof when standing
    recirc=0.10,                                     # A  share of outlet air drawn in again when standing (thermal.py 0.05, the pod is shorter)
    still_h=(4.0, 5.0, 8.0, 15.0, 9.0),              # G  W/m2K with fans stopped: fins, plate, inside of the dome, body sides, floor; painted or anodised surfaces
    cp_side=-0.15, cp_corner=0.10, cp_front=0.50,    # A  wind pressure at side, corner and front openings minus the rear grille; the side value can lie between -0.5 and +0.1
    k_rotor=6.0, a_rotor=0.0035,                     # A  stopped rotor, as in thermal.py
    g_bay=0.39,                                      # A  W/K, exhaust air to the fan bay walls below the lid: 195 cm2 at 20 W/m2K
    patm=101325.0,                                   #    air pressure, for the altitude case
    nu='rect',                                       # G  Nusselt number: 'rect' for channels of the real shape, 'plates' for wide parallel plates as in thermal.py
    h_scale=1.0,                                     #    factor on the fin heat transfer, for the uncertainty run
    lip=0.80,                                        # A  share of the slot that stays open behind mesh and posts
)
CURVE = PchipInterpolator([0, .2, .4, .6, .8, 1.0], [1, .80, .63, .50, .30, 0.0])      # A  axial fan curve with a stall dip, as in thermal.py


def air(t):
    k = t + 273.15
    return A['patm'] / (287.05 * k), 1.458e-6 * k ** 1.5 / (k + 110.4), 0.0263 * (k / 300) ** 0.86, 1007.0


# ------------------------------------------------------------------ geometry from pod.py
DX = 8.0                                             # mm, cell size


def cut(shape, axis, v):
    """Slice of a solid as a shapely polygon and its exact area."""
    d, o = [0, 0, 0], [0, 0, 75]
    d[axis], o[axis] = 1, v
    ax = [a for a in range(3) if a != axis]
    ring = lambda w: [tuple(p.toTuple()[a] for a in ax) for p in w.positions([i / 240 for i in range(240)])]
    r, area = [], 0.0
    for s in shape.vals():
        for q in cq.Face.makePlane(700, 700, tuple(o), tuple(d)).intersect(s).Faces():
            r.append(shapely.Polygon(ring(q.outerWire()), [ring(w) for w in q.innerWires()]).buffer(0))
            area += q.Area()
    return shapely.unary_union(r), area


def read_geometry():
    f, g = D.FINS, {}
    lid, fins = D.lid()
    body, dome_in = D.body(), D.dome_solid(3.0).intersect(bx(-300, 300, -300, 300, 0, D.NECK_Z - 6))
    n = 0
    while f['y0'] + n * f['p'] <= f['y1']:
        n += 1
    full = n * f['t'] * (f['x1'] - f['x0']) * (f['z1'] - D.ZL + .2)
    g['fins'] = dict(count=n, height=f['z1'] - D.ZL, t=f['t'], pitch=f['p'], x=(f['x0'], f['x1']), y=(f['y0'] - f['t'] / 2, f['y0'] + (n - 1) * f['p'] + f['t'] / 2),
                     cut_away_share=1 - fins.val().Volume() / full)
    # free areas, cm2
    fr = 142 * 28 - cut(D.louvre(1), 1, 197.0)[1]
    g['louvre_free_cm2_each'] = fr / 100
    gr = cut(D.rear_grille(), 0, -207.5)[0]
    ring = shapely.union_all([shapely.Point(sy * 41, 75).buffer(38, 64).difference(shapely.Point(sy * 41, 75).buffer(15, 64)) for sy in (1, -1)])      # rotor rings of the two fans
    g['grille_free_total_cm2'] = (162 * 82 - gr.area) / 100
    g['grille_free_cm2'] = ring.difference(gr).area / 100            # only these slots carry air, the fan stands 1 mm in front of them
    space = max((q for q in shapely.get_parts(D.outline(0).difference(cut(body, 2, 68.0)[0]))), key=lambda q: q.area)      # sealed space
    g['wet_m2'] = space.area / 1e6 + space.exterior.length * (D.ZS - D.Z0 - D.WALL) / 1e6                                   # floor and walls
    sens = sum(sorted(P.SENS[q]['size'])[-1] * sorted(P.SENS[q]['size'])[-2] for q in D.RAD) + len(D.CAM) * 32 ** 2
    g['side_open_m2'] = (.6 * sens + 162 * 82) / 1e6                 # radar faces and camera windows pass 40 % of the heat of bare wall (gap around the sensors, A), the grille none
    wall = cut(body, 0, -162.0)[0].intersection(shapely.box(-83, D.ZL, 83, D.ZR)).area
    g['fan_bay_front_wall_closed_share'] = wall / (166 * (D.ZR - D.ZL))
    g['fan_front_gap_mm'] = (D.XR - 4) - (-165)
    g['mass_kg'] = {'lid and fins': (lid.val().Volume() + fins.val().Volume()) * P.MAT['6063'] * 1e-9, 'body': body.val().Volume() * P.MAT['6061'] * 1e-9}
    # open height of both layers on the grid
    solid = fuse([D.pocket(q, D.WALL) for q in D.RAD] + [D.cam_hole(q, grow=3) for q in D.CAM] + [D.fan_bay(D.WALL)])
    ant = [shapely.box(u['pos'][0] - u['size'][0] / 2, -u['size'][1] / 2, u['pos'][0] + u['size'][0] / 2, u['size'][1] / 2) for u in D._ant]
    ant_z = (D._ant[0]['pos'][2] - D._ant[0]['size'][2] / 2, D._ant[0]['pos'][2] + D._ant[0]['size'][2] / 2)
    nx, ny = int(round(416 / DX)), int(round(400 / DX))
    x, y = (np.arange(nx) + .5) * DX - nx * DX / 2, (np.arange(ny) + .5) * DX - ny * DX / 2
    sub = np.array([-DX / 4, DX / 4])
    XX, YY = np.meshgrid((x[:, None] + sub).ravel(), (y[:, None] + sub).ravel(), indexing='ij')
    ras = lambda p: shapely.contains_xy(p, XX, YY).reshape(nx, 2, ny, 2).mean((1, 3))
    shell = shapely.Polygon(D.outline(D.WALL))
    out = {'F': [], 'T': []}
    for k, z, dz in [('F', D.ZL + 3 + 6 * i, 6.0) for i in range(6)] + [('T', 118.4, 6.8)] + [('T', 123.8 + 4 * i, 4.0) for i in range(7)]:
        p = shell if z < D.ZR + .8 else cut(dome_in, 2, z)[0]
        if z < 126:
            p = p.difference(cut(solid, 2, z)[0])
        if ant_z[0] < z < ant_z[1]:
            p = p.difference(shapely.union_all(ant))
        out[k].append(ras(p) * dz)
    g['HF'], g['HT'] = sum(out['F']) / 1e3, sum(out['T']) / 1e3
    g['HF'][g['HF'] < .009] = 0
    g['HT'][g['HT'] < .004] = 0
    for h in (g['HF'], g['HT']):
        h[x < -160, :] = 0                           # fan bay
    g['lid'] = ras(cut(lid, 2, D.ZL - 1)[0]) > .5
    g['lid_area_m2'] = cut(lid, 2, D.ZL - 1)[1] / 1e6
    ol = D.outline(0)
    g['top_area_m2'], g['perimeter_m'] = ol.area / 1e6, ol.length / 1e3
    g['x'], g['y'] = x / 1e3, y / 1e3
    XC, YC = np.meshgrid(x, y, indexing='ij')
    g['edge_mm'] = shapely.distance(ol.exterior, shapely.points(XC, YC))
    g['module'] = P.c2k(*P.MODULE_C)
    g['ped'] = dict(lx=98.0, ly=84.0, h=D.ZS - P.TTP_Z - .6)
    fy = g['fins']['y']
    g['fin_mask'] = (XC > f['x0']) & (XC < f['x1']) & (YC > fy[0]) & (YC < fy[1])
    g['XC'], g['YC'] = XC / 1e3, YC / 1e3
    return g


# ------------------------------------------------------------------ design variants
AS_DRAWN = dict(opening=False, cover=False, louvre=1.0, slot=0.0, slot_zone='front', fin_h=None, pitch=None, base=D.ZL - D.ZS, fan='fan', spread=1.0, grille=1.0, tim='tim', foul=1.0, mast=0.0, posts=False)


class Pod:
    """Flow network and heat balance of one variant."""

    def __init__(s, g, **kw):
        s.g, s.o = g, {**AS_DRAWN, **kw}
        s.t, s.p = g['fins']['t'] / 1e3, (s.o['pitch'] or g['fins']['pitch']) / 1e3
        s.H = (s.o['fin_h'] or g['fins']['height']) / 1e3
        s.b = s.p - s.t
        s.Dh = 2 * s.b * s.H / (s.b + s.H)
        s.sig = s.b / s.p
        s.L = (g['fins']['x'][1] - g['fins']['x'][0]) / 1e3
        s.HF, s.HT = g['HF'].copy(), g['HT'].copy()
        dh = s.H - g['fins']['height'] / 1e3         # taller fins take their height from the layer above
        s.HF = np.where(s.HF > 0, s.HF + dh, 0)
        s.HT = np.where(s.HT > 0, np.maximum(s.HT - dh, .004), 0)
        lift = (s.o['base'] - (D.ZL - D.ZS)) + (2.0 if s.o['cover'] else 0)          # thicker lid grows upward; 1 mm gap and 1 mm cover sheet
        s.HT = np.where(s.HT > 0, np.maximum(s.HT - lift / 1e3, .004), 0)
        if s.o['slot']:
            s.HT = np.where(s.HT > 0, s.HT + s.o['slot'] / 1e3, 0)              # the dome moves up by the slot height
        if s.o['mast']:                              # solid lidar mast of this radius standing on the lid
            for h in (s.HF, s.HT):
                h[np.hypot(g['XC'], g['YC']) < s.o['mast'] / 1e3] = 0
        if s.o['posts']:                             # four 12 mm lidar posts from strength.py, turned so that two stand in line: two strips of 16 mm carry no air
            s.HF[(np.abs(np.abs(g['XC']) - .028) < .005) & (np.abs(np.abs(g['YC']) - .032) < .0051)] = 0
        s.build()

    def build(s):
        g, d = s.g, DX / 1e3
        nx, ny = s.HF.shape
        idF, idT = -np.ones((nx, ny), int), -np.ones((nx, ny), int)
        idF[s.HF > 0] = np.arange((s.HF > 0).sum())
        nF = (s.HF > 0).sum()
        idT[s.HT > 0] = nF + np.arange((s.HT > 0).sum())
        s.idF, s.idT, s.n = idF, idT, nF + (s.HT > 0).sum()
        x, y = g['x'], g['y']
        s.cx = np.zeros(s.n)
        for ids in (idF, idT):
            s.cx[ids[ids >= 0]] = g['XC'][ids >= 0]
        fin = g['fin_mask'] & (idF >= 0)
        s.fin = fin
        fy = [v / 1e3 for v in g['fins']['y']]
        coll = (g['XC'] <= g['fins']['x'][0] / 1e3) & (g['YC'] > fy[0]) & (g['YC'] < fy[1])         # space between fins and fan bay
        s.under = fin | coll
        lk = []                                      # i, j, kind, area, length, extra K    kinds: 0 open, 1 fin channel, 2 fin tips
        for ids, H, lay in ((idF, s.HF, 'F'), (idT, s.HT, 'T')):
            for i in range(nx):
                for j in range(ny):
                    a = ids[i, j]
                    if a < 0:
                        continue
                    for ii, jj in ((i + 1, j), (i, j + 1)):
                        if ii >= nx or jj >= ny or ids[ii, jj] < 0:
                            continue
                        f0, f1 = fin[i, j], fin[ii, jj]
                        area = d * min(H[i, j], H[ii, jj])
                        if lay == 'F' and jj > j and (f0 or f1):
                            continue                 # fins are walls across y
                        if s.o['cover'] and lay == 'F' and coll[i, j] != coll[ii, jj] and not (f0 or f1):
                            continue                 # side sheets between fin field and fan bay
                        if lay == 'F' and f0 and f1:
                            lk.append((a, ids[ii, jj], 1, area * s.sig, d, 0))
                        elif lay == 'F' and (f0 or f1):
                            lk.append((a, ids[ii, jj], 1, area * s.sig, d, .42 * (1 - s.sig ** 2) + (1 - s.sig) ** 2))
                        else:
                            lk.append((a, ids[ii, jj], 0, area, d, 0))
        for i in range(nx):
            for j in range(ny):
                a, b = idF[i, j], idT[i, j]
                if a < 0 or b < 0 or (s.o['cover'] and (fin[i, j] or coll[i, j])):
                    continue
                lk.append((a, b, 2, d * d * s.sig, s.H / 2, A['k_tip']) if fin[i, j] else (a, b, 0, d * d, 0, A['k_turn']))
        # boundary: -1 outside air, -2 fan bay. cp is the wind pressure of the opening against the rear grille
        lou = [idF[i, j] for j in range(ny) if abs(y[j]) > .185 for i in range(nx) if -.073 < x[i] < .069 and idF[i, j] >= 0
               and ((j == 0 or idF[i, j - 1] < 0) if y[j] < 0 else (j == ny - 1 or idF[i, j + 1] < 0))]
        al = s.o['louvre'] * 2 * g['louvre_free_cm2_each'] * 1e-4
        cp = [0.0] * len(lk)
        for a in lou if al > 0 else []:
            lk.append((a, -1, 0, al / len(lou), 0, A['k_louvre'] * s.o['foul']))
            cp.append(A['cp_side'])
        s.A_in = al
        if s.o['slot']:
            wide = s.o['slot_zone'] == 'front half'  # front, both front corners and the sides up to x = 0, else front and corners only
            sel = (g['edge_mm'] > 4) & (g['edge_mm'] < 4 + 1.15 * DX) & (g['XC'] > (0 if wide else .130)) & (idT >= 0)
            run = 2 * (D.B - D.CH) + 2 * math.sqrt(2) * D.CH + (2 * (D.A - D.CH) if wide else 0)
            as_ = run / 1e3 * s.o['slot'] / 1e3 * A['lip']
            for i, j in zip(*np.where(sel)):
                lk.append((idT[i, j], -1, 0, as_ / sel.sum(), 0, A['k_slot'] * s.o['foul']))
                front, side = x[i] > .19 and abs(y[j]) < .125, abs(y[j]) > .18 and x[i] < .135
                cp.append(A['cp_front'] if front else A['cp_side'] if side else A['cp_corner'])
            s.A_in += as_
        ho = (D.ZR - D.ZL - (s.o['base'] - (D.ZL - D.ZS))) / 1e3
        if s.o['cover']:
            ho = min(ho, s.H + .001)                 # the opening ends at the cover sheet
        s.A_open = .166 * ho if s.o['opening'] else .166 * g['fan_front_gap_mm'] / 1e3
        kb = A['k_bay'] if s.o['opening'] else 2.4
        i0 = int(np.argmax(x > -.160))
        out = []
        for j in range(ny):
            if abs(y[j]) < .083:
                if idF[i0, j] >= 0:
                    out.append((idF[i0, j], 36.0))
                if idT[i0, j] >= 0 and not s.o['cover']:
                    out.append((idT[i0, j], 6.0))
        w = sum(q[1] for q in out)
        for a, q in out:
            lk.append((a, -2, 0, s.A_open * q / w, 0, kb))
            cp.append(0.0)
        L = np.array(lk)
        s.i, s.j, s.kind, s.Ar, s.len, s.K, s.cp = L[:, 0].astype(int), L[:, 1].astype(int), L[:, 2].astype(int), L[:, 3], L[:, 4], L[:, 5], np.array(cp)
        s.v = np.full(len(L), 1.0)
        s.dirx = np.isin(s.kind, (0, 1)) & (s.j >= 0) & (s.cx[s.i] != s.cx[np.maximum(s.j, 0)])
        nfin = fin.any(0).sum()
        s.fin_face = nfin * d * s.H * s.sig
        s.mid = (s.kind == 1) & np.isin(s.i, idF[int(np.argmin(abs(x))), :])

    # ---- flow
    def f_fin(s, re):
        """Fanning friction factor of the fin channels, laminar with entry length, Blasius above Re 2300, as in thermal.py."""
        a = s.b / s.H
        fre = 24 * (1 - 1.3553 * a + 1.9467 * a ** 2 - 1.7012 * a ** 3 + .9564 * a ** 4 - .2537 * a ** 5)
        re = np.maximum(re, 1.0)
        f = np.hypot(3.44 / np.sqrt(s.L / (s.Dh * re)), fre) / re
        return np.where(re > 2300, np.maximum(f, .079 * re ** -.25), f)

    def net(s, dp, ta, qd=0.0, it=80, tol=1e-3):
        """Air flow out of the pod into the fan bay in m3/s, fan bay at dp below the pressure at the rear grille. qd: dynamic pressure of the wind."""
        rho, mu, _, _ = air(ta)
        inner = s.j >= 0
        pb = np.where(s.j == -2, -dp, s.cp * qd)
        ii, jj, io = s.i[inner], s.j[inner], s.i[~inner]
        rows, cols = np.r_[ii, jj, ii, jj, io, np.arange(s.n)], np.r_[ii, jj, jj, ii, io, np.arange(s.n)]
        q0 = 0.0
        for k in range(it):
            v = np.abs(s.v)
            kk = s.K + np.where(s.kind == 0, A['k_path'] * s.len, 4 * s.f_fin(rho * v * s.Dh / mu) * s.len / s.Dh)
            r = .5 * rho * kk * v + 1e-4             # Pa per m/s
            c = s.Ar / r
            M = coo_matrix((np.r_[c[inner], c[inner], -c[inner], -c[inner], c[~inner], np.full(s.n, 1e-12)], (rows, cols)), shape=(s.n, s.n)).tocsc()
            b = np.zeros(s.n)
            np.add.at(b, io, c[~inner] * pb[~inner])
            p = splu(M).solve(b)
            vn = (p[s.i] - np.where(inner, p[np.where(inner, s.j, 0)], pb)) / r
            s.v = np.sign(vn) * np.sqrt(np.abs(vn) * np.maximum(v, 1e-6))        # geometric mean, stable for quadratic losses
            s.q, s.vv = vn * s.Ar, vn
            q = s.q[s.j == -2].sum()
            if k > 5 and abs(q - q0) < tol * max(abs(q), 1e-4):
                break
            q0 = q
        return q

    def fan(s, q, ta):
        """Static pressure of one fan."""
        n = s.o['fan']
        x = q / (A[n + '_q'] * A['fan_volt'])
        return (float(CURVE(max(x, 0))) if x <= 1 else 3 * (1 - x)) * A[n + '_p'] * A['fan_volt'] ** 2 * air(ta)[0] / 1.204 * A['fan_system']

    def operate(s, ta, mode='both', speed=0.0):
        """Operating point: fans and wind against intake, pod, fan bay and grille."""
        rho = air(ta)[0]
        qd = rho * (speed / 3.6) ** 2 / 2
        ag = s.g['grille_free_cm2'] * 1e-4 * s.o['grille']
        gr = lambda q: A['k_grille'] * rho / 2 * (q / ag) ** 2 * np.sign(q)
        rot = lambda q: A['k_rotor'] * rho / 2 * (q / 2 / A['a_rotor']) ** 2 * np.sign(q)
        leak = lambda dp: math.sqrt(2 * max(dp, 0) / rho / (A['k_rotor'] / A['a_rotor'] ** 2 + A['k_grille'] / (ag / 2) ** 2))         # through the stopped rotor and its half of the grille
        if mode == 'still':
            s.q, s.vv = np.zeros(len(s.i)), np.zeros(len(s.i))
            return dict(q=0.0, mode=mode)

        def res(dp):
            q = s.net(dp, ta, qd)
            if mode == 'both':
                have = s.fan(q / 2, ta) - gr(q)
            elif mode == 'one':                      # the other rotor stands still and lets air back in
                have = s.fan(q + leak(dp), ta) - gr(2 * (q + leak(dp)))        # the running fan has half of the grille
            else:                                    # 'wind': both fans stopped
                have = -gr(q) - rot(q)
            return have - dp
        top = 1.1 * A[s.o['fan'] + '_p']
        dp = brentq(res, -qd - 1 if mode == 'wind' else -20.0, qd + 1 if mode == 'wind' else top + 20, xtol=.15, rtol=1e-4)
        q = s.net(dp, ta, qd)
        pg = float(gr(2 * (q + leak(dp)) if mode == 'one' else q))
        fq = np.abs(s.q[s.mid]).sum()
        inlet = (s.j == -1) & (s.q < 0)
        return dict(q=q, mode=mode, dp_bay=dp, dp_grille=pg, fan_pressure=dp + pg, fin_q=fq, fin_v=fq / s.fin_face,
                    dp_intake=float((s.K[inlet] * rho / 2 * s.vv[inlet] ** 2 * np.abs(s.q[inlet])).sum() / max(np.abs(s.q[inlet]).sum(), 1e-9)),
                    lost_through_intakes=float(s.q[(s.j == -1) & (s.q > 0)].sum()))

    # ---- heat
    def h_fin(s, v, ta):
        """Channel heat transfer coefficient, laminar developing to turbulent, as in thermal.py."""
        rho, mu, kf, cp = air(ta)
        re = np.maximum(rho * np.abs(v) * s.Dh / mu, 1.0)
        pr = mu * cp / kf
        gz = s.Dh / s.L * re * pr
        if A['nu'] == 'plates':
            nu = 7.54 + .03 * gz / (1 + .016 * gz ** (2 / 3))
        else:                                        # Shah and London for a rectangle with four walls at one temperature, entry length after Stephan
            a, xs = s.b / s.H, 1 / gz
            nu = 7.541 * (1 - 2.61 * a + 4.97 * a ** 2 - 5.119 * a ** 3 + 2.702 * a ** 4 - .548 * a ** 5) + .024 * xs ** -1.14 / (1 + .0358 * xs ** -.64 * pr ** .17)
        r = np.maximum(re, 4000)
        f = (.79 * np.log(r) - 1.64) ** -2
        tur = f / 8 * (r - 1000) * pr / (1 + 12.7 * np.sqrt(f / 8) * (pr ** (2 / 3) - 1)) * (1 + (s.Dh / s.L) ** (2 / 3))
        nu = nu + np.clip((re - 2300) / 1700, 0, 1) * (tur - nu)
        return A['h_scale'] * nu * kf / s.Dh

    def eta(s, h):
        m = np.sqrt(2 * h / (A['k_al'] * s.t))
        return np.tanh(m * s.H) / (m * s.H)

    def speeds(s):
        """Mean air speed in each cell along x and y."""
        out = []
        for along_x in (True, False):
            m = (s.j >= 0) & (s.kind < 2) & (s.dirx if along_x else ~s.dirx) & (s.len > 0)
            a, n = np.zeros(s.n), np.zeros(s.n)
            for e in (s.i, s.j):
                np.add.at(a, e[m], np.abs(s.vv[m])); np.add.at(n, e[m], 1)
            out.append(a / np.maximum(n, 1))
        return out

    def heat(s, var, ta, op, driving=False, absorb=None, qmod=None, sun=1.0, budget=None):
        """Steady temperatures. Unknowns: lid plate cells, air cells of both layers, box air, body, dome."""
        g, o, d = s.g, s.o, DX / 1e3
        still, k = op['mode'] == 'still', 1 if driving else 0
        absorb = A['a_new'] if absorb is None else absorb
        rho, mu, kf, cp = air(ta + 5)
        B = budget or BUDGET[var]
        qm = QMOD[var] if qmod is None else qmod
        lid = g['lid']
        nl, nA = lid.sum(), s.n
        il = -np.ones(lid.shape, int)
        il[lid] = np.arange(nl)
        iB, iW, iD = nl + nA, nl + nA + 1, nl + nA + 2       # box air, body, dome skin
        N = nl + nA + 3
        R, Cc, V = [], [], []
        rhs = np.zeros((N, 2))                       # column 0: 1 W in the module, column 1: everything else
        out_w = []                                   # conductances to the outside, for the energy balance

        def con(a, b, val):                          # conductance between two unknowns
            R.extend((a, a, b, b)); Cc.extend((a, b, b, a)); V.extend((val, -val, val, -val))

        def gnd(a, val, t):                          # conductance to a fixed temperature
            R.append(a); Cc.append(a); V.append(val)
            rhs[a, 1] += val * t
            out_w.append((a, val, t))
        tin = ta + (0 if driving else A['intake_k'] * sun)
        X, Y = g['XC'], g['YC']
        mx, my = [v / 1e3 for v in g['module']]
        lx, ly = g['ped']['lx'] / 1e3, g['ped']['ly'] / 1e3
        wm = np.clip((lx / 2 - np.abs(X - mx)) / d + .5, 0, 1) * np.clip((ly / 2 - np.abs(Y - my)) / d + .5, 0, 1)
        # lid plate
        tb = np.full(lid.shape, o['base'] / 1e3)
        if o['spread'] > 1:                          # heat pipes or vapour chamber in a 200 x 200 mm field
            tb = np.where((np.abs(X - .001) < .100) & (np.abs(Y - .025) < .100), tb * o['spread'], tb)
        tb = tb + .5 * g['ped']['h'] / 1e3 * (wm > .5)                          # half of the pedestal height counts for spreading
        nx, ny = lid.shape
        edge = np.zeros(lid.shape, bool)
        for i in range(nx):
            for j in range(ny):
                if not lid[i, j]:
                    continue
                for ii, jj in ((i + 1, j), (i, j + 1), (i - 1, j), (i, j - 1)):
                    if 0 <= ii < nx and 0 <= jj < ny and lid[ii, jj]:
                        if ii > i or jj > j:
                            con(il[i, j], il[ii, jj], A['k_al'] * 2 * tb[i, j] * tb[ii, jj] / (tb[i, j] + tb[ii, jj]))
                    else:
                        edge[i, j] = True
        # fins and bare plate to the air of the fin layer
        ux, uy = s.speeds()
        ut = np.hypot(ux, uy)
        a_lid = d * d
        hfin = np.full(nA, A['still_h'][0]) if still else s.h_fin(ux, ta + 5)
        hs = hfin * (2 * s.eta(hfin) * s.H + s.b) / s.p
        hpl = A['still_h'][1] if still else A['h_plate']
        for i in range(nx):
            for j in range(ny):
                a, b = s.idF[i, j], s.idT[i, j]
                if lid[i, j] and a >= 0:
                    con(il[i, j], nl + a, (hs[a] if s.fin[i, j] else hpl) * a_lid)
                if a >= 0 and b >= 0:
                    if o['cover'] and s.under[i, j]:
                        con(nl + a, nl + b, (2.5 if still else 8.0) * a_lid)    # through the cover sheet
                    elif s.fin[i, j] and not still:
                        con(nl + a, nl + b, rho * cp * A['tip_mix'] * ut[b] * a_lid * s.sig)
        # air: upwind transport and some mixing between neighbours
        mix = 30.0 if still else .3                  # W/mK, eddy conductivity
        C = rho * cp * s.q
        for a, b, c, l, ar in zip(s.i, s.j, C, s.len, s.Ar):
            if b >= 0:
                up, dn = (a, b) if c > 0 else (b, a)
                R.extend((nl + dn, nl + dn)); Cc.extend((nl + dn, nl + up)); V.extend((abs(c), -abs(c)))
                con(nl + a, nl + b, mix * ar / max(l, .03) + 1e-6)
            elif c < 0:                              # air comes in from outside
                R.append(nl + a); Cc.append(nl + a); V.append(-c)
                rhs[nl + a, 1] += -c * tin
        if still:                                    # exchange of the warm air under the dome through louvres and slot by buoyancy
            q = .6 * s.A_in / 3 * math.sqrt(9.81 * .028 * 30 / 340)
            m = np.unique(s.i[s.j == -1])
            for a in m:
                gnd(nl + a, rho * cp * q / len(m), tin)
        # dome
        At = g['top_area_m2']
        idt = s.idT[s.idT >= 0]
        for a in idt:
            con(nl + a, iD, (A['still_h'][2] if still else A['h_dome_in']) * d * d)
        h_side, h_floor = A['still_h'][3:] if still and not driving else (A['h_side'][k], A['h_floor'][k])
        hr = 4 * .9 * SIGMA * (ta + 10 + 273.15) ** 3
        gnd(iD, A['h_dome'][k] * At, ta)
        gnd(iD, hr * At, ta - 15)                    # sky
        rhs[iD, 1] += absorb * A['solar'] * sun * At
        # sealed space and body
        for i, j in zip(*np.where(lid)):
            w = max(0, 1 - wm[i, j])
            if w > 0:
                con(iB, il[i, j], A['h_in'] * a_lid * w)
        con(iB, iW, A['h_in'] * g.get('wet_m2', g['perimeter_m'] * .05 + At))
        rhs[iB, 1] += (1 - A['phi']) * B['box']
        rhs[iW, 1] += A['phi'] * B['box'] + B['cameras'] + (1 - A['radar_own'][k]) * B['radars']
        for i, j in zip(*np.where(edge)):
            con(iW, il[i, j], A['g_joint'] / edge.sum())
        a_side = g['perimeter_m'] * (D.ZR - D.Z0) / 1e3
        gnd(iW, h_side * (a_side - g.get('side_open_m2', 0)), ta)
        if o['opening'] and not still:               # exhaust air cools the fan bay walls
            ex = np.unique(s.i[s.j == -2])
            for a in ex:
                con(iW, nl + a, A['g_bay'] / len(ex))
        gnd(iW, h_floor * At, ta + (0 if driving else A['roof_c'] * sun))
        rhs[iW, 1] += A['a_body'] * A['side_sun'] * sun * a_side
        ring = lid & (np.hypot(X, Y) > .040) & (np.hypot(X, Y) < .062)
        rhs[il[ring], 1] += A['lidar_down'] * (B['lidar'] + B['nav']) / ring.sum()
        rhs[il[lid], 0] += (wm / wm[lid].sum())[lid]
        M = splu(coo_matrix((V, (R, Cc)), shape=(N, N)).tocsc())
        u, w = M.solve(rhs[:, 0]), M.solve(rhs[:, 1])
        T = u * qm + w
        con_m = wm[lid] > .5
        rj = A[o['tim']] / (lx * ly * 1e4) + g['ped']['h'] / 1e3 / (A['k_al'] * lx * ly) + (.010 if o['spread'] > 1 else 0)     # solder and wick of the heat pipes, A
        leave = (s.j < 0) & (C > 0)
        carried = float((C[leave] * (T[nl + s.i[leave]] - tin)).sum())
        mcp = float(C[leave].sum())
        rec = 0.0 if (driving or mcp <= 0) else A['recirc'] * carried / mcp     # outlet air drawn in again
        tl = T[:nl] + rec
        plate = tl[con_m].max()
        ttp = plate + rj * qm
        r = u[:nl][con_m].max() + rj
        src = qm + B['box'] + B['cameras'] + (1 - A['radar_own'][k]) * B['radars'] + A['lidar_down'] * (B['lidar'] + B['nav']) + \
            absorb * A['solar'] * sun * At + A['a_body'] * A['side_sun'] * sun * a_side
        lost = carried + sum(val * (T[a] - t) for a, val, t in out_w)
        s.field = (il, tl)
        s.air_field = T[nl:nl + nA] + rec
        fin_cells = s.idF[s.fin]
        return dict(ttp_c=ttp, limit_c=LIM[var], margin_k=LIM[var] - ttp, highest_ambient_c=ta + LIM[var] - ttp, module_w_at_limit=max(0.0, qm + (LIM[var] - ttp) / r),
                    heat_in_pod_w=qm + B['box'] + B['cameras'] + B['radars'] + B['lidar'] + B['nav'], heat_to_air_stream_w=carried,
                    rise_k=dict(intake=tin - ta + rec, fins_and_air=float(tl.mean()) - tin - rec, spreading=plate - float(tl.mean()), joint=rj * qm),
                    lid_mean_c=float(tl.mean()), box_air_c=T[iB] + rec, body_c=T[iW] + rec, dome_c=T[iD],
                    air_flow_m3h=op['q'] * 3600, fin_flow_m3h=op.get('fin_q', 0) * 3600, fin_velocity=op.get('fin_v', 0), fin_reynolds=op.get('fin_v', 0) * s.Dh * air(ta)[0] / air(ta)[1],
                    fan_pressure_pa=op.get('fan_pressure', 0), dp_grille_pa=op.get('dp_grille', 0), dp_intake_pa=op.get('dp_intake', 0),
                    air_rise_k=carried / mcp if mcp else 0, h_fin=float(hfin[fin_cells].mean()), balance_error_w=src - lost)


# ------------------------------------------------------------------ heat budget of the pod
CAM_BOARDS_W = 2 * 0.14 * 12.0                       # C  own draw of the two RK-CAM4 boards (rk-cam4/DESIGN.md, 0.14 A at 12 V each), missing in power.json


def budget():
    """Heat that ends in the pod besides the module, W."""
    pw = json.loads((HERE.parents[1] / 'analysis' / 'results' / 'power.json').read_text())['budget']
    b = SPEC['power']['budget_w']
    ncam = len(D.CAM)
    cam = SPEC['sensors']['camera']['common']['power_w']
    out = {}
    for v in VARS:
        w = pw[v]['worst']
        nav = float(b['rk_nav'])                     # sits in the neck under the lidar
        lost_cam = (b['cameras'] - ncam * cam) * (1 / SPEC['power']['efficiency']['camera_buck'] - 1)       # converter loss of the seventh camera
        out[v] = dict(module=QMOD[v], box=w['heat_in_box_w'] - w['module_rail_w'] - nav - lost_cam + CAM_BOARDS_W, cameras=ncam * cam, radars=float(b['radar']),
                      lidar=float(SPEC['sensors']['lidar']['units'][0]['power_w']['max']), nav=nav)
    return out


BUDGET = budget()


def lidar_housing(lid_c, ta, power, post_d=.012, plate_m2=0.0, driving=False):
    """Lidar on four posts to the lid: housing temperature and heat into the lid. Housing 87 x 74.2 mm, one temperature."""
    length = (183 + 21 - 82) / 1e3                   # lid top to lidar plate, raised by 21 mm so that the lowest beam clears the raised dome
    gp = 4 * 167.0 * math.pi / 4 * post_d ** 2 / length                         # 6061
    area = math.pi * .087 * .0742 + math.pi / 4 * .087 ** 2 + plate_m2
    ho = (40.0 if driving else 7.0) + 4 * .9 * SIGMA * (ta + 15 + 273.15) ** 3
    sun = .5 * SPEC['environment']['solar_w_m2'] * .087 * .0742                 # half absorbed, sun from the side
    t = (power + BUDGET['T4000']['nav'] + sun + gp * lid_c + ho * area * ta) / (gp + ho * area)
    return dict(housing_c=t, heat_into_lid_w=gp * (t - lid_c), post_w_per_k=gp, outside_w_per_k=ho * area)


# ------------------------------------------------------------------ study
DUCT = dict(opening=True, cover=True)
FRONT = dict(DUCT, slot=12.0, louvre=0.0)
DESIGNS = {
    'A': ('as drawn in pod.py', {}),
    'B': ('A + fan bay wall opened above the lid, fans 15 mm back and shrouded', dict(opening=True)),
    'C': ('B + cover sheet over the fins and side sheets to the fan bay', DUCT),
    'D': ('C with a 12 mm slot under the front dome edge instead of the side louvres', FRONT),
    'E': ('D + fin pitch 5 mm, lid plate 10 mm, four lidar posts through the fins', dict(FRONT, pitch=5.0, base=10.0, posts=True)),
    'F': ('E + heat pipes in the lid + 38 mm deep fans, pod 12 mm longer', dict(FRONT, pitch=5.0, base=10.0, posts=True, spread=5.0, fan='fan2')),
}
CASES = {
    'standing in the sun': ({}, {}),
    'standing, dirty dome (absorptance 0.6)': ({}, dict(absorb=A['a_aged'])),
    'standing at night': ({}, dict(sun=0.0)),
    'driving 50 km/h': (dict(speed=50.0), {}),
    'driving 100 km/h': (dict(speed=100.0), dict(driving=True)),
    'one fan stopped, standing': (dict(mode='one'), {}),
    'both fans stopped, driving 100 km/h': (dict(mode='wind', speed=100.0), dict(driving=True)),
    'both fans stopped, driving 50 km/h': (dict(mode='wind', speed=50.0), {}),
    'both fans stopped, standing': (dict(mode='still'), {}),
    'both fans stopped, standing, module off, all else on': (dict(mode='still'), dict(qmod=0.0)),
}


class changed:
    """Assumptions changed for one run."""

    def __init__(s, **k):
        s.k = k

    def __enter__(s):
        s.old = {k: A[k] for k in s.k}
        A.update(s.k)

    def __exit__(s, *a):
        A.update(s.old)


LOW_V = {'T4000': 4.7, 'T5000': 6.8}                 # W, more loss in RK-PWR at 9.5 V than power.json counts: rk-pwr/DESIGN.md section 7 scaled from 300 W to the bus power of each module


def run(g, kw, op={}, ht={}, ta=50.0):
    s = Pod(g, **kw)
    o = s.operate(ta, **op)
    return {v: s.heat(v, ta, o, **ht) for v in VARS}


def ambient_limit(g, kw, op, ht, first):
    """Ambient at which the plate reaches its limit. Second run at the first result, because colder air is denser."""
    out = {}
    s = Pod(g, **kw)
    for v in VARS:
        t1 = first[v]['highest_ambient_c']
        out[v] = t1 + s.heat(v, t1, s.operate(t1, **op), **ht)['margin_k'] if abs(t1 - 50) > 1.5 else t1
    return out


def clean(o):
    if isinstance(o, dict):
        return {str(k): clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple, np.ndarray)):
        return [clean(v) for v in o]
    if isinstance(o, (bool, np.bool_)):
        return bool(o)
    if isinstance(o, (int, np.integer)):
        return int(o)
    if isinstance(o, (float, np.floating)):
        return float(f'{float(o):.4g}')
    return o


def line(name, r, lim=None):
    a, b = (r[v] for v in VARS)
    amb = [f"{(lim[v] if lim else r[v]['highest_ambient_c']):5.0f}" for v in VARS]
    print(f"{name[:74]:74s} {a['air_flow_m3h']:6.0f} {a['fin_flow_m3h']:6.0f} {a['ttp_c']:7.1f} {b['ttp_c']:6.1f} {a['margin_k']:7.1f} {b['margin_k']:6.1f}  {amb[0]} {amb[1]} {a['module_w_at_limit']:7.0f} {b['module_w_at_limit']:5.0f}")


HEAD = f"{'':74s} {'air':>6s} {'fins':>6s} {'plate C':>14s} {'margin K':>14s}  {'max amb. C':>11s} {'W at 50 C':>13s}\n{'':74s} {'m3/h':>6s} {'m3/h':>6s}" + (f" {'T4000':>7s} {'T5000':>6s}") * 4


def main():
    t0 = time.time()
    g = read_geometry()
    out = dict(geometry={k: v for k, v in g.items() if not isinstance(v, np.ndarray)}, assumptions=dict(A), heat_w=BUDGET, limits_c=LIM)
    for v in VARS:
        out['heat_w'][v]['total'] = sum(x for k, x in BUDGET[v].items() if k != 'total')
    print('Heat in the pod, W:', {v: {k: round(x, 1) for k, x in BUDGET[v].items()} for v in VARS})
    print('Geometry:', {k: clean(out['geometry'][k]) for k in ('fins', 'louvre_free_cm2_each', 'grille_free_cm2', 'fan_bay_front_wall_closed_share', 'fan_front_gap_mm', 'lid_area_m2', 'mass_kg')})

    print('\nDesign steps, 50 C ambient, module at full power\n' + HEAD)
    out['designs'] = {}
    for k, (name, kw) in DESIGNS.items():
        out['designs'][k] = dict(description=name)
        for c in ('standing in the sun', 'driving 100 km/h'):
            op, ht = CASES[c]
            r = run(g, kw, op, ht)
            lim = ambient_limit(g, kw, op, ht, r)
            for v in VARS:
                r[v]['highest_ambient_c'] = lim[v]
            out['designs'][k][c] = r
            line(f'{k} {name if c[0] == "s" else "   " + c}', r)

    print('\nDesign E, load cases at 50 C\n' + HEAD)
    kE = DESIGNS['E'][1]
    out['cases_E'] = {}
    for c, (op, ht) in CASES.items():
        out['cases_E'][c] = r = run(g, kE, op, ht)
        line(c, r)
    out['cases_E']['intake mesh fouled, loss x 4'] = r = run(g, dict(kE, foul=4.0))
    line('intake mesh fouled, loss x 4', r)
    with changed(h_in=20.0, phi=0.8):
        out['cases_E']['gap pads and an internal fan'] = r = run(g, kE)
        line('gap pads and an internal fan', r)
    for n, ch, kw in (('one fan stopped, flap behind each fan', dict(k_rotor=1e9), {}), ('one fan stopped, flaps and open wire guard', dict(k_rotor=1e9), dict(grille=1.5))):
        with changed(**ch):
            out['cases_E'][n] = r = run(g, dict(kE, **kw), dict(mode='one'))
        line(n, r)
    for n, ch, op in (('wind from behind, 36 km/h', dict(cp_front=-.8, cp_corner=-.6, cp_side=-.5), dict(speed=36.0)), ('altitude 2000 m', dict(patm=79500.0), {})):
        with changed(**ch):
            out['cases_E'][n] = r = run(g, kE, op)
        line(n, r)
    s = Pod(g, **kE)
    o = s.operate(50.)
    out['cases_E']['battery at 9.5 V'] = r = {v: s.heat(v, 50., o, budget=dict(BUDGET[v], box=BUDGET[v]['box'] + LOW_V[v])) for v in VARS}
    line('battery at 9.5 V', r)
    out['lidar_E'] = {}
    for n, k in (('12 mm posts', {}), ('20 mm posts', dict(post_d=.020)), ('12 mm posts and 300 cm2 of cooling surface in the open air', dict(plate_m2=.03))):
        out['lidar_E'][n] = {v: {f'{w} W': lidar_housing(out['cases_E']['standing in the sun'][v]['lid_mean_c'], 50., w, **k) for w in (15, 22)} for v in VARS}
        print('   lidar housing C at 15 and 22 W,', n, {v: [round(float(q['housing_c'])) for q in out['lidar_E'][n][v].values()] for v in VARS})
    print('   box air, body C:', {c: [round(float(r[v][q])) for v in VARS for q in ('box_air_c', 'body_c')] for c, r in out['cases_E'].items()})

    # single changes on design D
    print('\nSingle changes on design D, margin change in K at 50 C, standing in the sun')
    ref = out['designs']['D']['standing in the sun']
    single = {'fin height 24 mm': dict(fin_h=24.), 'fin height 30 mm': dict(fin_h=30.), 'fin height 42 mm': dict(fin_h=42.), 'fin pitch 4 mm': dict(pitch=4.), 'fin pitch 5 mm': dict(pitch=5.), 'fin pitch 8 mm': dict(pitch=8.),
              'lid plate 10 mm': dict(base=10.), 'lid plate 12 mm': dict(base=12.), '80 x 38 mm fans (Delta PFB0824UHEP6)': dict(fan='fan2'),
              'heat pipes, 5 x plate conductivity in 200 x 200 mm': dict(spread=5.), 'front slot 8 mm': dict(slot=8.), 'front slot 16 mm': dict(slot=16.),
              'open wire guard instead of the printed rear grille, 1.5 x free area': dict(grille=1.5),
              'front slot 12 mm and side louvres open': dict(louvre=1.), 'gel 0.6 mm instead of phase change pad': dict(tim='tim_gel'),
              'lidar on four 12 mm posts through the fins': dict(posts=True), 'lidar mast of 110 mm diameter on the lid': dict(mast=55.)}
    out['single_changes_D'] = {}
    for n, ch in single.items():
        r = run(g, {**FRONT, **ch})
        d = {v: r[v]['margin_k'] - ref[v]['margin_k'] for v in VARS}
        out['single_changes_D'][n] = dict(gain_k=d, air_flow_m3h=r['T4000']['air_flow_m3h'])
        print(f"  {n:52s} {d['T4000']:+5.1f} {d['T5000']:+5.1f}   {r['T4000']['air_flow_m3h']:4.0f} m3/h")

    # side louvres against the wind
    rho = air(50.)[0]
    p0 = A['fan_p'] * A['fan_volt'] ** 2 * rho / 1.204 * A['fan_system']
    out['side_intake_stall_kmh'] = {str(cp): 3.6 * math.sqrt(2 * p0 / (-cp * rho)) for cp in (-.15, -.3, -.5)}
    with changed(cp_side=-0.5):
        sp = out['side_intake_stall_kmh']['-0.5']
        r = run(g, DUCT, dict(speed=sp), dict(driving=True))
    out['side_intake_at_stall_speed'] = dict(speed_kmh=sp, **r)
    print('\nSide louvres, speed at which the wind cancels the fans, km/h:', {k: round(v) for k, v in out['side_intake_stall_kmh'].items()}, '| design C there, margin K', [round(float(r[v]['margin_k']), 1) for v in VARS])

    # uncertainty of design E
    print('\nUncertainty of design E, margin change in K')
    unc = {'fin heat transfer -20 %': dict(h_scale=.8), 'aluminium 167 instead of 200 W/mK (6061)': dict(k_al=167.), 'intake air 5 K instead of 2 K above ambient': dict(intake_k=5.), 'recirculation 30 % instead of 10 %': dict(recirc=.3),
           'fan bay loss x 2': dict(k_bay=6.), 'slot and grille loss +50 %': dict(k_grille=3.0, k_slot=2.7), 'fan pressure -25 %': dict(fan_system=.675), 'bare metal body, half the outside heat transfer': dict(h_side=(5., 20.), h_floor=(3., 12.)),
           'all lidar heat goes into the lid': dict(lidar_down=1.0), 'open space loss x 2': dict(k_path=20.), 'body to lid joint 20 W/K': dict(g_joint=20.)}
    refE = out['designs']['E']['standing in the sun']
    u = {}
    for n, ch in unc.items():
        with changed(**ch):
            r = run(g, kE)
        u[n] = {v: r[v]['margin_k'] - refE[v]['margin_k'] for v in VARS}
        print(f"  {n:52s} {u[n]['T4000']:+5.1f} {u[n]['T5000']:+5.1f}")
    out['uncertainty_E'] = dict(single=u, root_sum_square_k={v: math.sqrt(sum(x[v] ** 2 for x in u.values())) for v in VARS}, all_together_k={v: sum(x[v] for x in u.values()) for v in VARS})
    print('  root sum square', clean(out['uncertainty_E']['root_sum_square_k']), 'all together', clean(out['uncertainty_E']['all_together_k']))
    for n, ch in (('low', dict(tip_mix=0., k_path=5., h_plate=10.)), ('high', dict(tip_mix=.1, k_path=20., h_plate=30.))):
        with changed(**ch):
            r = run(g, DESIGNS['B'][1])
        out.setdefault('range_B_margin_k', {})[n] = {v: r[v]['margin_k'] for v in VARS}
    print('Design B, range of the margin:', clean(out['range_B_margin_k']))

    # fans stopped and cold start, design E
    m = g['mass_kg']
    c_lid, c_all = m['lid and fins'] * 896, sum(m.values()) * 896 + 900.0             # J/K, 900 J/K for module and boards (A)
    s = Pod(g, **kE)
    cold = {}
    for v in VARS:
        st = {sun: s.heat(v, -25., s.operate(-25., mode='still'), sun=sun) for sun in (0.0, 1.0)}
        r = refE[v]
        lim = {}
        for sun in (0.0, 1.0):
            t = -25. + st[sun]['margin_k']
            lim[sun] = t + s.heat(v, t, s.operate(t, mode='still'), sun=sun)['margin_k']
        tot = st[0.0]['heat_in_pod_w']
        tau = c_all * (st[0.0]['lid_mean_c'] + 25) / tot
        warm = -tau * math.log(1 - 30 / (st[0.0]['lid_mean_c'] + 25))
        cold[v] = dict(plate_at_minus25_fans_off_c={'night': st[0.0]['ttp_c'], 'sun': st[1.0]['ttp_c']}, highest_ambient_fans_off_c={'night': lim[0.0], 'sun': lim[1.0]},
                       minutes_from_minus25_to_plus5_at_full_power=warm / 60, seconds_to_limit_after_both_fans_stop_at_50c=dict(lid_only=c_lid * r['margin_k'] / r['heat_to_air_stream_w'], lid_and_body=c_all * r['margin_k'] / r['heat_to_air_stream_w']))
    out['fans_off_and_cold_E'] = cold
    print('\nFans stopped and cold start, design E:', json.dumps(clean(cold)))
    out['run_seconds'] = time.time() - t0
    (HERE / 'cooling.json').write_text(json.dumps(clean(out), indent=1) + '\n')
    print('\nLargest energy balance error, W:', round(max(abs(float(r[v]['balance_error_w'])) for d in out['designs'].values() for r in d.values() if isinstance(r, dict) for v in VARS), 3), '| run time', round(out['run_seconds']), 's')


def check():
    """Two checks of the solver: finer grid, and the finned lid of the older box against analysis/results/thermal.json."""
    global DX
    old = json.loads((HERE.parents[1] / 'analysis' / 'results' / 'thermal.json').read_text())
    for DX in (8.0, 5.0):
        r = run(read_geometry(), FRONT)
        print(f'design D on a {DX:g} mm grid, plate C and air m3/h:', {v: (round(float(r[v]['ttp_c']), 2), round(float(r[v]['air_flow_m3h']), 1)) for v in VARS})
    DX = 5.0
    nx, ny = int(416 / DX), int(400 / DX)
    x, y = (np.arange(nx) + .5) * DX - nx * DX / 2, (np.arange(ny) + .5) * DX - ny * DX / 2
    X, Y = np.meshgrid(x, y, indexing='ij')
    m, m2 = (abs(X) < 125) & (abs(Y) < 100), (abs(X) < 125 + DX) & (abs(Y) < 100)
    g = dict(HF=np.where(m2, .04, 0), HT=np.where(m2, .02, 0), lid=m, top_area_m2=.1, perimeter_m=1., x=x / 1e3, y=y / 1e3, XC=X / 1e3, YC=Y / 1e3, edge_mm=X * 0 + 100, module=(0, 0), ped=dict(lx=100., ly=87., h=0.0), fin_mask=m,
             fins=dict(count=33, height=40., t=1.6, pitch=6., x=(-125, 125), y=(-100, 100)), louvre_free_cm2_each=1, grille_free_cm2=70, fan_front_gap_mm=1)
    with changed(h_in=1e-9, g_joint=1e-9, k_al=167., recirc=0.0, nu='plates'):
        s = Pod(g, cover=True, base=6.0)
        rows, cols = np.where(m.any(0))[0], np.where(m2.any(1))[0]
        ref = old['as_specified']['Both fans, standing in the sun']['T5000']
        q = ref['fin_velocity'] * 200 / 6 * .0044 * .04
        lk = [(s.idF[a, r], s.idF[b, r], 1, q) for r in rows for a, b in zip(cols[:-1], cols[1:])] + [(s.idF[cols[0], r], -1, 0, -q) for r in rows] + [(s.idF[cols[-1], r], -2, 0, q) for r in rows]
        L = np.array(lk)
        s.i, s.j, s.kind, s.q = L[:, 0].astype(int), L[:, 1].astype(int), L[:, 2].astype(int), L[:, 3] / len(rows)
        s.Ar, s.len = np.full(len(L), DX / 1e3 * .04 * s.sig), np.full(len(L), DX / 1e3)
        s.vv, s.dirx = s.q / s.Ar, s.j >= 0
        zero = dict(box=0, cameras=0, radars=0, lidar=0, nav=0)
        a, b = (s.heat('T5000', 50., dict(q=q, mode='both'), qmod=w, sun=0., budget=zero)['ttp_c'] for w in (0., 1000.))
    print('old finned lid 250 x 200 x 40 mm, module centred: plate minus intake', round((b - a) / 1000 - A['tim'] / 87., 4), 'C/W, analysis/thermal.py gives', old['checks']['max_ttp_fine_c_per_w'])


if __name__ == '__main__':
    check() if '--check' in sys.argv else main()
