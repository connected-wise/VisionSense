"""Cooling estimate of the pod: air path through the fins, sealed space with boards, gap pads and an inside fan, lidar and RK-NAV.

Run: python cooling.py            all cases, writes cooling.json next to this file (about 10 minutes)
     python cooling.py --check    finer grid, and a hand calculation with one lid temperature that shares no code with the model

Geometry comes from pod.py (solids are cut in slices), values that other files need from ../../spec/spec.yaml. The losses of the boards and the
share of each gap pad come from board_temperatures.py. The air model is a flow network, not CFD:
outside, two layers seen from above (fin layer, and the space between cover sheet and dome); inside, four layers of the sealed space.
Nothing was built or measured.
"""
import json
import math
import os
import sys
import time
from pathlib import Path

os.environ.setdefault('OMP_NUM_THREADS', '2')
import numpy as np
import shapely
from scipy.interpolate import PchipInterpolator
from scipy.optimize import brentq
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'cad')]
sys.dont_write_bytecode = True
import cadquery as cq
import board_temperatures as BT
import params as P
import pod as D
from util import REG, bx, fuse

SPEC = P.SPEC
VARS = ('T4000', 'T5000')
LIM = {v: SPEC['compute'][v]['ttp_max_c'] for v in VARS}
QMOD = {v: SPEC['compute'][v]['power_max_w'] for v in VARS}
RATED, STRESS = float(SPEC['environment']['ambient_c'][1]), float(SPEC['environment']['stress_case_c'])
SIGMA = 5.670374e-8

# ------------------------------------------------------------------ assumptions
# Source marks: C = from CAD or spec, E = search excerpt, G = general knowledge, A = judgement.
A = dict(
    # main fans and air path outside
    fan_q=2.32 / 60, fan_p=210.0,                    # E  Sanyo Denki 9WPA0824P4G001, one fan: free flow m3/s, shut-off pressure Pa. Its 8.6 W leaves with the exhaust
    fan2_q=96.8 * 4.71947e-4, fan2_p=1.148 * 249.089,                   # E  Delta PFB0824UHEP6, 38 mm deep, option
    fan_volt=SPEC['power']['main_bus']['v'] / 24.0,
    fan_system=0.90,                                 # A  pressure lost because grille and wall stand close to the rotor
    k_grille=2.0,                                    # G  1.6 for a slotted wall behind a duct with the same open share, more for swirl; on the slots in front of the rotor rings
    k_bay=3.0,                                       # A  the opening is above the lid only, 55 % of the fan face is below it: turn down through 16 mm, on the area of the opening
    k_slot=1.8,                                      # G  intake slot under the dome edge with mesh, on the free area
    lip=0.80,                                        # A  share of the slot that stays open behind mesh and posts
    k_path=10.0,                                     # A  velocity heads lost per metre in the open air space
    k_turn=0.8, k_tip=1.5,                           # A  change of level in open space, and into or out of the fin tips
    tip_mix=0.04,                                    # A  turbulent exchange at the fin tips, as a share of the air speed above them
    k_rotor=6.0, a_rotor=0.0035,                     # A  stopped rotor
    intake_k=2.0,                                    # A  K, warm air layer above the car roof when standing
    recirc=0.10,                                     # A  share of outlet air drawn in again when standing
    cp_side=-0.15, cp_corner=0.10, cp_front=0.50,    # A  wind pressure at the intake (sides, corners, front) minus the rear grille
    patm=101325.0,                                   #    air pressure, for the altitude case
    # solids
    k_lid=200.0, k_body=167.0,                       # G  W/mK, 6063-T5 and 6061-T6
    tim=0.30, tim_gel=D.GEL / .75,                   # E  C cm2/W, phase change pad under pressure, or the nominal gap of the CAD filled with gel at 7.5 W/mK. The gap differs from unit to unit, so gel is the design
    h_joint=1500.0, land=6.0,                        # A  W/m2K dry anodised metal joint between lid and body, land 6 mm wide beside the seal
    # outside surfaces
    h_plate=15.0,                                    # A  W/m2K, lid plate outside the fin field
    h_dome_in=12.0,                                  # A  W/m2K, inside of the dome with fans running
    h_side=(10.0, 40.0), h_floor=(6.0, 25.0),        # G  W/m2K, painted or anodised body, standing and at 100 km/h
    h_dome=(8.0, 40.0),                              # A  convection only
    still_h=(4.0, 5.0, 8.0, 10.0, 6.0),              # G  W/m2K with fans stopped: fins, plate, inside of the dome, body sides, floor
    roof_c=10.0,                                     # A  K, the car roof under the pod is this much above ambient when standing in the sun
    g_bay=0.39,                                      # A  W/K, exhaust air to the fan bay walls below the lid: 195 cm2 at 20 W/m2K
    solar=float(SPEC['environment']['solar_w_m2']), a_new=0.30, a_aged=0.60,           # C and E  white dome new and aged
    a_body=0.4, side_sun=150.0,                      # A  body sides: absorptance and mean irradiance, W/m2
    radar_own=(0.3, 0.6),                            # A  share of radar heat that leaves through the radar face, standing and driving
    # sealed space
    ifan_q=1.26 / 60, ifan_p=243.0, ifan_w=6.72,     # E  Sanyo Denki 9GT0612P4G001, 60 x 60 x 25 mm, 12 V, -40 to +85 C: free flow, shut-off pressure, input at full speed
    ifan_system=0.80,                                # A  pressure lost because floor and lid stand 9 and 16 mm away from the fan
    k_in=15.0, k_level=1.5,                          # A  velocity heads per metre between boards, parts and cables, and for a change of level
    h_nat=3.0, h_forced=12.0,                        # G  W/m2K, natural convection, and forced over 100 mm of plate at 1 m/s (laminar plate formula), with the root of the speed
    h_rad=4.5,                                       # G  W/m2K between facing surfaces at 70 C, emissivity 0.8 and 0.85 (anodised inside)
    kt_board=0.05,                                   # A  W/K, conductivity x thickness of a board with 0.14 mm of copper left
    k_mix=1.0,                                       # A  W/mK, eddy conductivity of the air inside: 5 cm/s over 2 cm
    # numerics and uncertainty
    nu='rect',                                       # G  Nusselt number of the fins: 'rect' for channels of the real shape, 'plates' for wide parallel plates
    h_scale=1.0,                                     #    factor on the fin heat transfer
)
CURVE = PchipInterpolator([0, .2, .4, .6, .8, 1.0], [1, .80, .63, .50, .30, 0.0])      # A  axial fan curve with a stall dip


def air(t):
    k = t + 273.15
    return A['patm'] / (287.05 * k), 1.458e-6 * k ** 1.5 / (k + 110.4), 0.0263 * (k / 300) ** 0.86, 1007.0


# ------------------------------------------------------------------ geometry from pod.py
DX = 8.0                                             # mm, cell size
FLOOR = D.Z0 + D.WALL                                # inside of the floor
LAYERS = (FLOOR, 54.0, 66.0, 82.0, D.ZS)             # levels of the sealed space: under RK-PWR and RK-NET, under RK-CAR, beside the module, below the lid
IFAN = dict(x=84.0, y=36.0, size=60.0, z=(55.0, 80.0))          # inside fan, lies flat, blows up against the lid. Place checked against the CAD in this file


def cut(shape, axis, v):
    """Slice of a solid as a shapely polygon and its exact area."""
    d, o = [0, 0, 0], [0, 0, 99]
    d[axis], o[axis] = 1, v
    ax = [a for a in range(3) if a != axis]
    ring = lambda w: [tuple(p.toTuple()[a] for a in ax) for p in w.positions([i / 240 for i in range(240)])]
    r, area = [], 0.0
    for s in shape.vals():
        for q in cq.Face.makePlane(700, 700, tuple(o), tuple(d)).intersect(s).Faces():
            r.append(shapely.Polygon(ring(q.outerWire()), [ring(w) for w in q.innerWires()]).buffer(0))
            area += q.Area()
    return shapely.unary_union(r), area


def filled(shape, zs, px, py):
    """Horizontal slices of a part on the points px x py, True inside metal. Cuts the triangle mesh, quick for parts with many small solids."""
    out = np.zeros((len(zs), len(px), len(py)), bool)
    for s in shape.Solids():
        vs, ts = s.tessellate(.2)
        t = np.array([v.toTuple() for v in vs])[np.array(ts)]
        for i, z in enumerate(zs):
            h = t[:, :, 2] - z - 1e-5
            q = (h.min(1) < 0) & (h.max(1) > 0)
            if not q.any():
                continue
            t_, h_ = t[q], h[q]
            seg = []
            for a, b in ((0, 1), (1, 2), (2, 0)):    # points where the edges pass the plane, two per triangle
                w = h_[:, a] / np.where(h_[:, a] == h_[:, b], 1, h_[:, a] - h_[:, b])
                seg.append(np.where((h_[:, a] * h_[:, b] < 0)[:, None], t_[:, a, :2] + w[:, None] * (t_[:, b, :2] - t_[:, a, :2]), np.nan))
            seg = np.stack(seg, 1)
            seg = seg[~np.isnan(seg[:, :, 0])].reshape(-1, 2, 2)
            y0, y1 = seg[:, 0, 1], seg[:, 1, 1]
            inside = np.zeros((len(px), len(py)), int)
            for k, y in enumerate(py):               # even and odd crossings along x
                c = (y0 > y) != (y1 > y)
                if c.any():
                    x = seg[c, 0, 0] + (y - y0[c]) / (y1[c] - y0[c]) * (seg[c, 1, 0] - seg[c, 0, 0])
                    inside[:, k] = (x[None] > px[:, None]).sum(1)
            out[i] |= inside % 2 == 1
    return out


def read_geometry():
    f, g = D.FINS, {}
    if not REG:
        D.build(ctx=False)
    part = {p.name: p.shape for p in REG}
    lid, fins = D.lid()
    body, dome_in = D.body(), D.dome_solid(D.DOME['wall'])
    n = D.NFIN
    full = n * f['t'] * (f['x1'] - f['x0']) * (f['z1'] - D.ZL + .2)
    g['fins'] = dict(count=n, height=f['z1'] - D.ZL, t=f['t'], pitch=f['p'], x=(f['x0'], f['x1']), y=(f['y0'] - f['t'] / 2, f['y1'] + f['t'] / 2), cut_away_share=1 - fins.val().Volume() / full)
    gr = cut(D.rear_grille(), 0, -D.A + 2.5)[0]
    ring = shapely.union_all([shapely.Point(sy * D.FAN_Y, D.FAN_Z).buffer(38, 64).difference(shapely.Point(sy * D.FAN_Y, D.FAN_Z).buffer(15, 64)) for sy in (1, -1)])      # rotor rings of the two fans
    g['grille_free_cm2'] = ring.difference(gr).area / 100            # only these slots carry air, the fan stands 1 mm in front of them
    sens = sum(sorted(P.SENS[q]['size'])[-1] * sorted(P.SENS[q]['size'])[-2] for q in D.RAD) + len(D.CAM) * 32 ** 2
    g['side_open_m2'] = (.6 * sens + 162 * 83.5) / 1e6               # radar faces and camera windows pass 40 % of the heat of bare wall (gap around the sensors, A), the grille none
    g['fan_front_gap_mm'] = (D.XR - 4) - D.FAN_X[1]
    g['mass_kg'] = {'lid and fins': (lid.val().Volume() + fins.val().Volume()) * P.MAT['6063'] * 1e-9, 'body': body.val().Volume() * P.MAT['6061'] * 1e-9}
    solid = fuse([D.pocket(q, D.WALL) for q in D.RAD] + [D.cam_hole(q, grow=3) for q in D.CAM] + [D.fan_bay(D.WALL)])
    ant = [shapely.box(u['pos'][0] - u['size'][0] / 2, -u['size'][1] / 2, u['pos'][0] + u['size'][0] / 2, u['size'][1] / 2) for u in D._ant]
    ant_z = (D._ant[0]['pos'][2] - D._ant[0]['size'][2] / 2, D._ant[0]['pos'][2] + D._ant[0]['size'][2] / 2)
    nx, ny = int(round(416 / DX)), int(round(400 / DX))
    x, y = (np.arange(nx) + .5) * DX - nx * DX / 2, (np.arange(ny) + .5) * DX - ny * DX / 2
    sub = np.array([-DX / 4, DX / 4])
    XX, YY = np.meshgrid((x[:, None] + sub).ravel(), (y[:, None] + sub).ravel(), indexing='ij')
    ras = lambda p: shapely.contains_xy(p, XX, YY).reshape(nx, 2, ny, 2).mean((1, 3))
    # open height of both layers above the lid
    shell = shapely.Polygon(D.outline(D.WALL))
    out = {'F': [], 'T': []}
    for k, z, dz in [('F', D.ZL + 3 + 6 * i, 6.0) for i in range(6)] + [('T', D.COVER[1] + .5, 1.0)] + [('T', D.ZR + 2 + 4 * i, 4.0) for i in range(11)]:
        p = shell if z < D.ZR + .8 else cut(dome_in, 2, z)[0]
        if z < D.ZR:
            p = p.difference(cut(solid, 2, z)[0])
        if ant_z[0] < z < ant_z[1]:
            p = p.difference(shapely.union_all(ant))
        out[k].append(ras(p) * dz)
    g['HF'], g['HT'] = sum(out['F']) / 1e3, sum(out['T']) / 1e3
    g['HF'][g['HF'] < .009] = 0
    g['HT'][g['HT'] < .004] = 0
    for h in (g['HF'], g['HT']):
        h[x < -160, :] = 0                           # fan bay
    plate = cut(lid, 2, D.ZL - 1)[0]                 # seats of the lidar posts, cable glands and screws sit in holes of the lid. They are filled with metal, so they count as lid
    plate = shapely.union_all([shapely.Polygon(q.exterior) for q in (plate.geoms if hasattr(plate, 'geoms') else [plate])])
    g['lid'] = ras(plate) > .5
    g['lid_area_m2'] = plate.area / 1e6
    ol = D.outline(0)
    g['top_area_m2'], g['perimeter_m'] = ol.area / 1e6, ol.length / 1e3
    # sealed space: free height of four levels, openings between them, thickness of the floor
    names = [p.name for p in REG if (p.group == 'boards' and not p.name.startswith(('rk_nav', 'nav_'))) or p.name.startswith('cam_shelf')]
    zs = [z + 1 for z in np.arange(FLOOR, D.ZS, 2.0)]
    gate = (52.8, 54.8, 66.5, LAYERS[3])             # planes of RK-PWR, RK-NET, RK-CAR with the camera boards, and the last level
    fx, fy_ = XX[:, 0], YY[0]
    metal = np.any([filled(part[q], [*zs, *gate], fx, fy_) for q in names], axis=0)
    space = shapely.Polygon(D.outline(D.WALL)).intersection(shapely.box(D.XR, -D.B, D.XF, D.B))
    free = []
    for i, z in enumerate([*zs, *gate]):
        p = space.difference(cut(solid, 2, z)[0])
        if z > P.TTP_Z:
            mx, my = P.c2k(*P.MODULE_C)
            p = p.difference(shapely.box(mx - 49, my - 42, mx + 49, my + 42))                # pedestal of the lid
        free.append((shapely.contains_xy(p, XX, YY) & ~metal[i]).reshape(nx, 2, ny, 2).mean((1, 3)))
    sum_ = lambda a, b: sum(free[i] * 2.0 for i, z in enumerate(zs) if a < z < b) / 1e3
    g['HI'] = np.array([sum_(a, b) for a, b in zip(LAYERS[:-1], LAYERS[1:])])
    g['HI'][g['HI'] < .002] = 0
    k = len(zs)
    g['VI'] = np.array([np.minimum(free[k], free[k + 1]), free[k + 2], free[k + 3]])         # open share between the levels
    tf = sum(ras(cut(body, 2, z)[0]) * 2.0 for z in np.arange(D.Z0 + 1, 58, 2.0)) / 1e3
    g['foot'] = ras(ol) > .5
    g['tfloor'] = np.where(g['foot'], np.maximum(tf, .002), 0)
    g['space_area_m2'] = space.difference(cut(solid, 2, 92.0)[0]).area / 1e6
    # is the place of the inside fan free?
    s = IFAN['size'] / 2
    box = bx(IFAN['x'] - s, IFAN['x'] + s, IFAN['y'] - s, IFAN['y'] + s, *IFAN['z'])
    g['inside_fan_overlap_mm3'] = {p.name: v for p in REG if p.group in ('box', 'boards', 'sensors') and not p.name.startswith('fan_inside')
                                   for v in [sum(q.Volume() for q in cq.Workplane(obj=p.shape).intersect(box).solids().vals())] if v > .1}
    g['x'], g['y'] = x / 1e3, y / 1e3
    XC, YC = np.meshgrid(x, y, indexing='ij')
    g['edge_mm'] = shapely.distance(ol.exterior, shapely.points(XC, YC))
    g['module'] = P.c2k(*P.MODULE_C)
    g['ped'] = dict(lx=98.0, ly=84.0, h=D.ZS - P.TTP_Z - D.GEL)
    fy = g['fins']['y']
    g['fin_mask'] = (XC > f['x0']) & (XC < f['x1']) & (YC > fy[0]) & (YC < fy[1])
    g['XC'], g['YC'] = XC / 1e3, YC / 1e3
    # wall ring: points along the outline
    nr = int(round(ol.length / DX))
    pts = np.array([ol.exterior.interpolate(i / nr, normalized=True).coords[0] for i in range(nr)])
    g['ring'], g['ring_d'] = pts / 1e3, ol.length / nr / 1e3
    return g


# ------------------------------------------------------------------ heat budget
def budget(var, p=None):
    """Worst-case heat in the pod for a module power p, W. Same sums as analysis/power.py, from spec.yaml, shared out to the boards."""
    b, e = SPEC['power']['budget_w'], SPEC['power']['efficiency']
    p = float(b['module'][var] if p is None else p)
    buck = p * (1 / e['module_buck'] - 1)
    rails = b['carrier_other'] + b['nvme'] + b['sfp_10gbase_t'] + b['rk_net'] + b['rk_nav']
    cams = (b['cameras'] + b['camera_boards']) / e['camera_buck']
    bus = p + buck + rails / e['carrier_rails'] + cams + b['lidar'] + b['radar'] + b['fans']
    boards = {'RK-CAR': buck + rails * (1 / e['carrier_rails'] - 1) + b['carrier_other'] + b['sfp_10gbase_t'], 'RK-NET': float(b['rk_net']), 'RK-CAM4-A': b['camera_boards'] / 2, 'RK-CAM4-B': b['camera_boards'] / 2,
              'RK-PWR': bus * (1 / e['main_converter'] - 1) + cams - b['cameras'] - b['camera_boards'] + b['supervisor_and_cabin']}
    return dict(module=p, boards=boards, nvme=float(b['nvme']), cameras=float(b['cameras']), radars=float(b['radar']), lidar=float(b['lidar']), nav=float(b['rk_nav']), bus=bus, battery=bus / e['main_converter'] + b['supervisor_and_cabin'])


next(q for q in BT.PADS if q['n'] == 'P1')['at'] = (167, 193, 66, 93)            # decided after the board audit: the copper pads of U11 reach y = 92.75


def pads():
    """Heat that each gap pad takes, as share of the loss of its board, and where it lands. From board_temperatures.py at 70 C air."""
    out = {}
    for v in VARS:
        r, q, _ = BT.solve(v)
        own = {n: sum(s.w) for n, s in r.items()}
        out[v] = {}
        for p in BT.PADS:
            for side in ('A', 'B') if p['b'] == 'rk-cam4' else ('',):
                box = BT.kit_box(p) if side != 'B' else (82., 108., -49., -31.)
                name = {'rk-car': 'RK-CAR', 'rk-net': 'RK-NET', 'rk-pwr': 'RK-PWR', 'rk-nav': 'RK-NAV', 'rk-cam4': 'RK-CAM4-' + side}[p['b']]
                out[v][p['n'] + side] = dict(board=name, share=q[p['n']] / own[p['b']], to={'shelf': 'floor', 'lid_near': 'lid', 'plate': 'plate'}.get(p['to'], p['to']), box=box)
    return out


PADS = pads()
BOX = {**{k: v for k, v in P.rects().items()}}                        # x0, x1, y0, y1 in mm
LEVEL = {'RK-CAR': (1, 2), 'RK-CAM4-A': (1, 2), 'RK-CAM4-B': (1, 2), 'RK-NET': (0, 1), 'RK-PWR': (0, 1)}      # levels of air below and above each board

DESIGN = dict(cover=True, slot=D.SLOT, slot_zone='front', fin_h=None, pitch=None, base=D.ZL - D.ZS, fan='fan', spread=1.0, grille=1.0, tim='tim_gel', foul=1.0, posts=True,
              pads=True, ifan=.5, baffle=False, lid_ribs=1.0, floor_ribs=1.0, under_ribs=1.0)
# ifan: speed of the inside fan, 1 = full. baffle: sheet between fan and rear part of the space. ribs: factor on the area for convection


class Pod:
    """Flow networks and heat balance of one variant."""

    def __init__(s, g, **kw):
        s.g, s.o = g, {**DESIGN, **kw}
        s.t, s.p = g['fins']['t'] / 1e3, (s.o['pitch'] or g['fins']['pitch']) / 1e3
        s.H = (s.o['fin_h'] or g['fins']['height']) / 1e3
        s.b = s.p - s.t
        s.Dh = 2 * s.b * s.H / (s.b + s.H)
        s.sig = s.b / s.p
        s.L = (g['fins']['x'][1] - g['fins']['x'][0]) / 1e3
        s.HF, s.HT = g['HF'].copy(), g['HT'].copy()
        dh = s.H - g['fins']['height'] / 1e3
        s.HF = np.where(s.HF > 0, s.HF + dh, 0)
        s.HT = np.where(s.HT > 0, np.maximum(s.HT - dh, .004), 0)
        if s.o['posts']:                             # lidar posts, two in line with the air each: two strips of 14 mm carry no air
            for px, py in D.POSTS:
                s.HF[(np.abs(g['XC'] - px / 1e3) < .0041) & (np.abs(g['YC'] - py / 1e3) < .0071)] = 0
        s.build()
        s.inside()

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
        cp = [0.0] * len(lk)
        wide = s.o['slot_zone'] == 'front half'      # front, both front corners and the sides up to x = 0, else front and corners only
        sel = (g['edge_mm'] > 4) & (g['edge_mm'] < 4 + 1.15 * DX) & (g['XC'] > (0 if wide else D.SLOT_X / 1e3)) & (idT >= 0)
        run = 2 * (D.B - D.CH) + 2 * math.sqrt(2) * D.CH + (2 * (D.A - D.CH) if wide else 0)
        s.A_in = run / 1e3 * s.o['slot'] / 1e3 * A['lip']
        for i, j in zip(*np.where(sel)):
            lk.append((idT[i, j], -1, 0, s.A_in / sel.sum(), 0, A['k_slot'] * s.o['foul']))
            front, side = x[i] > .19 and abs(y[j]) < .125, abs(y[j]) > .18 and x[i] < .135
            cp.append(A['cp_front'] if front else A['cp_side'] if side else A['cp_corner'])
        s.A_open = .166 * min((D.COVER[0] if s.o['cover'] else D.ZR) - D.ZL, s.H * 1e3 + 1) / 1e3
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
            lk.append((a, -2, 0, s.A_open * q / w, 0, A['k_bay']))
            cp.append(0.0)
        L = np.array(lk)
        s.i, s.j, s.kind, s.Ar, s.len, s.K, s.cp = L[:, 0].astype(int), L[:, 1].astype(int), L[:, 2].astype(int), L[:, 3], L[:, 4], L[:, 5], np.array(cp)
        s.v = np.full(len(L), 1.0)
        s.dirx = np.isin(s.kind, (0, 1)) & (s.j >= 0) & (s.cx[s.i] != s.cx[np.maximum(s.j, 0)])
        nfin = fin.any(0).sum()
        s.fin_face = nfin * d * s.H * s.sig
        s.mid = (s.kind == 1) & np.isin(s.i, idF[int(np.argmin(abs(x))), :])

    # ---- sealed space
    def inside(s):
        """Air loop of the inside fan. Every loss grows with the square of the flow, so one solution at 1 m3/s scales to all speeds."""
        g, d = s.g, DX / 1e3
        X, Y = g['XC'], g['YC']
        H, V = g['HI'].copy(), g['VI'].copy()
        half = IFAN['size'] / 2e3
        foot = (np.abs(X - IFAN['x'] / 1e3) < half) & (np.abs(Y - IFAN['y'] / 1e3) < half)
        r = np.hypot(X - IFAN['x'] / 1e3, Y - IFAN['y'] / 1e3)
        ring = (r < .029) & (r > .012)
        if s.o['ifan']:
            H[1][foot] = H[2][foot] = 0
            V[0][foot] = V[1][foot] = V[2][foot] = 0
            if s.o['baffle']:
                V[1] = np.where(X > P.rects()['RK-CAR'][1] / 1e3 - .004, V[1] * .05, V[1])          # 5 % leaks past the sheet (A)
        ids = -np.ones(H.shape, int)
        ids[H > 0] = np.arange((H > 0).sum())
        n = s.nI = int((H > 0).sum())
        s.idI, s.HIo = ids, H
        a_, b_, ar, le, k_ = [], [], [], [], []
        for q0, q1, h in ((ids[:, :-1], ids[:, 1:], np.minimum(H[:, :-1], H[:, 1:])), (ids[:, :, :-1], ids[:, :, 1:], np.minimum(H[:, :, :-1], H[:, :, 1:]))):
            m = (q0 >= 0) & (q1 >= 0)
            a_.append(q0[m]); b_.append(q1[m]); ar.append(h[m] * d); le.append(np.full(m.sum(), d)); k_.append(np.zeros(m.sum()))
        for l in range(3):
            m = (ids[l] >= 0) & (ids[l + 1] >= 0) & (V[l] > .02)
            a_.append(ids[l][m]); b_.append(ids[l + 1][m]); ar.append(V[l][m] * d * d); le.append(np.zeros(m.sum())); k_.append(np.full(m.sum(), A['k_level']))
        s.Ii, s.Ij, s.IA, s.Il = (np.concatenate(q) for q in (a_, b_, ar, le))
        s.Iq, s.Ispeed, s.R_in = np.zeros(len(s.Ii)), np.zeros(n), 0.0
        s.jet = np.zeros(n, bool)
        lo, hi = ids[0][ring & (ids[0] >= 0)], ids[3][ring & (ids[3] >= 0)]
        s.jet[hi] = True
        s.ilo, s.ihi = lo, hi
        if s.o['ifan']:
            K = A['k_in'] * s.Il + np.concatenate(k_) + 1e-3
            src = np.zeros(n)
            src[lo] -= 1 / len(lo); src[hi] += 1 / len(hi)
            v = np.full(len(s.Ii), 1.0)
            for k in range(60):
                c = s.IA / (.5 * 1.03 * K * np.maximum(np.abs(v), 1e-4))
                M = coo_matrix((np.r_[c, c, -c, -c, np.full(n, 1e-9)], (np.r_[s.Ii, s.Ij, s.Ii, s.Ij, np.arange(n)], np.r_[s.Ii, s.Ij, s.Ij, s.Ii, np.arange(n)])), shape=(n, n)).tocsc()
                p = splu(M).solve(src)
                vn = c * (p[s.Ii] - p[s.Ij]) / s.IA
                if k > 8 and np.abs(vn - v).max() < 1e-3 * np.abs(vn).max():
                    break
                v = np.sign(vn) * np.sqrt(np.abs(vn) * np.maximum(np.abs(v), 1e-6))
            s.v1 = vn
            s.R_in = float(p[hi].mean() - p[lo].mean())                                              # Pa at 1 m3/s

    def inside_flow(s, ta):
        """Operating point of the inside fan at speed s.o['ifan'] and the air speeds that follow from it."""
        f = s.o['ifan']
        if not f:
            return dict(flow_m3h=0.0, pressure_pa=0.0, power_w=0.0)
        dens = air(ta)[0] / 1.204
        have = lambda q: (float(CURVE(min(q / (A['ifan_q'] * f), 1))) * A['ifan_p'] * A['ifan_system'] * f ** 2 - s.R_in / 1.03 * 1.204 * q * q) * dens
        q = brentq(have, 1e-6, A['ifan_q'] * f)
        s.Iq = s.v1 * s.IA * q
        sp, w = np.zeros(s.nI), np.zeros(s.nI)
        for e in (s.Ii, s.Ij):
            np.maximum.at(sp, e, np.abs(s.v1) * q * (s.Il > 0))
        s.Ispeed = sp
        s.Ispeed[s.jet] = q / (math.pi * (.029 ** 2 - .015 ** 2))
        ny = np.isin(s.Ii, s.idI[:, int(np.argmin(np.abs(s.g['x'] + .060))), :]) & (s.Il > 0) & np.isin(s.Ij, s.idI[:, int(np.argmin(np.abs(s.g['x'] + .060))) + 1, :])
        return dict(flow_m3h=q * 3600, pressure_pa=s.R_in * q * q * dens, power_w=A['ifan_w'] * f ** 3 * dens, flow_behind_carrier_m3h=float(np.abs(s.Iq[ny]).sum() / 2 * 3600), jet_m_s=float(s.Ispeed[s.jet].max()))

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
        m = np.sqrt(2 * h / (A['k_lid'] * s.t))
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

    def heat(s, ta, op, driving=False, absorb=None, p=None, sun=1.0, extra=None):
        """Steady temperatures of both variants. p: module power, one value or one per variant. extra: more loss per board, W, one dict per variant.
        Unknowns: lid plate cells, air above the lid, floor cells, wall ring (three rows), air inside, board cells, dome."""
        g, o, d = s.g, s.o, DX / 1e3
        still, k = op['mode'] == 'still', 1 if driving else 0
        absorb = A['a_new'] if absorb is None else absorb
        rho, mu, kf, cp = air(ta + 5)
        p = p if isinstance(p, dict) else {v: p for v in VARS}
        B = {v: budget(v, p[v]) for v in VARS}
        for v, e in (extra or {}).items():
            for q, w in e.items():
                B[v]['boards'][q] += w
        qm = np.array([B[v]['module'] for v in VARS])
        both = lambda f: np.array([f(B[v]) for v in VARS], float)
        fi = s.inside_flow(ta + 20)
        X, Y = g['XC'], g['YC']
        inbox = lambda b: (X > b[0] / 1e3) & (X < b[1] / 1e3) & (Y > b[2] / 1e3) & (Y < b[3] / 1e3)
        lid, foot, nr = g['lid'], g['foot'], len(g['ring'])
        nl, nA, nf, nI = int(lid.sum()), s.n, int(foot.sum()), s.nI
        il, iF, iP = (-np.ones(lid.shape, int) for _ in range(3))
        il[lid] = np.arange(nl)
        iF[foot] = nl + nA + np.arange(nf)
        iR = nl + nA + nf + np.arange(3 * nr).reshape(3, nr)             # rows: wall beside the space, wall at the lid, wall above the lid
        iA = nl + nA + nf + 3 * nr                                       # first cell of the air inside
        N = iA + nI
        iB = {}
        for n, b in BOX.items():                                         # RK-NET and RK-CAR lie above each other, so every board has its own numbers
            m = inbox(b)
            iB[n] = -np.ones(lid.shape, int)
            iB[n][m] = N + np.arange(m.sum())
            N += int(m.sum())
        iD, N = N, N + 1
        R, Cc, V = [], [], []
        rhs = np.zeros((N, 3))                       # column 0: 1 W in the module, columns 1 and 2: everything else for T4000 and T5000
        out_a, out_g, out_t = [], [], []             # conductances to the outside, for the energy balance

        def con(a, b, val):                          # conductance between unknowns
            a, b, val = np.broadcast_arrays(np.atleast_1d(a), np.atleast_1d(b), np.atleast_1d(np.asarray(val, float)))
            R.extend((a, a, b, b)); Cc.extend((a, b, b, a)); V.extend((val, -val, val, -val))

        def gnd(a, val, t):                          # conductance to a fixed temperature
            a, val, t = np.broadcast_arrays(np.atleast_1d(a), np.atleast_1d(np.asarray(val, float)), np.atleast_1d(np.asarray(t, float)))
            R.append(a); Cc.append(a); V.append(val)
            for c in (1, 2):
                np.add.at(rhs[:, c], a, val * t)
            out_a.append(a); out_g.append(val); out_t.append(t)
        heat_in = np.zeros(2)

        def put(cells, w):                           # w: one value, or one per variant
            nonlocal heat_in
            w = np.broadcast_to(np.asarray(w, float), 2)
            for c in (0, 1):
                np.add.at(rhs[:, c + 1], np.atleast_1d(cells), w[c] / np.size(cells))
            heat_in = heat_in + w

        def spot(ids, b):                            # cells of a pad, at least the nearest one
            c = ids[inbox(b)]
            c = c[c >= 0]
            return c if len(c) else ids[np.unravel_index(np.argmin(np.hypot(X - (b[0] + b[1]) / 2e3, Y - (b[2] + b[3]) / 2e3) + 9.0 * (ids < 0)), ids.shape)].reshape(1)

        def spread(ids, kt):                         # conduction in a plate, kt = conductivity x thickness, W/K
            for a, b, ka, kb in ((ids[:-1], ids[1:], kt[:-1], kt[1:]), (ids[:, :-1], ids[:, 1:], kt[:, :-1], kt[:, 1:])):
                m = (a >= 0) & (b >= 0)
                con(a[m], b[m], 2 * ka[m] * kb[m] / (ka[m] + kb[m]))
        tin = ta + (0 if driving else A['intake_k'] * sun)
        mx, my = [v / 1e3 for v in g['module']]
        lx, ly = g['ped']['lx'] / 1e3, g['ped']['ly'] / 1e3
        wm = np.clip((lx / 2 - np.abs(X - mx)) / d + .5, 0, 1) * np.clip((ly / 2 - np.abs(Y - my)) / d + .5, 0, 1)
        # lid plate and floor
        tb = np.full(lid.shape, o['base'] / 1e3)
        if o['spread'] > 1:                          # heat pipes or vapour chamber in a 200 x 200 mm field
            tb = np.where((np.abs(X - .001) < .100) & (np.abs(Y - .025) < .100), tb * o['spread'], tb)
        spread(il, A['k_lid'] * (tb + .5 * g['ped']['h'] / 1e3 * (wm > .5)))        # half of the pedestal height counts for spreading
        spread(iF, A['k_body'] * np.maximum(g['tfloor'], 1e-3))
        pad_ = np.pad(lid, 1)
        edge = lid & ~(pad_[2:, 1:-1] & pad_[:-2, 1:-1] & pad_[1:-1, 2:] & pad_[1:-1, :-2])
        # fins and bare plate to the air of the fin layer
        ux, uy = s.speeds()
        ut = np.hypot(ux, uy)
        a_c = d * d
        hfin = np.full(nA, A['still_h'][0]) if still else s.h_fin(ux, ta + 5)
        hs = hfin * (2 * s.eta(hfin) * s.H + s.b) / s.p
        hpl = A['still_h'][1] if still else A['h_plate']
        m = lid & (s.idF >= 0)
        con(il[m], nl + s.idF[m], np.where(s.fin[m], hs[s.idF[m]], hpl) * a_c)
        m = (s.idF >= 0) & (s.idT >= 0)
        if o['cover']:
            q = m & s.under
            con(nl + s.idF[q], nl + s.idT[q], (2.5 if still else 8.0) * a_c)        # through the cover sheet
        elif not still:
            q = m & s.fin
            con(nl + s.idF[q], nl + s.idT[q], rho * cp * A['tip_mix'] * ut[s.idT[q]] * a_c * s.sig)
        # air above the lid: upwind transport and some mixing between neighbours
        mix = 30.0 if still else .3                  # W/mK, eddy conductivity
        C = rho * cp * s.q
        m = s.j >= 0
        up, dn = np.where(C[m] > 0, s.i[m], s.j[m]), np.where(C[m] > 0, s.j[m], s.i[m])
        R.extend((nl + dn, nl + dn)); Cc.extend((nl + dn, nl + up)); V.extend((np.abs(C[m]), -np.abs(C[m])))
        con(nl + s.i[m], nl + s.j[m], mix * s.Ar[m] / np.maximum(s.len[m], .03) + 1e-6)
        m = (s.j < 0) & (C < 0)                      # air comes in from outside
        R.append(nl + s.i[m]); Cc.append(nl + s.i[m]); V.append(-C[m])
        for c in (1, 2):
            np.add.at(rhs[:, c], nl + s.i[m], -C[m] * tin)
        if still:                                    # exchange of the warm air under the dome through the slot by buoyancy
            q = .6 * s.A_in / 3 * math.sqrt(9.81 * .028 * 30 / 340)
            m = np.unique(s.i[s.j == -1])
            gnd(nl + m, rho * cp * q / len(m), tin)
        # dome
        At = g['top_area_m2']
        con(nl + s.idT[s.idT >= 0], iD, (A['still_h'][2] if still else A['h_dome_in']) * a_c)
        h_side, h_floor = A['still_h'][3:] if still and not driving else (A['h_side'][k], A['h_floor'][k])
        gnd(iD, A['h_dome'][k] * At, ta)
        gnd(iD, 4 * .9 * SIGMA * (ta + 10 + 273.15) ** 3 * At, ta - 15)             # sky
        put(iD, absorb * A['solar'] * sun * At)
        # body: wall ring on the floor
        rd, w_t = g['ring_d'], D.WALL / 1e3
        cells = np.argwhere(foot)
        xy = cells * d + np.array([g['x'][0], g['y'][0]])
        c_ = cells[((xy[None] - g['ring'][:, None]) ** 2).sum(2).argmin(1)]
        h1, h2, h3 = (D.ZS - D.Z0) / 1e3, (D.ZL - D.ZS) / 1e3, (D.ZR - D.ZL) / 1e3
        kw = A['k_body'] * w_t * rd
        con(iF[c_[:, 0], c_[:, 1]], iR[0], kw / (h1 / 2))
        con(iR[0], iR[1], kw / ((h1 + h2) / 2)); con(iR[1], iR[2], kw / ((h2 + h3) / 2))
        a_side = g['perimeter_m'] * (D.ZR - D.Z0) / 1e3
        bare = 1 - g['side_open_m2'] / a_side
        for r, h in zip(iR, (h1, h2, h3)):
            con(r, np.roll(r, 1), A['k_body'] * w_t * h / rd)
            gnd(r, h_side * bare * rd * h, ta)
            put(r, A['a_body'] * A['side_sun'] * sun * g['perimeter_m'] * h)
        gnd(iF[foot], h_floor * o['under_ribs'] * At / nf, ta + (0 if driving else A['roof_c'] * sun))
        if not still:                                # exhaust air cools the fan bay walls
            ex = np.unique(s.i[s.j == -2])
            fb = iF[foot & (X < -.164) & (np.abs(Y) < .083)]
            con(np.repeat(fb, len(ex)), nl + np.tile(ex, len(fb)), A['g_bay'] / len(ex) / len(fb))
        # joint between lid and body. Edges at the outline go to the wall ring, edges at pockets and fan bay straight down a wall to the floor
        gj = A['h_joint'] * A['land'] / 1e3 * d
        ei, ej = np.where(edge)
        outer = g['edge_mm'][edge] < 14
        rx = np.argmin(((np.c_[X[edge], Y[edge]][:, None] - g['ring'][None]) ** 2).sum(2), 1)
        con(il[edge][outer], iR[1][rx[outer]], gj)
        q = foot[ei, ej] & ~outer
        con(il[ei[q], ej[q]], iF[ei[q], ej[q]], 1 / (1 / gj + h1 / (A['k_body'] * w_t * d)))
        # air inside
        CI = rho * cp * s.Iq
        up, dn = np.where(CI > 0, s.Ii, s.Ij), np.where(CI > 0, s.Ij, s.Ii)
        R.extend((iA + dn, iA + dn)); Cc.extend((iA + dn, iA + up)); V.extend((np.abs(CI), -np.abs(CI)))
        if fi['flow_m3h']:                           # through the fan itself: what leaves the cells below comes out above
            q = rho * cp * fi['flow_m3h'] / 3600
            lo, hi = s.ilo, s.ihi
            R.append(np.r_[iA + hi, np.repeat(iA + hi, len(lo))]); Cc.append(np.r_[iA + hi, np.tile(iA + lo, len(hi))])
            V.append(np.r_[np.full(len(hi), q / len(hi)), np.full(len(hi) * len(lo), -q / len(hi) / len(lo))])
            put(iA + hi, fi['power_w'])
        con(iA + s.Ii, iA + s.Ij, A['k_mix'] / np.where(s.Il > 0, d, .013) * s.IA)
        hc = (A['h_nat'] ** 3 + (A['h_forced'] * np.sqrt(s.Ispeed)) ** 3) ** (1 / 3)
        for l, ids, rib in ((3, il, o['lid_ribs']), (0, iF, o['floor_ribs'])):
            m = (s.idI[l] >= 0) & (ids >= 0)
            con(iA + s.idI[l][m], ids[m], hc[s.idI[l][m]] * a_c * np.broadcast_to(rib(X, Y) if callable(rib) else rib, lid.shape)[m])
        for l in range(4):                           # outer walls
            q = np.pad(s.idI[l], 1, constant_values=-1)
            m = (s.idI[l] >= 0) & ((q[2:, 1:-1] < 0) | (q[:-2, 1:-1] < 0) | (q[1:-1, 2:] < 0) | (q[1:-1, :-2] < 0)) & (g['edge_mm'] < 20)
            rr = np.argmin(((np.c_[X[m], Y[m]][:, None] - g['ring'][None]) ** 2).sum(2), 1)
            con(iA + s.idI[l][m], iR[0][rr], hc[s.idI[l][m]] * d * s.HIo[l][m])
        # boards: cells with conduction in the copper, air on both sides, radiation to lid, floor or the next board. Heat of the pads goes straight into the metal
        over = np.zeros(lid.shape, bool)
        for n, b in BOX.items():
            m, ids = inbox(b), iB[n]
            over |= m
            spread(ids, np.full(lid.shape, A['kt_board']))
            w = both(lambda q: q['boards'][n])
            if n == 'RK-CAR' and not o['pads']:
                w = w + both(lambda q: q['nvme'])    # without its pad the drive heats the board and the air around it
            if o['pads']:
                share = {q: np.array([PADS[v][q]['share'] for v in VARS]) for q in PADS[VARS[0]] if PADS[VARS[0]][q]['board'] == n}
                for q, r in share.items():
                    u = PADS[VARS[0]][q]
                    put(spot(il if u['to'] == 'lid' else iF, u['box']), r * w)
                w = w * (1 - sum(share.values()))
            put(ids[m], w)
            lo_, hi_ = LEVEL[n]
            under_mod = (wm > .5) & (n == 'RK-CAR')
            for l in (lo_, hi_):
                q = m & (s.idI[l] >= 0) & ~(under_mod & (l == hi_))
                con(ids[q], iA + s.idI[l][q], hc[s.idI[l][q]] * a_c)
            top = m & lid & ~under_mod
            if n == 'RK-NET':
                q = m & (iB['RK-CAR'] >= 0)
                con(ids[q], iB['RK-CAR'][q], A['h_rad'] * a_c)
                top &= iB['RK-CAR'] < 0
            con(ids[top], il[top], A['h_rad'] * a_c)
            low = m & foot & ((iB.get('RK-NET', ids * 0 - 1) < 0) | (n != 'RK-CAR'))
            con(ids[low], iF[low], A['h_rad'] * a_c)
            if under_mod.any():                      # 5.5 mm of air below the module, its underside 8 K above its plate (A)
                q = m & under_mod
                con(ids[q], il[q], 10.0 * a_c)
                for c in (1, 2):
                    np.add.at(rhs[:, c], ids[q], 80.0 * a_c); np.add.at(rhs[:, c], il[q], -80.0 * a_c)
        if o['pads']:
            put(spot(iF, BT.SSD['kit']), both(lambda q: q['nvme']))
        m = lid & foot & ~over & (g['HI'].sum(0) > 0)
        con(il[m], iF[m], A['h_rad'] * a_c)
        # sensors
        pw = sum(P.SENS[e]['power_w_max'] for e in D.RAD)
        for q in D.RAD:
            u = P.SENS[q]
            r = np.argsort(((g['ring'] - np.array(u['pos'][:2]) / 1e3) ** 2).sum(1))[:14]
            put(iR[:2, r].ravel(), (1 - A['radar_own'][k]) * u['power_w_max'] / pw * both(lambda q: q['radars']))
        for q in D.CAM:
            r = np.argsort(((g['ring'] - np.array(P.SENS[q]['pos'][:2]) / 1e3) ** 2).sum(1))[:5]
            put(iR[2, r], both(lambda q: q['cameras']) / len(D.CAM))
        rhs[il[lid], 0] += (wm / wm[lid].sum())[lid]
        M = splu(coo_matrix((np.concatenate(V), (np.concatenate(R), np.concatenate(Cc))), shape=(N, N)).tocsc())
        posts = [il[np.unravel_index(np.argmin((X - px / 1e3) ** 2 + (Y - py / 1e3) ** 2 + 9 * ~lid), lid.shape)] for px, py in D.POSTS]
        e = np.zeros(N); e[posts] = 1 / len(posts)
        u, z = M.solve(rhs[:, 0]), M.solve(e)
        leave = (s.j < 0) & (C > 0)
        mcp = float(C[leave].sum())
        neck = nl + s.idT[(np.abs(X) < .032) & (np.abs(Y) < .032) & (s.idT >= 0)]
        con_m = wm[lid] > .5
        rj = A[o['tim']] / (lx * ly * 1e4) + g['ped']['h'] / 1e3 / (A['k_lid'] * lx * ly) + (.010 if o['spread'] > 1 else 0)     # solder and wick of the heat pipes, A
        vol = np.zeros(nI)
        for l in range(4):
            vol[s.idI[l][s.idI[l] >= 0]] = s.HIo[l][s.idI[l] >= 0]
        res = {}
        for c, v in enumerate(VARS):
            T = u * qm[c] + M.solve(rhs[:, c + 1])
            carried = lambda: float((C[leave] * (T[nl + s.i[leave]] - tin)).sum())
            back = lambda: 0.0 if driving or mcp <= 0 else A['recirc'] * carried() / mcp        # outlet air drawn in again
            li = lidar_plate(ta, float(T[posts].mean() + back()), float(z[posts].mean()), float(T[neck].mean() + back()), B[v]['lidar'], B[v]['nav'], driving, sun)
            T = T + z * li['heat_into_lid_w']        # heat of the lidar goes down the posts into the lid
            rec = back()
            lost = carried() + sum(float((q * (T[a] - t)).sum()) for a, q, t in zip(out_a, out_g, out_t))
            T_ = T + rec
            tl, TA, TF = T_[:nl], T_[iA:iA + nI], T_[iF[foot]]
            plate = float(tl[con_m].max())
            ttp = plate + rj * qm[c]
            at = {}
            for n in BOX:                            # air on both sides of each board
                q = np.concatenate([s.idI[l][(iB[n] >= 0) & (s.idI[l] >= 0)] for l in LEVEL[n]])
                at[n] = float((TA[q] * vol[q]).sum() / vol[q].sum())
            fb = {n: float(T_[spot(il if q['to'] == 'lid' else iF, q['box'])].mean()) for n, q in PADS[v].items() if q['to'] in ('lid', 'floor')}
            fb['SSD'] = float(T_[spot(iF, BT.SSD['kit'])].mean())
            res[v] = dict(module_w=float(qm[c]), ttp_c=ttp, limit_c=LIM[v], margin_k=LIM[v] - ttp, highest_ambient_c=ta + LIM[v] - ttp, module_w_at_limit=max(0.0, qm[c] + (LIM[v] - ttp) / (u[:nl][con_m].max() + rj)),
                          heat_in_pod_w=qm[c] + sum(B[v]['boards'].values()) + sum(B[v][q] for q in ('nvme', 'cameras', 'radars', 'lidar', 'nav')), heat_to_air_stream_w=carried(),
                          rise_k=dict(intake=tin - ta + rec, fins_and_air=float(tl.mean()) - tin - rec, spreading=plate - float(tl.mean()), joint=rj * qm[c]),
                          lid_mean_c=float(tl.mean()), box_air_c=float((TA * vol).sum() / vol.sum()), box_air_max_c=float(TA.max()), air_at_boards_c=at, board_mean_c={n: float(T_[iB[n][iB[n] >= 0]].mean()) for n in BOX},
                          floor_c=float(TF[(g['tfloor'][foot] < .006)].mean()), under_pads_c=fb, walls_c=[float(T_[r].mean()) for r in iR], dome_c=float(T_[iD]), lidar=li, inside_fan=fi,
                          air_flow_m3h=op['q'] * 3600, fin_flow_m3h=op.get('fin_q', 0) * 3600, fin_velocity=op.get('fin_v', 0), fan_pressure_pa=op.get('fan_pressure', 0), dp_grille_pa=op.get('dp_grille', 0),
                          dp_intake_pa=op.get('dp_intake', 0), exhaust_c=tin + rec + (carried() / mcp if mcp else 0), h_fin=float(hfin[s.idF[s.fin]].mean()), balance_error_w=float(qm[c] + heat_in[c] + li['heat_into_lid_w'] - lost))
            s.field = dict(il=il, iF=iF, iA=iA, iB=iB, T=T_)
        return res


# ------------------------------------------------------------------ lidar and RK-NAV on the plate
def plate_area():
    """Surface of lidar plate, collar and cooling rings above the dome, m2: all of it for convection, the outer envelope for radiation."""
    ri, ro, rr = D.COLLAR
    top = P.SENS['L0']['body']['diameter'] / 2
    c = math.pi * (rr ** 2 - top ** 2) + 2 * math.pi * rr * D.PLATE + math.pi * (rr ** 2 - ro ** 2) + 2 * (2 * math.pi * (rr ** 2 - ro ** 2) + 2 * math.pi * rr * 2.5) + 2 * math.pi * ro * 13
    r = math.pi * (rr ** 2 - top ** 2) + 2 * math.pi * rr * 23.5 + math.pi * (rr ** 2 - ro ** 2)
    return c / 1e6, r / 1e6


def lidar_plate(ta, lid_c, lid_k_per_w, neck_c, power, nav, driving=False, sun=1.0, post_d=None, plate=True):
    """Lidar housing and plate as one temperature, on four posts to the lid. lid_c: lid at the posts without this heat, it rises by lid_k_per_w."""
    b = P.SENS['L0']['body']
    dl, hl = b['diameter'] / 1e3, b['height'] / 1e3
    length = (D.NECK_Z - D.PLATE - D.ZL) / 1e3
    gp = len(D.POSTS) * A['k_body'] * math.pi / 4 * ((post_d or D.POST_D) / 1e3) ** 2 / length
    gp = 1 / (1 / gp + lid_k_per_w)
    ac, ar = plate_area() if plate else (0.0, 0.0)
    house = math.pi * dl * hl + math.pi / 4 * dl ** 2
    hc, hr = 40.0 if driving else 6.5, 4 * .9 * SIGMA * (ta + 12 + 273.15) ** 3
    go = hc * (house + ac) + hr * (house + ar)
    gi = 5.0 * math.pi * (D.COLLAR[0] / 1e3) ** 2    # underside inside the collar to the neck air
    q_sun = .5 * A['solar'] * sun * dl * hl          # half absorbed, sun from the side
    t = (power + nav + q_sun + gp * lid_c + go * ta + gi * neck_c) / (gp + go + gi)
    return dict(housing_c=t, heat_into_lid_w=gp * (t - lid_c), post_w_per_k=gp, outside_w_per_k=go, neck_air_c=neck_c)


# ------------------------------------------------------------------ parts on the boards at the air and metal temperatures of the pod
def parts(var, r, top_pad=False):
    """Runs board_temperatures.py with the temperatures of one pod result. Returns the parts that decide."""
    keep = dict(BT.METAL)
    air_, pad_ = r['air_at_boards_c'], r['under_pads_c']
    out = {}
    try:
        L, _ = BT.losses(var)
        p = r['module_w']
        x = (p - 90) / 40
        L['rk-car']['U11'] = (3.9 + 1.8 * x, *L['rk-car']['U11'][1:])
        L['rk-car']['L3'] = (.8 + .3 * x, *L['rk-car']['L3'][1:])
        for n, kit in (('rk-car', 'RK-CAR'), ('rk-net', 'RK-NET'), ('rk-cam4', 'RK-CAM4-A'), ('rk-pwr', 'RK-PWR')):
            t = air_[kit]
            own = [q for q in BT.PADS if q['b'] == n]
            BT.METAL.update(floor=r['floor_c'] - t, lid=r['lid_mean_c'] - t, lid_near=r['lid_mean_c'] + 1.5 - t, shelf=r['floor_c'] + 1.5 - t)
            rise = {q['n']: pad_[q['n'] + ('A' if q['n'] == 'P9' else '')] - t - BT.METAL[q['to']] for q in own if q['n'] + ('A' if q['n'] == 'P9' else '') in pad_}
            if top_pad and n == 'rk-car':
                own = own + [dict(n='P14', b='rk-car', at=(177.7, 181.7, 88.5, 92.5), side='T', t=1.0, k=6.0, boss=27.0, to='lid_near', part='U11', rin=20.0)]
            s = BT.Plate(n, L[n], own, rise=rise, h=None if r['inside_fan']['flow_m3h'] else 10.0)       # less heat to still air (A)
            out[n] = {k: t + v for k, v in s.Tp.items()}
        # RK-NAV: underside to the air of the neck, top to the air under its cover, posts and P13 to the lidar plate. The cover stands on the plate and is taken half way between plate and neck air (A)
        plate, neck = r['lidar']['housing_c'], r['lidar']['neck_air_c']
        t = (8 * neck + 5 * (plate + neck) / 2) / 13
        BT.METAL.update(plate=plate - t)
        s = BT.Plate('rk-nav', L['rk-nav'], [q for q in BT.PADS if q['b'] == 'rk-nav'])
        nav = dict(nav_u4_c=t + s.Tp['U4'], nav_board_max_c=t + float(s.T.max()), nav_board_mean_c=t + float(s.T.mean()), nav_air_c=t)
    finally:
        BT.METAL.clear(); BT.METAL.update(keep)
    return dict(u11_c=out['rk-car']['U11'], u13_c=out['rk-car']['U13'], net_u2_c=out['rk-net']['U2'], cam4_u7_c=out['rk-cam4']['U7'], pwr_q6_c=out['rk-pwr']['Q6'], **nav)


class changed:
    """Assumptions changed for one run."""

    def __init__(s, **k):
        s.k = k

    def __enter__(s):
        s.old = {k: A[k] for k in s.k}
        A.update(s.k)

    def __exit__(s, *a):
        A.update(s.old)


def run(g, kw={}, op={}, ht={}, ta=STRESS):
    s = Pod(g, **kw)
    return s.heat(ta, s.operate(ta, **op), **ht)


def clean(o):
    if isinstance(o, dict):
        return {str(k): clean(v) for k, v in o.items() if not callable(v)}
    if isinstance(o, (list, tuple, np.ndarray)):
        return [clean(v) for v in o]
    if isinstance(o, (bool, np.bool_)):
        return bool(o)
    if isinstance(o, (int, np.integer)):
        return int(o)
    if isinstance(o, (float, np.floating)):
        return float(f'{float(o):.4g}')
    return o


HEAD = f"{'':58s} {'air':>5s} {'plate C':>12s} {'margin K':>12s} {'box air C':>11s} {'at RK-CAR':>11s} {'floor C':>11s} {'lid C':>9s} {'lidar C':>9s} {'W at limit':>11s}"


def line(name, r):
    a, b = (r[v] for v in VARS)
    two = lambda f, w=5, n=0: f'{f(a):{w}.{n}f} {f(b):{w}.{n}f}'
    print(f"{name[:58]:58s} {a['air_flow_m3h']:5.0f} {two(lambda q: q['ttp_c'], 6, 1)} {two(lambda q: q['margin_k'], 6, 1)} {two(lambda q: q['box_air_c'], 5, 1)}  {two(lambda q: q['air_at_boards_c']['RK-CAR'], 5, 1)} "
          f"{two(lambda q: q['floor_c'], 5, 1)} {two(lambda q: q['lid_mean_c'], 4)} {two(lambda q: q['lidar']['housing_c'], 4)} {two(lambda q: q['module_w_at_limit'], 5)}", flush=True)
LOW_V = {'T4000': 4.7, 'T5000': 6.8}                 # W, more loss in RK-PWR at 9.5 V battery: rk-pwr/DESIGN.md section 7 scaled from 300 W to the bus power of each module
U11_MAX = 125.0                                      # C, junction limit of the module supply U11 on RK-CAR (data sheet, see board-temperatures.md)
REAR = dict(cp_front=-.8, cp_corner=-.6, cp_side=-.5)                     # A  wind pressure with wind from behind
HIGH = dict(patm=79500.0)

CASES = {                                            # design changes, operating point, heat options, assumptions
    'standing in the sun': ({}, {}, {}, {}),
    'dirty dome, absorptance 0.6': ({}, {}, dict(absorb=A['a_aged']), {}),
    'intake mesh dirty, four times the loss': (dict(foul=4.0), {}, {}, {}),
    'wind from behind, 36 km/h': ({}, dict(speed=36.0), {}, REAR),
    'altitude 2000 m': ({}, {}, {}, HIGH),
    'battery at 9.5 V': ({}, {}, dict(extra={v: {'RK-PWR': LOW_V[v]} for v in VARS}), {}),
    'driving 100 km/h': ({}, dict(speed=100.0), dict(driving=True), {}),
    'inside fan stopped': (dict(ifan=0), {}, {}, {}),
    'one main fan stopped': ({}, dict(mode='one'), {}, {}),
    'one main fan stopped, module at 86 and 115 W': ({}, dict(mode='one'), dict(p=dict(T4000=86.0, T5000=115.0)), {}),
    'both main fans stopped, driving 100 km/h': ({}, dict(mode='wind', speed=100.0), dict(driving=True), {}),
    'both main fans stopped, driving 50 km/h': ({}, dict(mode='wind', speed=50.0), {}, {}),
    'both main fans stopped, standing': ({}, dict(mode='still'), {}, {}),
    'both main fans stopped, standing, module off': ({}, dict(mode='still'), dict(p=0.001), {}),
}


def case(g, name, ta=STRESS, **ht):
    kw, op, h, ch = CASES[name]
    with changed(**ch):
        return run(g, kw, op, {**h, **ht}, ta)


def held(g, ta, name='standing in the sun', top_pad=True):
    """Module power that keeps the plate and U11 inside their limits, W. Two runs, straight line between them."""
    lo, hi = {'T4000': 60.0, 'T5000': 80.0}, dict(QMOD)
    a, b = case(g, name, ta, p=lo), case(g, name, ta, p=hi)
    out = {}
    for v in VARS:
        at = lambda f, lim: lo[v] + (lim - f(a[v])) * (hi[v] - lo[v]) / (f(b[v]) - f(a[v]))
        u = lambda r: parts(v, r, top_pad)['u11_c']
        q = dict(plate=at(lambda r: r['ttp_c'], LIM[v]), u11=at(u, U11_MAX))
        out[v] = dict(q, held=max(0.0, min(hi[v], *q.values())))
    return out


def u11_rule(g):
    """U11 has no sensor. Straight line for its temperature with P14 from two values the firmware can read: drive temperature and module power."""
    out = {}
    pts = {v: [] for v in VARS}
    for ta, name in ((30.0, 'standing in the sun'), (45.0, 'standing in the sun'), (50.0, 'one main fan stopped'), (45.0, 'driving 100 km/h')):
        for f in (.7, 1.0):
            r = case(g, name, ta, p={v: QMOD[v] * f for v in VARS})
            for v in VARS:
                q = r[v]['under_pads_c']['SSD'] + BT.drive(0.0)[0] - BT.METAL['floor']
                pts[v].append((q, QMOD[v] * f, parts(v, r[v], True)['u11_c']))
    for v in VARS:
        a = np.array(pts[v])
        M = np.c_[np.ones(len(a)), a[:, 0], a[:, 1]]
        c = np.linalg.lstsq(M, a[:, 2], rcond=None)[0]
        out[v] = dict(constant=c[0], per_c_of_drive=c[1], per_w_of_module=c[2], largest_error_k=float(np.abs(M @ c - a[:, 2]).max()))
    return out


def hand(g, ta=STRESS):
    """Hand calculation: one lid temperature, one metal temperature inside, one air path. Uses the same assumptions, no code of the model."""
    rho, mu, k, cp = 1.09, 1.96e-5, .0281, 1007.0
    ag, ab = g['grille_free_cm2'] * 1e-4, .166 * .037
    run_ = 2 * (D.B - D.CH) + 2 * math.sqrt(2) * D.CH
    ai = run_ * D.SLOT * 1e-6 * A['lip']
    b, H, n, L = .0034, .036, D.NFIN - 1, .242
    af, dh = n * b * H, 2 * b * H / (b + H)

    def loss(q):
        v = q / af
        f = 4 * 21.0 / (rho * v * dh / mu)                               # laminar, f Re = 21 for this shape
        s = lambda K, a: K * rho / 2 * (q / a) ** 2
        return s(A['k_slot'], ai) + s(A['k_grille'], ag) + s(A['k_bay'], ab) + (f * L / dh + 1.5 + 1.0) * rho / 2 * v ** 2 + s(1.5, .12 * .040)        # last: turns under the dome
    p0 = A['fan_p'] * A['fan_volt'] ** 2 * rho / 1.204 * A['fan_system']
    q = brentq(lambda q: float(CURVE(min(q / 2 / (A['fan_q'] * A['fan_volt']), 1))) * p0 - loss(q), 1e-4, .07)
    v, m = q / af, rho * q * cp
    gz = dh / L * rho * v * dh / mu * .71
    h = (7.2 + .024 * gz ** 1.14 / (1 + .0358 * gz ** .64 * .8)) * k / dh
    eta = math.tanh(math.sqrt(2 * h / 200 / .0016) * H) / (math.sqrt(2 * h / 200 / .0016) * H)
    ua = h * n * L * (2 * eta * H + b)
    g_air = m * (1 - math.exp(-ua / m))
    out = dict(air_flow_m3h=q * 3600, h_fin=h)
    for v_ in VARS:
        B = budget(v_)
        box = sum(B['boards'].values()) + B['nvme']
        w_in = .7 * B['radars'] + B['cameras'] + .4 * 150 * 1.447 * .103                    # sensors and sun on the sides
        # metal: joint, floor and sides to ambient
        gj = (1.447 + .55) / (1 / (A['h_joint'] * .006) + .054 / (A['k_body'] * D.WALL / 1e3))         # 4 mm wall, 54 mm high, then the joint, along the outline and the inner pockets
        go = 10 * (1.447 * .103 - g['side_open_m2']) + 6 * g['top_area_m2']
        pad_floor = sum(q_['share'] * B['boards'][q_['board']] for q_ in PADS[v_].values() if q_['to'] == 'floor') + B['nvme']
        pad_lid = sum(q_['share'] * B['boards'][q_['board']] for q_ in PADS[v_].values() if q_['to'] == 'lid')
        rest = box - pad_floor - pad_lid
        tin = ta + 2.7
        # lid: g_air (T_l - tin) = module + pads + half of the rest + lidar share + joint; metal: joint + outside = pads + half of the rest + sensors
        M = np.array([[g_air + gj, -gj], [-gj, gj + go]])
        r = np.array([B['module'] + pad_lid + rest / 2 + 6 + g_air * tin, pad_floor + rest / 2 + w_in + go * (ta + 4)])
        tl, tm = np.linalg.solve(M, r)
        spread = B['module'] / (math.pi * 200 * .0125) * (math.log(.105 / .051) - .5 + .25)   # disc of 51 mm radius in a disc of 105 mm, plate 10 mm and half a pedestal
        ttp = tl + spread + B['module'] * (A['tim_gel'] / 82.3 + .0088 / 200 / 82.3e-4)
        hc = (A['h_nat'] ** 3 + (A['h_forced'] * .25 ** .5) ** 3) ** (1 / 3)
        area = .116 + .116 + .07                                                            # lid, floor, walls, m2
        gain = rest * .6 / (hc * area)
        out[v_] = dict(plate_c=ttp, lid_c=tl, floor_and_walls_c=tm, box_air_c=(tl * .116 + tm * .186) / .302 + gain)
    return out


def t5000_at(g, watt=100.0):
    """T5000 at the power limit that holds until U11 is measured. U11 in two models that share no code: board_temperatures.py, and the finer copper model of the board audit (K above the air per watt)."""
    audit = dict(without_p14=(146 - 70) / 5.7, with_p14=(129 - 70) / 5.7)
    out = {}
    for ta in (RATED, STRESS):
        for n in ('standing in the sun', 'one main fan stopped'):
            r = case(g, n, ta, p=dict(T4000=QMOD['T4000'], T5000=watt))['T5000']
            loss, t = 3.9 + 1.8 * (watt - 90) / 40, r['air_at_boards_c']['RK-CAR']
            out[f'{n}, {ta:.0f} C'] = dict(plate_c=r['ttp_c'], margin_k=r['margin_k'], box_air_c=r['box_air_c'], air_at_rk_car_c=t, drive_c=r['under_pads_c']['SSD'] + BT.drive(0.0)[0] - BT.METAL['floor'], u11_loss_w=loss, u11_c=parts('T5000', r)['u11_c'], u11_with_p14_c=parts('T5000', r, True)['u11_c'],
                                           u11_audit_model_c=t + loss * audit['without_p14'], u11_audit_model_with_p14_c=t + loss * audit['with_p14'],
                                           power_at_u11_limit_audit_model_w={k: 90 + 40 / 1.8 * ((U11_MAX - t) / v - 3.9) for k, v in audit.items()})
    return out


def for_report(out):
    """analysis/report.py reads two cases at 50 C under these older names."""
    c = out['cases'][f'{STRESS:g}']
    pick = lambda n: {v: {k: c[n][v][k] for k in ('module_w', 'ttp_c', 'margin_k', 'module_w_at_limit')} for v in VARS}
    out['designs'] = {'E': {'standing in the sun': pick('standing in the sun')}}
    out['cases_E'] = {'one fan stopped, standing': pick('one main fan stopped')}
    return out


def main():
    t0 = time.time()
    g = read_geometry()
    out = dict(geometry={k: v for k, v in g.items() if not isinstance(v, np.ndarray)}, assumptions=dict(A), heat_w={v: budget(v) for v in VARS}, limits_c=LIM, u11_limit_c=U11_MAX, inside_fan_place_mm=IFAN)
    print('Heat, W:', json.dumps(clean(out['heat_w'])))
    print('Inside fan overlaps:', g['inside_fan_overlap_mm3'] or 'none', '| fins', clean(g['fins']))
    out['pads'] = {v: {n: dict(heat_w=q['share'] * budget(v)['boards'].get(q['board'], budget(v)['nav']), to=q['to'], box=q['box']) for n, q in PADS[v].items()} for v in VARS}

    out['cases'] = {}
    for ta in (RATED, STRESS):
        print(f'\nLoad cases at {ta:.0f} C\n' + HEAD)
        out['cases'][f'{ta:.0f}'] = {}
        for n in CASES:
            out['cases'][f'{ta:.0f}'][n] = r = case(g, n, ta)
            line(n, r)
    ref = out['cases'][f'{STRESS:.0f}']['standing in the sun']

    print('\nBoards, standing in the sun. Air on both sides of each board, and the hottest parts without and with a pad P14 on U11')
    out['boards'] = {}
    for ta in (RATED, STRESS):
        for n in ('standing in the sun', 'inside fan stopped', 'one main fan stopped, module at 86 and 115 W'):
            r = out['cases'][f'{ta:.0f}'][n]
            for v in VARS:
                q = dict(air_c=r[v]['air_at_boards_c'], under_pads_c=r[v]['under_pads_c'], board_mean_c=r[v]['board_mean_c'], parts_c=parts(v, r[v]), parts_with_p14_c=parts(v, r[v], True), lidar=r[v]['lidar'])
                out['boards'][f'{ta:.0f} C, {n}, {v}'] = q
                print(f"  {ta:.0f} C {v} {n[:30]:30s}", {k[3:]: round(x, 1) for k, x in q['air_c'].items()}, {k: round(x) for k, x in q['parts_c'].items()}, 'U11 with P14', round(q['parts_with_p14_c']['u11_c']), '| lidar', round(r[v]['lidar']['housing_c']))

    print('\nModule power held, W: by the plate, by U11 without and with P14')
    out['power_held_w'] = {}
    for n, tas in (('standing in the sun', (35., 40., 45., 50., 55.)), ('one main fan stopped', (35., 45., 50.)), ('altitude 2000 m', (45.,)), ('driving 100 km/h', (45., 50., 55.))):
        for ta in tas:
            a, b = held(g, ta, n, False), held(g, ta, n)
            out['power_held_w'][f'{n}, {ta:.0f} C'] = {v: dict(plate=b[v]['plate'], u11=a[v]['u11'], u11_with_p14=b[v]['u11'], held=b[v]['held']) for v in VARS}
            print(f'  {n:24s} {ta:.0f} C', {v: {k: round(x) for k, x in out['power_held_w'][f'{n}, {ta:.0f} C'][v].items()} for v in VARS})

    out['t5000_at_100_w'] = t5000_at(g)
    print('\nT5000 at 100 W')
    for n, q in out['t5000_at_100_w'].items():
        print('  ', n, json.dumps(clean(q)))

    out['u11_estimate_from_drive_and_module_power'] = u11_rule(g)
    print('  U11 with P14 =', json.dumps(clean(out['u11_estimate_from_drive_and_module_power'])))

    print('\nOne measure taken away or changed, 50 C, standing in the sun\n' + HEAD)
    ribs = lambda X, Y: 1 + 1.3 * ((X > .046) & (X < .150) & (Y > -.016) & (Y < .104))
    out['changes'] = {}
    for n, kw, ch in (('as designed', {}, {}), ('no cover sheet', dict(cover=False), {}), ('fin pitch 6 mm', dict(pitch=6.0), {}), ('lid plate 7 mm', dict(base=7.0), {}), ('lid plate 13 mm', dict(base=13.0), {}), ('slot 8 mm', dict(slot=8.0), {}), ('slot 16 mm', dict(slot=16.0), {}),
                      ('open wire guard, 1.5 x free area', dict(grille=1.5), {}), ('80 x 38 mm fans', dict(fan='fan2'), {}), ('heat pipes, 5 x conductivity in 200 x 200 mm', dict(spread=5.0), {}), ('no gap pads, no inside fan', dict(pads=False, ifan=0), {}), ('gap pads, no inside fan', dict(ifan=0), {}),
                      ('inside fan, no gap pads', dict(pads=False), {}), ('inside fan 30 %', dict(ifan=.3), {}), ('inside fan 70 %', dict(ifan=.7), {}), ('inside fan 100 %', dict(ifan=1.0), {}), ('sheet between the fan and the rear part', dict(baffle=True), {}),
                      ('ribs under the lid at the fan, 8.5 mm high', dict(lid_ribs=ribs), {}), ('ribs on the floor, area x 2', dict(floor_ribs=2.0), {}), ('ribs under the body, area x 1.7', dict(under_ribs=1.7), {}), ('thermal paste in the lid joint', {}, dict(h_joint=5000.0)),
                      ('flat gasket between lid and body, no metal contact', {}, dict(h_joint=150.0)), ('bare metal inside', {}, dict(h_rad=.5)), ('phase change pad under pressure on the module', dict(tim='tim'), {})):
        with changed(**ch):
            out['changes'][n] = r = run(g, kw)
        line(n, r)

    print('\nError of single assumptions, change in K at 50 C: margin of the plate, air at RK-CAR')
    unc = {'fin heat transfer -20 %': dict(h_scale=.8), 'lid 6061 instead of 6063, 167 W/mK': dict(k_lid=167.0), 'intake air 5 K instead of 2 K above ambient': dict(intake_k=5.0), 'recirculation 30 % instead of 10 %': dict(recirc=.3), 'fan bay loss x 2': dict(k_bay=6.0),
           'slot and grille loss +50 %': dict(k_grille=3.0, k_slot=2.7), 'fan pressure -25 %': dict(fan_system=.675), 'body outside, half the heat transfer': dict(h_side=(5., 20.), h_floor=(3., 12.)), 'lid joint 500 W/m2K': dict(h_joint=500.0),
           'all radar heat stays in the body': dict(radar_own=(0., 0.)), 'inside heat transfer -30 %': dict(h_forced=8.4, h_nat=2.1), 'inside air path, three times the loss': dict(k_in=45.0), 'air inside mixes 3 times less': dict(k_mix=.33)}
    u = {}
    for n, ch in unc.items():
        with changed(**ch):
            r = run(g)
        u[n] = {v: dict(margin_k=r[v]['margin_k'] - ref[v]['margin_k'], air_at_rk_car_k=r[v]['air_at_boards_c']['RK-CAR'] - ref[v]['air_at_boards_c']['RK-CAR']) for v in VARS}
        print(f'  {n:46s}', '  '.join(f"{v} {u[n][v]['margin_k']:+5.1f} {u[n][v]['air_at_rk_car_k']:+5.1f}" for v in VARS))
    tot = {k: {v: dict(at_random=math.sqrt(sum(x[v][k] ** 2 for x in u.values())), all_together=sum(x[v][k] for x in u.values())) for v in VARS} for k in ('margin_k', 'air_at_rk_car_k')}
    out['uncertainty'] = dict(single=u, total=tot)
    print('  total', clean(tot))

    # main fans stopped, and start in the cold
    m = g['mass_kg']
    c_lid, c_all = m['lid and fins'] * 896, sum(m.values()) * 896 + 900.0             # J/K, 900 J/K for module and boards (A)
    s = Pod(g)
    cold, stop = {}, {}
    q0 = {sun: s.heat(-20., s.operate(-20., mode='still'), sun=sun) for sun in (0.0, 1.0)}
    qi = {sun: s.heat(-20., s.operate(-20., mode='still'), sun=sun, p=dict(T4000=30.0, T5000=30.0)) for sun in (0.0, 1.0)}
    for v in VARS:
        lim = {}
        for sun in (0.0, 1.0):
            t = -20. + q0[sun][v]['margin_k']
            lim[sun] = t + s.heat(t, s.operate(t, mode='still'), sun=sun)[v]['margin_k']
        tot_w = q0[0.0][v]['heat_in_pod_w']
        rise = q0[0.0][v]['lid_mean_c'] + 20
        tau = c_all * rise / tot_w
        cold[v] = dict(plate_fans_off_c={'night': q0[0.0][v]['ttp_c'], 'sun': q0[1.0][v]['ttp_c']}, plate_fans_off_module_30w_c={'night': qi[0.0][v]['ttp_c'], 'sun': qi[1.0][v]['ttp_c']}, box_air_fans_off_c=q0[0.0][v]['box_air_c'],
                       highest_ambient_fans_off_c={'night': lim[0.0], 'sun': lim[1.0]}, minutes_until_lid_reaches_plus_5=-tau * math.log(1 - 25 / rise) / 60, time_constant_min=tau / 60)
        stop[v] = {f'{ta:.0f}': dict(minutes_lid_only=c_lid * r['margin_k'] / r['heat_to_air_stream_w'] / 60, minutes_lid_and_body=c_all * r['margin_k'] / r['heat_to_air_stream_w'] / 60)
                   for ta in (RATED, STRESS) for r in [out['cases'][f'{ta:.0f}']['standing in the sun'][v]]}
    out['start_at_minus_20'], out['time_to_plate_limit_after_both_fans_stop'] = cold, stop
    print('\nStart at -20 C:', json.dumps(clean(cold)), '\nBoth fans stop, minutes to the plate limit:', json.dumps(clean(stop)))
    out['hand_calculation'] = {f'{ta:.0f}': hand(g, ta) for ta in (RATED, STRESS)}
    print('Hand calculation:', json.dumps(clean(out['hand_calculation'])))
    out['run_seconds'] = time.time() - t0
    drop = ('under_pads_c', 'board_mean_c', 'inside_fan', 'h_fin', 'limit_c', 'highest_ambient_c')
    out['inside_fan'] = ref['T4000']['inside_fan']
    worst_error = max(abs(r[v]['balance_error_w']) for c in out['cases'].values() for r in c.values() for v in VARS)
    for group in (*out['cases'].values(), out['changes']):                    # the file keeps what the pages need
        for r in group.values():
            for v in VARS:
                r[v] = {k: q for k, q in r[v].items() if k not in drop}
    (HERE / 'cooling.json').write_text(json.dumps(clean(for_report(out)), indent=1) + '\n')
    print('\nLargest energy balance error, W:', round(worst_error, 3), '| run time', round(out['run_seconds']), 's')


def check():
    """Finer grid, and the hand calculation."""
    global DX
    for DX in (8.0, 5.0):
        g = read_geometry()
        r = run(g)
        print(f'{DX:g} mm grid:', {v: {k: round(float(r[v][k]), 2) for k in ('ttp_c', 'air_flow_m3h', 'box_air_c', 'floor_c')} | {'RK-CAR air': round(r[v]['air_at_boards_c']['RK-CAR'], 2)} for v in VARS})
    print('hand calculation at 50 C:', json.dumps(clean(hand(g))))


if __name__ == '__main__':
    check() if '--check' in sys.argv else main()
