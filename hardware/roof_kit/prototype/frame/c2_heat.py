"""Heat of C2 with the metal frame, compared with the milled housing. Uses the model of ../../mechanical/pod/cooling.py without a copy of its code.

    python c2_heat.py          about 15 minutes, writes heat.json next to this file. Set C2_HEAT_CACHE to a file name to keep the geometry for the next run

What changes against the housing: walls of ASA instead of aluminium, an 8 mm plate instead of the floor, posts carry heat between plate and lid, radars and cameras give their heat to the plate, the plate is bare. Everything else stays, also the lid, the fins and the fans.
Calculated only. The air model is a flow network with an error of about 4 K, see ../../mechanical/pod/cooling.md.
"""
import json
import math
import os
import pickle
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_fill_holes

import c2_frame as F                                     # sets the search path
import cooling as C
from shape import *                                      # noqa: F401

HERE = Path(__file__).resolve().parent
K_ASA, K_AL = .2, 167.0                                  # W/mK
WALL = 4.0                                               # mm, printed wall (A)
JOINT = {'posts without paste': 1500., 'posts with heat paste': 8000.}      # W/m2K, dry metal joint as in cooling.py, and paste under pressure (A)
w, t, e, _ = F.BAR
AREA = (w * t - 2 * math.pi * 2.25 ** 2) * 1e-6          # m2, end of a post
SEAT = 80 * 10e-6                                        # m2, ring pressed on the lid beside a post (A)


def post_k_per_w(h):
    """Lid, joint, ring, joint, post, joint, plate."""
    return 1 / (C.A['h_joint'] * SEAT) + F.T_RING * 1e-3 / (K_AL * AREA) + 2 / (h * AREA) + F.POST_L * 1e-3 / (K_AL * AREA)


_coo, _splu, CHANGE = C.coo_matrix, C.splu, {}


def coo(data, shape):
    """Adds the posts to the matrix of the heat balance. All other matrices pass unchanged."""
    if CHANGE and shape[0] > CHANGE['n']:
        a, b, g = CHANGE['a'], CHANGE['b'], CHANGE['g']
        v, (r, c) = data
        data = (np.r_[v, np.full(len(a), g), np.full(len(a), -g), np.full(len(a), g), np.full(len(a), -g)], (np.r_[r, a, a, b, b], np.r_[c, a, b, b, a]))
        CHANGE['next'] = True
    return _coo(data, shape=shape)


class Solver:
    """Solver of the heat balance. Moves the heat of radars and cameras from the walls to the plate: in C2 they stand on metal feet. cooling.py solves four right sides: module, lidar, T4000, T5000."""

    def __init__(s, m, move):
        s.lu, s.move, s.count = _splu(m), move, 0

    def solve(s, b):
        s.count += 1
        if s.count > 2:
            b = b.copy()
            for cells, w in s.move:
                np.add.at(b, cells, w[s.count - 3] / len(cells))
        return s.lu.solve(b)


def splu(m):
    if CHANGE.pop('next', False):
        return Solver(m, CHANGE['move'])
    return _splu(m)


class Pod(C.Pod):
    """Pod of cooling.py with the posts between lid and plate."""

    def heat(s, ta, op, driving=False, p=None, **k):
        g = s.g
        lid, foot = g['lid'], g['foot']
        nl, nf, nr = int(lid.sum()), int(foot.sum()), len(g['ring'])
        il, fl = -np.ones(lid.shape, int), -np.ones(lid.shape, int)
        il[lid], fl[foot] = np.arange(nl), nl + s.n + np.arange(nf)
        ring = nl + s.n + nf + np.arange(3 * nr).reshape(3, nr)                          # numbers of the wall cells, as in cooling.py
        near = lambda ids, q: ids.flat[np.argmin(np.hypot(g['XC'] * 1e3 - q[0], g['YC'] * 1e3 - q[1]) + 1e6 * (ids < 0))]
        wall = lambda q, n: np.argsort(((g['ring'] - np.array(P.SENS[q]['pos'][:2]) / 1e3) ** 2).sum(1))[:n]
        both = lambda q: np.array([C.budget(v, None)[q] for v in C.VARS], float)
        move = []
        for q in RAD:
            w = (1 - C.A['radar_own'][1 if driving else 0]) * both('radars') * P.SENS[q]['power_w_max'] / sum(P.SENS[e]['power_w_max'] for e in RAD)
            move += [(ring[:2, wall(q, 14)].ravel(), -w), (np.array([near(fl, x) for x in F.radar_foot_at(q)]), w)]
        for q in CAM:
            w = both('cameras') / len(CAM)
            move += [(ring[2, wall(q, 5)], -w), (np.array([near(fl, spot(q, x)) for x in F.CAM_X]), w)]
        CHANGE.update(n=nl + s.n + nf + s.nI, a=np.array([near(il, q) for q, _ in F.POST_AT]), b=np.array([near(fl, q) for q, _ in F.POST_AT]), g=s.post_g, move=move)
        C.coo_matrix, C.splu = coo, splu
        try:
            return super().heat(ta, op, driving=driving, p=p, **k)
        finally:
            C.coo_matrix, C.splu = _coo, _splu
            CHANGE.clear()


PAINTED = {}                                             # surfaces as in the milled housing: underside painted, anodised inside
BARE = dict(h_floor=(2.5, 20.0), h_rad=2.5)              # W/m2K, bare plate: hardly any radiation from its underside, the inside gets the mean of a black lid and a bare plate (A)


def heat(g, ta, posts=None, p=None, name='standing in the sun', surface=PAINTED):
    """posts None: the milled housing."""
    kw, op, h, ch = C.CASES[name]
    if posts is None:
        with C.changed(**ch):
            r = C.run(g, kw, op, {**h, 'p': p}, ta)
        return r
    q = dict(g, tfloor=np.where(g['foot'], F.T_PLATE * 1e-3 * K_AL / K_ASA, 0))         # the plate conducts as metal although k_body is that of ASA
    side = tuple(1 / (1 / v + WALL * 1e-3 / K_ASA) for v in C.A['h_side'])
    with C.changed(**ch, k_body=K_ASA, h_side=side, g_bay=.1, **surface):
        s = Pod(q, **kw)
        s.post_g = 1 / posts
        old = C.lidar_plate
        C.lidar_plate = lambda *a, **k_: metal(old, *a, **k_)                           # the lidar posts stay metal
        try:
            r = s.heat(ta, s.operate(ta, **op), **{**h, 'p': p})
        finally:
            C.lidar_plate = old
        for v in C.VARS:
            r[v]['floor_c'] = None                       # cooling.py reads it only where the floor is thin
    return r


def metal(f, *a, **k):
    with C.changed(k_body=K_AL):
        return f(*a, **k)


def geometry():
    """Geometry from cooling.py. The seats of the lidar posts in the lid count as metal, not as holes."""
    c = os.environ.get('C2_HEAT_CACHE')
    if c and Path(c).exists():
        g = pickle.loads(Path(c).read_bytes())
    else:
        g = C.read_geometry()
        if c:
            Path(c).write_bytes(pickle.dumps(g))
    return dict(g, lid=binary_fill_holes(g['lid']))


def main():
    g = geometry()
    for p in C.BT.PADS:                                  # these three pads get 4 mm instead of 3 or 2 mm
        if p['n'] in ('P6', 'P7', 'P8'):
            p['t'] = 3.8
    out = dict(post=dict(count=len(F.POST_AT), **{n: dict(k_per_w_each=post_k_per_w(h), k_per_w_all=post_k_per_w(h) / len(F.POST_AT)) for n, h in JOINT.items()}), cases={})
    paste, dry = (post_k_per_w(JOINT[n]) for n in ('posts with heat paste', 'posts without paste'))
    kinds = {'milled housing': (None, PAINTED), 'C2': (paste, BARE), 'C2, underside and inside painted': (paste, PAINTED), 'C2, no paste at the posts': (dry, BARE), 'C2, no posts, for comparison': (1e6, BARE)}
    P100 = dict(T4000=90.0, T5000=100.0)
    lim = {'RK-CAR': dict(T4000=72, T5000=71), 'RK-NET': dict(T4000=77, T5000=77), 'RK-CAM4-A': dict(T4000=76, T5000=76), 'RK-CAM4-B': dict(T4000=76, T5000=76), 'RK-PWR': dict(T4000=78, T5000=77)}      # highest air at the boards, table in board-temperatures.md. RK-CAR with T5000: without U11, that one is u11_with_top_pad_c below
    for case, name in (('standing in the sun', 'standing in the sun'), ('one main fan stopped', 'one main fan stopped')):
        for ta in (25., 35., 45.):
            for k, (r, surface) in kinds.items():
                if (case != 'standing in the sun' and (ta != 35. or k not in ('milled housing', 'C2'))) or ('no posts' in k and ta != 35.):
                    continue
                x = heat(g, ta, r, P100, name, surface)
                o = out['cases'].setdefault(f'{case}, {ta:.0f} C', {})[k] = {}
                for v in C.VARS:
                    y = x[v]
                    if y['floor_c'] is None:
                        y['floor_c'] = float(np.mean([q for n, q in y['under_pads_c'].items() if C.PADS[v].get(n, {}).get('to', 'floor') == 'floor']))      # T4000: mean below the pads
                    b = C.parts(v, y, True)
                    o[v] = dict(plate_of_module_c=y['ttp_c'], margin_k=y['margin_k'], box_air_c=y['box_air_c'], air_at_boards_c=y['air_at_boards_c'], room_to_the_board_limits_k=min(lim[n][v] - q for n, q in y['air_at_boards_c'].items()), floor_c=y['floor_c'],
                                below_the_drive_c=y['under_pads_c']['SSD'], u11_with_top_pad_c=b['u11_c'], pwr_q6_c=b['pwr_q6_c'], lid_mean_c=y['lid_mean_c'], walls_c=y['walls_c'], balance_error_w=y['balance_error_w'])
                print(f'{case:24s} {ta:3.0f} C  {k:34s}', '  '.join(f"{v}: module {q['plate_of_module_c']:5.1f}  air {q['box_air_c']:5.1f}  RK-CAR {q['air_at_boards_c']['RK-CAR']:5.1f}  room {q['room_to_the_board_limits_k']:5.1f}  floor {q['floor_c']:5.1f}  drive {q['below_the_drive_c']:5.1f}  U11 {q['u11_with_top_pad_c']:5.1f}  err {q['balance_error_w']:.1f}" for v, q in o.items()), flush=True)
    hot = {}
    for k in list(kinds)[:4]:
        a, b = out['cases']['standing in the sun, 35 C'][k], out['cases']['standing in the sun, 45 C'][k]
        hot[k] = {v: 35 + 10 * a[v]['room_to_the_board_limits_k'] / (a[v]['room_to_the_board_limits_k'] - b[v]['room_to_the_board_limits_k']) for v in C.VARS}
    out['ambient at which the first board reaches its limit, standing in the sun, T4000 90 W, T5000 100 W'] = hot
    print(json.dumps(C.clean(dict(posts=out['post'], limit=hot)), indent=1))
    (HERE / 'heat.json').write_text(json.dumps(C.clean(out), indent=1) + '\n')


if __name__ == '__main__':
    main()
