"""Checks of the metal frame of C2 against the pod model, with the functions of ../../mechanical/pod/check.py.

    python c2_check.py         builds the pod once, some minutes. Set C2_POD_CACHE to a file name to keep the meshes for the next run.

A pass says that the geometry keeps the limit. It says nothing about a built part. The printed walls are not in this model.
"""
import itertools
import os
import pickle
import re
import sys
import time
from pathlib import Path

import numpy as np
from shapely.geometry import Point

import c2_frame as F
from shape import *                                      # noqa: F401
import body as Q
import check as K
import dexel
import hardware
import pod

# parts of the pod model that C2 does not have, or has in another form
GONE = r'pod_body|wordmark_.*|type_plate|fan_shroud|fan_inserts|fan_foam|fan_shroud_screws|radar_carrier.*|radar_pad.*|pod_lid_screws|connector_screws|rk_car_screws|rk_net_screws|tie_bases|tie_base_screws|ground_stud'
OFFSET = {r'connector.*|cable|cable_plug': (0, -F.CONN_OUT, 0), r'pod_gland_r[1-4]': (0, 0, 4), 'pod_gland_fans': (0, 0, 8), r'fan_plug_\d': F.SHIFT['fan_plug_0']}      # the connector stands further out, the glands higher
SOFT = r'coax_c\d'                                       # cables that are laid by hand
RAILS = r'crossbars|rails'
M_STRENGTH = float(re.search(r'^M_C2 = ([\d.]+)', (Path(__file__).with_name('c2_strength.py')).read_text(), re.M)[1])


def pod_model():
    """name -> group, mass in kg, points, triangles. From the pod model of today, or from the file of an earlier run."""
    c = os.environ.get('C2_POD_CACHE')
    if c and Path(c).exists():
        return pickle.loads(Path(c).read_bytes())
    out = {p.name: (p.group, p.kg(), *K.mesh(p.shape)) for p in pod.build(True)}
    if c:
        Path(c).write_bytes(pickle.dumps(out))
    return out


def offset(n):
    return next((v for k, v in OFFSET.items() if re.fullmatch(k, n)), (0, 0, 0))


class Part:
    def __init__(s, group, kg):
        s.group, s.kg = group, kg


def small_parts():
    """Parts of the pod that sit on the plate in another way."""
    g = F.GROUND
    v = lambda pts, z: [((*p, z), (0, 0, -1)) for p in pts]
    S = F.Screw
    car = [p for p in Q.CAR_X if p != Q.CAR_PIN]
    scr = [S('rk_car_screws', 'RK-CAR', 'cap', 'M2', 20, v(car, P.CAR_TOP), 'plate', P.CAR_TOP - F.PT + .4, .25, 4, F.A2, min_engage=2.2),
           S('rk_net_screws', 'RK-NET', 'cap', 'M2.5', 10, v(Q.NET_X, P.NET_TOP), 'plate', P.NET_TOP - F.PT, .45, 3, F.A2, min_engage=3.7),
           S('rk_pwr_screws', 'RK-PWR', 'cap', 'M3', 8, v([p for p in Q.PWR_X if p != Q.PWR_POST], P.PWR_TOP), 'plate', P.PWR_TOP - F.PT, .8, 2, F.A2, min_engage=4.2),
           S('fan_inside_screws', 'inside fan', 'cap', 'M4', 35, v([(Q.IFAN['c'][0] + a, Q.IFAN['c'][1] + b) for a in (25, -25) for b in (25, -25)], Q.IFAN['z'][1]), 'plate', Q.IFAN['z'][1] - F.PT, 1.0, 6, F.A2, min_engage=4.8),
           S('tie_base_screws', 'bases for cable ties', 'low', 'M3', 6, v(F.BASES, F.PT + 1.5), 'plate', 1.5, .6, 1, F.A2, min_engage=4.2),
           S('connector_screws', 'connector for the car', 'cap', 'M3', 8, [((CONN[0] + a, CONN[1] - F.CONN_OUT - 3.15, CONN[2] + b), (0, 1, 0)) for a in (19.05, -19.05) for b in (19.05, -19.05)], 'conn_holder', 3.15, .5, 1, F.A4, min_engage=2.4),
           S('pod_lid_screws', 'lid', 'cap', 'M4', 12, v(Q.LID_X, ZL - W.LID_CB), 'lid_ring', 10 - W.LID_CB, 2.0, 10, F.A2, min_engage=3.8)]
    bases = comp([bx(x - 7, x + 7, y - 5, y + 5, F.PT, F.PT + 5).cut(cyl((x, y, F.PT - 1), (0, 0, 1), 1.6, 20)).cut(cyl((x, y, F.PT + 1.5), (0, 0, 1), 3.1, 20)) for x, y in F.BASES])
    stud = cyl((*g, F.PT - 6), (0, 0, 1), CORE['M5'] / 2 - .03, 21).union(cyl((*g, F.PT), (0, 0, 1), 4.6, 10))
    return scr, {'tie_bases': bases, 'ground_stud': stud}


import top as W                                          # noqa: E402
from hardware import CORE                                # noqa: E402

FRAME, SCREWS, POD = {}, F.screws(), {}


def load():
    """Fills the tables of check.py: frame, bought spacers, screws and every part of the pod that stays."""
    POD.update(pod_model())
    FRAME.update(F.build())
    own, extra = small_parts()
    SCREWS.extend(own)
    K.MESH, K.REG_ = {}, {}
    kg = lambda s, d=2.7e-6: s.val().Volume() * d
    for n, s in FRAME.items():
        K.MESH[n], K.REG_[n] = K.mesh(s.val()), Part('frame', kg(s, F.DENS[F.number(n)[2]]))
    for n, _, s in F.spacers():
        K.MESH[n], K.REG_[n] = K.mesh(s), Part('frame', s.Volume() * 7.9e-6)
    for s in SCREWS:
        K.MESH[s.name], K.REG_[s.name] = K.mesh(hardware.solid(s)), Part('frame', hardware.steel_mass(s))
    for n, s in extra.items():
        s = s.val() if hasattr(s, 'val') else s
        K.MESH[n], K.REG_[n] = K.mesh(s), Part('frame', POD[n][1])
    for n, (g, m, v, f) in POD.items():
        if not re.fullmatch(GONE, n) and n not in K.MESH:
            K.MESH[n], K.REG_[n] = (v + np.array(offset(n)), f), Part(g, m)
    K.D.clear()
    K.D.update({n: dexel.Dexel(*m) for n, m in K.MESH.items()})


def parts():
    K.group('Parts of the frame')
    K.say(not (b := [n for n, s in FRAME.items() if not s.val().isValid() or len(s.val().Solids()) != 1]), 'parts that are not one valid solid', b or 0, '0')
    mine = [n for n in K.D if K.REG_[n].group == 'frame']
    hits, soft = {}, {}
    for a in mine:
        for b in K.D:
            if a == b or (b in mine and b < a):
                continue
            v = K.D[a].hit(K.D[b])
            if v[0] > 1:
                (soft if re.fullmatch(SOFT, a) or re.fullmatch(SOFT, b) else hits)[a, b] = v
    for k, v in (*hits.items(), *soft.items()):
        print('      ', *k, f'{v[0]:.0f} mm3', v[1])
    K.say(not hits, f'collisions of {len(mine)} parts of the frame with each other and with {len(K.D) - len(mine)} parts of pod and rails', len(hits), '0')
    # a camera cable that touches a post is laid beside it
    for a, b in soft:
        c = a if re.fullmatch(SOFT, a) else b
        x0, x1, y0, y1, *_ = soft[a, b][1]
        v, f = K.MESH[c]
        near = (v[:, 0] > x0 - 12) & (v[:, 0] < x1 + 12) & (v[:, 1] > y0 - 12) & (v[:, 1] < y1 + 12)
        t = f[near[f].any(1)]
        best = None
        for r in range(2, 17, 2):
            for dx, dy, dz in ((0, -r, 0), (0, r, 0), (r, 0, 0), (-r, 0, 0), (0, 0, r)):
                q = v[near] + (dx, dy, dz)
                if not K.inside(q, [n for n in K.D if n != c]).any():
                    best = r, (dx, dy, dz)
                    break
            if best:
                break
        K.say(best is not None and best[0] <= 14, f'cable {c} passes beside {a if c == b else b}', f'free when it lies {best[0]} mm further, direction {best[1]}' if best else 'no way', '14 mm')


def places():
    """The boards, sensors and holding points stand where the housing has them."""
    K.group('Same places as the housing')
    h = {'RK-PWR': (F.PT + 2, Q.PWR_Z), 'RK-NET': (F.PT + 4, Q.NET_Z), 'RK-CAR': (F.PT - .4 + 8, Q.CAR_Z), 'camera shelves': (F.PT - .3 + 10, Q.SHELF_Z - SHELF_T), 'inside fan': (F.PT + 5, Q.IFAN['z'][0]), 'lid': (F.RT, ZS), 'camera holders': (LEDGE, 104.0)}
    for n, (a, b) in h.items():
        K.say(abs(a - b) <= .06, f'height of {n} on stock spacers', f'{a:.2f} mm, housing {b:.2f} mm', '0.05 mm')
    for n in ('pad_p10', 'pad_p11', 'pad_p12', 'pad_drive', 'pad_p1', 'pad_p2', 'pad_p3', 'pad_p6', 'pad_p7', 'pad_p8'):
        v = POD[n][2]
        x, y, z = (v[:, 0].min() + v[:, 0].max()) / 2, (v[:, 1].min() + v[:, 1].max()) / 2, v[:, 2].min()
        lo, hi, t = v[:, 0].min(), v[:, 0].max(), v[:, 2].max() - z
        pts = np.array([(a, b, z - d) for a in np.linspace(lo + 1, hi - 1, 9) for b in np.linspace(v[:, 1].min() + 1, v[:, 1].max() - 1, 9) for d in (.2,)])
        gap = 0.0
        while gap < 5 and K.inside(pts - (0, 0, gap), ['plate', 'heat_block']).mean() < .75:
            gap += .1
        K.say(gap < 2.5, f'metal below gap pad {n[4:]}', f'{t + gap:.1f} mm to fill, {t:.1f} mm in the housing')
    head = 4.0 + F.SINK
    gap = min(Point(p).distance(SEAL.exterior) - CORD / 2 - head for i in range(len(F.POST_AT)) for p in F.post_screws(i))
    K.say(gap >= .3, 'countersinks of the ring beside the cord of the lid', f'{gap:.1f} mm', '0.3 mm or more')
    K.say(land := F.RING_PLAN.buffer(.01).contains(SEAL.exterior.buffer(SEAL_W / 2)), 'the ring is below the whole groove of the lid', 'yes' if land else 'no')
    lug = K.D['pod_body_old'] = dexel.Dexel(*POD['pod_body'][2:])
    now = [K.D[n] for n in FRAME if n.startswith('lug_')]
    vol = lambda d, a, b: float(np.clip(np.minimum(d.b, b) - np.maximum(d.a, a), 0, None).sum()) * dexel.H ** 2
    old, new = vol(lug, 0, 28.9), sum(vol(d, 0, 28.9) for d in now)
    com = sum(lug.hit(d, (0, 0, 0))[0] - max(0, 0) for d in now)
    print(f'      metal below z = 29 mm: housing {old / 1e3:.1f} cm3, lugs of C2 {new / 1e3:.1f} cm3, both together {com / 1e3:.1f} cm3 (with the flanges)')
    del K.D['pod_body_old']


def rails():
    """The same way in and out on the rails as the pod: check.rails() with the metal of C2 in the place of the housing."""
    v, f, k = [], [], 0
    for n in FRAME:
        if n == 'plate' or n.startswith('lug_'):
            a, b = K.MESH[n]
            v.append(a); f.append(b + k); k += len(a)
    K.MESH['pod_body'], K.REG_['pod_body'] = (np.concatenate(v), np.concatenate(f)), Part('box', 0)
    K.D['pod_body'] = dexel.Dexel(*K.MESH['pod_body'])
    K.rails()
    for t in (K.D, K.MESH, K.REG_):
        del t['pod_body']


BENCH = {  # parts that are there when a screw goes in
    'c2_conn_holder_screws': r'plate|lug_.*|conn_holder', 'connector_screws': r'conn_holder|connector|connector_gasket',
    'c2_lug_screws': r'plate|lug_.*|heat_block|post_\d|lid_ring', 'c2_block_screws': r'plate|lug_.*|heat_block', 'c2_fan_plate_screws': r'plate|lug_.*|heat_block|fan_plate', 'c2_wall_screws': r'plate|lug_.*',
    'c2_ring_screws': r'plate|lug_.*|heat_block|fan_plate|post_\d|lid_ring|(rk_|spacer_|cam_shelf|jetson|fan_inside|coax|connector|tie_bases|ground_stud).*', 'c2_cam_post_screws': r'plate|lug_.*|heat_block|fan_plate|post_\d|lid_ring|cam_post_.*|(rk_|spacer_|cam_shelf|jetson|fan_inside|tie_bases).*',
    'c2_radar_foot_screws': r'plate|lug_.*|radar.*|rear_grille|fan_(left|right)', 'rk_car_screws': r'plate|heat_block|spacer_.*|rk_.*|post_\d', 'rk_net_screws': r'plate|heat_block|spacer_.*|rk_(net|pwr).*|post_\d', 'rk_pwr_screws': r'plate|heat_block|spacer_.*|rk_pwr.*|post_\d',
    'fan_inside_screws': r'plate|heat_block|spacer_.*|rk_.*|post_\d|jetson.*|fan_inside|cam_shelf.*|lid_ring', 'tie_base_screws': r'plate|heat_block|post_\d', 'pod_lid_screws': r'lid_ring|pod_lid|pod_fins|cam_post.*|camera.*'}


def screws():
    keep = hardware.all_screws, K.M.stage
    try:
        hardware.all_screws = lambda: [s for s in SCREWS if s.into != 'printed']
        K.M.stage = lambda n: 0
        K.screws()
        for s in SCREWS:
            s.bench = BENCH[s.name]
        hardware.all_screws = lambda: SCREWS
        K.reach(False)
    finally:
        hardware.all_screws, K.M.stage = keep


def ways():
    K.group('Ways in and out')
    all_ = [n for n in K.D if K.REG_[n].group not in ('rails', 'crossbars')]
    for q in CAM:
        n = q.lower()
        K.way(f'camera post {q} comes out from above, without its camera', [f'cam_post_{n}'], [m for m in all_ if m != f'cam_post_{n}' and not re.fullmatch(rf'c2_cam_post_screws|camera_(holder_screws|pins)|camera_{n}.*|pod_lid_cap.*|pod_dome.*|coax.*|window.*|bezel.*|cable.*|sling.*', m)], [(0, 0, 90)])
    for q in RAD:
        u, n = P.rot(P.SENS[q]['rpy']) @ np.array([1.0, 0, 0]), q.lower()
        bad = {}
        there = ['plate', *K.names(r'cam_post_.*|bezel_.*|window_c\d|post_\d')]
        for m in (f'radar_{n}', f'radar_{n}_housing', f'radar_{n}_plug', f'radar_foot_{n}', f'nut_strip_{n}'):
            for t in np.arange(2, 46, 4.0):
                d = K.moved(m, np.eye(3), u * t + (0, 0, .15))
                for k in there:
                    v = d.hit(K.D[k], tol=.4)[0]
                    if v > max(8, bad.get((m, k), 0)):
                        bad[m, k] = round(v)
        K.say(not bad, f'radar {q} with its foot comes straight out', bad or 'free')
    boards = K.names(r'rk_(pwr|net|car|cam4).*|jetson.*|cam_shelf.*|fan_inside.*|coax.*|spacer.*|tie_base.*|pad_.*|gel.*')
    K.way('lid ring lifts off with its posts in place', ['lid_ring'], [m for m in all_ if re.fullmatch(r'plate|post_\d|cam_post_.*|heat_block', m) or m in boards], [(0, 0, 40)])


def wall_room():
    """The room for the printed walls that c2_frame.ROOM promises. Parts that pass through a wall are left out."""
    K.group('Room for the printed walls')
    through = r'connector.*|cable.*|sling.*|pod_gland.*|pod_vent.*|c2_wall_screws|pod_lid_screws|c2_radar_foot_screws|radar_r\d_plug.*|fan_plug.*|' + SOFT
    for n, (g, a, b) in F.ROOM.items():
        d = dexel.Dexel(*K.mesh(prism(g, a + .05, b - .05).val()))
        hits = {m: (round(v[0]), v[1]) for m in K.D if not re.fullmatch(through, m) and K.REG_[m].group not in ('rails', 'crossbars') for v in [d.hit(K.D[m])] if v[0] > 2}
        K.say(not hits, f'{n}, z {a:g} to {b:g}', hits or 'free')


def mass():
    """Mass against the limit of the pod."""
    K.group('Mass')
    frame = sum(K.REG_[n].kg for n in FRAME)
    small = sum(K.REG_[n].kg for n in K.D if K.REG_[n].group == 'frame' and n not in FRAME)
    keep = {n: (POD[n][1], POD[n][2].mean(0)) for n in K.D if n in POD and K.REG_[n].group not in ('rails', 'crossbars', 'frame') and n not in pod.OFF_POD}
    stay = sum(m for m, _ in keep.values())
    was = sum(m for n, (g, m, *_) in POD.items() if g not in pod.POD_ONLY and n not in pod.OFF_POD)
    d = dexel.Dexel(*POD['pod_body'][2:])
    vol = float(np.clip(d.b - np.maximum(d.a, F.PT + 2), 0, None).sum()) * dexel.H ** 2
    inside = sum(d.hit(K.D[n])[0] for n in FRAME if re.fullmatch(r'lid_ring|post_\d|cam_post_.*|radar_foot_.*', n))         # where the frame stands there is no plastic
    vol -= inside
    walls = vol * 1.07e-6                                # ASA 1.07 g/cm3, value from memory
    lim = P.SPEC['mechanical']['mass_budget_kg'] if 'mass_budget_kg' in P.SPEC.get('mechanical', {}) else 17.0
    print(f'      frame {frame:.2f} kg, its screws, spacers and small parts {small:.2f} kg, parts of the pod that stay {stay:.2f} kg. Pod with the milled housing: {was:.2f} kg')
    print(f'      housing above the plate without the places of ring and posts: {vol / 1e3:.0f} cm3, as solid ASA {walls:.2f} kg')
    tot = frame + small + stay + walls
    print(f'      C2 with walls as thick as those of the housing: {tot:.2f} kg, {tot - lim:+.2f} kg against the {lim:g} kg of the design. {lim - frame - small - stay:.2f} kg are left for the printed walls inside {lim:g} kg')
    K.say(tot + .3 <= M_STRENGTH, 'mass with 0.3 kg for harness, glue and foam', f'{tot + .3:.2f} kg', f'{M_STRENGTH:g} kg, the value of c2_strength.py')
    return dict(frame_kg=frame, small_kg=small, stay_kg=stay, walls_solid_kg=walls, total_kg=tot, limit_kg=lim)


def main():
    load()
    print(f'{len(K.D)} parts [{time.time() - K.T0:.0f} s]')
    parts()
    places()
    screws()
    ways()
    wall_room()
    rails()
    mass()
    K.group('Result')
    print(f'{K.RESULT.count(True)} checks passed, {K.RESULT.count(False)} failed')
    return K.RESULT.count(False)


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
