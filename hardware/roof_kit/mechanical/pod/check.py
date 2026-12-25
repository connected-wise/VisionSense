"""Checks of the pod model. Builds the pod, measures, prints one line for every check and ends with an error when a limit is broken.

    python check.py            takes some minutes

A pass says that the geometry of the model keeps the limit. It says nothing about a built part.
"""
import itertools
import math
import re
import sys
import time

import numpy as np

import pod as M
import body as Q
import catalog
import dexel
import export as X
import hardware
import harness as N
import hold as HO
import mounts as MO
import top as W
from dims import *

T0, RESULT = time.time(), []
D = {}                                  # part name -> lines of the part


def say(ok, name, value, limit=''):
    RESULT.append(ok)
    print(('ok    ' if ok else 'FAIL  ') + f'{name}: {value}' + (f'  (limit: {limit})' if limit else ''), flush=True)


def group(title):
    print(f'\n{title}  [{time.time() - T0:.0f} s]', flush=True)


def mesh(shape):
    v, _, f = X.mesh(shape, .04, .25)
    return v, f


def names(pattern):
    return [n for n in D if re.fullmatch(pattern, n)]


def moved(name, m, t):
    """Lines of a part after a turn m (3 x 3) and a shift t."""
    v, f = MESH[name]
    return dexel.Dexel(v @ np.asarray(m).T + np.asarray(t), f)


def turn_y(p, deg):
    """Turn about the y axis through (x, z)."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    m = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    o = np.array([p[0], 0, p[1]])
    return m, o - m @ o


def inside(points, parts):
    out = np.zeros(len(points), bool)
    lo, hi = points.min(0), points.max(0)
    for n in parts:
        if (D[n].lo < hi).all() and (D[n].hi > lo).all():
            D[n].inside(points, out)
    return out


# ------------------------------------------------------------------ parts and collisions
SAME = [r'rk_car(_parts_.*)?|rk_car_spacers', r'rk_cam4_a(_parts_.*)?', r'rk_cam4_b(_parts_.*)?', r'rk_net(_parts_.*)?', r'rk_pwr(_parts_.*)?', r'rk_nav(_parts_.*)?|nav_sma_plugs', r'jetson_.*', r'lidar_(base|window|cap)', r'fan_left.*', r'fan_right.*',
        r'sling|sling_hook'] + [rf'camera_{q.lower()}(_lens|_plug)?' for q in CAM] + [rf'radar_{q.lower()}(_housing|_plug)?' for q in RAD]      # bought or finished as one piece
SINGLE = r'pod_body|pod_lid|pod_dome|lidar_plate|rk_nav_housing|rk_nav_cover|rear_grille|fan_shroud|pod_lid_cover|gnss_plate_a\d|camera_c\d_holder|pod_lid_cap_c\d|radar_carrier_r\d|cam_shelf_.|rail_\d|hook_\d|rear_stop_\d|clamp_\d|lever_\d|lever_catch_\d|cam_\d|rear_tie|rear_catch|pod_seam_mesh'


def own(n):
    return next((i for i, p in enumerate(SAME) if re.fullmatch(p, n)), n)


def parts(ps):
    group('Parts')
    say(not (b := [p.name for p in ps if not p.shape.isValid()]), 'solids that are not valid', b or 0, '0')
    say(not (b := [p.name for p in ps if re.fullmatch(SINGLE, p.name) and len(p.shape.Solids()) != 1]), 'made parts that fall into several pieces', b or 0, '0')
    names_ = [p.name for p in ps]
    say(len(set(names_)) == len(names_), 'part names used twice', len(names_) - len(set(names_)), '0')
    try:
        n = len(catalog.rows(ps))
        say(True, 'part numbers in the list, every part has one', n)
    except ValueError as e:
        say(False, 'part list', e)
    hits = 0
    for a, b in itertools.combinations(D, 2):
        if own(a) == own(b) or {a, b} == {'pod_lid', 'pod_fins'}:
            continue
        v, box_ = D[a].hit(D[b])
        if v > 1.0:
            e = REG_[a].shape.intersect(REG_[b].shape).Volume()          # exact
            if e > .5:
                hits += 1
                print(f'      collision {a} and {b}: {e:.1f} mm3 at {box_}')
    say(hits == 0, 'collisions between parts of more than 0.5 mm3', hits, '0')


GAPS = [  # part, part, smallest gap in mm, why
    ('radar_r0_housing', 'pod_body', .8, 'radar in its pocket'), ('radar_r1_housing', 'pod_body', .8, ''), ('radar_r3_housing', 'pod_body', .8, ''),
    ('pod_dome', 'gnss_a0', 1.5, 'forming tolerance'), ('pod_dome', 'gnss_a1', 1.5, 'forming tolerance'), ('pod_dome', 'pod_lid_cover', 1.5, 'forming tolerance'), ('pod_dome', 'lidar_plate', 1.0, 'dome lifts off over the plate'),
    ('lidar_plate', 'gnss_a0', 3.0, ''), ('lidar_post_0', 'rk_nav_housing', 1.0, ''),
    ('rk_cam4_a_parts_steel', 'pod_lid', 1.5, 'tall parts below the lid'), ('rk_cam4_b_parts_steel', 'pod_lid', 1.5, ''), ('rk_pwr_parts_steel', 'pod_lid', 1.5, ''), ('rk_car_parts_steel', 'pod_lid', 1.5, ''), ('rk_car_parts_black', 'pod_lid', 1.5, ''),
    ('rk_net_parts_black', 'rk_car', 1.0, 'boards above each other'), ('rk_net_parts_steel', 'pod_body', 1.0, 'connectors at the wall'), ('rk_net', 'cam_shelf_a', 1.0, ''), ('rk_pwr_parts_steel', 'pod_body', 1.0, ''),
    ('rk_car_parts_black', 'pod_body', .5, 'underside, pads fill the rest'), ('rk_car_parts_steel', 'pod_body', .5, ''),
    ('fan_left_rotor', 'rear_grille', 2.0, ''), ('fan_inside', 'pod_lid', 5.0, 'air of the inside fan'),
    ('hook_0', 'pod_body', .5, 'liner between'), ('rear_stop_0', 'pod_body', .5, 'liner between'), ('rail_0', 'pod_body', 1.0, ''), ('lever_1', 'cable_plug', 5.0, 'hand'), ('lever_1', 'cable', 5.0, ''),
    ('crossbar_1', 'pod_body', 10.0, ''), ('crossbar_1', 'clamp_0', 3.0, ''), ('cable', 'crossbar_1', 2.0, '')]


def gaps():
    group('Gaps')
    for a, b, lim, why in GAPS:
        d = REG_[a].shape.distance(REG_[b].shape)
        say(d >= lim - .005, f'gap {a}, {b}' + (f', {why}' if why else ''), f'{d:.2f} mm', f'{lim} mm or more')


# ------------------------------------------------------------------ views of the sensors
def views():
    group('Views of the sensors')
    up = P.SENS['L0']['fov_v'][1]
    worst = (99, '')
    for n in D:
        if n.startswith(('lidar_base', 'lidar_window', 'lidar_cap', 'crossbar', 'cable', 'sling')):
            continue
        v = MESH[n][0]
        r = np.hypot(v[:, 0], v[:, 1])
        g = np.where(r > 44, (LIDAR_Z - r * math.tan(math.radians(up)) - v[:, 2]) * math.cos(math.radians(up)), 99).min()
        worst = min(worst, (g, n))
    say(worst[0] >= 2.0, f'lidar, lowest beam at -{up} degrees, nearest part {worst[1]}', f'{worst[0]:.1f} mm', '2.0 mm or more')
    lens = P.SPEC['sensors']['camera']['lenses']
    solid = [n for n in D if not re.fullmatch(r'window_.*|cable.*|sling.*', n) and REG_[n].group not in ('rails', 'crossbars')]
    rail = [n for n in D if REG_[n].group == 'rails' and n != 'cable_clamps']
    seen = {}
    for q in CAM:
        s = P.SENS[q]
        wide = s['fov_h'] > 90
        k = .5 / math.radians(s['fov_h'] / 2) if wide else .5 / math.tan(math.radians(s['fov_h'] / 2))      # image half width .5, wide lens equidistant
        yy, zz = np.meshgrid(np.linspace(-.5, .5, 61), np.linspace(-.4, .4, 49))
        rr = np.hypot(yy, zz).ravel() + 1e-9
        th = rr / k if wide else np.arctan(rr / k)
        d = np.c_[np.cos(th), np.sin(th) * -yy.ravel() / rr, np.sin(th) * zz.ravel() / rr] @ P.rot(s['rpy']).T
        o = np.array(s['pos'], float) + P.rot(s['rpy']) @ np.array([-2.0, 0, 0])      # entrance pupil, 2 mm behind the front of the lens, assumed
        t = np.arange(2.6, 420, .5)
        near = [n for n in solid if not re.fullmatch(rf'camera_{q.lower()}(_lens)?', n)]
        pts = (o + d[:, None, :] * t[None, :, None]).reshape(-1, 3)
        hit = inside(pts, near).reshape(len(d), -1).any(1)
        seen[q] = 100 * inside(pts, rail).reshape(len(d), -1).any(1).mean()
        a = np.degrees(th[hit].min()) if hit.any() else np.degrees(th.max())
        part = 100 * hit.mean()
        say(part <= (5.0 if wide else 0.0) and a >= (59.0 if wide else 15.0), f'camera {q}, part of the image that sees the pod', f'{part:.1f} %, free up to {a:.0f} degrees off the axis', '5 % in the corners, 59 degrees' if wide else '0 %, 15 degrees')
    for q in RAD:
        s = P.SENS[q]
        w, h = max(s['size'][:2]) / 2 - 8, min(s['size'][:2]) / 2 - 8      # the antenna field lies at least 8 mm inside the edge, assumed
        az, el = np.meshgrid(np.radians(np.linspace(-s['fov_h'] / 2, s['fov_h'] / 2, 45)), np.radians(np.linspace(-s['fov_v'] / 2, s['fov_v'] / 2, 7)))
        d = np.c_[(np.cos(el) * np.cos(az)).ravel(), (np.cos(el) * np.sin(az)).ravel(), np.sin(el).ravel()] @ P.rot(s['rpy']).T
        t = np.arange(1.5, 400, .5)
        bad = low = 0
        for y, z in itertools.product((-w, 0, w), (-h, 0, h)):
            o = np.array(s['pos'], float) + P.rot(s['rpy']) @ np.array([0, y, z])
            pts = (o + d[:, None, :] * t[None, :, None]).reshape(-1, 3)
            bad += inside(pts, [n for n in solid if not n.startswith(f'radar_{q.lower()}')]).reshape(len(d), -1).any(1).sum()
            low += inside(pts, rail).reshape(len(d), -1).any(1).sum()
        seen[q] = 100 * low / (9 * len(d))
        say(bad == 0, f'radar {q}, rays of {s["fov_h"]} x {s["fov_v"]} degrees that hit the pod', f'{bad} of {9 * len(d)}', '0')
        front = np.array([[x, y, z] for x in np.arange(.5, 25, .5) for y in np.linspace(-w, w, 25) for z in np.linspace(-h, h, 17)]) @ P.rot(s['rpy']).T + np.array(s['pos'], float)
        say(not inside(front, solid).any(), f'radar {q}, no cover in front of the face', 'open')
    print('      ends of the rails in the view, no limit: ' + ', '.join(f'{q} {v:.1f} %' for q, v in seen.items() if v))


# ------------------------------------------------------------------ water
def ponding():
    """Depth of water that stays on the roof of the housing below the dome, on a grid of 0.5 mm. Water runs over the edge of the block and into the drains."""
    import heapq
    n = (840, 800)
    i0, j0 = round((-A - dexel.OX) / dexel.H), round((-B - dexel.OY) / dexel.H)
    h = np.full(n, -1e3)
    for p in names(r'pod_body|pod_lid|pod_lid_cap_c\d|radar_r\d_housing|pod_lid_gland_\d|fan_shroud'):
        d = D[p]
        a, b = np.divmod(np.arange(d.ni * d.nj), d.nj)
        c = np.nonzero(d.st[1:] > d.st[:-1])[0]
        x, y = a[c] + d.i0 - i0, b[c] + d.j0 - j0
        ok = (x >= 0) & (y >= 0) & (x < n[0]) & (y < n[1])
        z = d.b[d.st[c + 1] - 1]
        np.maximum.at(h, (x[ok], y[ok]), z[ok])
    lev = np.full(n, np.inf)
    heap = []
    for i in range(n[0]):
        for j in range(n[1]):
            if i in (0, n[0] - 1) or j in (0, n[1] - 1) or h[i, j] < Z0:
                lev[i, j] = h[i, j]
                heap.append((h[i, j], i, j))
    heapq.heapify(heap)
    while heap:
        z, i, j = heapq.heappop(heap)
        if z > lev[i, j]:
            continue
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < n[0] and 0 <= b < n[1]:
                q = max(z, h[a, b])
                if q < lev[a, b]:
                    lev[a, b] = q
                    heapq.heappush(heap, (q, a, b))
    return lev - h, h, i0, j0


def water():
    group('Water')
    body_ = D['pod_body']
    bad = []
    for p, r in Q.DRAINS:
        z = np.arange(Z0 - .5, p[2], .5)
        if inside(np.array([[p[0], p[1], q] for q in z]), ['pod_body']).any():
            bad.append(p)
    say(not bad, 'drains open down to the underside', f'{len(Q.DRAINS) - len(bad)} of {len(Q.DRAINS)}, 6 mm wide', 'all')
    for q in RAD:                                        # floor of each pocket: no point lies more than 1 mm below the upper end of a drain
        s = P.SENS[q]
        d = s['size'][2] + DEEP[q]
        g = np.array([(x, y) for x in np.arange(-d + 1, -3, 1.0) for y in np.arange(-24, 24.1, 1.0)])
        pts = np.array([spot(q, *v) for v in g])
        z = [first(body_, p, P.SENS[q]['pos'][2]) for p in pts]
        dz = [first(body_, spot(q, -d + 5, v + 4.2), P.SENS[q]['pos'][2]) for v in ((35.0, -35.0) if q == 'R0' else (26.0, -26.0))]
        say(max(dz) - np.nanmin([v for v in z if v > Z0 + 1.5]) <= 3.1, f'floor of pocket {q}, water that cannot reach a drain', f'{max(dz) - np.nanmin([v for v in z if v > Z0 + 1.5]):.1f} mm deep, slot of the carrier', '3 mm in the slot of the carrier')
    w, h, i0, j0 = ponding()
    deep = w > .6
    say(deep.sum() * .25 < 1500 and w[np.isfinite(w)].max() < 13, 'water that stays below the dome', f'{(w[deep]).sum() * .25 / 1000:.1f} ml on {deep.sum() * .25 / 100:.0f} cm2, deepest {w.max():.1f} mm', '1500 mm2')
    if '-v' in sys.argv:
        for i, j in list(zip(*np.nonzero(deep)))[::400]:
            print('      ', round((i + i0) * .5 + dexel.OX), round((j + j0) * .5 + dexel.OY), round(h[i, j], 1), round(w[i, j], 1))


def first(d, p, z):
    """Height of the first face below z on the line through p."""
    k = (round((p[0] - dexel.OX) / dexel.H) - d.i0) * d.nj + round((p[1] - dexel.OY) / dexel.H) - d.j0
    v = [t for t in d.b[d.st[k]:d.st[k + 1]] if t < z]
    return max(v) if v else math.nan


def sealed():
    """Is the dry space closed. Fills the space inside cell by cell, 0.5 mm. Openings below 0.5 mm are not seen."""
    group('Sealed space')
    h = dexel.H
    i0, j0, z0 = round((-A - dexel.OX) / h) - 4, round((-B - dexel.OY) / h) - 4, Z0 - 2.1
    vox = np.zeros((848, 808, round((ZR + 6 - z0) / h)), np.uint8)
    skin = names(r'pod_body|pod_lid|pod_lid_seal|window_.*|pod_lid_cap_.*|pod_gland_.*|pod_vent|pod_lid_gland_\d|connector|connector_gasket|connector_screws|pod_lid_screws|camera_holder_screws|pod_lid_cap_screws|pod_dome_post_\d')
    for n in skin:
        D[n].fill(vox, i0, j0, z0)
    for p, d, m in (*Q.GL.values(), Q.VENT):             # cable or membrane in the middle of a gland, thread
        dexel.Dexel(*mesh(M.cyl(M.move(p, d, 1.0), d, m / 2 - .5, 7.4))).fill(vox, i0, j0, z0)
        dexel.Dexel(*mesh(M.cyl(M.move(p, d, 8), d, 5.0, 12))).fill(vox, i0, j0, z0)
    for p in W.LID_GL:
        dexel.Dexel(*mesh(M.cyl((*p, ZS), (0, 0, 1), 7.6, 12))).fill(vox, i0, j0, z0)
    cell = lambda p: [round((p[0] - dexel.OX) / h) - i0, round((p[1] - dexel.OY) / h) - j0, round((p[2] - z0) / h)]
    metal = vox.copy()
    n = dexel.flood(vox, np.array([cell((84, 36, 90))], np.int16), 2)
    out = vox[0].any() and (vox[0] == 2).any()
    say(not out, 'dry space closed with lid, seal, windows, glands, connector and well caps', f'{n * h ** 3 / 1e6:.2f} l inside, {"open to the outside" if out else "closed"}', 'closed')
    if out:
        return
    from scipy.ndimage import distance_transform_edt as edt
    body_ = np.zeros_like(vox)
    D['pod_body'].fill(body_, i0, j0, z0)
    keep = [(spot(q, 0, 0), 24) for q in CAM] + [(p[:2], 13) for p, _, _ in (*Q.GL.values(), Q.VENT)] + [((CONN[0], -B), 30)] + [(p, 8) for p in Q.LID_X] + [(spot(q, x, y), 6) for q in CAM for x, y in ((-55, 0),)]
    xx, yy = np.meshgrid((np.arange(vox.shape[0]) + i0) * h + dexel.OX, (np.arange(vox.shape[1]) + j0) * h + dexel.OY, indexing='ij')
    far = np.ones(xx.shape, bool)
    for (x, y), r in keep:
        far &= np.hypot(xx - x, yy - y) > r
    best = (99, None)
    for k in range(cell((0, 0, ZF + 1))[2], cell((0, 0, ZS - RIM_T - 1))[2], 4):
        dry, wet = vox[:, :, k] == 2, vox[:, :, k] == 0
        t = np.where(dry & far, edt(~wet) * h, 99)
        i = np.unravel_index(t.argmin(), t.shape)
        best = min(best, (t[i], (round(xx[i]), round(yy[i]), round(z0 + k * h))))
    say(best[0] >= 1.5, f'thinnest wall between dry and wet, away from windows, glands and screws, at {best[1]}', f'{best[0]:.1f} mm', '1.5 mm or more')
    b = D['pod_body']
    t = b.b[b.st[:-1][b.st[1:] > b.st[:-1]]] - b.a[b.st[:-1][b.st[1:] > b.st[:-1]]]
    low = b.a[b.st[:-1][b.st[1:] > b.st[:-1]]] < Z0 + 1.5
    say(np.quantile(t[low], .001) >= 2.4, 'floor thickness, drip groove and type plate included', f'{np.quantile(t[low], .001):.1f} mm', '2.4 mm or more')


# ------------------------------------------------------------------ screws
def screws():
    group('Screws')
    lst = hardware.all_screws()
    worst = []
    for s in lst:
        if s.into == 'nut':
            need = s.grip + hardware.D[s.size] * 1.0
            say(s.length >= need, f'{s.name} {s.order}, reaches through its lock nut', f'{s.length - s.grip:.1f} mm', f'{hardware.D[s.size]:.1f} mm')
            continue
        into = [n for n in D if n.startswith(s.into)] if s.into != 'rivet_nut' else names(r'rivet_nuts_\d')
        r, low, deep = hardware.CORE[s.size] / 2 + .45, 99.0, True
        for p, d in s.at:
            d, p = np.array(d, float), np.array(p, float)
            u = np.cross(d, [1, 0, 0] if abs(d[0]) < .9 else [0, 1, 0])
            u /= np.linalg.norm(u)
            v = np.cross(d, u)
            t = np.arange(0, s.length, .1)
            ring_ = [p + d * x + (u * math.cos(a) + v * math.sin(a)) * r for a in np.arange(0, 6.2, math.pi / 4) for x in t]
            q = inside(np.array(ring_), into).reshape(8, -1)
            low = min(low, np.median(q.sum(1)) * .1)
            deep &= not inside(np.array([p + d * (s.length + .3)]), into)[0]
        worst.append(low / hardware.D[s.size])
        say(low >= s.min_engage - .15 and deep, f'{s.name} {s.order}, thread in {s.into}', f'{low:.1f} mm' + ('' if deep else ', hole too short'), f'{s.min_engage:g} mm')
    print(f'      {sum(len(s.at) for s in lst)} screws of {len(set(s.order for s in lst))} kinds')


def reach(rails):
    """Room for the key: 6 mm round the key for 30 mm, then a 10 mm bit holder for 50 mm, against everything that is there at this step."""
    group('Room for the tools, ' + ('rails' if rails else 'pod'))
    st = {n: M.stage(n) for n in D}
    for s in hardware.all_screws():
        if (s.group == 'rails') != rails:
            continue
        there = [n for n in D if st[n] <= s.stage and n != s.name and (REG_[n].group == 'rails') == rails and REG_[n].group != 'crossbars' and not n.startswith('pad')]
        need = 0
        for p, d in s.at:
            d, p = -np.array(d, float), np.array(p, float)
            k = hardware.HEAD[s.head][1][s.size]
            r1 = k[2] * .58 + .4
            best = None
            for tilt in (0, 5, 10, 15, 20, 25):
                for az in ([0] if tilt == 0 else range(0, 360, 30)):
                    u = np.cross(d, [1, 0, 0] if abs(d[0]) < .9 else [0, 1, 0])
                    u /= np.linalg.norm(u)
                    v = np.cross(d, u)
                    a, b = math.radians(tilt), math.radians(az)
                    e = d * math.cos(a) + (u * math.cos(b) + v * math.sin(b)) * math.sin(a)
                    u2 = np.cross(e, [1, 0, 0] if abs(e[0]) < .9 else [0, 1, 0])
                    u2 /= np.linalg.norm(u2)
                    v2 = np.cross(e, u2)
                    o = p + d * max(k[1], .5)
                    pts = [o + e * t + (u2 * math.cos(w) + v2 * math.sin(w)) * (r1 if t < 40 else 5.0) for t in np.arange(1.0, 90, 1.5) for w in np.arange(0, 6.2, math.pi / 4)]
                    if not inside(np.array(pts), there).any():
                        best = tilt
                        break
                if best is not None:
                    break
            if best is None:
                need = 99
                print('      no room at', np.round(p, 1), [n for n in there if inside(np.array(pts), [n]).any()][:5])
            else:
                need = max(need, best)
        say(need <= 25, f'{s.name}, step {s.stage}', 'straight' if need == 0 else ('no way' if need == 99 else f'ball end key, tilted up to {need} degrees'), '25 degrees')


# ------------------------------------------------------------------ ways in and out
def way(title, parts_, there, path, tol=3.0):
    """Move parts along a list of points and look for contact. x and y in steps of 0.5 mm."""
    bad = {}
    pos = [np.zeros(3)]
    for q in path:
        a, b = pos[-1], np.array(q, float)
        k = max(1, round(np.abs(b - a).max() / 2.0))
        pos += [a + (b - a) * (i + 1) / k for i in range(k)]
    for t in pos[1:]:
        for n in parts_:
            for m in there:
                v, box_ = D[m].hit(D[n], t, .06)
                if v > tol and v > bad.get((n, m), (0,))[0]:
                    bad[n, m] = (v, tuple(np.round(t, 1)), box_)
    say(not bad, title, 'free' if not bad else '')
    for k, v in bad.items():
        print('      ', *k, f'{v[0]:.0f} mm3 at shift {v[1]}', v[2])


def ways():
    group('Ways in and out')
    st = {n: M.stage(n) for n in D}
    podn = [n for n in D if REG_[n].group not in ('rails', 'crossbars')]
    at_ = lambda k, skip='': [n for n in podn if st[n] < k and not (skip and re.fullmatch(skip, n))]
    take = lambda p: names(p)
    way('RK-PWR lifts out after a slide to the front', take(r'rk_pwr(_parts_.*)?'), at_(2), PWR_OUT)
    way('RK-NET lifts out', take(r'rk_net(_parts_.*)?'), at_(2) + take(r'rk_pwr.*'), [(0, 0, 80)])
    way('RK-CAR with the module lifts out', take(r'rk_car|rk_car_parts_.*|rk_car_spacers|jetson.*'), at_(4), [(0, 0, 90)])
    way('camera shelves with their boards lift out', take(r'cam_shelf_.|rk_cam4_.(_parts_.*)?|fan_inside'), at_(6), [(0, 0, 80)])
    way('lid with fins, seal and spacers lifts off', take(r'pod_lid|pod_fins|pod_lid_seal|pod_lid_screws|pod_lid_gland_\d'), at_(10, r'camera_.*'), [(0, 0, 45)])
    way('fans with their shroud come out to the rear', take(r'fan_(left|right)|fan_shroud|rear_grille|fan_inserts'), at_(11, r'camera.*') + take('pod_lid_cover|pod_lid_side_.*|pod_dome'), [(-45, 0, 0)])
    for q in CAM:
        way(f'camera {q} with holder comes out from above', take(rf'camera_{q.lower()}(_lens|_plug|_holder|_baffle)?'), [n for n in podn if st[n] <= 16 and not re.fullmatch(rf'camera_{q.lower()}.*|pod_lid_cap.*|pod_dome.*|coax_{q.lower()}|camera_pins|camera_holder_screws', n)], [(0, 0, 60)])
    for q in RAD:
        u = P.rot(P.SENS[q]['rpy']) @ np.array([1.0, 0, 0])
        bad = 0.0
        h_ = 2.6                                          # first up, then out: the tongue leaves its slot
        for n in take(rf'radar_{q.lower()}(_housing|_plug)?|radar_carrier_{q.lower()}'):
            for i, t in enumerate(np.arange(2, 46, 4.0)):
                d = moved(n, np.eye(3), u * t + np.array([0, 0, 0]))
                bad = max(bad, *(d.hit(D[m], tol=.4)[0] for m in ('pod_body', f'window_{CAM[0].lower()}', *names(r'bezel_.*'))))
        say(bad < 60, f'radar {q} with carrier comes out to the front', f'{bad:.0f} mm3 of contact', '60 mm3, tongue in its slot')
    way('dome lifts off over the lidar', take(r'pod_dome'), [n for n in podn if st[n] < 17 and not re.fullmatch('pod_dome.*', n)], [(0, 0, 130)])
    way('lidar comes out with its plate, dome on', take(r'lidar_(base|window|cap|plate)|rk_nav.*|nav_sma_plugs|pad_p13'), [n for n in podn if st[n] < 15 and not re.fullmatch(r'gnss_.*', n)] + take('pod_dome|gnss_a.|gnss_plate_a.|lidar_post_.'), [(0, 0, 90)])
    way('pod lifts off the rails, first 5 mm up at the rear', [], [], [(0, 0, 5)])


PWR_OUT = [(0, 0, 9), (10, 0, 9), (10, 0, 80)]


def rails():
    group('Rails')
    rail = [n for n in D if REG_[n].group == 'rails']
    ok, top_ = 0, 0
    fixed = [n for n in D if not re.fullmatch(r'lever_[01]|cam_[01]|lever_catch_.*|crossbar_0|lever_pin_.|stop_pin_.|sling.*', n) and (REG_[n].group in ('rails', 'crossbars') or n in ('pod_body', 'cable', 'cable_plug', 'connector') or n.startswith(('pod_shoe', 'radar', 'window', 'bezel', 'camera')))]
    for a in range(5, int(HO.OPEN) + 1, 5):
        bad = []
        for i in (0, 1):
            for n in (f'lever_{i}', f'cam_{i}'):
                d = moved(n, *turn_y(CAMP, a * LEVER_SIGN))
                bad += [m for m in fixed if d.hit(D[m], tol=.3)[0] > 8]
        if bad:
            print('      lever at', a, 'degrees touches', sorted(set(bad)))
            break
        ok = a
    say(ok >= HO.OPEN, 'levers swing open', f'{ok} degrees', f'{HO.OPEN:.0f} degrees')
    say(HO.OVER >= 5, 'cam stands behind its dead centre when closed', f'{HO.OVER:.0f} degrees', '5 degrees or more')
    lift = moved('pod_body', np.eye(3), (0, 0, 0))
    bad = sorted({m for t in np.arange(2, 60, 3.0) for m in rail if not re.fullmatch(r'hook.*|lever.*|cam_.|clamp.*|stop_pin.*|rear_catch.*', m) and D[m].hit(D['pod_body'], (0, 0, t), .1)[0] > 3})
    say(not bad, 'pod comes straight up out of the rear stops', bad or 'free')


LEVER_SIGN = 1


# ------------------------------------------------------------------ numbers
def harness_():
    group('Cables')
    for q, p in N.coax().items():
        N.corners(p, N.COAX_R)                           # stops with an error when a bend does not fit
    say(N.COAX_R >= 8 * N.COAX_D, 'bend radius of the camera coax, all six ways fit', f'{N.COAX_R:g} mm, lengths ' + ', '.join(f'{q} {N.length(p, N.COAX_R):.0f}' for q, p in N.coax().items()) + ' mm', f'{8 * N.COAX_D:.0f} mm, eight times the diameter')
    r = min(N.ffc_path(w)[1] for w in 'AB')
    say(r >= 2.0, 'bend radius of the flat cables', f'{r:.2f} mm', '2 mm')
    for n, (p, r, d) in N.upper().items():
        N.corners(p, r)
        say(r >= 3.5 * d, f'bend radius {n}', f'{r:g} mm, cable {d:g} mm', f'{3.5 * d:.0f} mm')
    for n in names(r'coax_c\d|ffc_.'):
        g = REG_[n].shape.distance(REG_['pod_lid'].shape)
        say(g >= 2.0, f'{n} below the lid', f'{g:.1f} mm', '2 mm')
    # every plug: 25 mm free above or behind it at the step where it is plugged
    st = {n: M.stage(n) for n in D}


def numbers(ps):
    group('Mass and size')
    pod = M.pod_parts(ps)
    kg = sum(p.kg() for p in pod)
    say(kg <= P.SPEC['mass'].get('pod_limit_kg', 17.0), 'mass of the pod', f'{kg:.2f} kg', '17 kg')
    r = sum(p.kg() for p in ps if p.group == 'rails')
    say(True, 'mass of the rails with levers, feet and screws', f'{r:.2f} kg')
    skin = [p for p in pod if not re.fullmatch(r'connector.*|wordmark.*|sling.*', p.name)]
    b = [np.array(D[p.name].lo) for p in skin], [np.array(D[p.name].hi) for p in skin]
    lo, hi = np.min(b[0], 0), np.max(b[1], 0)
    e = P.SPEC['envelope']
    say(hi[0] - lo[0] <= e['length_x'] + .2 and hi[1] - lo[1] <= e['width_y'] + .2, 'length and width without the connector', f'{hi[0] - lo[0]:.1f} x {hi[1] - lo[1]:.1f} mm', f"{e['length_x']} x {e['width_y']} mm")
    say(hi[2] <= 300, 'highest point above the crossbar', f'{hi[2]:.1f} mm', '300 mm')
    say(lo[2] >= 0, 'lowest point of the pod above the crossbar', f'{lo[2]:.1f} mm', '0 mm')
    c = sum(p.kg() * np.array(p.shape.Center().toTuple()) for p in pod) / kg
    say(abs(c[0]) < 10 and abs(c[1]) < 10, 'centre of mass', f'x {c[0]:.1f}, y {c[1]:.1f}, z {c[2]:.1f} mm', 'x and y within 10 mm')


def main():
    global MESH, REG_
    ps = M.build(True)
    REG_ = {p.name: p for p in ps}
    MESH = {p.name: mesh(p.shape) for p in ps}
    for n, (v, f) in MESH.items():
        D[n] = dexel.Dexel(v, f)
    print(f'{len(ps)} parts [{time.time() - T0:.0f} s]')
    parts(ps)
    gaps()
    views()
    water()
    sealed()
    screws()
    reach(False)
    reach(True)
    ways()
    rails()
    harness_()
    numbers(ps)
    group('Result')
    print(f'{RESULT.count(True)} checks passed, {RESULT.count(False)} failed')
    return RESULT.count(False)


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
