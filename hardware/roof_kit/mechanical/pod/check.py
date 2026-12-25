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


def dome_wall():
    """Thickness of the dome, measured square to its outer surface."""
    v, f = MESH['pod_dome']
    e = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    a = np.linalg.norm(e, axis=1) / 2
    k = (a > 1e-4) & (e[:, 2] > .6 * a)
    c, n, a = v[f[k]].mean(1), e[k] / (2 * a[k][:, None]), a[k]
    t = np.arange(.2, 8, .1)
    h = inside((c[:, None, :] - n[:, None, :] * t[None, :, None]).reshape(-1, 3), ['pod_dome']).reshape(len(c), -1)
    w = np.where(h.all(1), 8, t[np.argmin(h, 1)])
    lim = DOME['wall'] - .2
    say((part := 100 * a[w >= lim].sum() / a.sum()) >= 98, f'part of the dome with a wall of {lim:g} mm or more', f'{part:.1f} %', '98 %')


def gaps():
    group('Gaps')
    for a, b, lim, why in GAPS:
        d = REG_[a].shape.distance(REG_[b].shape)
        say(d >= lim - .005, f'gap {a}, {b}' + (f', {why}' if why else ''), f'{d:.2f} mm', f'{lim} mm or more')
    dome_wall()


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
VOX = {}


def water():
    """Rain that gets below the dome must run out again. Cells of 1 x 1 x 0.5 mm: how high would the water have to rise in each of them to run away."""
    group('Water')
    low = [n for n in D if REG_[n].group == 'rails']
    bad = []
    for p, r in Q.DRAINS:
        z = np.arange(Z0 - 6, p[2], .5)
        q = np.array([[p[0] + a, p[1] + b, c] for a, b in ((0, 0), (2, 0), (-2, 0), (0, 2), (0, -2)) for c in z])
        if inside(q, ['pod_body']).any() or inside(q, low).reshape(5, -1).any(1).all():
            bad.append(tuple(round(v) for v in p[:2]))
    say(not bad, f'drains of {2 * Q.DRAINS[0][1]:g} mm open, free for 6 mm below at least at one side', f'{len(Q.DRAINS) - len(bad)} of {len(Q.DRAINS)}' + (f', closed: {bad}' if bad else ''), 'all')
    if not VOX:
        say(False, 'water below the dome', 'not checked, the dry space is open')
        return
    vox, i0, j0, z0 = VOX['v'].copy(), *VOX['o']
    vox[vox == 2] = 1                                    # dry space
    for n in names(r'pod_fins|pod_lid_spacer_\d|lidar_post_\d|radar_r\d(_housing)?|radar_carrier_.*|radar_pad_.*|fan_(shroud|foam|left|right|inserts)|pod_lid_side_.*|pod_shoe.*|fan_shroud_screws|radar_carrier_screws.*|bezel_.*|rear_grille|lidar_cable|rk_nav_cable'):
        D[n].fill(vox, i0, j0, z0)
    vox = (vox[1::2, 1::2] > 0).astype(np.uint8)
    lev = dexel.spill(vox)
    k = np.arange(vox.shape[2])
    wet = (lev > k + 1) & (vox == 0)
    ml = wet.sum() * .5 / 1000
    depth = wet.sum(2) * .5
    from scipy import ndimage as nd
    lab, n = nd.label(depth >= 1.0)
    pools = sorted(((depth[lab == i].sum() / 1000, depth[lab == i].max(), *(np.argwhere(lab == i).mean(0) * 1.0 + .5)) for i in range(1, n + 1)), reverse=True)
    pools = [(m, d, round(x + i0 * .5 + dexel.OX), round(y + j0 * .5 + dexel.OY)) for m, d, x, y in pools if m > .1]
    VOX['pools'] = depth
    say(ml < 25 and (not pools or pools[0][0] < 6), 'water that stays below the dome and in the pockets', f'{ml:.1f} ml in all' + (f', largest pool {pools[0][0]:.1f} ml, {pools[0][1]:.1f} mm deep at x {pools[0][2]}, y {pools[0][3]}' if pools else ''), '25 ml in all, 6 ml in one place')
    if '-v' in sys.argv:
        for m, d, x, y in pools[:20]:
            print(f'      pool {m:.1f} ml, {d:.1f} mm deep at x {x}, y {y}')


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
        dexel.Dexel(*mesh(M.cyl(M.move(p, d, 1.0), d, m / 2 - .5, 7.4).val())).fill(vox, i0, j0, z0)
        dexel.Dexel(*mesh(M.cyl(M.move(p, d, 8), d, 5.0, 12).val())).fill(vox, i0, j0, z0)
    for p in W.LID_GL:
        dexel.Dexel(*mesh(M.cyl((*p, ZS), (0, 0, 1), 7.6, 12).val())).fill(vox, i0, j0, z0)
    cell = lambda p: [round((p[0] - dexel.OX) / h) - i0, round((p[1] - dexel.OY) / h) - j0, round((p[2] - z0) / h)]
    metal = vox.copy()
    n = dexel.flood(vox, np.array([cell((84, 36, 90))], np.int16), 2)
    out = vox[0].any() and (vox[0] == 2).any()
    say(not out, 'dry space closed with lid, seal, windows, glands, connector and well caps', f'{n * h ** 3 / 1e6:.2f} l inside, {"open to the outside" if out else "closed"}', 'closed')
    if out:
        VOX.clear()
        return
    VOX.update(v=vox, o=(i0, j0, z0))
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
    k = np.nonzero(b.st[1:] > b.st[:-1])[0]
    a, t, x = b.a[b.st[k]], b.b[b.st[k]] - b.a[b.st[k]], (k // b.nj + b.i0) * h + dexel.OX
    low = (a > Z0 - 2.5) & (a < Z0 + 1.5)
    for sel, name, lim in ((x < XF, 'floor of the dry space, below the threads', 2.0), ((x > XF) & (x < A - 6), 'floor of the front radar pocket', 1.4)):
        v = np.quantile(t[low & sel], .0005)
        say(v >= lim - .03, f'thinnest place, {name}', f'{v:.1f} mm', f'{lim} mm or more')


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
        into = [n for n in D if n.startswith(tuple(s.into.split('|')))] if s.into != 'rivet_nut' else names(r'rivet_nuts_\d')
        r, low, deep = hardware.CORE[s.size] / 2 + .45, 99.0, True
        end = s.length - s.washer                        # tip of the screw below its seat
        for p, d in s.at:
            d, p = np.array(d, float), np.array(p, float)
            u = np.cross(d, [1, 0, 0] if abs(d[0]) < .9 else [0, 1, 0])
            u /= np.linalg.norm(u)
            v = np.cross(d, u)
            t = np.arange(0, end, .1)
            ring_ = [p + d * x + (u * math.cos(a) + v * math.sin(a)) * r for a in np.arange(0, 6.2, math.pi / 4) for x in t]
            q = inside(np.array(ring_), into).reshape(8, -1)
            low = min(low, np.median(q.sum(1)) * .1)
            deep &= not inside(np.array([p + d * (end + .3)]), into)[0]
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
        there = [n for n in D if st[n] <= s.stage and (REG_[n].group == 'rails') == rails and REG_[n].group != 'crossbars' and not n.startswith('pad')]
        if s.bench:
            there = names(s.bench)
        there = [n for n in there if n != s.name and not (s.later and st[n] == s.stage and re.fullmatch(s.later, n))]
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
        say(need <= 25, f'{s.name}, step {s.stage}', ('straight' if need == 0 else ('no way' if need == 99 else f'ball end key, tilted up to {need} degrees')) + (', on the bench' if s.bench else ''), '25 degrees')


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
    way('RK-PWR lifts out: 15 mm up, 27 mm to the front, up', take(r'rk_pwr(_parts_.*)?'), at_(2), [(0, 0, 15), (27, 0, 15), (27, 0, 80)])
    way('RK-NET lifts out: 20 mm up, 5 mm to the front, up', take(r'rk_net(_parts_.*)?'), at_(2) + take(r'rk_pwr.*'), [(0, 0, 20), (5, 0, 20), (5, 0, 80)])
    way('RK-CAR with the module lifts out', take(r'rk_car|rk_car_parts_.*|rk_car_spacers|jetson.*'), at_(4), [(0, 0, 90)])
    way('camera shelf A with its board lifts out', take(r'cam_shelf_a|rk_cam4_a(_parts_.*)?'), at_(6), [(0, 0, 20), (0, -4, 20), (0, -4, 80)])
    way('camera shelf B with its board lifts out', take(r'cam_shelf_b|rk_cam4_b(_parts_.*)?'), at_(6), [(0, 0, 20), (-4, 0, 20), (-4, 0, 80)])
    way('lid with fins, seal and spacers lifts off', take(r'pod_lid|pod_fins|pod_lid_seal|pod_lid_screws|pod_lid_gland_\d'), at_(10, r'camera_.*'), [(0, 0, 45)])
    way('fans with their shroud come out to the rear', take(r'fan_(left|right)|fan_shroud|rear_grille|fan_inserts'), [n for n in at_(11, r'camera.*') if n != 'pod_lid_screws'] + take('pod_lid_cover|pod_lid_side_.*|pod_dome'), [(-45, 0, 0)])
    for q in CAM:
        c, n_ = math.radians(P.SENS[q]['rpy'][2]), q.lower()
        b = tuple(-round(MO.BACK_OFF * v * 2 + .2 * np.sign(round(v))) / 2 for v in (math.cos(c), math.sin(c)))      # to a full line of the grid
        way(f'camera {q} with its holder comes out from above, {MO.BACK_OFF} mm back first', take(rf'camera_{n_}(_lens|_plug|_holder)?'), [n for n in podn if st[n] <= 16 and not re.fullmatch(rf'camera_{n_}(_lens|_plug|_holder|_foam)?|pod_lid_cap.*|pod_dome.*|coax_{n_}|camera_holder_screws', n)], [(*b, 0), (*b, 60)])
    for q in RAD:
        u = P.rot(P.SENS[q]['rpy']) @ np.array([1.0, 0, 0])
        bad = {}
        for n in take(rf'radar_{q.lower()}(_housing|_plug)?|radar_carrier_{q.lower()}'):
            for t in np.arange(2, 46, 4.0):
                d = moved(n, np.eye(3), u * t)
                for m in ('pod_body', f'radar_pad_{q.lower()}', *names(r'bezel_.*|window_c\d')):
                    v = d.hit(D[m], tol=.4)[0]
                    if v > max(8, bad.get((n, m), 0)):
                        bad[n, m] = round(v)
        say(not bad, f'radar {q} with its carrier comes straight out', bad or 'free')
    way('dome lifts off over the lidar', take(r'pod_dome'), [n for n in podn if st[n] < 17 and not re.fullmatch('pod_dome.*', n)], [(0, 0, 130)])
    way('lidar and RK-NAV come up with their plate, dome off, cables open', take(r'lidar_(base|window|cap|plate)|rk_nav(?!_cable|_gland).*|nav_sma_plugs|pad_p13'), [n for n in podn if st[n] < 16 and not re.fullmatch(r'gnss_cable.*|rk_nav.*|nav_.*|pad_p13|lidar_.*', n)] + take(r'lidar_post_\d'), [(0, 0, 90)])


def rails():
    group('Rails')
    turning = lambda i: (f'lever_{i}', f'cam_{i}', f'lever_catch_{i}', 'lever_catch_screws')
    fixed = [n for n in D if not re.fullmatch(r'lever_[01]|cam_[01]|lever_catch_.*|crossbar_0|sling.*|lever_pin_.', n) and (REG_[n].group in ('rails', 'crossbars') or n in ('pod_body', 'cable', 'cable_plug', 'connector') or n.startswith(('pod_shoe', 'radar', 'window', 'bezel', 'camera')))]

    def touch(a):
        bad = set()
        for i in (0, 1):
            for n in turning(i)[:3]:
                d = moved(n, *turn_y(CAMP, a))
                bad |= {m for m in fixed if d.hit(D[m], tol=.3)[0] > 6}
        return bad
    ok = 0
    for a in (*range(4, int(HO.OPEN), 4), HO.OPEN):
        if bad := touch(a):
            print(f'      lever at {a:g} degrees touches', sorted(bad))
            break
        ok = a
    say(ok >= HO.OPEN, 'levers swing open', f'{ok:.0f} degrees', f'{HO.OPEN:.0f} degrees')
    bad = touch(HO.OPEN + 2)
    say(bad == {'stop_pin_0', 'stop_pin_1'}, 'heel of the open lever stops on the stop pin before anything else', sorted(bad))
    say(HO.OVER >= 5, 'cam stands behind its dead centre when closed', f'{HO.OVER:.0f} degrees', '5 degrees or more')
    # the way of the pod: rear up while the front lugs turn in the hooks, then 22 mm back, then up. Levers open, the spring catch gives way
    mv = {n: D[n] for n in D if REG_[n].group == 'rails' and not re.fullmatch(r'lever_[01]|cam_[01]|lever_catch.*|rear_catch.*|foot_.*|t_bolt.*|tie_.*|cable.*|clamp_screws|hook_screws.*|rivet.*|rail_(caps|sleeves).*', n)}
    for i in (0, 1):
        for n in turning(i)[:2]:
            mv[n] = moved(n, *turn_y(CAMP, HO.OPEN))
    low = ['pod_body', *names(r'pod_shoe_.*|connector|radar_r[34](_housing)?')]
    pivot, stuck = (HO.PAD_X[0] + 16, Z0), None
    last, trail = (0.0, 0.0), []

    def blocked(th, dx, dz, soft):
        out = {}
        for n in low:
            for m, e in mv.items():
                v = e.hit(PART[th, n], (dx, 0, dz), .1)[0]
                if v > (soft if m.startswith('pads') else 30 if 'liner' in m else 6):
                    out[n, m] = round(v)
        return out
    PART = {}
    for th in (.5, 1, 1.5, 2, 2.5, 3, 3.5, 4, 5, 6):
        for n in low:
            PART[th, n] = moved(n, *turn_y(pivot, th))
        best = None
        for dx, dz in sorted(itertools.product((last[0], last[0] - .5, last[0] + .5, last[0] - 1.0), (0, .25, .5)), key=lambda q: abs(q[0] - last[0]) + q[1]):
            b = blocked(th, dx, dz, 400)
            if not b:
                last, best = (dx, dz), 1
                break
            if stuck is None or len(b) < len(stuck):
                stuck = b
        if best is None:
            break
        trail.append((th, *last))
        stuck = None
    say(stuck is None, 'rear of the pod lifts out past the open levers and the rear stops', f'up to {trail[-1][0] if trail else 0:g} degrees' + (f', shift {last[0]:g} mm' if not stuck else f', then {stuck}'), '6 degrees')
    if not stuck:
        bad = {}
        for dx in np.arange(last[0], -22.5, -2.0):
            bad.update(blocked(6, dx, last[1] + .5 - .2 * dx, 400))      # the lip of the hook rises by 15 degrees
        for dz in np.arange(6, 60, 4.0):
            bad.update(blocked(6, -22.0, dz, 400))
        say(not bad, 'then 22 mm back out of the hooks, rising along their taper, and up', bad or 'free')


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
    plugs()


PLUG = {'Nano-Fit': 6.7, 'Mini-Fit': 11.0, 'Micro-Fit': 7.5, 'JST_SH': 3.6}      # height of the plug above the board, mm, estimated
OUT = 10.0                              # an angled plug stands out by this much, estimated. The next 8 mm are for the bend of the wires
RISE = {'J8': 4.6}                      # its wires bend up over the edge of RK-NET
GAP_WIRES = {'J2': (4.1, 10.7)}         # RK-PWR J2: the post of RK-CAR stands in front of the middle contacts. They stay empty. The wires of the four outer contacts pass it with a slight bend


def plugs():
    """Room for plug and wires at every connector of the boards: 18 mm in front of an angled one, 20 mm above an upright one. The plugs of RK-PWR go in before RK-CAR."""
    import json
    bd = json.loads((HERE.parent / 'cad' / 'boards.json').read_text(encoding='utf-8'))
    st, bad, n = {k: M.stage(k) for k in D}, {}, 0
    for name, z in (('RK-PWR', P.PWR_TOP), ('RK-NET', P.NET_TOP)):
        w, h = bd[name]['size']
        there = [k for k in D if st[k] <= 7 and REG_[k].group not in ('rails', 'crossbars') and not re.match(name.lower().replace('-', '_'), k)]
        for p in bd[name]['parts']:
            key = next((k for k in PLUG if k in p['fp']), None)
            if key is None or p['ref'] == 'J13':
                continue
            x0, x1, y0, y1, top, ref = p['x0'] + .3, p['x1'] - .3, p['y0'] + .3, p['y1'] - .3, PLUG[key], p['ref'] if name == 'RK-PWR' else ''
            grid = lambda a0, a1, b0, b1, z0, z1: [(*P.c2k(P.LAYOUT[name]['x'][0] + a, P.LAYOUT[name]['y'][0] + b), c) for a in np.arange(a0, a1, .5) for b in np.arange(b0, b1, .5) for c in np.arange(z0, z1, .5)]
            if 'Horizontal' in p['fp']:
                e = min((x0, 'l'), (w - x1, 'r'), (y0, 'u'), (h - y1, 'd'))[1]
                strip = lambda f, t: {'u': (x0, x1, -t, -f), 'd': (x0, x1, h + f, h + t), 'l': (-t, -f, y0, y1), 'r': (w + f, w + t, y0, y1)}[e]
                wires = grid(*strip(OUT, OUT + 8), z + RISE.get(ref, .7), z + top)
                if ref in GAP_WIRES:
                    lo, hi = GAP_WIRES[ref]
                    mid = P.c2k(P.LAYOUT[name]['x'][0] + x0, 0)[1]
                    wires = [q for q in wires if not lo < mid - q[1] < hi]
                q = np.array(grid(*strip(0, OUT), z + .7, z + top) + wires)
            else:
                q = np.array(grid(x0, x1, y0, y1, z + 10, z + 30))
            n += 1
            for m in there:
                v = inside(q, [m]).sum()
                if v > 12:
                    bad[f'{name} {p["ref"]}', m] = f'{v / 8:.0f} mm3'
    say(not bad, f'room for {n} plugs: 18 mm in front of an angled one, 20 mm above an upright one', bad or 'free')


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
    sealed()
    water()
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
