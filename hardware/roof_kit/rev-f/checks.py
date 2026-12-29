"""Checks of revision F: overlaps, loose parts, cables, service, view of the sensors, size, mass, heat.

    python checks.py [--cap] [parts] [walls] [joined] [cables] [service] [view] [numbers]      no word: all. Exit code 1 when a check fails

Uses the functions of ../rev-e/check.py. What the cameras see around a real car is in view.py.
"""
import os
import pickle
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'rev-e')]
sys.dont_write_bytecode = True
import numpy as np
import shapely
import trimesh

import check as C
import heat
import unit as K
from check import mesh, say, solid

# pressed together or glued on purpose
C.PRESSED = [('dome', 'dome_screws'), ('dome_posts', 'dome_screws'), ('dome_posts', 'dome_inserts')]
CAR = ('crossbar', 'rail', 'foot', 'clamp', 'hook', 't_bolt', 'pads', 'knob')        # they lie on the roof
SKIN = ('housing', 'dome', 'dome_', 'seam', 'intake_mesh', 'mesh_screws', 'grille', 'wordmark', 'window_', 'radar_cover', 'service_hatch', 'lidar_cap_blind', 'car_connector', 'network_', 'cable_plug', 'cable_to_car', 'skin_', 'hatch_')


def parts(ps, lidar):
    for n, _, _, f in K.OWN.values():
        s = next((solid(p) for p in ps if p.name == n), None) if n in ('housing', 'dome', 'base_plate', 'heat_sink', 'lidar_plate', 'grille') else K.comp(f().vals())
        if s is not None and not (s.isValid() and len(s.Solids()) == 1):
            say(False, f'{n} is not one closed solid: {len(s.Solids())}')
    c, n = C.clashes(ps)
    say(not c, f'{len(ps)} parts, {n} pairs of solids compared, none inside another' if not c else 'parts in one another: ' + ''.join(f'\n       {v:7d} mm3  {a} / {b}' for v, a, b in c))


def walls(ps, lidar):
    """Thickness of the printed covers. Dome: distance from its inner to its outer surface. Housing: rays through the wall."""
    from scipy.spatial import cKDTree
    def tri(s):
        v, f = s.val().tessellate(.05, .15)
        return trimesh.Trimesh([q.toTuple() for q in v], f)
    out, inn = tri(K.T.dome_solid()), tri(K.T.dome_solid(K.DOME_T))
    a, b = (trimesh.sample.sample_surface(m, n, seed=1)[0] for m, n in ((out, 900000), (inn, 60000)))
    z0 = K.T.dome_loops()[1][0][0]
    b = b[(b[:, 2] > z0 + 1) & (np.hypot(b[:, 0], b[:, 1]) > 70)]
    d = cKDTree(a).query(b)[0]
    say(d.min() > .85 * K.DOME_T and d.max() < 1.25 * K.DOME_T, f'dome {d.min():.1f} to {d.max():.1f} mm thick, wanted {K.DOME_T:.0f}')
    m = tri(K.skin())
    p, f = trimesh.sample.sample_surface(m, 6000, seed=1)
    n = m.face_normals[f]
    at, ray, _ = m.ray.intersects_location(p - n * .02, -n, multiple_hits=False)
    t = np.linalg.norm(at - p[ray], axis=1)
    thin = t < .6
    say(thin.mean() < .004, f'housing: {(t > 1.5).mean():.1%} of the surface has 1.5 mm or more behind it, {thin.mean():.1%} less than 0.6 mm')


def joined(ps, lidar):
    C.joined(ps, lidar)


def cables(ps, lidar):
    w = {}
    for a, b, at, d in C.wires([p for p in ps if p.name != 'cable_foam'], lidar):         # they run through slits in the foam
        if (a, b) not in w or d < w[a, b][1]:
            w[a, b] = at, d
    w = [(*k, *v) for k, v in w.items()]
    say(not w, f'{len(K.cables(lidar))} cables clear of all parts and of each other' if not w else 'cables touch: ' + ''.join(f'\n       {q}' for q in w))


def lifts(cover, stay, step=2.0):
    """Points of the parts that stay and stand in the way when the cover goes straight up, as part name and place."""
    m, out = trimesh.util.concatenate([mesh(p) for p in cover]), {}
    pts, own = [], []
    for p in stay:
        q = mesh(p)
        v = np.vstack([q.vertices, trimesh.sample.sample_surface(q, int(q.area / 25) + 50, seed=1)[0]])
        pts.append(v), own.extend([p.name] * len(v))
    pts, own = np.vstack(pts), np.array(own)
    for z in np.arange(m.bounds[0][2] + .5, m.bounds[1][2], step):
        s = m.section([0, 0, 1], [0, 0, z])
        if s is None:
            continue
        flat, T = s.to_2D(to_2D=np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, -z], [0, 0, 0, 1.0]]))
        area = shapely.unary_union([g.buffer(-.15) for g in flat.polygons_full])
        up = pts[:, 2] > z + .5
        hit = shapely.contains_xy(area, pts[up, 0], pts[up, 1])
        for n, v in zip(own[up][hit], pts[up][hit]):
            out.setdefault(str(n), v.round().tolist())
    return out


def service(ps, lidar):
    ps = [p for p in ps if p.group not in ('crossbars', 'rails', 'mounts') and not p.name.startswith(('cable_', 'fan_rotor', 'drive_plug'))]       # cables and plugs come off first
    is_ = lambda p, names: p.name.startswith(names)
    dome = ('dome', 'dome_caps', 'dome_screws', 'lidar_cap_blind')
    hit = lifts([p for p in ps if p.name == 'dome'], [p for p in ps if p.name not in dome])
    say(not hit, 'dome lifts off upwards over lidar and antennas' if not hit else f'in the way of the dome: {hit}')
    hit = lifts([p for p in ps if p.name in ('housing', 'grille') or p.name.startswith(('window_', 'radar_cover', 'service_hatch'))], [p for p in ps if not is_(p, SKIN)])
    say(not hit, 'skin lifts off upwards, all sensors stay on the base plate' if not hit else f'in the way of the skin: {hit}')
    deck = ('heat_sink', 'cover_', 'lidar_', 'case', 'entry', 'ports', 'carrier', 'case_screws', 'jetson', 'module_pad', 'camera_board', 'io_board')
    hit = lifts([p for p in ps if is_(p, deck)], [p for p in ps if not is_(p, SKIN + deck) and p.name not in ('air_guide_top', 'cable_foam')])
    say(not hit, 'heat sink with computer and lidar lifts out upwards' if not hit else f'in the way of the computer: {hit}')
    hit = C.touches(K.opening(-5, K.ZB[1] - .2, 0).val(), ps)
    say(not hit, 'lid of the computer box opens from below, through the base plate' if not hit else f'below the lid: {hit}')
    o = C.touches(K.bx(K.BOX[1] + 5.1, 230, -60, 88, 44, 90).val(), [p for p in ps if p.name not in ('housing', 'service_hatch', 'data_drive', 'drive_holder')])
    say(not o, 'data drive and plugs in reach behind the service hatch' if not o else f'behind the hatch: {o}')


def view(ps, lidar):
    sc = C.scene([p for p in ps if p.group in ('skin', 'sensors', 'crossbars', 'mounts', 'rails') and not p.name.startswith('window_')])
    for q in K.CAM:
        n, s = K.NAMES[q], K.P.SENS[q]
        _, R = K.camera_frame(q)
        w, h = (100, 78) if n.startswith('front') else (118, 92)
        a, b = (v.ravel() for v in np.meshgrid(np.radians(np.linspace(-w / 2, w / 2, 48)), np.radians(np.linspace(-h / 2, h / 2, 38))))
        t = np.hypot(a, b)                               # equidistant lens
        d = np.c_[np.cos(t), np.sin(t) * a / t, np.sin(t) * b / t] @ R.T
        hit = C.look(sc, np.array(K.camera_point(q, -4.0)), d / np.linalg.norm(d, axis=1)[:, None], (f'camera_{n}',))
        car = np.array([bool(h) and h.startswith(CAR) for h in hit])
        own, level = [h for h in hit if h and not h.startswith(CAR)], sum(bool(h) and not h.startswith(CAR) for h, v in zip(hit, d) if abs(v[2]) < np.sin(np.radians(12)))
        far = (car & (d[:, 2] > -np.sin(np.radians(6)) * np.linalg.norm(d, axis=1))).sum()
        say(not far and level < 8 and len(own) < .12 * len(hit), f'camera {n}: {w} x {h} degrees, rails and crossbars in {100 * car.mean():.0f} % of the picture, none of it higher than 6 degrees below the horizon' + (f', edge of the window in the corners, {100 * len(own) / len(hit):.1f} %: {sorted(set(own))}' if own else ''))
    for q, n in K.CORNERS.items():
        p, yw = K.radar_frame(q)
        hit = C.look(sc, np.array(p) + .5 * np.array([np.cos(np.radians(yw)), np.sin(np.radians(yw)), 0]), C.fan(yw, np.linspace(-75, 75, 31), np.linspace(-14, 10, 9)), (f'radar_{n}', f'radar_cover_{n}'))
        rim = sum(h in ('housing', 'intake_mesh', 'seam') for h in hit) / len(hit)
        own = {h for h in hit if h and h not in ('housing', 'intake_mesh', 'seam') and not h.startswith(CAR)}
        say(not own, f'radar {n}: 150 x 24 degrees, looks through its cover, through the plastic wall beside the cover in {100 * rim:.0f} % of it' + (f', in the way: {own}' if own else ''))
    if lidar:
        o = np.array([0, 0, K.LIDAR_Z])
        for v in range(-30, 0):
            hit = C.look(sc, o, C.fan(0, np.arange(0, 360, 3), [v]), ('lidar_base', 'lidar_window', 'lidar_cap'))
            if not any(h and not h.startswith(('crossbar', 'rail', 'foot', 't_bolt')) for h in hit):
                break
        say(v <= -18, f'lidar: the unit leaves the view free all around from {v} degrees up')


def numbers(ps, lidar):
    own = K.unit_parts(ps)
    total = sum(p.mass or 0 for p in own) + .5
    b = np.array([mesh(p).bounds for p in own if p.name in ('housing', 'dome', 'lidar_cap', 'lidar_cap_blind', 'base_plate')])
    x, y, z = b[[p.name for p in own if p.name in ('housing', 'dome', 'lidar_cap', 'lidar_cap_blind', 'base_plate')].index('housing')].T
    print(f'     housing {x[1] - x[0]:.0f} x {y[1] - y[0]:.0f} mm, underside {b[:, 0, 2].min():.0f}, top {b[:, 1, 2].max():.0f} mm above the crossbars, {total:.1f} kg with 0.5 kg for screws, rails and clamps {sum(p.kg() for p in ps if p.group == "rails" or p.group == "mounts"):.1f} kg')
    for g in sorted({p.group for p in own}):
        print(f'     {g}: {sum(p.mass or 0 for p in own if p.group == g):.1f} kg')
    for m, (w, lim) in heat.MODULE.items():
        t = heat.plate(w, heat.OTHER[m], 45, 1.0)
        say(t <= lim, f'{m} at {w} W, 45 C outside, sun, car standing, both fans at full speed: module plate {t:.0f} C, limit {lim} C')


def model(lidar):
    """Model from unit.py. CACHE=file keeps it between runs as long as no source file changes."""
    f = os.environ.get('CACHE')
    src = max(p.stat().st_mtime for p in [*HERE.glob('[ou]*.py')])
    if f and (f := Path(f + ('' if lidar else '-cap'))).exists() and f.stat().st_mtime > src:
        return pickle.loads(f.read_bytes())
    if f:
        K.keep(os.environ['CACHE'])
    ps = list(K.build(lidar=lidar))
    for p in ps:
        p.shape = solid(p)
    if f:
        f.write_bytes(pickle.dumps(ps))
    return ps


if __name__ == '__main__':
    lidar, want = '--cap' not in sys.argv, [a for a in sys.argv[1:] if a[0] != '-']
    ps = model(lidar)
    if want == ['only']:                                 # fills the cache
        sys.exit()
    for f in (parts, walls, joined, cables, service, view, numbers):
        if not want or f.__name__ in want:
            f(ps, lidar)
    print('FAILED' if C.bad else 'all checks passed')
    sys.exit(bool(C.bad))
