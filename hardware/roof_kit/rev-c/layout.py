"""Space model of revision C, the version made for a low price.   python layout.py [OUT.glb] [--full]

Simple shapes in real size: does everything fit, what does it weigh, does a sensor look into the housing?
x forward, y left, z up, millimetres. z = 0 is the top of the crossbars. --full adds the lidar.
"""
import itertools
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'mechanical' / 'cad'))
import util as U
from util import add, bx, comp, cyl, fuse, poly, rbx, wp

import cadquery as cq

AL = 2.70e-6       # kg/mm3
T = 2.5            # sheet
IN_X, IN_Y = 145, 130            # half inside of the box
Z0, Z1 = 32, 82                  # underside of the box, seal plane
SINK_X, SINK_Y = 150, 150        # half of the heat sink, a standard profile 300 mm wide, cut to 300 mm
SINK_BASE, SINK_H = 10, 40       # base and total height of the profile (typical, not from a drawing)
COVER_Z = 151
RAIL_Y = 105

RADAR_LONG = (138, 91, 31)       # front radar class ARS408, width, height, depth
RADAR_CORNER = (110, 70, 25)     # corner radar 120 degrees, size assumed
LIDAR_D, LIDAR_H, LIDAR_OPT = 103, 78, 45      # spinning lidar with 16 or 32 lines, size assumed

CAMS = {   # window centre on the wall: x, y, z, yaw, horizontal field of view
    'front_wide': (IN_X, 104, 57, 0, 118), 'front_tele': (IN_X, -104, 57, 0, 30), 'left': (30, IN_Y, 57, 90, 118), 'right': (30, -IN_Y, 57, -90, 118),
    'rear_wide': (-IN_X, 0, 57, 180, 118), 'rear_tele': (-IN_X, -46, 57, 180, 30)}
RADARS = {'front': (IN_X + T + 4 + RADAR_LONG[2], -19, 66, 0), 'rear_left': (-160, 172, 46, 120), 'rear_right': (-160, -172, 46, -120)}
FAN = [(-48, 47), (-48, -47)]


def turn(s, yaw, p):
    return s.rotate((0, 0, 0), (0, 0, 1), yaw).translate(p)


def camera(name):
    x, y, z, yaw, _ = CAMS[name]
    brd = bx(-24, -22, -19, 19, -19, 19)
    lens = cyl((-22, 0, 0), (1, 0, 0), 7, 20)
    return turn(comp_wp([brd]), yaw, (x, y, z)), turn(lens, yaw, (x, y, z))


def comp_wp(v):
    return cq.Workplane(obj=comp(v))


def radar(size, p):
    w, h, d = size
    x, y, z, yaw = p
    b = bx(-d, 0, -w / 2, w / 2, -h / 2, h / 2).edges('|X').fillet(6)
    return turn(b, yaw, (x, y, z))


def cover_outline(gap=0.0):
    a, b, c = 177 - gap, 161 - gap, 28
    return [(a, b - c), (a - c, b), (-a + c, b), (-a, b - c), (-a, -b + c), (-a + c, -b), (a - c, -b), (a, -b + c)]


def build(full=False):
    U.REG.clear()
    # rails and crossbars
    for i, sy in enumerate((1, -1)):
        r = bx(-490, 490, sy * RAIL_Y - 15, sy * RAIL_Y + 15, 0, 30)
        for k in (0, 1):
            r = r.cut(bx(-491, 491, sy * RAIL_Y - 4, sy * RAIL_Y + 4, 21 if k else -1, 31 if k else 9))
        add(f'rail_{i}', 'rails', r, 'alu', mass=0.98 * .95)          # 30 x 30 light profile, about 0.95 kg/m
        for j, x in enumerate((380, -380)):
            add(f'clamp_{i}_{j}', 'rails', bx(x - 28, x + 28, sy * (RAIL_Y + 15), sy * (RAIL_Y + 45), 0, 8), 'steel', mass=.09)
        for j, x in enumerate((95, -95)):
            add(f'knob_{i}_{j}', 'rails', cyl((x, sy * (IN_Y + 21), 34.5), (0, 0, 1), 13, 20), 'black', mass=.04)
            add(f'foot_{i}_{j}', 'mounts', bx(x - 20, x + 20, sy * 90, sy * (IN_Y + 36), 30, 32), 'steel', mass=.06)
    for i, x in enumerate((380, -380)):
        add(f'crossbar_{i}', 'crossbars', rbx(x - 40, x + 40, -590, 590, -28, 0, 12, 'Y'), 'black', mass=0)
    # box of bent sheet with a flange, open at the top
    box = bx(-IN_X - T, IN_X + T, -IN_Y - T, IN_Y + T, Z0, Z1 - T).edges('|Z').fillet(5).cut(bx(-IN_X, IN_X, -IN_Y, IN_Y, Z0 + T, Z1).edges('|Z').fillet(3))
    fl = bx(-SINK_X, SINK_X, -SINK_Y, SINK_Y, Z1 - T, Z1).cut(bx(-IN_X + 8, IN_X - 8, -IN_Y + 8, IN_Y - 8, 0, 200))
    win, glass = [], []
    for n, (x, y, z, yaw, _) in CAMS.items():
        win.append(turn(cyl((-10, 0, 0), (1, 0, 0), 13, 20), yaw, (x, y, z)))
        glass.append(turn(cyl((T, 0, 0), (1, 0, 0), 18, 2), yaw, (x, y, z)))
    for w in win:
        box = box.cut(w)
    add('housing', 'box', box.union(fl), 'grey', mass=(box.union(fl)).val().Volume() * AL)
    add('camera_windows', 'box', comp_wp(glass), 'window', mass=6 * .005)
    # heat sink: the lid itself
    base = bx(-SINK_X, SINK_X, -SINK_Y, SINK_Y, Z1, Z1 + SINK_BASE)
    fins = [bx(-SINK_X, SINK_X, y - 1.1, y + 1.1, Z1 + SINK_BASE - .1, Z1 + SINK_H) for y in [-145 + 10 * i for i in range(30)]]
    add('heat_sink', 'box', base, 'alu_dark', mass=base.val().Volume() * AL)
    add('heat_sink_fins', 'box', comp_wp(fins), 'alu_dark', mass=sum(f.val().Volume() for f in fins) * AL)
    # boards
    mb = bx(-118, 12, -100, 100, 56.6, 58.3)
    add('main_board', 'boards', mb, 'pcb', mass=.21)
    add('jetson_module', 'boards', bx(-97, -10, -50, 50, 62.3, 77.6), 'alu', mass=.35)
    add('spreader', 'boards', bx(-97, -10, -50, 50, 78.6, Z1), 'alu', mass=87 * 100 * 3.4 * AL)       # plate glued below the heat sink, 1 mm pad to the module
    add('main_board_connectors', 'boards', comp_wp([bx(6, 11, -78 + 26 * i, -66 + 26 * i, 58.3, 61) for i in range(6)]), 'white', mass=.01)
    add('ssd', 'boards', bx(-96, -16, 60, 82, 59.5, 63), 'black', mass=.01)
    add('power_board', 'boards', bx(20, 110, -80, 80, 40.5, 42.1), 'pcb', mass=.2)
    add('power_board_parts', 'boards', comp_wp([bx(34, 60, -62, -12, 42.1, 56), bx(34, 60, 12, 62, 42.1, 56), bx(80, 104, -70, 70, 42.1, 54)]), 'black', mass=.03)
    # cameras
    for n in CAMS:
        b, l = camera(n)
        add(f'camera_{n}', 'sensors', b, 'pcb', mass=.014)
        add(f'camera_{n}_lens', 'sensors', l, 'glass', mass=.006)
    # radars
    for n, p in RADARS.items():
        add(f'radar_{n}', 'sensors', radar(RADAR_LONG if n == 'front' else RADAR_CORNER, p), 'radar', mass=.32 if n == 'front' else .2)
    # cooling, antenna
    for i, (x, y) in enumerate(FAN):
        f = bx(x - 40, x + 40, y - 40, y + 40, Z1 + SINK_H, Z1 + SINK_H + 25).cut(cyl((x, y, 0), (0, 0, 1), 38, 400))
        add(f'fan_{i}', 'box', f.union(cyl((x, y, Z1 + SINK_H + 2), (0, 0, 1), 18, 21)), 'black', mass=.16)
    ant = (-128, 0) if full else (90, 0)
    add('gnss_antenna', 'sensors', bx(ant[0] - 30, ant[0] + 30, -30, 30, Z1 + SINK_H + 1, Z1 + SINK_H + 21).edges('|Z').fillet(12), 'white', mass=.15)
    # cover, one thin shell without load
    o = poly(cover_outline(), Z1 + 2, COVER_Z).edges('|Z').fillet(18).faces('>Z').edges().fillet(9)
    i = poly(cover_outline(3), Z1, COVER_Z - 3).edges('|Z').fillet(15)
    c = o.cut(i).cut(bx(140, 230, -19 - 73, -19 + 73, 0, 66 + 50))
    for x, y in FAN:
        c = c.cut(comp_wp([bx(x - 36, x + 36, y - 33 + 9 * k, y - 28 + 9 * k, COVER_Z - 8, COVER_Z + 8) for k in range(8)]))
    vents = [bx(s * 90 - 60, s * 90 + 60, -400, 400, 104 + 9 * k, 108.5 + 9 * k) for k in range(3) for s in (1, -1)]
    c = c.cut(comp_wp(vents))
    add('cover', 'skin', c, 'white', mass=c.val().Volume() * 1.07e-6 if len(c.vals()) == 1 else sum(v.Volume() for v in c.vals()) * 1.07e-6)
    # plugs at the rear, straight ones
    add('car_plugs', 'cabling', comp_wp([cyl((-IN_X - T, 46, 48), (-1, 0, 0), 9, 34)] + [bx(-IN_X - T - 32, -IN_X - T, -92, -70, 38, 58), bx(-IN_X - T - 32, -IN_X - T, 70, 92, 38, 58)]), 'black', mass=.12)
    if full:
        z = COVER_Z + 14
        post = [cyl((70 + dx, dy, Z1 + SINK_H), (0, 0, 1), 6, z - Z1 - SINK_H) for dx in (-32, 32) for dy in (-32, 32)]
        add('lidar_posts', 'mounts', comp_wp(post), 'alu', mass=4 * 113 * (z - Z1 - SINK_H) * AL)
        add('lidar_plate', 'mounts', cyl((70, 0, z), (0, 0, 1), 52, 6), 'alu', mass=8495 * 6 * AL)
        b0 = z + 6
        add('lidar_base', 'sensors', cyl((70, 0, b0), (0, 0, 1), LIDAR_D / 2, 18), 'alu_dark', mass=.4)
        add('lidar_window', 'sensors', cyl((70, 0, b0 + 18), (0, 0, 1), LIDAR_D / 2 - 1, 46), 'lidar_window', mass=.3)
        add('lidar_cap', 'sensors', cyl((70, 0, b0 + 64), (0, 0, 1), LIDAR_D / 2, LIDAR_H - 64), 'alu_dark', mass=.1)
        p = next(p for p in U.REG if p.name == 'cover')
        p.shape = wp(p.shape).cut(comp_wp([cyl((70 + dx, dy, 100), (0, 0, 1), 8, 100) for dx in (-32, 32) for dy in (-32, 32)])).val()
    return U.REG



def clashes(ps):
    out = []
    bb = {p.name: p.shape.BoundingBox() for p in ps}
    for a, b in itertools.combinations(ps, 2):
        A, B = bb[a.name], bb[b.name]
        if min(A.xmax, B.xmax) - max(A.xmin, B.xmin) < .2 or min(A.ymax, B.ymax) - max(A.ymin, B.ymin) < .2 or min(A.zmax, B.zmax) - max(A.zmin, B.zmin) < .2:
            continue
        v = wp(a.shape).intersect(wp(b.shape)).vals()
        v = sum(x.Volume() for x in v if hasattr(x, 'Volume'))
        if v > 2:
            out.append((a.name, b.name, round(v)))
    return out


def sight(ps):
    """Rays over the useful field of each camera and of the lidar. Returns the share of rays that hit a part of the pod."""
    import numpy as np
    import trimesh
    import export as X
    skip = ('camera_', 'crossbar', 'rail')
    m = trimesh.util.concatenate([X.tmesh(p.shape, .4, .5) for p in ps if not p.name.startswith(skip)])
    res = {}
    for n, (x, y, z, yaw, hf) in CAMS.items():
        vf = hf * 94 / 118 if hf > 60 else hf * .8
        az, el = np.meshgrid(np.radians(np.linspace(-hf / 2, hf / 2, 41)), np.radians(np.linspace(-vf / 2, vf / 2, 33)))
        a = az.ravel() + math.radians(yaw)
        d = np.c_[np.cos(el.ravel()) * np.cos(a), np.cos(el.ravel()) * np.sin(a), np.sin(el.ravel())]
        o = np.array([x, y, z]) + np.array([math.cos(math.radians(yaw)), math.sin(math.radians(yaw)), 0]) * (T + 2.2)
        h = m.ray.intersects_any(np.repeat(o[None], len(d), 0), d)
        up = np.degrees(el.ravel())
        res[n] = (float(h.mean()), float(up[h].min()) if h.any() else None, float(h[up < 15].mean()))
    lw = [p for p in ps if p.name == 'lidar_window']
    if lw:
        c = lw[0].shape.Center()
        d = np.array([[math.cos(math.radians(e)) * math.cos(math.radians(a)), math.cos(math.radians(e)) * math.sin(math.radians(a)), math.sin(math.radians(e))]
                      for a in range(0, 360, 3) for e in range(-16, 16)])
        m2 = trimesh.util.concatenate([X.tmesh(p.shape, .4, .5) for p in ps if not p.name.startswith(('lidar',) + skip)])
        res['lidar'] = float(m2.ray.intersects_any(np.repeat([[c.x, c.y, c.z]], len(d), 0), d).mean())
    return res


if __name__ == '__main__':
    full = '--full' in sys.argv
    ps = build(full)
    pod = [p for p in ps if p.group not in ('rails', 'crossbars') and not p.name.startswith('knob')]
    kg = sum(p.kg() for p in pod)
    bb = cq.Compound.makeCompound([p.shape for p in pod if p.group != 'cabling']).BoundingBox()
    print(f"{'full' if full else 'base'}: {bb.xlen:.0f} x {bb.ylen:.0f} mm, top at z {bb.zmax:.0f}, pod {kg:.2f} kg in the model, rails {sum(p.kg() for p in ps if p.group == 'rails'):.2f} kg")
    for g in ('box', 'boards', 'sensors', 'mounts', 'skin', 'cabling'):
        print(f"  {g}: {sum(p.kg() for p in pod if p.group == g):.2f} kg")
    print('clashes:', clashes(ps) or 'none')
    for k, v in sight(ps).items():
        print('sight', k, v)
    for a in sys.argv[1:]:
        if a.endswith('.glb'):
            import export as X
            X.write_glb(ps, a, .15, .25)
