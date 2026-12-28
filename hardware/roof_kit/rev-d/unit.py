"""Roof unit, revision D: two formed shells over bought, sealed parts.

    python unit.py OUT.glb [--cap]     model for the pictures, --cap: cap in place of the lidar
    python unit.py --step              STEP files of our own parts in step/
    python check.py                    all checks

x forward, y left, z up, millimetres. Origin on top of the crossbars, below the lidar axis.
"""
import math
import sys
from functools import lru_cache
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'mechanical' / 'cad'))
import cadquery as cq
import numpy as np
import util as U
from util import add, bx, comp, cyl, hexa, poly_yz, poly_xz, rbx, wp

# ------------------------------------------------------------------ numbers
A, B = 390.0, 275.0                     # half length and half width
CUT, R = 128.0, 46.0                    # corner faces for the radars, rounding between the faces
SHELL = 3.5                             # wall of both formed shells
ZB, ZR, ZL, ZC = 2.0, 65.0, 71.0, 96.0  # underside, upper edge of the belt, lower edge of the lid, top of the lid
CROWN, RT = 9000.0, 12.0                # the top is a slice of a large ball, rounding of its edge
INSET, TAPER, RB = 1.5, 5.0, 13.0       # belt behind the lid, slope of the belt in degrees, rounding at the bottom
KEEL = (-246.0, 232.0, 128.0, -33.0)    # deeper part between the crossbars: x, x, half width, underside
ZS = 36.0                               # middle of cameras and radars
RAIL_Y, RAIL_X, RAIL_Z = 142.0, 340.0, (6.0, 26.0)            # T-slot profile 40 x 20 lying flat
BAR = 318.0                             # crossbars at +-318, possible from 295 to 322
BOX = (-85.0, 190.0, 87.5, -26.0, 41.0)                       # bought die-cast box 275 x 175 x 67
SINK = (-78.0, 172.0, 100.0, 41.0, 40.0)                      # bought profile 200 x 40, 250 mm long
FINS = dict(base=10.0, t=3.2, n=20)                           # base and total thickness fit 10.6 kg/m, the number of fins is ASSUMED
FAN = (-172.0, 60.7, 120.0, 25.0)                             # two bought fans side by side, flat above the openings in the keel
ZBR = 82.5                              # underside of the bridge that carries the lidar
RI, ZI = 130.0, 3.0                     # insert in the lid: radius, thickness
RN, ZN, RF = 41.0, 158.0, (112.0, 44.0, 5.0)    # base of the lidar: radius and height of its top, radius at the lid, rounding below and above
ZLID = 148.0                            # underside of the lidar
LIDAR = (75.0, 70.0)                    # diameter, height
LOCK_Y, STRAP_X = 125.0, 366.0           # two key locks at the rear, two hooks in front, straps in the lid
POST = (252.0, 142.0)                   # four posts below the lid
CAMBOX = (35.0, 35.0, 36.8)
RADAR = (76.0, 50.0, 22.0)              # room for the radar. ASSUMED, the maker gives no size
CAM = {'front_wide': (1, 42, 0, 118), 'front_tele': (1, -42, 0, 30), 'left': (0, 1, 90, 118), 'right': (0, -1, -90, 118), 'rear_wide': (-1, -42, 180, 118), 'rear_tele': (-1, 42, 180, 30)}
RADARS = {'front_left': 45, 'front_right': -45, 'rear_left': 135, 'rear_right': -135}
ABS, AL = 1.06e-6, 2.70e-6


# ------------------------------------------------------------------ shells
def plan(off, z, h, taper=0.0):
    """Plan view with four corner faces, drawn out from z by h."""
    a, b = A - off, B - off
    c = CUT - off * (2 - math.sqrt(2))
    p = [(a, b - c), (a - c, b), (c - a, b), (-a, b - c), (-a, c - b), (c - a, -b), (a - c, -b), (a, c - b)]
    k = [_round(p[i - 1], p[i], p[(i + 1) % 8], R - off) for i in range(8)]
    w = cq.Workplane('XY').workplane(offset=z).moveTo(*k[0][2])
    for s, m, e in k[1:] + k[:1]:
        w = w.lineTo(*s).threePointArc(m, e)
    return w.close().extrude(h, taper=taper)


def _round(a, p, b, r):
    """Arc in the corner p of a polygon: start, middle, end."""
    a, p, b = map(np.array, (a, p, b))
    u, v = (a - p) / np.linalg.norm(a - p), (b - p) / np.linalg.norm(b - p)
    h = math.acos(float(u @ v)) / 2
    q = p + (u + v) / np.linalg.norm(u + v) * r / math.sin(h)
    l = r / math.tan(h)
    return tuple(p + u * l), tuple(q - (u + v) / np.linalg.norm(u + v) * r), tuple(p + v * l)


def ball(z):
    return wp(cq.Solid.makeSphere(CROWN, cq.Vector(0, 0, z - CROWN), cq.Vector(0, 0, 1), -90, 90, 360))


@lru_cache
def lid_body(d=0.0):
    """Outside of the lid for d = 0, the space under it for d = wall."""
    z = ZL - (5 if d else 0)
    s = plan(d, z, 60).intersect(ball(ZC - d))
    return s.faces('%SPHERE').edges().fillet(RT - d * .8)


@lru_cache
def lid():
    s = lid_body().cut(lid_body(SHELL))
    s = s.union(cyl((0, 0, ZC - ZI - 5.5), (0, 0, 1), RI + 8, 5)).cut(cyl((0, 0, ZC - 40), (0, 0, 1), RI - 9, 90))       # flange below the insert
    return s.cut(cyl((0, 0, ZC - ZI - 2.5), (0, 0, 1), RI, 40))


def belt(z):
    """How far the outside of the tub stands behind the lid at height z."""
    return INSET + (ZR - z) * math.tan(math.radians(TAPER))


@lru_cache
def tub_body(d=0.0, up=0.0):
    s = plan(INSET + d - up * math.tan(math.radians(TAPER)), ZR + up, -(ZR + up - ZB - max(d, 0)), TAPER)
    return s.faces('<Z').edges().fillet(RB - d)


@lru_cache
def keel(d=0.0):
    x0, x1, y, z = KEEL
    s = bx(x0 + d, x1 - d, d - y, y - d, z + d, ZB + 6).edges('|Z').fillet(18 - d)
    return s.faces('<Z').edges().fillet(7 - d)


def at(n):
    """Place of a camera on the belt and its turn."""
    i, y, yaw, _ = CAM[n]
    return (i * (A - belt(ZS)), y, yaw) if i else (0.0, y * (B - belt(ZS)), yaw)


def corner(q):
    """Middle of a corner face."""
    k = belt(ZS) / math.sqrt(2)
    x, y = A - CUT / 2 - k, B - CUT / 2 - k
    return x * (1 if abs(q) < 90 else -1), y * (1 if q > 0 else -1)


def turn(s, yaw, p=(0, 0, 0)):
    return s.rotate((0, 0, 0), (0, 0, 1), yaw).translate(p)


def tools(v):
    r = v[0]
    for q in v[1:]:
        r = r.union(q)
    return r


SOCKETS = [(62, 26), (104, 21), (142, 21)]           # in the right side of the keel: power, network, signals


@lru_cache
def tub():
    s = tub_body().union(keel()).cut(tub_body(SHELL, 5.0)).cut(keel(SHELL))
    for n in CAM:
        x, y, yaw = at(n)
        s = s.cut(turn(cyl((-30, 0, 0), (1, 0, 0), 16.4, 60), yaw, (x, y, ZS)))
    s = s.cut(tools([cyl((FAN[0], k * FAN[1], -60), (0, 0, 1), 57, 50) for k in (1, -1)]))
    s = s.cut(tools([bx(k * BAR - (30 if k > 0 else 10), k * BAR + (10 if k > 0 else 30), m * RAIL_Y + j * 10 - 4.5, m * RAIL_Y + j * 10 + 4.5, -5, 5.6) for k in (1, -1) for m in (1, -1) for j in (-1, 1)]))
    s = s.cut(tools([cyl((-A - 5, k * LOCK_Y, ZS), (1, 0, 0), 9.7, 30) for k in (1, -1)]))
    s = s.cut(tools([cyl((x, -KEEL[2] + 30, -14), (0, -1, 0), d / 2, 60) for x, d in SOCKETS]))
    return s


INLAYS = {'front': (0, 206.0), 'rear': (180, 206.0), 'left': (90, 74.0), 'right': (-90, 74.0), **{k: (v, 122.0) for k, v in RADARS.items()}}


@lru_cache
def inlay(n):
    """Flush gloss field in the belt. Every sensor sits in one or behind one."""
    q, w = INLAYS[n]
    x, y = corner(q) if n in RADARS else {'front': (A, 0), 'rear': (-A, 0), 'left': (0, B), 'right': (0, -B)}[n]
    s = skin(.3).intersect(turn(bx(-60, 40, -w / 2, w / 2, -20.0, 20.0).edges('|X').fillet(11), q, (x, y, ZS)))
    for c in CAM:
        a, b, yaw = at(c)
        if yaw % 360 == q % 360:
            s = s.cut(turn(cyl((-30, 0, 0), (1, 0, 0), 16.6, 60), yaw, (a, b, ZS)))
    return s


@lru_cache
def skin(t):
    """Thin layer on the outside of the belt."""
    k = math.tan(math.radians(TAPER))
    return plan(INSET - t, ZR, ZB + RB + 1 - ZR, TAPER).cut(plan(INSET - 5 * k, ZR + 5, ZB + RB - 4 - ZR, TAPER))


# ------------------------------------------------------------------ bent sheet, foot of the lidar
def seat():
    """Turned disc on four bought spacers. The lidar is screwed on it from below."""
    s = cyl((0, 0, ZLID - 6), (0, 0, 1), 36, 6).cut(cyl((0, 0, ZLID - 9), (0, 0, 1), 10, 30))
    for x, y in ring4(29.0):
        s = s.cut(cyl((x, y, ZLID - 9), (0, 0, 1), 2.6, 30)).cut(cyl((x, y, ZLID - 3.2), (0, 0, 1), 4.6, 10))
    return s


def neck():
    """Insert of the lid with the lidar: a low cone up to the window of the lidar."""
    rb, f1, f2 = RF
    o = cq.Workplane('XZ').polyline([(0, ZC - ZI), (RI - .6, ZC - ZI), (RI - .6, ZC - 1), (rb, ZC - .6), (RN, ZN), (0, ZN)]).close().revolve(360, (0, 0, 0), (0, 1, 0))
    o = o.edges(cq.selectors.RadiusNthSelector(0)).fillet(f2)
    e = [q for q in o.edges().vals() if q.geomType() == 'CIRCLE' and abs(q.radius() - rb) < .1]
    o = o.newObject(e).fillet(f1)
    k = 2.6 / math.cos(math.atan2(ZN - ZC, rb - RN))
    i = cq.Workplane('XZ').polyline([(0, ZC - 20), (rb - k, ZC - 20), (rb - k, ZC - 1), (RN - k + 6, ZN - 12), (0, ZN - 12)]).close().revolve(360, (0, 0, 0), (0, 1, 0))
    return o.cut(i).cut(cyl((0, 0, ZC), (0, 0, 1), RN - 2.6, 90))


def cap():
    """Flat insert of the lid when there is no lidar."""
    return cyl((0, 0, ZC - ZI), (0, 0, 1), RI - .6, 10).intersect(ball(ZC))


def lip():
    """Rubber lip between neck and lidar."""
    return cyl((0, 0, ZN - 5), (0, 0, 1), RN - 2.7, 4).cut(cyl((0, 0, ZN - 10), (0, 0, 1), LIDAR[0] / 2 + .05, 20))


def ring4(r):
    return [(r * math.cos(math.radians(45 + 90 * i)), r * math.sin(math.radians(45 + 90 * i))) for i in range(4)]


def bridge():
    """Bent from 4 mm sheet, stands on both rails, across the heat sink. It carries the lidar, so the lid carries nothing."""
    t, y1, y2 = 4.0, 108.0, 160.0
    z0 = RAIL_Z[1]
    p = [(-y2, z0), (-y1, z0), (-y1, ZBR), (y1, ZBR), (y1, z0), (y2, z0), (y2, z0 + t), (y1 + t, z0 + t), (y1 + t, ZBR + t), (-y1 - t, ZBR + t), (-y1 - t, z0 + t), (-y2, z0 + t)]
    s = poly_yz(p, -48, 48)
    s = s.cut(tools([bx(-28, 28, k * 100, k * 118, 40, 70).edges('|Y').fillet(8) for k in (1, -1)]))
    s = s.cut(tools([cyl((x, y, ZBR - 5), (0, 0, 1), 2.2, 20) for x, y in ring4(29.0)] + [cyl((0, 0, ZBR - 5), (0, 0, 1), 14, 20)]))
    return s.cut(tools([cyl((k * 38, m * RAIL_Y, z0 - 5), (0, 0, 1), 3.3, 20) for k in (1, -1) for m in (1, -1)]))


def hanger(x):
    """Bent strap below the box, from rail to rail."""
    t, w = 2.6, 14.0
    y1, y2, z0, z1 = 90.0, 160.0, BOX[3] - t, RAIL_Z[1]
    return poly_yz([(-y2, z1), (-y1 - t, z1), (-y1 - t, z0), (y1 + t, z0), (y1 + t, z1), (y2, z1), (y2, z1 + t), (y1, z1 + t), (y1, z0 + t), (-y1, z0 + t), (-y1, z1 + t), (-y2, z1 + t)], x - w, x + w)


def beam(k):
    """Cross strap at the nose or the tail with two cameras and one antenna."""
    t, z = 3.0, RAIL_Z[1]
    x = at('front_wide')[0] if k > 0 else -at('rear_wide')[0]
    xf = x - CAMBOX[2] - 1
    s = bx(xf - 62, xf, -158, 158, z, z + t).cut(tools([bx(xf - 70, xf - 34, m * 64, m * 116, z - 5, z + 9).edges('|Z').fillet(6) for m in (1, -1)]))
    s = s.cut(tools([bx(BAR - 30, BAR + 10, m * RAIL_Y + j * 10 - 4.4, m * RAIL_Y + j * 10 + 4.4, z - 5, z + 9) for m in (1, -1) for j in (1, -1)]))
    s = s.cut(bx(xf - 20, xf + 5, -62.5, 62.5, z - 5, z + 9)).union(bx(xf - 23, xf - 20, -62, 62, 14, z + t))
    s = s.union(bx(xf - 23, xf, -62, 62, 11.5, 14.5))
    if k > 0:
        return s.union(tools([bx(xf - 1, STRAP_X + 6, m * LOCK_Y - 9, m * LOCK_Y + 9, z, z + t) for m in (1, -1)]))         # tongues for the hooks of the lid
    return wp(comp(s.vals())).rotate((0, 0, 0), (0, 0, 1), 180)


def under(x, y):
    """Height of the underside of the lid."""
    return ZC - SHELL - (x * x + y * y) / 2 / CROWN


def strap(k):
    """Bonded into the lid. In front it hooks over a tongue of the beam, at the rear the cam of the lock goes through it."""
    z = under(STRAP_X, LOCK_Y) - .3
    s = bx(STRAP_X, STRAP_X + 2, -13, 13, 21, z).union(bx(STRAP_X - 22, STRAP_X + 2, -13, 13, z - 2, z))
    s = s.cut(bx(STRAP_X - 5, STRAP_X + 5, -9.5, 9.5, 25.5, 29.6) if k > 0 else cyl((STRAP_X - 5, 0, ZS), (1, 0, 0), 9.8, 20))
    return s if k > 0 else s.rotate((0, 0, 0), (0, 0, 1), 180)


def side_bracket(k):
    y = at('left')[1] - CAMBOX[2] - 1
    z = RAIL_Z[1] + 4                   # on the foot of the bridge, same screws
    s = bx(-24, 24, 126, y - 14, z, z + 3).union(bx(-24, 24, y - 17, y - 14, 14, z + 3)).union(bx(-24, 24, y - 17, y + 8, 11.5, 14.5))
    return s if k > 0 else wp(comp(s.vals())).mirror('XZ')


def radar_bracket(q):
    """Angle on the end of a rail."""
    x, y = corner(q)
    d = SHELL + 6 + RADAR[2]
    s = turn(bx(-d - 3, -d, -34, 34, 9, 58), q, (x, y, 0))
    sx, sy = math.copysign(1, x), math.copysign(1, y)
    foot_ = bx(sx * 238, sx * 278, sy * 124, sy * 214, RAIL_Z[1], RAIL_Z[1] + 3)
    lim = turn(bx(-400, -d, -34, 34, 0, 100), q, (x, y, 0))
    arm = turn(bx(-d - 62, -d, -20, 20, RAIL_Z[1], RAIL_Z[1] + 3), q, (x, y, 0))
    return s.union(arm).union(foot_.intersect(lim)).cut(bx(min(sx * 285, sx * 400), max(sx * 285, sx * 400), -159, 159, 20, 40)).cut(rail(sy))


def guide():
    """Bent from thin sheet: covers the fins from above and leads the air down to the fans."""
    x0, x1, w = FAN[0] - 63, SINK[0] - .5, 121.5
    zt = SINK[3] + SINK[4] + .1
    out = poly_xz([(x0, 2.0), (x1 - 12, 2.0), (x1 - 12, SINK[3] + 1), (x1, SINK[3] + 1), (x1, zt + 1.4), (x1 - 45, zt + 1.4), (x0, 74)], -w, w)
    inn = poly_xz([(x0 + 1.5, 3.5), (x1 - 13.5, 3.5), (x1 - 13.5, SINK[3] + 2.5), (x1 - 1.5, SINK[3] + 2.5), (x1 - 1.5, zt), (x1 - 44, zt), (x0 + 1.5, 73)], 1.5 - w, w - 1.5)
    s = out.cut(inn).cut(bx(x1 - 3, x1 + 3, -99.5, 99.5, SINK[3] + 2.5, zt)).union(bx(x1 - 2, SINK[1], -100, 100, zt, zt + 1.4))
    return s.cut(tools([cyl((FAN[0], k * FAN[1], -5), (0, 0, 1), 57, 20) for k in (1, -1)]))


def rail(sy):
    y = sy * RAIL_Y
    s = bx(-RAIL_X, RAIL_X, y - 20, y + 20, *RAIL_Z).edges('|X').fillet(1.5)
    for m in (-10, 10):
        for z0, z1 in ((RAIL_Z[1] - 6, RAIL_Z[1] + 1), (RAIL_Z[0] - 1, RAIL_Z[0] + 6)):
            s = s.cut(bx(-500, 500, y + m - 3, y + m + 3, z0, z1))
    s = s.cut(comp([cq.Workplane('XY').polyline([(k * (RAIL_X - 18), sy * 163), (k * (RAIL_X + 1), sy * 163), (k * (RAIL_X + 1), sy * 144)]).close().extrude(40).val() for k in (1, -1)]))
    for z in (16,):
        s = s.cut(bx(-500, 500, y - 21, y - 14, z - 3, z + 3)).cut(bx(-500, 500, y + 14, y + 21, z - 3, z + 3))
    s = s.cut(tools([bx(k * BAR - (30 if k > 0 else 10), k * BAR + (10 if k > 0 else 30), y + j * 10 - 4.4, y + j * 10 + 4.4, 0, 40) for k in (1, -1) for j in (1, -1)]))
    return s.cut(tools([poly_xz([(k * RAIL_X, 5), (k * (RAIL_X + 1), 5), (k * (RAIL_X + 1), 19), (k * (RAIL_X - 13), 5)], y - 30, y + 30) for k in (1, -1)]))


# ------------------------------------------------------------------ everything
def build(lidar=True, ctx=True, look=False):
    U.REG.clear()
    vol = lambda s: sum(v.Volume() for v in s.vals())
    s = lid(); add('lid', 'skin', s, 'white', made='formed', mass=vol(s) * ABS)
    s = tub(); add('tub', 'skin', s, 'piano', made='formed', mass=vol(s) * ABS)
    for n in INLAYS:
        add(f'inlay_{n}', 'skin', inlay(n), 'field' if n in RADARS else 'gloss', mass=0)
    if not look:
        inside(lidar, vol)
    outside(lidar, look, vol)
    if ctx:
        crossbars()
    return U.REG


def inside(lidar, vol):
    # frame
    for i, sy in enumerate((1, -1)):
        s = rail(sy); add(f'rail_{i}', 'frame', s, 'alu', mass=vol(s) * AL)
    for n, s in (('bridge', bridge()), ('hanger_front', hanger(160)), ('hanger_rear', hanger(-63)), ('beam_front', beam(1)), ('beam_rear', beam(-1)), ('bracket_left', side_bracket(1)), ('bracket_right', side_bracket(-1)), ('air_guide', guide())):
        add(n, 'frame', s, 'alu' if n != 'air_guide' else 'silver', made='bent', mass=vol(s) * AL)
    for n, q in RADARS.items():
        s = radar_bracket(q); add(f'radar_bracket_{n}', 'frame', s, 'alu', made='bent', mass=vol(s) * AL)
    # lid: posts, hooks in front, key locks at the rear
    px, py = POST
    z = under(px, py) - .3
    q = [(a * px, b * py) for a in (1, -1) for b in (1, -1)]
    add('lid_posts', 'frame', comp([hexa((x, y, RAIL_Z[1] + 3), (0, 0, 1), 13, z - 3 - RAIL_Z[1] - 3) for x, y in q]), 'steel', mass=.12)
    add('lid_buffers', 'frame', comp([cyl((x, y, z - 3), (0, 0, 1), 9, 3) for x, y in q]), 'rubber', mass=.01)
    add('lid_straps', 'skin', comp([strap(k).translate((0, m * LOCK_Y, 0)) for k in (1, -1) for m in (1, -1)]), 'alu', made='bent', mass=.06)
    # bought box, heat sink, fan
    x0, x1, y, z0, z1 = BOX
    b = bx(x0, x1, -y, y, z0, z1).edges('|Z').fillet(12).faces('<Z').edges().fillet(3)
    b = b.cut(bx(x0 + 4, x1 - 4, -y + 4, y - 4, z0 + 4, z1 - 4).edges('|Z').fillet(8))
    b = b.cut(bx(x0 - 5, x1 + 5, -y - 5, y + 5, 64, 65).cut(bx(x0 + 1, x1 - 1, -y + 1, y - 1, 60, 70)))
    b = b.cut(bx(SINK[0] + 12, SINK[1] - 12, -88, 88, z1 - 10, z1 + 5))
    add('case', 'box', b, 'silver', mass=2.6)
    f0, f1, fy, fz, fh = SINK
    pitch = (2 * fy - FINS['t']) / (FINS['n'] - 1)
    hs = bx(f0, f1, -fy, fy, fz, fz + FINS['base']).union(comp([bx(f0, f1, -fy + i * pitch, -fy + i * pitch + FINS['t'], fz + FINS['base'] - .5, fz + fh) for i in range(FINS['n'])]))
    add('heat_sink', 'box', hs, 'alu', mass=vol(hs) * AL)
    fx, y0, fw, ft = FAN
    z = KEEL[3] + SHELL
    for i, fy in enumerate((y0, -y0)):
        q = bx(fx - 60, fx + 60, fy - 60, fy + 60, z, z + ft).edges('|Z').fillet(6).cut(cyl((fx, fy, z - 5), (0, 0, 1), 57, 60))
        add(f'fan_{i}', 'box', q, 'black', mass=.25)
        bl = [bx(fx - 9, fx + 9, fy, fy + 55, z + 10, z + 13).rotate((fx, fy, z + 11), (fx, fy + 1, z + 11), 28).rotate((fx, fy, 0), (fx, fy, 1), 360 / 7 * k) for k in range(7)]
        add(f'fan_rotor_{i}', 'box', tools([cyl((fx, fy, z + 2), (0, 0, 1), 22, 20)] + bl), 'grey', mass=0)
        g = [cyl((fx, fy, z - 2.4), (0, 0, 1), d + 1, 2).cut(cyl((fx, fy, z - 3), (0, 0, 1), d - 1, 9)) for d in (14, 25, 36, 47)]
        add(f'fan_guard_{i}', 'box', comp(g + [bx(fx - 56.5, fx + 56.5, fy - 1, fy + 1, z - .4, z - .02), bx(fx - 1, fx + 1, fy - 56.5, fy - 1.02, z - .4, z - .02), bx(fx - 1, fx + 1, fy + 1.02, fy + 56.5, z - .4, z - .02)]), 'steel', mass=.03)
    # inside the box
    zb = z1 - 3.5 - 1.0 - 19.3
    add('carrier', 'boards', bx(-64, 104, -76.5, 76.5, zb - 1.6, zb), 'pcb', mass=.25)
    add('jetson_module', 'boards', rbx(-30, 57, -50, 50, zb + 4, zb + 14.8, 3), 'black', mass=.25)
    add('jetson_plate', 'boards', rbx(-29.5, 56.5, -49.5, 49.5, zb + 14.8, zb + 19.3, 4), 'alu', mass=.15)
    add('module_block', 'boards', rbx(-29, 56, -49, 49, zb + 19.3, z1 - 3.5, 2), 'gel', mass=.03)
    add('carrier_parts', 'boards', comp([bx(-60 + 17 * i, -46 + 17 * i, 54, 74, zb, zb + 13) for i in range(4)] + [bx(66, 100, -70 + 36 * i, -40 + 36 * i, zb, zb + 7) for i in range(4)] + [bx(-60 + 22 * i, -44 + 22 * i, -74, -56, zb, zb + 9) for i in range(4)]), 'black', mass=.1)
    add('carrier_posts', 'boards', comp([cyl((x, k * 70, zb - 1.6), (0, 0, -1), 4, zb - 1.6 - z0 - 4) for x in (-58, 98) for k in (1, -1)]), 'steel', mass=.06)
    add('gnss_receiver', 'boards', bx(130, 169, -80, -54, z0 + 14, z0 + 20), 'pcb', mass=.03)
    # cables
    cs, g = cables(lidar)
    for n, d, p in cs:
        add(n, 'cabling', tube(p, d)[0], 'rubber', mass=.05)
    add('glands', 'box', comp([hexa((x0_, y_, z_), (1, 0, 0), 11, 7).union(cyl((x0_ + 6.9, y_, z_), (1, 0, 0), 5.2, 9)).cut(cyl((x0_ - 1, y_, z_), (1, 0, 0), 2.7, 30)) for _, y_, z_ in g.values() for x0_ in (x1,)]), 'black', mass=.08)
    # beside the box
    add('converter', 'boards', rbx(60, 134, 180, 230, 7, 39, 3), 'alu_dark', mass=.4)
    for n, x in (('front', at('front_wide')[0] - 85), ('rear', at('rear_wide')[0] + 78)):
        add(f'gnss_antenna_{n}', 'sensors', cyl((x, 0, RAIL_Z[1] + 3), (0, 0, 1), 14, 48).edges('>Z').fillet(6), 'black', mass=.04)


def tube(p, d):
    """Cable through the points p, corners rounded."""
    p = np.array(p, float)
    for _ in range(3):
        q = [p[0]]
        for a, b in zip(p[:-1], p[1:]):
            l = np.linalg.norm(b - a)
            f = min(.25, 14 / l)
            q += [a + (b - a) * f, b - (b - a) * f]
        p = np.array(q + [p[-1]])
    s = [cyl(tuple(a), tuple((b - a) / np.linalg.norm(b - a)), d / 2, float(np.linalg.norm(b - a))) for a, b in zip(p[:-1], p[1:]) if np.linalg.norm(b - a) > .01]
    return comp(s), p


def cables(lidar):
    """Paths from the glands in the front of the box to every sensor: name, diameter, points."""
    xg, z = BOX[1] + 22, (-14.0, 8.0)
    g = {}
    row = ['radar_front_left', 'camera_left', 'radar_rear_left', 'camera_rear_tele', 'camera_front_wide', 'lidar', 'camera_front_tele', 'camera_rear_wide', 'radar_rear_right', 'camera_right', 'radar_front_right']
    for i, n in enumerate(row):
        g[n] = (xg, 70.0 - 14 * i, z[i % 2])
    out = []
    for n in row:
        if n == 'lidar' and not lidar:
            continue
        a, k = g[n], 1 if g[n][1] > 0 else -1
        s = [(a[0] - 21.5, a[1], a[2]), a]
        lane, zl = k * (169.0 if 'camera' in n else 174.0), 11.0 if 'camera' in n else 17.0
        over = [(xg + 6, a[1], 32), (xg + 4, k * 112, 34), (xg, k * 164, 34), (xg - 6, lane, zl)]
        if n.startswith('camera_front'):
            x, y, _ = at(n[7:]); s += [(xg + 5, a[1], 34), (x - 100, a[1], 40), (x - 72, y, 45), (x - CAMBOX[2] - 1, y, 45)]
        elif n.startswith('radar_front'):
            x, y = corner(RADARS[n[6:]]); c = (SHELL + 6 + RADAR[2]) * .7071
            s += [(xg + 6, a[1], 34), (240, k * 100, 36), (x - c - 22, y - k * (c + 22), 46), (x - c, y - k * c, 46)]
        elif n in ('camera_left', 'camera_right'):
            y = k * (at(n[7:])[1] * k - CAMBOX[2] - 1)
            s += over + [(60, lane, zl), (34, lane, zl), (36, k * 205, 40), (6, k * 212, 45), (0, y, 45)]
        elif n.startswith('radar_rear'):
            x, y = corner(RADARS[n[6:]]); c = (SHELL + 6 + RADAR[2]) * .7071
            s += over + [(-215, lane, zl), (-232, k * 188, 40), (x + c + 14, y - k * (c + 14) + k * 6, 47), (x + c, y - k * c, 46)]
        elif n.startswith('camera_rear'):
            x, y, _ = at(n[7:])
            s += over + [(-205, lane, zl), (-222, k * 168, 36), (-240, k * 118, 40), (x + 74, y, 45), (x + CAMBOX[2] + 1, y, 45)]
        else:
            s += [(xg + 6, a[1], 60), (196, 28, 85), (160, 24, 85), (112, 20, 85), (76, 15, 86), (58, 12, 89.5), (12, 0, 97), (0, 0, 118), (0, 0, ZLID)]
        out.append((f'cable_{n}', 5.0 if n.startswith('radar') else 4.0, s))
    return out, g


def outside(lidar, look, vol):
    # sensors
    for n, (_, _, _, fov) in CAM.items():
        x, y, yaw = at(n)
        c = bx(-CAMBOX[2] - 1, -8, -17.5, 17.5, -17.5, 17.5).edges('|X').fillet(4)
        add(f'camera_{n}', 'sensors', turn(c.union(cyl((-10, 0, 0), (1, 0, 0), 14.4, 8.4)), yaw, (x, y, ZS)), 'black', mass=.09)
        r = cyl((-8, 0, 0), (1, 0, 0), 16.2, 8.6).faces('>X').edges().fillet(.6).cut(cyl((-9, 0, 0), (1, 0, 0), 14.6, 20))
        add(f'camera_{n}_ring', 'sensors', turn(r, yaw, (x, y, ZS)), 'alu_dark', mass=.005)
        k = 12 if fov > 60 else 10
        R = 26 if fov > 60 else 34
        g_ = R - math.sqrt(R * R - k * k)                         # height of the dome
        g = cq.Workplane('XY').moveTo(-1.6, 0).lineTo(-1.6, k).lineTo(1.6 - g_, k).radiusArc((1.6, 0), R).close().revolve(360, (0, 0, 0), (1, 0, 0))
        add(f'camera_{n}_lens', 'sensors', turn(g, yaw, (x, y, ZS)), 'glass', mass=.004)
        add(f'camera_{n}_barrel', 'sensors', turn(cyl((-1.55, 0, 0), (1, 0, 0), 14.5, .8).cut(cyl((-3, 0, 0), (1, 0, 0), k + .2, 9)), yaw, (x, y, ZS)), 'black', mass=0)
    xl = -(A - belt(ZS))
    add('locks', 'mounts', comp([cyl((xl - .6, k * LOCK_Y, ZS), (1, 0, 0), 9.5, 24).faces('<X').edges().fillet(.5).cut(bx(xl - 5, xl + 1.4, k * LOCK_Y - .8, k * LOCK_Y + .8, ZS - 4, ZS + 4)).union(bx(xl + 23, xl + 25, k * LOCK_Y - 6, k * LOCK_Y + 6, ZS - 8, ZS + 17)) for k in (1, -1)]), 'steel', mass=.08)
    for n, q in RADARS.items():
        x, y = corner(q)
        w, h, d = RADAR
        add(f'radar_{n}', 'sensors', turn(bx(-SHELL - 6 - d, -SHELL - 6, -w / 2, w / 2, -h / 2, h / 2).edges('|X').fillet(5), q, (x, y, ZS)), 'grey', mass=.15)
    # seat, lidar or cap
    if lidar:
        add('spacers', 'frame', comp([hexa((x, y, ZBR + 4), (0, 0, 1), 10, ZLID - 6 - ZBR - 4).cut(cyl((x, y, ZBR), (0, 0, 1), 2.5, 80)) for x, y in ring4(29.0)]), 'steel', mass=.06)
        add('lidar_foot', 'frame', seat(), 'alu', made='turned', mass=vol(seat()) * AL)
        add('seat_screws', 'frame', comp([cyl((x, y, ZLID - 3.2), (0, 0, 1), 4.3, 2.8).cut(hexa((x, y, ZLID - 1.8), (0, 0, 1), 3, 3)).union(cyl((x, y, ZLID - 16), (0, 0, 1), 2.4, 13)) for x, y in ring4(29.0)]), 'steel', mass=.01)
        z, a = ZLID, LIDAR[0] / 2
        add('lidar_base', 'sensors', cyl((0, 0, z), (0, 0, 1), a, 17).faces('<Z').edges().chamfer(.8), 'satin', mass=.12)
        add('lidar_window', 'sensors', cyl((0, 0, z + 17), (0, 0, 1), a - .8, 43), 'lidar_window', mass=.12)
        add('lidar_cap', 'sensors', cyl((0, 0, z + 60), (0, 0, 1), a - .4, 10).faces('>Z').edges().fillet(4), 'satin', mass=.1)
        add('lidar_neck', 'skin', neck(), 'white', made='formed', mass=.12)
        add('lidar_lip', 'skin', lip(), 'rubber', mass=.01)
    else:
        add('seat_cap', 'skin', cap(), 'white', made='cut', mass=vol(cap()) * ABS)
    # to the car
    add('sockets', 'mounts', comp([cyl((x, -KEEL[2] + 12, -14), (0, -1, 0), d / 2 - .3, 11).cut(cyl((x, -KEEL[2] + 3, -14), (0, -1, 0), d / 2 - 3, 20)) for x, d in SOCKETS]), 'steel', mass=.09)
    spot = [(k * BAR, m * RAIL_Y, m * RAIL_Y + j * 10) for k in (1, -1) for m in (1, -1) for j in (1, -1)]
    add('clamp_plates', 'mounts', comp([bx(x - 11, x + 11, m - 17, m + 17, RAIL_Z[1] + 3, RAIL_Z[1] + 7).edges('|Z').fillet(3).cut(tools([cyl((x, m + j * 10, 0), (0, 0, 1), 4.3, 60) for j in (1, -1)])) for x, m in sorted({s[:2] for s in spot})]), 'steel', mass=.13)
    add('clamp_nuts', 'mounts', comp([hexa((x, y, RAIL_Z[1] + 7), (0, 0, 1), 13, 8).union(cyl((x, y, -8), (0, 0, 1), 3.95, RAIL_Z[1] + 25)) for x, _, y in spot]), 'steel', mass=.2)
    add('pads', 'mounts', comp([bx(x - 40, x + 40, m - 20, m + 20, 0, ZB - .02).cut(bx(x - 31, x + 31, m - 15, m + 15, -5, 5)) for x, m in sorted({s[:2] for s in spot})]), 'rubber', mass=.05)
    for n, yaw in (('left', 90), ('right', -90)):
        x, y = -165, yaw // 90
        t = cq.Workplane('YZ').text('VisionSense', 15, 4, font='Arial', kind='bold', halign='center', valign='center')
        t = turn(t.translate((-2, 0, 0)), yaw, (x, y * (B - belt(ZS)), ZS)).intersect(skin(.12))
        add(f'wordmark_{n}', 'skin', t, 'mark', mass=0)


def crossbars():
    for i, x in enumerate((BAR, -BAR)):
        t = [math.pi * 2 * k / 48 for k in range(48)]
        pr = [(x + 40 * math.cos(a), -14 + 14 * (abs(math.sin(a)) ** .7) * (1 if math.sin(a) > 0 else -1)) for a in t]
        q = cq.Workplane('XZ').workplane(offset=-590).polyline(pr).close().extrude(1180)
        add(f'crossbar_{i}', 'crossbars', q.cut(bx(x - 25, x + 25, -600, 600, -10, 5)), 'black', mass=0)


def unit_parts(ps):
    return [p for p in ps if p.group != 'crossbars']


OWN = [('lid', lid), ('tub', tub), ('neck', neck), ('seat-cap', cap), ('lidar-foot', seat), ('bridge', bridge), ('hanger', lambda: hanger(0)), ('camera-beam', lambda: beam(1)), ('lid-strap', lambda: strap(1)), ('side-bracket', lambda: side_bracket(1)), ('radar-bracket', lambda: radar_bracket(45)), ('air-guide', guide)]


if __name__ == '__main__':
    ps = build(lidar='--cap' not in sys.argv, look='--look' in sys.argv)
    import export as X
    if '--step' in sys.argv:
        (HERE / 'step').mkdir(exist_ok=True)
        for n, f in OWN:
            s = f()
            X.write_step(s.val() if len(s.vals()) == 1 else comp(s.vals()), HERE / 'step' / f'{n}.step', n)
    for a in sys.argv[1:]:
        if a.endswith('.glb'):
            X.write_glb(ps, a, *((.15, .16) if '--look' in sys.argv else (.08, .10)))
