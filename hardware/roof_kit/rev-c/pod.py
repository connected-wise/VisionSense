"""Revision C of the pod: one cast body, one finned lid, one cover, one seat for the lidar.

    python pod.py OUT.glb [--cap]      model for the pictures, --cap: blank cap in place of the lidar
    python pod.py --step               STEP files of our own parts in step/ and the cover for the printer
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
import util as U
from shapely.geometry import LineString, Polygon
from util import add, bx, comp, cyl, hexa, poly_xz, poly_yz, rbx, wp

# ------------------------------------------------------------------ numbers
H, CUT, R = 157.0, 82.0, 14.0           # half length and half width of the body, corner cut, rounding. 314 mm fits on the bed of the H2C
Z0, ZS, ZT = 42.0, 120.0, 130.0         # underside, seal plane, top of the body
WALL, FLOOR, LEDGE = 4.5, 5.0, 5.0      # cast walls
FACE = (2 * H - CUT) / math.sqrt(2)     # corner face from the axis
BOLT = 50.0                             # x of the four M8 screws, up through the rails into the body. None of them shows
ZSENS = 81.0                            # middle of cameras and radars
XB = -111.0                             # rear edge of the lid, behind it stand the fans
LID_T, FIN_H, FIN_T, FIN_P = 10.0, 34.0, 1.5, 5.0
FIN_X, FIN_Y = (-103.0, 106.0), 105.0
SLOT, LIP = 14.0, 150.0                 # air intake in front, upper end of the upright edge of the cover
ZC, SHELL = 190.0, 3.0                  # top of the cover, thickness
REAR = 185.5                            # upper end of the upright edge at the rear, above the fans
SEAM = .8                               # black strip between body and cover
MOD = (-48.0, 0.0)                      # middle of the Jetson module
RADAR = (96.0, 58.0, 24.0)              # corner radar, 120 degrees: width, height, depth
LIDAR = (103.0, 76.0)                   # 16 line lidar: diameter, height
SEAT_D, SEAT_T, DISC_D, DISC_T = 126.0, 9.0, 138.0, 8.0      # the foot of the lidar covers the gap in the cover
SEAT_BC = 115.0                         # circle of the four M5 screws of the lidar
RAIL_Y, RAIL, RAIL_X = 100.0, 40.0, (-745.0, 112.0)          # T-slot profile 40 x 40. It ends below the pod, so nothing stands in front of the cameras
BAR, SPREAD = 85.0, 740.0               # front crossbar, distance to the rear one. The rear feet slide, 600 to 800 mm
BOARD = (-103.0, 47.0, 95.0)            # main board: x from, to, half width
CAM = {'front_wide': (H, 34, 0, 118), 'front_tele': (H, -34, 0, 30), 'left': (30, H, 90, 118), 'right': (30, -H, -90, 118), 'rear_wide': (-H, -34, 180, 118), 'rear_tele': (-H, 34, 180, 30)}
RADARS = {'front_left': 45, 'front_right': -45, 'rear_left': 135, 'rear_right': -135}
FANS = (32.0, -32.0)
CAP_T = 7.0
HOLD = [(x, s) for x in (-30, 30) for s in (1, -1)]             # flat screws of the cover, two on each side
ANT = (-95.0, 60.0)                     # GNSS patch antenna beside the lidar, above the fins
AL, CAST = 2.70e-6, 2.68e-6


def octo(off, z0, z1, cut=CUT, r=R):
    a = H - off
    c = cut - off * (2 - math.sqrt(2))
    p = [(a, a - c), (a - c, a), (c - a, a), (-a, a - c), (-a, c - a), (c - a, -a), (a - c, -a), (a, c - a)]
    s = cq.Workplane('XY').workplane(offset=z0).polyline(p).close().extrude(z1 - z0)
    return s.edges('|Z').fillet(max(2.5, r - off)) if r else s


def ring(p, d, ro, ri, h):
    return cyl(p, d, ro, h).cut(cyl(tuple(a - b for a, b in zip(p, d)), d, ri, h + 2))


def csink(p, d, r, l, rh):
    """Tool for a hole with a countersink of 90 degrees."""
    q = [a - b for a, b in zip(p, d)]
    return cyl(q, d, r, l + 1).union(wp(cq.Solid.makeCone(rh + .5, r, rh + .5 - r, cq.Vector(*[a - .5 * b for a, b in zip(p, d)]), cq.Vector(*d))))


def turn(s, yaw, p=(0, 0, 0)):
    return s.rotate((0, 0, 0), (0, 0, 1), yaw).translate(p)


def tools(v):
    """Cut tools that may touch each other: one fused solid."""
    r = v[0]
    for q in v[1:]:
        r = r.union(q)
    return r


def four(f):
    return [f(sx, sy) for sx in (1, -1) for sy in (1, -1)]


# ------------------------------------------------------------------ body
def pocket(yaw, g=0.0):
    w, h, d = RADAR
    a = bx(FACE - d - 4 - g, FACE + 60, -w / 2 - 1.5 - g, w / 2 + 1.5 + g, -h / 2 - 1.5 - g, h / 2 + 1.5 + g).edges('|X').fillet(6 + g)
    b = bx(FACE - d - 18 - g, FACE - d, -30 - g, 30 + g, -h / 2 + 4 - g, h / 2 - 4 + g).edges('|X').fillet(5 + g)
    return turn(a.union(b), yaw, (0, 0, ZSENS))


def window(n, grow=0.0, d0=0.0, d1=2.0):
    x, y, yaw, _ = CAM[n]
    return turn(bx(-d1, -d0, -18 - grow, 18 + grow, -18 - grow, 18 + grow).edges('|X').fillet(6 + grow), yaw, (x, y, ZSENS))


def body():
    s = octo(0, Z0, ZT).faces('<Z').edges().chamfer(3)
    # inside, ledge for the lid, seat of the lid
    inner = octo(WALL, Z0 + FLOOR, ZS - LEDGE)
    for q in RADARS.values():
        inner = inner.cut(pocket(q, WALL - .5))
    s = s.cut(inner)
    s = s.cut(octo(WALL + 16, ZS - LEDGE - 1, ZS + 1).intersect(bx(XB + 16, H, -H, H, 0, 200)))
    s = s.cut(octo(WALL, ZS, ZT + 1))
    s = s.cut(bx(-H - 5, -H + 20, -66, 66, ZS, ZT + 1))                                       # the fans blow out here
    for x, y in [(i * BOLT, j * RAIL_Y) for i in (1, -1) for j in (1, -1)]:                   # threads for the rails
        s = s.union(cyl((x, y, Z0 + 1), (0, 0, 1), 9, 17))
    # belly with the three sockets, between the rails, one piece with the body
    k = poly_xz([(-H, 9), (-92, 9), (-62, Z0 + 1), (-H, Z0 + 1)], -72, 72).edges('|X or |Z').edges('<Z or >X or <X').edges('not >Z').fillet(6)
    s = s.union(k).cut(poly_xz([(-H + 5, 14), (-93.5, 14), (-70, Z0 + FLOOR + 1), (-H + 5, Z0 + FLOOR + 1)], -67, 67))
    s = s.cut(tools([cyl((-H - 1, y, 25), (1, 0, 0), d / 2 + 1.2, 3.2).union(cyl((-H - 1, y, 25), (1, 0, 0), d / 2 - 3, 12)) for y, d in PLUGS]))
    for q in RADARS.values():
        s = s.cut(pocket(q))
    for n in CAM:
        x, y, yaw, _ = CAM[n]
        s = s.cut(window(n, .4, -5, 2.2)).cut(turn(bx(-9, 1, -14.5, 14.5, -14.5, 14.5).edges('|X').fillet(4), yaw, (x, y, ZSENS)))
    s = s.cut(tools(four(lambda i, j: cyl((i * BOLT, j * RAIL_Y, Z0 - 1), (0, 0, 1), 3.4, 16))))
    return s.cut(tools([cyl((x, y, ZS - 9), (0, 0, 1), 1.65, 12) for x, y in lid_screws()]))


PLUGS = [(-42, 27), (4, 20), (42, 20)]          # power, network, signals: y and diameter of the round sockets


def lid_screws():
    o = H - WALL - 6.5
    f = FACE - WALL - 6.5
    a = [(o, y) for y in (-56, 0, 56)] + [(x, s * o) for x in (-50, 0, 60) for s in (1, -1)]
    d = lambda t: [((f / math.sqrt(2) + t), (f / math.sqrt(2) - t))]
    a += [(x, s * y) for x, y in d(28) + d(-28) for s in (1, -1)] + [(XB + 7, y) for y in (-100, -50, 0, 50, 100)]
    return a


# ------------------------------------------------------------------ lid with fins, seat of the lidar
def lid():
    p = octo(WALL + .6, ZS, ZT).intersect(bx(XB, H, -H, H, 0, 300))
    return p.cut(tools([cyl((x, y, ZS - 1), (0, 0, 1), 2.2, 20).union(cyl((x, y, ZT - 4.4), (0, 0, 1), 4.2, 10)) for x, y in lid_screws()])).cut(cyl((0, 0, ZS - 1), (0, 0, 1), 9, 20))


def fins():
    n = int(FIN_Y * 2 / FIN_P)
    f = comp([bx(*FIN_X, y - FIN_T / 2, y + FIN_T / 2, ZT, ZT + FIN_H) for y in [-FIN_Y + FIN_P / 2 + FIN_P * i for i in range(n)]])
    return wp(f).cut(cyl((0, 0, ZT - 1), (0, 0, 1), 37, 80)).intersect(octo(17, ZT, ZT + 60, r=0))      # room for the seat, shorter at the corners


def seat():
    """Turned from bar, screwed on the lid from below. It carries the lidar, the cover carries nothing."""
    z = ZC - SEAT_T
    pts = [(9, ZT), (35, ZT), (35, ZT + 9), (24, ZT + 16), (24, z - 14), (SEAT_D / 2 - 5, z), (SEAT_D / 2, z + 1), (SEAT_D / 2, ZC), (17, ZC), (17, ZT + 8), (9, ZT + 8)]
    s = cq.Workplane('XZ').polyline(pts).close().revolve(360, (0, 0, 0), (0, 1, 0))
    return s.cut(tools(four(lambda i, j: cyl((i * SEAT_BC / 2 * .7071, j * SEAT_BC / 2 * .7071, ZC - 12), (0, 0, 1), 2.1, 20))))


def disc(top, cap=False):
    """Foot of the lidar, or the cap that closes the seat. Both use the same four screws and cover the edge of the cover."""
    s = cyl((0, 0, ZC + .5), (0, 0, 1), DISC_D / 2, top - .5).faces('>Z').edges().chamfer(top * .5, 4.0 if not cap else 12.0)
    s = s.union(cyl((0, 0, ZC), (0, 0, 1), SEAT_D / 2 - 2, 1))
    if not cap:
        s = s.cut(cyl((0, 0, ZC - 1), (0, 0, 1), 15, 30))
    p = [(i * SEAT_BC / 2 * .7071, j * SEAT_BC / 2 * .7071) for i in (1, -1) for j in (1, -1)]
    return s.cut(tools([cyl((x, y, ZC - 1), (0, 0, 1), 2.8, 30).union(cyl((x, y, ZC + top - 5.2), (0, 0, 1), 4.9, 30)) for x, y in p]))


# ------------------------------------------------------------------ cover
def outline(off):
    """Plan view of the body as a shapely polygon."""
    o, r = R, R - off
    a, c = H - o, CUT - o * (2 - math.sqrt(2))
    return Polygon([(a, a - c), (a - c, a), (c - a, a), (-a, a - c), (-a, c - a), (c - a, -a), (a - c, -a), (a, c - a)]).buffer(r, 64)


def rim(t):
    """Upper end of the upright edge along the angle t: low in front and on the sides, high behind, where the fans stand."""
    u = min(1, max(0, (abs(math.degrees(math.atan2(math.sin(t), math.cos(t)))) - 95) / 55))
    return LIP + (REAR - LIP) * u * u * (3 - 2 * u)


@lru_cache
def shape(d=0.0):
    """Outside of the cover for d = 0, inside for d = wall. Bands between rings: upright edge, then an ellipse up to the seat."""
    n = 180
    th = [2 * math.pi * (i / n + 1 / 8) for i in range(n)]                                    # four arcs per ring, joined in the middle of the corner faces
    pl = outline(d)
    ro = [LineString([(0, 0), (400 * math.cos(t), 400 * math.sin(t))]).intersection(pl).length for t in th]
    zb, zc, rc = ZT + SEAM - (2 if d else 0), ZC - d, DISC_D / 2 - 4
    rings = [[(r, zb + (rim(t) - d * .3 - zb) * k) for t, r in zip(th, ro)] for k in (0, 1)]
    for f in (8, 16, 24, 32, 40, 48, 57, 67, 78, 90):
        c, q = math.cos(math.radians(f)), math.sin(math.radians(f))
        rings.append([(rc + (r - rc) * c, rim(t) - d * .3 + (zc - rim(t) + d * .3) * q) for t, r in zip(th, ro)])
    w = []
    for g in rings:
        v = [cq.Vector(r * math.cos(t), r * math.sin(t), z) for t, (r, z) in zip(th, g)]
        v.append(v[0])
        w.append(cq.Wire.assembleEdges([cq.Edge.makeSpline(v[k * n // 4:(k + 1) * n // 4 + 1]) for k in range(4)]))
    return wp(cq.Solid.makeLoft(w, True))


@lru_cache
def cover():
    s = shape().cut(shape(SHELL))
    s = s.cut(cyl((0, 0, ZC - 20), (0, 0, 1), SEAT_D / 2 + 1, 40))                            # seat of the lidar
    s = s.cut(bx(-H - 5, -H + 12, -66, 66, ZT - 2, 183.8)).cut(bx(74, H + 5, -H, H, ZT - 2, ZT + SLOT))      # fans at the rear, intake in front
    for x, j in HOLD:
        s = s.cut(csink((x, j * H, ZT + 8.5), (0, -j, 0), 2.2, 6, 4.2))
    return s


def seam():
    return octo(1.2, ZT, ZT + SEAM).cut(octo(4.4, ZT - 1, ZT + 2)).cut(bx(-H - 5, -H + 12, -66, 66, ZT - 2, 183.8)).cut(bx(74, H + 5, -H, H, ZT - 2, ZT + SLOT))


def intake():
    """Black grille in the intake slot, 3 mm behind the edge."""
    a = octo(3.0, ZT, ZT + SLOT).cut(octo(6.0, ZT - 1, ZT + SLOT + 1)).intersect(bx(75, H, -H, H, 0, 300))
    b = octo(2.0, ZT, ZT + SLOT).cut(octo(6.5, ZT - 1, ZT + SLOT + 1)).intersect(bx(75, H, -H, H, 0, 300))
    holes = tools([bx(60, 200, -200, 200, ZT + 1.6 + 4.2 * i, ZT + 4.4 + 4.2 * i) for i in range(3)])
    ribs = [turn(bx(-60, 60, y - 1.2, y + 1.2, ZT, ZT + SLOT), 0, (H, 0, 0)) for y in range(-70, 71, 20)]
    ribs += [turn(bx(FACE - 20, FACE + 5, y - 1.2, y + 1.2, ZT, ZT + SLOT), q) for y in range(-50, 51, 20) for q in (45, -45)]
    return b.cut(holes).union(a.intersect(tools(ribs)))


def grille():
    """Black rear grille in front of both fans. It closes the opening in body and cover."""
    s = bx(-H - .2, -H + 7, -65.4, 65.4, ZS + .4, 183.4).edges('|X').fillet(4)
    c = tools([bx(-H - 5, -H + 1, y0, y1, ZS + 5 + 6.4 * i, ZS + 9.4 + 6.4 * i) for i in range(9) for y0, y1 in ((-61, -2), (2, 61))])
    return s.cut(bx(-H + 3, -H + 12, -62.4, 62.4, ZS + .8, 181.4)).cut(c.translate((3.5, 0, 0)).union(c))


# ------------------------------------------------------------------ mount
def rail(sy):
    """Profile 40 x 40 with slot 8. The screws into the body go in from below, their heads sit under the lips of the upper slot. A strip closes the upper slot."""
    y = sy * RAIL_Y
    s = bx(*RAIL_X, y - 20, y + 20, 0, RAIL).edges('|X').fillet(3)
    for q in (90, 180, 270):
        t = tools([bx(-900, 200, -4.1, 4.1, 10, 25), bx(-900, 200, -9, 9, 8.5, 15.5)]).rotate((0, 0, 0), (1, 0, 0), q).translate((0, y, 20))
        s = s.cut(t)
    s = s.cut(bx(-900, 200, y - 9, y + 9, 28.5, 35.5)).cut(cyl((-900, y, 20), (1, 0, 0), 3.4, 1100))
    return s.cut(tools([cyl((k * BOLT, y, -1), (0, 0, 1), 8.6, 31) for k in (1, -1)] + [cyl((k * BOLT, y, 30), (0, 0, 1), 4.5, 20) for k in (1, -1)]))


FEET = (BAR, BAR - SPREAD)
FOOT_Y = 168.0                          # screw into the crossbar, beside the body, free from above


def foot(x, sy):
    """Angle from extruded 60 x 40 x 6, two screws into the side slot of the rail, one T-bolt into the crossbar."""
    a = RAIL_Y + RAIL / 2
    s = bx(x - 25, x + 25, a, a + 6, 0, 38).union(bx(x - 25, x + 25, a, 182, 0, 7)).edges('|Z and >Y').fillet(10)
    s = s.union(poly_yz([(a + 5, 6), (a + 24, 6), (a + 5, 30)], x - 4, x + 4))
    s = s.cut(tools([cyl((x, FOOT_Y, -1), (0, 0, 1), 4.5, 20)] + [cyl((x + k * 15, a - 1, 20), (0, 1, 0), 4.3, 9) for k in (1, -1)]))
    return s if sy > 0 else wp(comp(s.vals()).mirror('XZ'))


def foot_screws(x, sy):
    a = RAIL_Y + RAIL / 2
    s = cyl((x, FOOT_Y, 7), (0, 0, 1), 8, 1.6).union(cyl((x, FOOT_Y, 8.6), (0, 0, 1), 6.5, 8)).cut(hexa((x, FOOT_Y, 13), (0, 0, 1), 6, 8)).union(cyl((x, FOOT_Y, 9), (0, 0, -1), 3.95, 15))
    for k in (1, -1):
        s = s.union(cyl((x + k * 15, a + 6, 20), (0, 1, 0), 6.5, 5).cut(hexa((x + k * 15, a + 8.5, 20), (0, 1, 0), 5, 5))).union(cyl((x + k * 15, a + 7, 20), (0, -1, 0), 3.95, 14))
    return s if sy > 0 else wp(comp(s.vals()).mirror('XZ'))


def screw(x, y, z, m=8, l=16):
    dk, k = {4: (7, 4), 5: (8.5, 5), 8: (13, 8)}[m]
    return cyl((x, y, z), (0, 0, 1), dk / 2, k).cut(hexa((x, y, z + k * .45), (0, 0, 1), m * .75, k)).union(cyl((x, y, z - l), (0, 0, 1), m / 2 - .05, l))


# ------------------------------------------------------------------ everything
def build(lidar=True, ctx=True):
    U.REG.clear()
    vol = lambda s: sum(v.Volume() for v in s.vals())
    b = body(); add('pod_body', 'box', b, 'silver', made='cast', mass=vol(b) * CAST)
    l = lid(); add('pod_lid', 'box', l, 'alu', made='machined', mass=vol(l) * AL)
    f = fins(); add('pod_fins', 'box', f, 'alu', made='machined', mass=vol(f) * AL)
    s = seat(); add('seat', 'box', s, 'alu', made='turned', mass=vol(s) * AL)
    c = cover(); add('pod_cover', 'skin', c, 'white', made='printed', mass=vol(c) * 1.07e-6)
    add('pod_intake', 'skin', intake(), 'black', made='printed', mass=.03)
    add('rear_grille', 'skin', grille(), 'black', made='printed', mass=.05)
    add('pod_seam', 'skin', seam(), 'black', mass=.01)
    add('cover_screws', 'skin', comp([csink((x, j * (H - .15), ZT + 8.5), (0, -j, 0), 1.95, 11, 3.9).intersect(bx(x - 9, x + 9, -H + .15, H - .15, ZT, ZT + 20)).cut(hexa((x, j * H, ZT + 8.5), (0, -j, 0), 2.6, 1.5)) for x, j in HOLD]), 'steel', mass=.004)
    add('cover_blocks', 'box', comp([bx(x - 9, x + 9, j * (H - 14), j * (H - 4.6), ZT, ZT + 16).cut(cyl((x, j * H, ZT + 8.5), (0, -j, 0), 2, 13)) for x, j in HOLD]), 'alu', mass=.02)
    for i, y in enumerate(FANS):
        q = bx(-152, -127, y - 30, y + 30, ZS + 1, ZS + 61).edges('|X').fillet(4).cut(cyl((-160, y, ZS + 31), (1, 0, 0), 28, 60))
        add(f'fan_{i}', 'box', q, 'black', mass=.11)
        blades = [bx(-149, -133, y - 3, y + 3, ZS + 31, ZS + 57.5).rotate((-140, y, ZS + 31), (-139, y, ZS + 31), 360 / 7 * k) for k in range(7)]
        add(f'fan_{i}_rotor', 'box', tools([cyl((-151, y, ZS + 31), (1, 0, 0), 14, 22)] + blades), 'grey', mass=0)
    # sensors
    w, h, d = RADAR
    for n, q in RADARS.items():
        a = bx(FACE - 9, FACE - .5, -w / 2, w / 2, -h / 2, h / 2).edges('|X').fillet(5).faces('>X').edges().fillet(1.2)
        r = bx(FACE - d, FACE - 9, -w / 2 + 2, w / 2 - 2, -h / 2 + 2, h / 2 - 2).union(bx(FACE - d - 14, FACE - d, -13, 13, -9, 9))
        g = bx(FACE - 5, FACE - 1.5, -w / 2 - 1.45, w / 2 + 1.45, -h / 2 - 1.45, h / 2 + 1.45).edges('|X').fillet(5.9).cut(bx(0, 300, -w / 2, w / 2, -h / 2, h / 2).edges('|X').fillet(5))
        add(f'radar_{n}', 'sensors', turn(a, q, (0, 0, ZSENS)), 'radar', mass=.09)
        add(f'radar_{n}_back', 'sensors', turn(r, q, (0, 0, ZSENS)), 'black', mass=.09)
        add(f'radar_{n}_seal', 'sensors', turn(g, q, (0, 0, ZSENS)), 'rubber', mass=.005)
    for n, (x, y, yaw, fov) in CAM.items():
        add(f'window_{n}', 'mounts', window(n), 'window', mass=.007)
        k = 26 if fov > 60 else 22
        brd = bx(-k - 1.6, -k, -19, 19, -19, 19).union(bx(-k, -13, -9, 9, -9, 9))
        add(f'camera_{n}', 'sensors', turn(brd, yaw, (x, y, ZSENS)), 'pcb', mass=.016)
        add(f'camera_{n}_lens', 'sensors', turn(cyl((-13, 0, 0), (1, 0, 0), 7, 9.5), yaw, (x, y, ZSENS)), 'glass', mass=.006)
        br = bx(-k - 4.6, -k - 1.6, -21, 21, -21, 21)
        add(f'camera_{n}_bracket', 'mounts', turn(br, yaw, (x, y, ZSENS)), 'alu', mass=.012)
    add('gnss_antenna', 'sensors', bx(ANT[0] - 30, ANT[0] + 30, ANT[1] - 30, ANT[1] + 30, ZT + FIN_H + 2, ZT + FIN_H + 15).edges('|Z').fillet(8), 'silver', mass=.09)
    add('gnss_posts', 'box', comp([bx(ANT[0] - 32 + 0, ANT[0] - 9, ANT[1] + k - 5, ANT[1] + k + 5, ZT + FIN_H + .5, ZT + FIN_H + 2) for k in (-20, 20)]), 'alu', mass=.01)
    if lidar:
        add('lidar_disc', 'sensors', disc(DISC_T), 'silver', made='turned', mass=vol(disc(DISC_T)) * AL)
        z = ZC + DISC_T
        r = LIDAR[0] / 2
        add('lidar_base', 'sensors', cyl((0, 0, z), (0, 0, 1), r, 20).faces('<Z').edges().chamfer(1), 'alu_dark', mass=.35)
        add('lidar_window', 'sensors', cyl((0, 0, z + 20), (0, 0, 1), r - 1.2, 40), 'lidar_window', mass=.25)
        cap = cyl((0, 0, z + 60), (0, 0, 1), r - 1, LIDAR[1] - 60).faces('>Z').edges().fillet(3)
        cap = cap.cut(tools([cyl((0, 0, z + 90), (0, 0, 1), 1, 1)] + [bx(33, 60, -1.2, 1.2, z + 63, z + 90).rotate((0, 0, 0), (0, 0, 1), 10 * k) for k in range(36)]))
        add('lidar_cap', 'sensors', cap, 'alu_dark', mass=.2)
    else:
        q = disc(CAP_T, True)
        add('seat_cap', 'skin', q, 'white', made='turned', mass=vol(q) * AL)
    add('seat_screws', 'mounts', comp([screw(i * SEAT_BC / 2 * .7071, j * SEAT_BC / 2 * .7071, ZC + (DISC_T if lidar else CAP_T) - 5.2, 5, 12) for i in (1, -1) for j in (1, -1)]), 'steel', mass=.014)
    # boards
    x0, x1, yb = BOARD
    zb = ZS - 1 - 19.3
    c = 34
    pts = [(x1, yb), (x0 + c, yb), (x0, yb - c), (x0, c - yb), (x0 + c, -yb), (x1, -yb)]
    add('main_board', 'boards', cq.Workplane('XY').workplane(offset=zb - 1.7).polyline(pts).close().extrude(1.7), 'pcb', mass=.21)
    mx, my = MOD
    add('jetson_module', 'boards', rbx(mx - 43.5, mx + 43.5, my - 50, my + 50, zb + 4, zb + 14.8, 3), 'black', mass=.2)
    add('jetson_plate', 'boards', rbx(mx - 43, mx + 43, my - 49.5, my + 49.5, zb + 14.8, zb + 19.3, 4), 'alu', mass=.15)
    add('module_pad', 'boards', bx(mx - 41, mx + 41, my - 47, my + 47, zb + 19.3, ZS), 'gel', mass=.02)
    add('main_board_parts', 'boards', comp([bx(38, 45, -82 + 28 * i, -64 + 28 * i, zb, zb + 3) for i in range(6)] + [rbx(8, 30, -30 + 24 * i, -12 + 24 * i, zb, zb + 6, 1) for i in range(3)]), 'black', mass=.03)
    add('ssd', 'boards', bx(-60, 20, 62, 84, zb + 2.5, zb + 6), 'black', mass=.01)
    add('main_board_posts', 'box', comp([cyl((x, y, Z0 + FLOOR), (0, 0, 1), 4, zb - 1.7 - Z0 - FLOOR) for x, y in ((41, 88), (41, -88), (-62, 88), (-62, -88))]), 'silver', mass=.05)
    zp = Z0 + FLOOR + 6
    add('power_board', 'boards', bx(-68, 92, -45, 45, zp, zp + 1.6), 'pcb', mass=.12)
    add('power_board_parts', 'boards', comp([rbx(-10, 14, y0, y0 + 26, zp + 1.6, zp + 12, 1) for y0 in (-38, -6)] + [rbx(22 + 11 * i, 32 + 11 * i, -36, -26, zp + 1.6, zp + 14, 2) for i in range(4)] + [bx(72, 88, -36, 36, zp + 1.6, zp + 14)]), 'black', mass=.12)
    # three round sockets in the belly, flush
    add('car_sockets', 'mounts', comp([ring((-H + 1.8, y, 25), (-1, 0, 0), d / 2 + 1, d / 2 - 3.2, 2.8).union(cyl((-H + 9, y, 25), (-1, 0, 0), d / 2 - 3.2, 6)) for y, d in PLUGS]), 'steel', mass=.09)
    add('car_socket_pins', 'mounts', comp([cyl((-H + 3, y, 25), (-1, 0, 0), d / 2 - 3.4, .6) for y, d in PLUGS]), 'black', mass=.01)
    add('mount_screws', 'mounts', comp(four(lambda i, j: cyl((i * BOLT, j * RAIL_Y, 35.4), (0, 0, -1), 6.5, 8).union(cyl((i * BOLT, j * RAIL_Y, 35.4), (0, 0, 1), 3.95, 20)))), 'steel', mass=.08)
    for j in (1, -1):
        t = cq.Workplane('XZ').text('VisionSense', 12.5, .3, font='Arial', kind='bold', halign='center', valign='center')
        add(f'wordmark_{"left" if j > 0 else "right"}', 'skin', (t.rotate((0, 0, 0), (0, 0, 1), 180) if j > 0 else t).translate((-32, j * (H + (.3 if j < 0 else 0)) if j < 0 else H, ZSENS)), 'grey', mass=0)
    for i, sy in enumerate((1, -1)):
        r = rail(sy)
        add(f'rail_{i}', 'rails', r, 'graphite', mass=vol(r) * AL)
        add(f'rail_ends_{i}', 'rails', comp([bx(min(x, x + k * 4), max(x, x + k * 4), sy * RAIL_Y - 20, sy * RAIL_Y + 20, 0, RAIL).edges('|X').fillet(3) for x, k in zip(RAIL_X, (-1, 1))]), 'black', mass=.02)
        for j, x in enumerate(FEET):
            add(f'foot_{i}_{j}', 'rails', foot(x, sy), 'graphite', mass=vol(foot(x, sy)) * AL)
            add(f'foot_{i}_{j}_screws', 'rails', foot_screws(x, sy), 'steel', mass=.05)
    if ctx:
        for i, x in enumerate(FEET):
            t = [math.pi * 2 * k / 48 for k in range(48)]
            pr = [(x + 40 * math.cos(a), -14 + 14 * (abs(math.sin(a)) ** .7) * (1 if math.sin(a) > 0 else -1)) for a in t]
            q = cq.Workplane('XZ').workplane(offset=-590).polyline(pr).close().extrude(1180)
            add(f'crossbar_{i}', 'crossbars', q.cut(bx(x - 11, x + 11, -600, 600, -10, 5)), 'black', mass=0)
    return U.REG


def pod_parts(ps):
    return [p for p in ps if p.group not in ('rails', 'crossbars') ]


if __name__ == '__main__':
    ps = build(lidar='--cap' not in sys.argv)
    if '--step' in sys.argv:
        import export as X
        (HERE / 'step').mkdir(exist_ok=True)
        U.REG.clear()
        for n, s in (('body', body()), ('lid', lid().union(wp(comp(fins().vals())))), ('cover', cover()), ('seat', seat()), ('lidar-disc', disc(DISC_T)), ('seat-cap', disc(CAP_T, True)), ('rear-grille', grille()), ('intake-grille', intake())):
            X.write_step(s.val() if len(s.vals()) == 1 else comp(s.vals()), HERE / 'step' / f'{n}.step', n)
    for a in sys.argv[1:]:
        if a.endswith('.glb'):
            import export as X
            X.write_glb(ps, a, .12, .22)
