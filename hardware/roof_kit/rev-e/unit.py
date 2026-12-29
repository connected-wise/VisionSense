"""Roof unit, revision E: sensors on one stiff plate high above the roof, computer as a cartridge behind the rear hatch.

    python unit.py OUT.glb [--cap]     model for the pictures, --cap: cap in place of the lidar
    python unit.py OUT.glb --half      the same, cut in the middle. --plan: cut level through the computer
    python unit.py --step              STEP files of our own parts in step/
    python check.py                    all checks

x forward, y left, z up, millimetres. Origin on top of the crossbars, in the middle of the unit.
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

# ------------------------------------------------------------------ outside
A, B = 220.0, 320.0                     # half length and half width at the height of the crossbars
LEAN, RAKE = 5.5, 9.0                   # sides and rear, front: degrees against the vertical
CUT, R = 100.0, 34.0                    # corner faces for the radars, rounding between the faces
CROWN = (4.0, 5.0, 1.5)                 # the faces are slightly curved: front and rear, sides, corners
WALL, STEP = 3.0, 5.0                   # wall of the shells. The head stands back, so the body lifts off over it
BODY, HEAD, LID = (9.0, 184.0), (187.0, 272.0), (279.0, 290.0, 322.0)
EDGE = (4.0, 17.0, 1.6)                  # bought rubber profile on the lower edge: from, to, thickness of its lips
BAND = 2.4                              # black liner behind the windows, two half waves at 77 GHz. To be tuned on samples
ZC = 233.0                              # middle of the cameras and radars
HATCH = 188.0                           # half width of the hatch
RHOLE, RSEAT, ZLID = 57.0, 55.0, 338.0  # opening in the lid, seat of the lidar, underside of the lidar
LIDAR = (75.0, 70.0)                    # diameter, height
# ------------------------------------------------------------------ inside
RUN = (170.0, 200.0, 4.0, 24.0)         # two T-slot profiles 40 x 20 that stay on the car: y, half length, z
BAR = 160.0                             # crossbars in the pictures at +-160, possible from 130 to 180
BASE, RING = (24.0, 28.0), (186.0, 191.0)       # base plate 4 mm, sensor plate 5 mm
POST = (150.0, 124.0)                   # four T-slot posts 30 x 30
TRAY = (29.0, 32.0)
BOX = (-112.0, 163.0, 87.5, 32.0, 99.0)         # bought die-cast box 275 x 175 x 67, upside down: closed floor against the heat sink, lid below
FLOOR, PAD = 4.0, 1.0                   # floor of the box, gel pad between it and the module. ASSUMED: the maker's drawing has to confirm the 4 mm
SINK = (-100.0, 150.0, 100.0, 99.0, 40.0)       # bought profile 200 x 40, 250 mm long
FINS = dict(base=10.0, t=3.2, n=20)             # number of fins is ASSUMED
FAN = (25.0, 60.7, 149.0, 25.0)                 # two bought fans lying flat, one behind the other
PANEL = -153.0                          # all plugs of the cartridge on one panel
PBOX = (-118.0, 53.0, 146.0, 267.0, 28.0, 129.0)        # bought die-cast box 171 x 121 x 101 for all power parts
LANE = lambda k: 96.0 + 6 * k + (1.5 if k == 6 else 0)           # cable lanes on the sensor plate
CAMBOX = (35.0, 35.0, 36.8)
RADAR = (76.0, 50.0, 22.0)              # room for the radar. ASSUMED, the maker gives no size
# face, place on it, tilt down, picture in degrees (wide x high)
CAM = {'front_wide': ('front', 46, 2, (118, 92)), 'front_tele': ('front', -46, 1, (30, 24)), 'stereo_left': ('front', 138, 2, (60, 46)), 'stereo_right': ('front', -138, 2, (60, 46)),
       'left': ('left', 0, 10, (118, 92)), 'right': ('right', 0, 10, (118, 92)), 'rear_wide': ('rear', 46, 2, (118, 92)), 'rear_mid': ('rear', -46, 2, (60, 46))}
RADARS = {'front_left': 45, 'front_right': -45, 'rear_left': 135, 'rear_right': -135}
YAW = {'front': 0, 'left': 90, 'right': -90, 'rear': 180, **RADARS}
WINDOW = {'front': 350, 'rear': 220, 'left': 150, 'right': 150, **{k: 104 for k in RADARS}}
ABS, AL, STEEL = 1.06e-6, 2.70e-6, 7.85e-6

tan = lambda d: math.tan(math.radians(d))
V = cq.Vector


# ------------------------------------------------------------------ shape
def line(z, d=0.0):
    """Middle of the front, of the rear and of the side faces at height z, d inside the outer surface."""
    return A - z * tan(RAKE) - d, -A + z * tan(LEAN) + d, B - z * tan(LEAN) - d


def sec(z, d=0.0):
    return (*line(z, d), CUT - .1 * z * tan(LEAN) - .586 * d, max(R - d, 5.0), z)


def _arc(p, q, s):
    m, d = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2), (q[0] - p[0], q[1] - p[1])
    n = (d[1] / math.hypot(*d), -d[0] / math.hypot(*d))
    return cq.Edge.makeThreePointArc(V(*p, 0), V(m[0] + n[0] * s, m[1] + n[1] * s, 0), V(*q, 0))


@lru_cache(maxsize=None)
def outline(f, r, b, c, rad, z):
    k, s, e = CROWN
    x, u, y = f - k, r + k, b - s
    p = [(x, c - y), (x, y - c), (x - c, y), (u + c, y), (u, y - c), (u, c - y), (u + c, -y), (x - c, -y)]
    g = cq.Face.makeFromWires(cq.Wire.assembleEdges([_arc(p[i], p[(i + 1) % 8], (k, e, s, e, k, e, s, e)[i]) for i in range(8)]))
    return g.fillet2D(rad, g.Vertices()).outerWire().moved(cq.Location(V(0, 0, z)))


def prism(z0, z1, d0=0.0, d1=None):
    """Body between two heights, d inside the outer surface."""
    return wp(cq.Solid.makeLoft([outline(*sec(z0, d0)), outline(*sec(z1, d0 if d1 is None else d1))], True))


def spot(face, u=0.0, d=0.0, z=ZC):
    """Point on a face: u to the left seen from outside the middle of the face, d inside the outer surface."""
    f, r, b, c, _, _ = sec(z, d)
    k, s, e = CROWN
    if face in ('front', 'rear'):
        g = k * (u / (b - s - c)) ** 2
        return (f - g, u, z) if face == 'front' else (r + g, u, z)
    if face in ('left', 'right'):
        return ((f + r) / 2 + u, b if face == 'left' else -b, z)
    q = RADARS[face]
    g = c / 2 - e / math.sqrt(2)
    return ((f - k - g) if abs(q) < 90 else (r + k + g), (b - s - g) * (1 if q > 0 else -1), z)


X0 = (line(LID[1])[0] + line(LID[1])[1]) / 2            # axis of the lidar


def turn(s, yaw, p=(0, 0, 0)):
    return s.rotate((0, 0, 0), (0, 0, 1), yaw).translate(tuple(p))


def tools(v):
    r = v[0]
    for q in v[1:]:
        r = r.union(q)
    return r


def low(z):
    return cq.selectors.BoxSelector((-900, -900, z - .5), (900, 900, z + .5))


def frustum(d, z=0.0):
    """The lid as a solid: a rim, then a low pyramid up to the seat of the lidar."""
    z0, z1, z2 = LID
    s = wp(cq.Solid.makeLoft([outline(*sec(z1 - z, d)), cq.Wire.assembleEdges([cq.Edge.makeCircle(RHOLE + 3, V(X0, 0, z2 - z))])], True))
    return prism(z0 - (z and 9), z1 - z, d).union(s)


# ------------------------------------------------------------------ skins
@lru_cache
def lid():
    s = frustum(STEP - 2)
    s = s.edges(low(LID[1])).fillet(8).edges(low(LID[0])).fillet(1.2)
    s = s.cut(frustum(STEP - 2 + WALL, WALL)).cut(cyl((X0, 0, 250), (0, 0, 1), RHOLE, 100))
    return s.cut(tools([cyl((x, y, 270), (0, 0, 1), 11.2, 80) for x, y in LIDPOST]))


@lru_cache
def body():
    """White body with the opening for the hatch."""
    s = prism(*BODY).edges(low(BODY[1])).fillet(2.2)
    return s.cut(prism(BODY[0] - 1, BODY[1] + 1, WALL))


@lru_cache
def edge():
    """Rubber on the lower edge. Protects the roof when the unit is set down."""
    z0, z1, t = EDGE
    s = prism(z0, z1, -t).edges().fillet(1.2).cut(prism(z0 - 1, z1 + 1, WALL + t))
    return s.cut(prism(BODY[0], z1 + 1, -.02).cut(prism(BODY[0] - 1, z1 + 2, WALL + .02)))


DOOR = lambda e: bx(-400, -120, -HATCH + e, HATCH - e, 0, 200)


def shell():
    return body().cut(DOOR(-1))


def hatch():
    return body().intersect(DOOR(1)).cut(tools([cyl((-260, k * LOCK[0], LOCK[1]), (1, 0, 0), 9.7, 90) for k in (1, -1)]))


HOOK = 176.0                            # two hooks on the profiles hold the front of the base plate
LOCK = (160.0, 150.0)                   # two key locks in the hatch: y, z
LIDPOST = [(112.0, 168.0), (112.0, -168.0), (-150.0, 150.0), (-150.0, -150.0)]


@lru_cache
def head():
    """White ring with one window in each of the eight faces."""
    s = prism(*HEAD, STEP).cut(prism(HEAD[0] - 1, HEAD[1] + 1, STEP + WALL))
    for n, w in WINDOW.items():
        s = s.cut(turn(bx(-40, 40, -w / 2, w / 2, ZC - 32, ZC + 30).edges('|X').fillet(12), YAW[n], (*spot(n, 0, STEP)[:2], 0)))
    return s


def lens_hole(n, r, l0=-40, l1=40):
    return place(cyl((l0, 0, 0), (1, 0, 0), r, l1 - l0), n)


@lru_cache
def band():
    """Black liner behind the windows. The radars look through it."""
    s = prism(HEAD[0] + 5, HEAD[1] - 3, STEP + WALL + .05).cut(prism(HEAD[0] + 3, HEAD[1], STEP + WALL + BAND))
    for n in CAM:
        s = s.cut(lens_hole(n, 17.6))
    return s


def place(s, n):
    """From the frame of a camera (x along its axis, origin on the liner) to its place."""
    f, u, p, _ = CAM[n]
    return turn(s.rotate((0, 0, 0), (0, 1, 0), p), YAW[f], spot(f, u if f != 'rear' else u, STEP + WALL))


def camera_point(n, x, z=0.0):
    f, u, p, _ = CAM[n]
    a, c, s = math.radians(p), math.cos(math.radians(YAW[f])), math.sin(math.radians(YAW[f]))
    q, h = x * math.cos(a) + z * math.sin(a), z * math.cos(a) - x * math.sin(a)
    o = spot(f, u, STEP + WALL)
    return (o[0] + q * c, o[1] + q * s, o[2] + h)


@lru_cache
def grille():
    """Fins in the gap below the lid, where the fresh air comes in."""
    w = outline(*sec(275, STEP + 13))
    n = int(w.Length() / 9)
    out = []
    for i in range(n):
        p, t = w.positionAt(i / n), w.tangentAt(i / n)
        a = math.degrees(math.atan2(t.y, t.x)) - 90
        out.append(turn(bx(-6, 5, -.9, .9, 268.2, 281.5), a, (p.x, p.y, 0)))
    ring = prism(266, 268.2, STEP + 6.5, STEP + 6.5).cut(prism(260, 280, STEP + 19))
    return comp(out + [ring])


# ------------------------------------------------------------------ frame: base plate, posts, sensor plate, bridge
def flat(z, d, t0, t1):
    """Plate with the plan of the unit at height z."""
    return wp(cq.Solid.extrudeLinear(outline(*sec(z, d)[:5], t0), [], V(0, 0, t1 - t0)))


OUTLET = [(160, 198, -98, 98), (-150, -114, -98, 98), (-100, 128, 109, 140), (-100, 128, -140, -109)]
CARPLUG = [(26, 210, 12.0), (26, 242, 10.0), (-4, 242, 10.0)]           # power, network, signals: x, y, radius. In the floor of the power box, between the crossbars


@lru_cache
def base():
    s = flat(BASE[1], WALL + 2.5, *BASE)
    s = s.cut(tools([bx(*q, 0, 50).edges('|Z').fillet(8) for q in OUTLET]))
    s = s.cut(tools([cyl((x, y, 0), (0, 0, 1), r + 3.5, 60) for x, y, r in CARPLUG]))
    s = s.cut(comp([cyl((k * POST[0], m * POST[1], 0), (0, 0, 1), 4.3, 60) for k in (1, -1) for m in (1, -1)]))
    s = s.cut(tools([bx(HOOK - .5, HOOK + 18, k * RUN[0] - 17, k * RUN[0] + 17, 0, 60).edges('|Z').fillet(3) for k in (1, -1)]))      # set down, push 10 mm forward
    grid = [cyl((x, y, 0), (0, 0, 1), 2.5, 60) for x in range(-125, 126, 50) for y in (-165, -205, -245, -285)]           # threads M6 in the free bay
    return s.cut(comp(grid + [cyl((-186, k * RUN[0], 0), (0, 0, 1), 4.3, 60) for k in (1, -1)]))


def mesh():
    """Steel mesh in the openings of the base plate, where air and rain leave."""
    out = []
    for x0, x1, y0, y1 in OUTLET:
        out += [bx(x, x + 1.2, y0 + .1, y1 - .1, 25, 26.2) for x in np.arange(x0 + 5, x1 - 3, 6.0)] + [bx(x0 + .1, x1 - .1, y, y + 1.2, 25, 26.2) for y in np.arange(y0 + 5, y1 - 3, 6.0)]
    keep = [bx(x0 + .1, x1 - .1, y0 + .1, y1 - .1, 20, 30).edges('|Z').fillet(8) for x0, x1, y0, y1 in OUTLET]
    return comp([v for q in out for k in keep for v in q.intersect(k).solids().vals()])


@lru_cache
def ring():
    """Sensor plate: carries every camera, radar and antenna, the motion sensor and the lidar."""
    s = flat(RING[0], STEP + WALL + BAND + 1.5, *RING)
    s = s.cut(bx(FAN[0] - 121, FAN[0] + 121, -66, 66, 180, 200).edges('|Z').fillet(24))
    s = s.cut(bx(-300, -159, -112, 112, 180, 200).edges('|Z').fillet(8))                      # cables to the panel
    s = s.cut(tools([bx(*q, 180, 200).edges('|Z').fillet(10) for q in ((-62, 34, 160, 210),)]))              # weight, hand hole
    return s.cut(comp([cyl((k * POST[0], m * POST[1], 180), (0, 0, 1), 4.3, 20) for k in (1, -1) for m in (1, -1)]))


def post(k, m):
    x, y = k * POST[0], m * POST[1]
    s = bx(x - 15, x + 15, y - 15, y + 15, BASE[1], RING[0]).edges('|Z').fillet(2)
    for a, b in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        s = s.cut(bx(x + a * 12 - (1 if a else 0) * 4 - (4 if not a else 0), x + a * 12 + (1 if a else 0) * 4 + (4 if not a else 0), y + b * 12 - (1 if b else 0) * 4 - (4 if not b else 0), y + b * 12 + (1 if b else 0) * 4 + (4 if not b else 0), 0, 300))
    return s.cut(cyl((x, y, 0), (0, 0, 1), 3.4, 300))


def bridge():
    """Bent from 4 mm sheet, stands on the sensor plate. The lidar is screwed on it, the lid touches neither."""
    t, y, z0, z1 = 4.0, 85.0, RING[1], 312.0
    p = [(-68, z0), (-68, z0 + t), (-y, z0 + t), (-y, z1), (y, z1), (y, z0 + t), (68, z0 + t), (68, z0), (y + t, z0), (y + t, z1 - t), (y + t, z1)]
    out = [(-68, z0), (-y - t, z0), (-y - t, z1), (y + t, z1), (y + t, z0), (68, z0), (68, z0 + t), (y, z0 + t), (y, z1 - t), (-y, z1 - t), (-y, z0 + t), (-68, z0 + t)]
    s = poly_yz(out, X0 - 45, X0 + 45)
    s = s.cut(tools([bx(X0 - 26, X0 + 26, k * 80, k * 95, 215, 285).edges('|Y').fillet(10) for k in (1, -1)]))
    return s.cut(comp([cyl((X0 + x, y_, z1 - 9), (0, 0, 1), 2.6, 20) for x, y_ in ring4(40)] + [cyl((X0, 0, z1 - 9), (0, 0, 1), 15, 20)]))


def ring4(r):
    return [(r * math.cos(math.radians(45 + 90 * i)), r * math.sin(math.radians(45 + 90 * i))) for i in range(4)]


def seat():
    """Turned disc with ribs. The lidar is screwed on it from below, the disc on the bridge from above."""
    s = cyl((X0, 0, 312), (0, 0, 1), 47, ZLID - 312)
    for z in (322.5, 328.2, 333.9):
        s = s.union(cyl((X0, 0, z), (0, 0, 1), RSEAT, 3.9 if z < 333 else ZLID - z).edges().fillet(1.0))
    s = s.cut(cyl((X0, 0, 300), (0, 0, 1), 13, 60)).cut(cyl((X0, 0, 300), (0, 0, 1), 32, 22))
    return s.cut(comp([cyl((X0 + x, y, 300), (0, 0, 1), 2.7, 60) for x, y in ring4(43)] + [cyl((X0 + x, y, ZLID - 4), (0, 0, 1), 4.6, 60) for x, y in ring4(43)]))


def cap():
    """In place of the seat when there is no lidar."""
    s = cyl((X0, 0, 312), (0, 0, 1), 47, 12).union(cyl((X0, 0, 322.5), (0, 0, 1), RSEAT, 9).edges('>Z').fillet(6))
    return s.cut(cyl((X0, 0, 300), (0, 0, 1), 40, 24))


def lip():
    """Rubber lip in the lid around the seat."""
    return cyl((X0, 0, LID[2] - 3), (0, 0, 1), RHOLE - .05, 2.4).cut(cyl((X0, 0, 300), (0, 0, 1), 47.4, 50))


# ------------------------------------------------------------------ brackets, bent from 2.5 mm sheet
def camera_bracket(n):
    """The same blank for all eight. The last bend gives the tilt, the foot points in or out."""
    out = n.startswith(('front', 'stereo'))
    t = 2.5
    p = place(bx(-CAMBOX[2] - 1, -8, -17, 17, -17.5 - t, -17.5), n)
    zr = RING[1]
    f, u, _, _ = CAM[n]
    a, b = camera_point(n, -CAMBOX[2] - 1, -17.5), spot(f, u, STEP + WALL)
    l = math.hypot(a[0] - b[0], a[1] - b[1])                   # distance of the bend from the liner
    riser = bx(-l - (0 if out else t), -l + (t if out else 0), -17, 17, zr, a[2] - .5)
    foot = bx(-l, -l + 31, -17, 17, zr, zr + t) if out else bx(-l - 30, -l, -17, 17, zr, zr + t)
    return p.union(turn(riser.union(foot), YAW[f], (b[0], b[1], 0)))


def radar_place(q):
    """Middle of the liner in the corner, how far the front of the radar stands behind it."""
    return spot(q, 0, STEP + WALL), BAND + 9.0


def radar_bracket(n):
    p, d = radar_place(n)
    d += RADAR[2]
    t, z0 = 2.5, RING[1]
    s = bx(-d - t, -d, -36, 36, z0, ZC + 24).cut(tools([bx(-d - 9, -d + 9, m * 14 - 9, m * 14 + 9, ZC - 34, ZC - 12) for m in (0,)]))
    return turn(s.union(bx(-d - 32, -d, -22, 22, z0, z0 + t)), YAW[n], (p[0], p[1], 0))


# ------------------------------------------------------------------ cartridge
def tray():
    """Bent from 3 mm sheet: floor under the box and the panel for all plugs."""
    s = bx(PANEL, 166, -103, 103, *TRAY).union(bx(PANEL, PANEL + 3, -103, 103, TRAY[0], 178).edges('|X and >Z').fillet(6))
    s = s.union(comp([bx(PANEL, 166, k * 103 - (3 if k > 0 else 0), k * 103 + (0 if k > 0 else 3), TRAY[0], TRAY[0] + 18) for k in (1, -1)]))
    s = s.cut(bx(-148, -116, -92, 92, 0, 60).edges('|Z').fillet(6))                    # air from the rear ends of the fins
    s = s.cut(tools([bx(PANEL - 5, PANEL + 9, y - 4.7, y + 4.7, z - 6.2, z + 6.2) for y, z in COAX.values()]))
    return s.cut(tools([cyl((PANEL - 5, y, z), (1, 0, 0), r, 14) for y, z, r in list(ROUND.values()) + list(PORTS.values())]))


COAX = {n: (77.0 - 22 * i, 160.0) for i, n in enumerate(('left', 'stereo_left', 'front_wide', 'rear_wide', 'rear_mid', 'front_tele', 'stereo_right', 'right'))}
ROUND = {n: (y, 130.0, 8.2) for n, y in (('radar_rear_left', 66.0), ('radar_front_left', 44.0), ('lidar', 22.0), ('radar_front_right', -22.0), ('nav', -44.0), ('radar_rear_right', -66.0))}
PORTS = {'network_1': (80.0, 96.0, 13.5), 'network_2': (47.0, 96.0, 13.5), 'usb': (14.0, 96.0, 11.0), 'hdmi': (-20.0, 96.0, 14.5), 'power': (82.0, 56.0, 11.0)}


def hood():
    """Leads the air of the fans down into the fins. It leaves at both ends of the fins."""
    x0, x1, w, z0, z1 = SINK[0], SINK[1], SINK[2], SINK[3] + SINK[4], FAN[2]
    s = bx(x0, x1, -w, w, z0, z1).cut(bx(x0 + 1.5, x1 - 1.5, -w + 1.5, w - 1.5, z0 - 1, z1 - 1.5))
    return s.cut(tools([cyl((FAN[0] + k * FAN[1], 0, z0), (0, 0, 1), 57, 30) for k in (1, -1)]))


# ------------------------------------------------------------------ everything
def build(lidar=True, ctx=True):
    U.REG.clear()
    vol = lambda s: sum(v.Volume() for v in s.vals()) if hasattr(s, 'vals') else s.Volume()
    formed = lambda n, s, c: add(n, 'skin', s, c, made='formed', mass=vol(s) * ABS)
    sheet = lambda n, s, c='alu', g='frame': add(n, g, s, c, made='bent', mass=vol(s) * AL)
    formed('lid', lid(), 'white'); formed('shell', shell(), 'white'); formed('hatch', hatch(), 'white'); formed('head', head(), 'white'); formed('band', band(), 'piano')
    add('grille', 'skin', grille(), 'black', made='printed', mass=.09)
    add('edge_shell', 'skin', edge().cut(DOOR(-1)), 'rubber', mass=.10); add('edge_hatch', 'skin', edge().intersect(DOOR(1)), 'rubber', mass=.02)
    frame(vol, sheet); cartridge(vol, sheet); power(vol, sheet); sensors(lidar, vol, sheet); mount(vol, sheet)
    for n, d, p in cables(lidar):
        add(n, 'cabling', tube(p, d)[0], 'rubber', mass=.05)
    if ctx:
        crossbars()
    return U.REG


def frame(vol, sheet):
    sheet('base_plate', base()); sheet('sensor_plate', ring()); sheet('bridge', bridge())
    add('outlet_mesh', 'frame', mesh(), 'steel', mass=.12)
    for i, (k, m) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        add(f'post_{i}', 'frame', post(k, m), 'alu', mass=vol(post(k, m)) * AL)
    q = [(x, y, under(x, y) - 1.5) for x, y in LIDPOST]
    add('lid_posts', 'frame', comp([hexa((x, y, RING[1]), (0, 0, 1), 13, z - RING[1]) for x, y, z in q]), 'steel', mass=.24)
    add('lid_fasteners', 'mounts', comp([cyl((x, y, z), (0, 0, 1), 11, 7.6).edges('>Z').fillet(1).cut(bx(x - 7, x + 7, y - 1.1, y + 1.1, z + 5.6, z + 9)) for x, y, z in q]), 'silver', mass=.05)
    clips, liner = [], prism(BASE[1] + 2, 58, WALL + .05).cut(prism(BASE[1], 60, WALL + 2.5))
    for f, us in (('front', (-120, 120)), ('left', (-60, 60)), ('right', (-60, 60))):
        for u in us:                    # bonded into the shell, snap on ball studs on the base plate
            p, a = spot(f, u, WALL, 40), YAW[f]
            wall = liner.intersect(turn(bx(-30, 30, -16, 16, 0, 90), a, (p[0], p[1], 0)))
            p = spot(f, u, WALL + 2.5, BASE[1])
            clips += [wall, turn(bx(-13, -.4, -16, 16, BASE[1] + .02, BASE[1] + 2), a, (p[0], p[1], 0)), turn(cyl((-7, 0, BASE[1] + 2), (0, 0, 1), 4, 4).edges('>Z').fillet(1.2), a, (p[0], p[1], 0))]
    add('shell_clips', 'frame', comp(clips), 'alu_dark', mass=.12)


def under(x, y):
    """Height of the inside of the lid."""
    s = comp(frustum(STEP - 2 + WALL, WALL).vals()).intersect(cq.Edge.makeLine(V(x, y, 200), V(x, y, 340)))
    return s.BoundingBox().zmax


def cartridge(vol, sheet):
    sheet('tray', tray(), 'silver', 'box')
    x0, x1, y, z0, z1 = BOX
    b = bx(x0, x1, -y, y, z0, z1).edges('|Z').fillet(12).faces('>Z').edges().fillet(2)
    b = b.cut(bx(x0 + 4, x1 - 4, -y + 4, y - 4, z0 + 4, z1 - FLOOR).edges('|Z').fillet(8))
    b = b.cut(bx(x0 - 5, x1 + 5, -y - 5, y + 5, z0 + 7, z0 + 8).cut(bx(x0 + 1, x1 - 1, -y + 1, y - 1, z0, z1)))         # joint of the lid
    add('case', 'box', b, 'silver', mass=1.02)
    f0, f1, fy, fz, fh = SINK
    pitch = (2 * fy - FINS['t']) / (FINS['n'] - 1)
    hs = bx(f0, f1, -fy, fy, fz, fz + FINS['base']).union(comp([bx(f0, f1, -fy + i * pitch, -fy + i * pitch + FINS['t'], fz + FINS['base'] - .5, fz + fh) for i in range(FINS['n'])]))
    add('heat_sink', 'box', hs, 'alu', mass=10.6 * (f1 - f0) / 1000)
    sheet('hood', hood(), 'silver', 'box')
    for i, k in enumerate((1, -1)):
        fx, z, ft = FAN[0] + k * FAN[1], FAN[2], FAN[3]
        add(f'fan_{i}', 'box', bx(fx - 60, fx + 60, -60, 60, z, z + ft).edges('|Z').fillet(6).cut(cyl((fx, 0, z - 5), (0, 0, 1), 57, 60)), 'black', mass=.25)
        bl = [bx(fx - 9, fx + 9, 0, 55, z + 11, z + 14).rotate((fx, 0, z + 12), (fx, 1, z + 12), -28).rotate((fx, 0, 0), (fx, 0, 1), 360 / 7 * j) for j in range(7)]
        add(f'fan_rotor_{i}', 'box', tools([cyl((fx, 0, z + 2), (0, 0, 1), 22, 20)] + bl), 'grey', mass=0)
        g = [cyl((fx, 0, z + ft + .5), (0, 0, 1), d + 1, 1.8).cut(cyl((fx, 0, z), (0, 0, 1), d - 1, 60)) for d in (14, 25, 36, 47)]
        add(f'fan_guard_{i}', 'box', comp(g + [bx(fx - 59, fx + 59, -1, 1, z + ft, z + ft + .5), bx(fx - 1, fx + 1, -59, -1, z + ft, z + ft + .5), bx(fx - 1, fx + 1, 1, 59, z + ft, z + ft + .5)]), 'steel', mass=.03)
    # inside the box: carrier board 168 x 155 mm on four spacers from the floor, module between board and floor
    c, zb = FAN[0], z1 - FLOOR - PAD - 19.3
    add('carrier', 'boards', bx(c - 84, c + 84, -77.5, 77.5, zb - 1.6, zb), 'pcb', mass=.25)
    add('jetson_module', 'boards', rbx(c - 43.5, c + 43.5, -50, 50, zb + 4, zb + 14.8, 3), 'black', mass=.25)
    add('jetson_plate', 'boards', rbx(c - 43, c + 43, -49.5, 49.5, zb + 14.8, zb + 19.3, 4), 'alu', mass=.15)
    add('module_pad', 'boards', rbx(c - 42.5, c + 42.5, -49, 49, zb + 19.3, z1 - FLOOR, 2), 'gel', mass=.02)
    add('carrier_parts', 'boards', comp([bx(c - 80, c - 58, -69 + 18 * i, -54 + 18 * i, zb, zb + 13) for i in range(4)] + [bx(c - 80, c - 64, 5 + 17 * i, 18 + 17 * i, zb, zb + 7) for i in range(4)] + [bx(c - 40 + 24 * i, c - 24 + 24 * i, 58, 74, zb, zb + 9) for i in range(5)] + [bx(c - 30 + 28 * i, c - 9 + 28 * i, -74, -60, zb, zb + 8) for i in range(4)]), 'black', mass=.08)
    add('camera_board', 'boards', bx(c + 52, c + 82, -48, 48, zb + 9, zb + 10.6).union(comp([bx(c + 56, c + 78, k * 26 - 11, k * 26 + 11, zb + 10.6, zb + 17) for k in (1, -1)])), 'pcb', mass=.05)
    add('camera_board_plug', 'boards', comp([bx(c + 62, c + 70, -25, 25, zb, zb + 9)] + [hexa((c + 67, k * 43, zb), (0, 0, 1), 5, 9) for k in (1, -1)]), 'black', mass=.01)
    add('carrier_posts', 'boards', comp([hexa((c + k * 80.5, m * 74, zb), (0, 0, 1), 5.5, z1 - FLOOR - zb).union(cyl((c + k * 80.5, m * 74, zb - 1.6), (0, 0, -1), 2.8, 2.4)) for k in (1, -1) for m in (1, -1)]), 'steel', mass=.03)
    # panel: couplers, sockets, drive
    xp = PANEL
    add('panel_coax', 'box', comp([bx(xp - 6, xp + 16, y_ - 4.6, y_ + 4.6, z_ - 6.1, z_ + 6.1) for y_, z_ in COAX.values()]), 'blue', mass=.04)
    add('panel_round', 'box', comp([cyl((xp - 4, y_, z_), (1, 0, 0), r - .1, 21).union(cyl((xp - 3, y_, z_), (1, 0, 0), r + 1.4, 2.95)) for y_, z_, r in ROUND.values()]), 'steel', mass=.12)
    add('panel_ports', 'box', comp([cyl((xp - 3.5, y_, z_), (1, 0, 0), r - .1, 24).union(cyl((xp - 4, y_, z_), (1, 0, 0), r + 2.5, 3.95)).cut(rbx(xp - 9, xp + 6, y_ - w, y_ + w, z_ - h, z_ + h, .9, 'X')) for (n, (y_, z_, r)), (w, h) in zip(PORTS.items(), ((6.5, 5.5), (6.5, 5.5), (4.8, 1.9), (8, 3), (5, 5)))]), 'black', mass=.12)
    q = [bx(xp - 28, xp - 6.02, y_ - 5, y_ + 5, z_ - 6.3, z_ + 6.3).edges('|X').fillet(1.5) for y_, z_ in COAX.values()]
    add('plugs_coax', 'cabling', comp(q), 'blue', mass=.05)
    turned = lambda y_, z_, r, dy, dz, l: cyl((xp - 4.02, y_, z_), (-1, 0, 0), r, 19).union(cyl((xp - 16, y_, z_), (0, dy, dz), r - 1, l))
    q = [turned(y_, z_, 7.4, 0, 1, 20.5) for y_, z_, _ in ROUND.values()] + [turned(PORTS['power'][0], PORTS['power'][1], 9, 0, -1, 15), turned(PORTS['network_1'][0], PORTS['network_1'][1], 11, 1, 0, 25)]
    add('plugs_round', 'cabling', comp(q), 'graphite', mass=.18)
    add('plugs_drive', 'cabling', comp([rbx(xp - 16, xp - 4.02, 14 - 5.5, 14 + 5.5, 96 - 3.6, 96 + 3.6, 1.5, 'X'), rbx(xp - 13.5, xp - 5.5, 32.02, 41, 53, 63, 1.5, 'Y')]), 'black', mass=.01)
    add('data_drive', 'box', rbx(xp - 16, xp - 3.05, -78, 32, 42, 74, 5, 'X').edges('<X').fillet(1.2), 'alu_dark', mass=.12)
    add('drive_holder', 'box', comp([bx(xp - 18, xp, y_ - 5, y_ + 5, z_, z_ + 2) for y_ in (-60, 14) for z_ in (39.8, 74.2)] + [bx(xp - 18.2, xp - 16.2, y_ - 5, y_ + 5, 41.8, 46) for y_ in (-60, 14)]), 'black', mass=.03)
    add('entry', 'box', rbx(x0 - 12, x0 - .02, -70, 70, 44, 86, 5, 'X').edges('<X').fillet(2), 'black', mass=.09)
    pig = []
    for i, (y_, z_) in enumerate(list(COAX.values()) + [q[:2] for q in ROUND.values()] + [q[:2] for q in PORTS.values()]):
        back = xp + (16.8 if i < 8 else 17.8 if i < 14 else 21.3)
        pig.append(tube([(back, y_, z_), (back + 5, y_, z_ - 1), (-129, y_ * .9, (z_ + 70) / 2 + 6), (-129.5, y_ * .74, 66 + 9 * ((i % 3) - 1)), (x0 - 12.8, y_ * .74, 65 + 9 * ((i % 3) - 1))], 4.0)[0])
    pig += [tube([(FAN[0] + k * FAN[1] - 60.6, -54 - 4 * i, 160), (FAN[0] + k * FAN[1] - 66 - 0 * i, -54 - 4 * i, 160)] if k > 0 else [(-96.5, -54, 160), (-108, -54, 158), (-126, -54, 146), (-129.5, -52, 84), (x0 - 12.8, -52, 80)], 3.0)[0] for i, k in enumerate((-1,))]
    add('panel_wires', 'box', comp([v for q in pig for v in q.Solids()]), 'rubber', mass=.25)


def power(vol, sheet):
    x0, x1, y0, y1, z0, z1 = PBOX
    b = bx(x0, x1, y0, y1, z0, z1).edges('|Z').fillet(10).edges('>Z').fillet(2.5)
    b = b.cut(bx(x0 + 3.5, x1 - 3.5, y0 + 3.5, y1 - 3.5, z0 + 3.5, z1 - 3.5).edges('|Z').fillet(6)).cut(bx(x0 - 5, x1 + 5, y0 - 5, y1 + 5, z1 - 14, z1 - 13).cut(bx(x0 + 1, x1 - 1, y0 + 1, y1 - 1, 0, 200)))
    b = b.cut(tools([cyl((x, y, z0 - 5), (0, 0, 1), r, 20) for x, y, r in CARPLUG]))
    add('power_case', 'power', b, 'silver', mass=.85)
    add('converter', 'power', rbx(x0 + 12, x0 + 86, y0 + 10, y0 + 60, z0 + 3.6, z0 + 35.6, 3), 'alu_dark', mass=.4)
    add('power_board', 'power', bx(x0 + 5, x1 - 5, y0 + 12, y0 + 102, z0 + 46, z0 + 47.6), 'pcb', mass=.12)
    add('power_board_posts', 'power', comp([hexa((x, y0 + y, z0 + 3.5), (0, 0, 1), 5.5, 42.5) for x in (x0 + 8.6, x1 - 8.6) for y in (16, 98)]), 'steel', mass=.04)
    add('power_parts', 'power', comp([rbx(x0 + 14 + 24 * i, x0 + 32 + 24 * i, y0 + 20, y0 + 38, z0 + 47.6, z0 + 62, 2) for i in range(6)] + [rbx(x0 + 14 + 30 * i, x0 + 37 + 30 * i, y0 + 60, y0 + 90, z0 + 47.6, z0 + 68, 2) for i in range(5)]), 'black', mass=.2)
    add('power_glands', 'power', comp([hexa((x, y, z), (s, 0, 0), 18, 7).union(cyl((x + s * 6.9, y, z), (s, 0, 0), 7.5, 9)) for x, y, z, s in ((x0, y0 + 16, z0 + 18, -1), (x0, y0 + 40, z0 + 18, -1))]), 'black', mass=.08)
    add('car_sockets', 'mounts', comp([cyl((x, y, 9), (0, 0, 1), r - .1, 37).union(cyl((x, y, 24.5), (0, 0, 1), r + 3, 3.45)).cut(cyl((x, y, 8), (0, 0, 1), r - 3, 8)) for x, y, r in CARPLUG]), 'steel', mass=.12)
    s = bx(-168, -165.5, 152, 200, 28, 128).union(bx(-165.5, -146, 152, 200, 28, 30.5))
    sheet('switch_plate', s.cut(cyl((-180, 170, 104), (1, 0, 0), 11, 30)), 'silver', 'power')
    k = cyl((-172, 170, 104), (1, 0, 0), 15, 3.9).union(cyl((-168.1, 170, 104), (1, 0, 0), 10.8, 24)).union(rbx(-186, -172, 165.5, 174.5, 90, 118, 3, 'X'))
    add('main_switch', 'power', k, 'red', mass=.06)
    add('fuses', 'power', rbx(-180, -168.05, 155, 186, 60, 86, 3, 'X'), 'window', mass=.05)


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
    """Every sensor cable, from the sensor over its lane on the plate to its place on the panel: name, diameter, points."""
    zl = RING[1] + 4.0
    order = {'rear_wide': 0, 'lidar': 1, 'front_wide': 2, 'stereo_left': 3, 'radar_front_left': 4, 'left': 5, 'radar_rear_left': 6, 'rear_mid': 0, 'front_tele': 1, 'stereo_right': 2, 'radar_front_right': 3, 'right': 4, 'nav': 5, 'radar_rear_right': 6}         # from the inside to the outside, so that none crosses another
    out = []
    for n, k in order.items():
        if n == 'lidar' and not lidar:
            continue
        yp, zp = (COAX[n] if n in COAX else ROUND[n][:2])
        m, y = (1 if yp > 0 else -1), LANE(k)
        lane = lambda *xs: [(x, m * y, zl) for x in xs]
        if n in CAM:
            a, b = camera_point(n, -57), camera_point(n, -69)
            s = [a, b]
            if n in ('left', 'right'):
                s += [(b[0] - 5, m * 165, 233), (b[0] - 18, m * 143, 226), (-46, m * 134, 200)] + lane(-62, -128)
            elif n.startswith('stereo'):
                s += [(92, m * 134, 222), (74, m * 124, 201)] + lane(58, -128)
            elif n.startswith('front'):
                s += [(96, m * 58, 236), (80, m * 82, 216), (66, m * 102, 199)] + lane(50, -128)
            else:
                s += [(-112, m * 58, 238), (-106, m * 76, 219), (-112, m * 92, 201)] + lane(-128)
        elif n.startswith('radar'):
            p, d = radar_place(n[6:]); d += RADAR[2] + 2.5
            c, h = (1 if 'front' in n else -1), .7071
            g = lambda e, z: (p[0] - c * h * (d + e), p[1] - m * h * (d + e), z)
            s = [g(-2.6, ZC - 21), g(8, ZC - 22), g(24, 206)]
            s += ([(56, m * 142, 199)] + lane(40, -128)) if c > 0 else ([(-112, m * 150, 200)] + lane(-128))
        elif n == 'lidar':
            s = [(X0, 0, ZLID), (X0, 0, 304), (X0 - 18, 14, 298), (-66, 58, 280), (-72, 92, 224)] + [(-78, y, 199)] + lane(-90, -128)
        else:
            s = [(-60, -172, 203), (-72, -170, 203), (-90, -140, 198)] + lane(-106, -128)
        # over the rear edge of the plate, down to the panel
        yq = 65 + 5.9 * k + (1.5 if k == 6 else 0)
        s += [(-150, m * (yq + 8), zl)]
        if n in COAX:
            s += [(-164, m * yq, zl + 3), (-177, m * (.8 * yq + .2 * abs(yp)), zl + 1), (-185.5, m * (.4 * yq + .6 * abs(yp)), 184), (-190, yp, 173), (-190, yp, zp + 1), (PANEL - 28, yp, zp)]
        else:
            s += [(-161.5, m * (yq + 1), zl - 1), (-167, m * (.7 * yq + .3 * abs(yp)), 188), (-169, yp, 177), (PANEL - 16, yp, zp + 21)]
        out.append((f'cable_{n}', 5.0 if n not in COAX else 4.0, s))
    g, h, y = PORTS['power'], PORTS['network_1'], PBOX[2]
    out.append(('cable_power', 8.0, [(PANEL - 16, g[0], g[1] - 15), (PANEL - 17, g[0] + 4, 36), (-172, 106, 35), (-174, 128, 36), (-171, 144, 39), (-156, 147, 43), (-146, 156, 46), (PBOX[0] - 24, y + 16, 46), (PBOX[0] - 16, y + 16, 46)]))
    out.append(('cable_network', 6.0, [(PANEL - 16, h[0] + 25, h[1]), (-171, 116, 94), (-172, 130, 80), (-172, 143.5, 62), (-160, 146, 55), (-151, 160, 50), (-144, 180, 47), (PBOX[0] - 24, y + 40, 46), (PBOX[0] - 16, y + 40, 46)]))
    out.append(('cable_drive', 3.6, [(PANEL - 9.5, 41, 58), (PANEL - 9.5, 47, 58), (PANEL - 15, 48, 66), (PANEL - 25, 30, 79), (PANEL - 27, 16, 90), (PANEL - 23, 14, 96), (PANEL - 16, 14, 96)]))
    a, b, z = (X0 + 49, 250.0), (X0 - 49, -250.0), RING[1]
    out.append(('cable_antenna_left', 3.0, [(a[0] - 6, a[1] - 15.5, z + 43), (a[0] - 12, 222, z + 30), (10, 214.6, z + 6), (0, 214.6, z + 2.2), (-58, 214.6, z + 2.2), (-76, 166, z + 2.4), (-94, 148, z + 6), (-103, 137, z + 10.4), (-103, 92, z + 10.4), (-103, 82, z + 2.4),
                                            (-103, -82, z + 2.4), (-103, -92, z + 10.4), (-103, -132, z + 10.4), (-92, -152, z + 20), (-74, -158, z + 22), (-61, -158, z + 22)]))
    out.append(('cable_antenna_right', 3.0, [(b[0] + 6, b[1] + 15.5, z + 43), (b[0] + 14, -230, z + 32), (b[0] + 18, -226, z + 20), (b[0] + 18, -220, z + 18)]))
    return out


def sensors(lidar, vol, sheet):
    for n, (_, _, _, pic) in CAM.items():
        add(f'camera_{n}', 'sensors', place(bx(-CAMBOX[2] - 1, -8, -17.5, 17.5, -17.5, 17.5).edges('|X').fillet(4).union(cyl((-10, 0, 0), (1, 0, 0), 14.4, 11.4)), n), 'black', mass=.09)
        add(f'camera_{n}_ring', 'sensors', place(cyl((-7.9, 0, 0), (1, 0, 0), 17.4, 13.4).faces('>X').edges().fillet(1.2).cut(cyl((-9, 0, 0), (1, 0, 0), 14.6, 30)), n), 'graphite', mass=.006)
        k, rad = (11, 24) if pic[0] > 100 else (8.5, 30)
        g = rad - math.sqrt(rad * rad - k * k)                  # height of the dome
        add(f'camera_{n}_lens', 'sensors', place(cq.Workplane('XY').moveTo(1.45, 0).lineTo(1.45, k).lineTo(4.6 - g, k).radiusArc((4.6, 0), rad).close().revolve(360, (0, 0, 0), (1, 0, 0)), n), 'glass', mass=.004)
        add(f'camera_{n}_barrel', 'sensors', place(cyl((1.45, 0, 0), (1, 0, 0), 14.5, 1.0).cut(cyl((0, 0, 0), (1, 0, 0), k + .2, 9)), n), 'black', mass=0)
        add(f'camera_{n}_plug', 'sensors', place(bx(-57, -CAMBOX[2] - 1.02, -5, 5, -6, 6).edges('|X').fillet(1), n), 'blue', mass=.006)
        sheet(f'camera_{n}_bracket', camera_bracket(n), 'alu')
    for n, q in RADARS.items():
        p, d = radar_place(n)
        w, h, t = RADAR
        add(f'radar_{n}', 'sensors', turn(bx(-d - t, -d, -w / 2, w / 2, -h / 2, h / 2).edges('|X').fillet(5), q, p), 'grey', mass=.15)
        sheet(f'radar_{n}_bracket', radar_bracket(n), 'alu')
    # position: two antennas far apart, receiver and motion sensor on the same plate as the cameras
    for n, k in (('left', 1), ('right', -1)):
        x, y = X0 + k * 49, k * 250.0
        add(f'antenna_{n}_post', 'frame', hexa((x, y, RING[1]), (0, 0, 1), 13, 42).union(cyl((x, y, RING[1] + 42), (0, 0, 1), 17, 3)), 'alu', mass=.05)
        add(f'antenna_{n}', 'sensors', cyl((x, y, RING[1] + 45), (0, 0, 1), 14, 48).edges('>Z').fillet(6), 'black', mass=.04)
    add('nav_box', 'sensors', rbx(-60, 40, -219, -151, RING[1], RING[1] + 34, 5).edges('>Z').fillet(2), 'silver', mass=.25)
    if lidar:
        add('lidar_seat', 'frame', seat(), 'white', made='turned', mass=vol(seat()) * AL)
        add('seat_screws', 'frame', comp([cyl((X0 + x, y, ZLID - 4), (0, 0, 1), 4.3, 3.4).cut(hexa((X0 + x, y, ZLID - 2.4), (0, 0, 1), 3, 3)) for x, y in ring4(43)]), 'steel', mass=.02)
        z, a = ZLID, LIDAR[0] / 2
        add('lidar_base', 'sensors', cyl((X0, 0, z), (0, 0, 1), a, 17).faces('<Z').edges().chamfer(.8), 'satin', mass=.12)
        add('lidar_window', 'sensors', cyl((X0, 0, z + 17), (0, 0, 1), a - .8, 43), 'lidar_window', mass=.12)
        add('lidar_cap', 'sensors', cyl((X0, 0, z + 60), (0, 0, 1), a - .4, 10).faces('>Z').edges().fillet(4), 'satin', mass=.1)
    else:
        add('seat_cap', 'skin', cap(), 'white', made='turned', mass=vol(cap()) * ABS)
    add('lid_lip', 'skin', lip(), 'rubber', mass=.01)


def mount(vol, sheet):
    y0, l, z0, z1 = RUN
    for i, k in enumerate((1, -1)):
        y = k * y0
        s = bx(-l, l, y - 20, y + 20, z0, z1).edges('|X').fillet(1.5)
        for m in (-10, 10):
            for a, b in ((z1 - 6, z1 + 1), (z0 - 1, z0 + 6)):
                s = s.cut(bx(-500, 500, y + m - 3, y + m + 3, a, b))
        s = s.cut(bx(-500, 500, y - 21, y - 14, 11, 17)).cut(bx(-500, 500, y + 14, y + 21, 11, 17))
        add(f'runner_{i}', 'mounts', s, 'alu', mass=vol(s) * AL)
    add('runner_pads', 'mounts', comp([bx(k * BAR - 34, k * BAR + 30, m * y0 - 20, m * y0 + 20, .02, z0) for k in (1, -1) for m in (1, -1)]), 'rubber', mass=.04)
    c = []
    for k in (1, -1):
        for m in (1, -1):
            for e in (1, -1):
                x, y = k * BAR - 2, m * y0 + e * 20
                a = bx(x - 12, x + 12, y, y + e * 4, .5, 22).union(bx(x - 12, x + 12, y, y + e * 28, .5, 4.5))
                c += [a, hexa((x, y + e * 17, 4.5), (0, 0, 1), 13, 7), cyl((x, y + e * 4, 14), (0, e, 0), 5, 4)]
    add('clamps', 'mounts', comp(c), 'steel', mass=.45)
    add('front_hooks', 'mounts', comp([bx(HOOK, HOOK + 7, k * y0 - 16, k * y0 + 16, z1, z1 + 4.3).union(bx(HOOK - 9, HOOK + 7, k * y0 - 16, k * y0 + 16, z1 + 4.3, z1 + 7.3)) for k in (1, -1)]), 'steel', mass=.12)
    add('rear_knobs', 'mounts', comp([cyl((-186, k * y0, BASE[1]), (0, 0, 1), 13, 14).edges('>Z').fillet(3).cut(comp([cyl((-186 + 15 * math.cos(math.radians(60 * i)), k * y0 + 15 * math.sin(math.radians(60 * i)), 20), (0, 0, 1), 4, 40) for i in range(6)])) for k in (1, -1)]), 'black', mass=.08)
    y, z = LOCK
    x = spot('rear', y, 0, z)[0]
    add('locks', 'mounts', comp([cyl((x - .8, k * y, z), (1, 0, 0), 9.5, 24).faces('<X').edges().fillet(.5).cut(bx(x - 5, x + 1.2, k * y - .8, k * y + .8, z - 4, z + 4)).union(bx(x + 21, x + 23, min(k * (y - 7), k * (y + 34)), max(k * (y - 7), k * (y + 34)), z - 7, z + 7)) for k in (1, -1)]), 'steel', mass=.1)
    zt = 104
    t = cq.Workplane('YZ').text('VisionSense', 30, 40, font='Arial', kind='bold', halign='center', valign='center')
    film = prism(BODY[0] + 60, BODY[1] - 40, -.2).cut(prism(BODY[0] + 50, BODY[1] - 30, .35))
    for n, k in (('left', 1), ('right', -1)):
        w = turn(t.translate((-20, 0, 0)), 90 * k, (sum(line(zt)[:2]) / 2, k * line(zt)[2], zt))
        add(f'wordmark_{n}', 'skin', w.intersect(film.intersect(bx(-200, 200, min(250 * k, 400 * k), max(250 * k, 400 * k), 0, 200))), 'mark', mass=0)


def crossbars():
    for i, x in enumerate((BAR, -BAR)):
        pr = [(x - 2 + 38 * math.cos(a), -13 + 13 * math.copysign(abs(math.sin(a)) ** .75, math.sin(a)) - 1.25 * (math.cos(a) + 1)) for a in np.linspace(0, 2 * np.pi, 61)[:-1]]
        q = cq.Workplane('XZ').workplane(offset=-650).polyline(pr).close().extrude(1300)
        add(f'crossbar_{i}', 'crossbars', q.cut(bx(x - 9, x + 5, -700, 700, -6, 5)), 'black', mass=0)


def cut(ps, room):
    """The parts inside a box, cut at its walls. For pictures."""
    import copy
    a, out = room.BoundingBox(), []
    outside = lambda b: b.ymax < a.ymin + .01 or b.zmin > a.zmax - .01
    inside = lambda b: b.ymin > a.ymin - .01 and b.zmax < a.zmax + .01
    for p in ps:
        v = []
        for s in comp(p.shape.vals() if hasattr(p.shape, 'vals') else [p.shape]).Solids():
            b = s.BoundingBox()
            v += [] if outside(b) else [s] if inside(b) else s.intersect(room).Solids()
        if v:
            q = copy.copy(p)
            q.shape = comp(v)
            out.append(q)
    return out


def unit_parts(ps):
    return [p for p in ps if p.group != 'crossbars']


OWN = [('lid', lid), ('shell', shell), ('hatch', hatch), ('head', head), ('band', band), ('base-plate', base), ('sensor-plate', ring), ('bridge', bridge), ('lidar-seat', seat), ('seat-cap', cap), ('tray', tray), ('hood', hood), ('camera-bracket', lambda: camera_bracket('left')), ('radar-bracket', lambda: radar_bracket('front_left')), ('grille', grille)]


if __name__ == '__main__':
    ps = build(lidar='--cap' not in sys.argv)
    import export as X
    if '--step' in sys.argv:
        (HERE / 'step').mkdir(exist_ok=True)
        for n, f in OWN:
            s = f()
            v = s.vals() if hasattr(s, 'vals') else [s]
            X.write_step(v[0] if len(v) == 1 else comp(v), HERE / 'step' / f'{n}.step', n)
    if '--half' in sys.argv:
        ps = cut(ps, bx(-900, 900, 0, 900, -100, 600).val())
    if '--plan' in sys.argv:
        ps = cut(ps, bx(-900, 900, -900, 900, -100, 92).val())
    for a in sys.argv[1:]:
        if a.endswith('.glb'):
            X.write_glb(ps, a, .12, .18)
