"""Roof unit, revision F, with everything inside. The outside comes from outside.py.

    python unit.py OUT.glb [--cap] [--half]     model for the pictures, --cap: cap in place of the lidar, --half: left half, --open: boxes cut open
    python unit.py --step              STEP files of our own parts in step/
    python checks.py                   all checks

From below: rails on the crossbars, base plate, bought die-cast box with the computer, bought heat sink on the box, cover
sheet, dome. The cameras and radars stand on brackets on the base plate, the skin only covers them. Air runs through the
fins from front to rear and leaves through the two fans. x forward, y left, z up, millimetres, origin on top of the crossbars.
"""
import math
import os
import pickle
import sys
from functools import lru_cache

import outside as O
from outside import *

HERE = Path(__file__).resolve().parent  # after the import, which brings a HERE of its own
AL, STEEL, PLASTIC = 2.70e-6, 7.85e-6, 1.07e-6          # kg/mm3
ZB = (Z0, Z0 + 5.0)                     # base plate
REAR = dict(x=-168.0, high=88.0, low=70.0)          # holes for cables in the sides of the air guide
SKIN = 4.0                              # wall of the skin
FLANGE = (117.5, 24.0)                  # inner rim of the skin that carries the dome: underside, reach from the outside
BOX = (-115.0, 160.0, 87.5, ZB[1], ZB[1] + 67.0)        # bought box 275 x 175 x 67 mm, lid below, floor above against the heat sink
FLOOR, PAD_T = 4.0, 1.0                 # floor of the box, gel pad. ASSUMED: the maker's drawing has to confirm the 4 mm
LEAVE = 2.5                             # foam strip between box and base plate
SINK = (-105.0, 145.0, 150.0, BOX[4], 40.0)             # bought profile 300 x 40 mm, 250 mm long
FINS = dict(base=10.0, t=4.0, n=26)     # number of fins ASSUMED, thickness from the weight of the profile
DECK = [(-95.0, 140.0), (-95.0, -140.0), (131.0, 122.0), (131.0, -122.0)]       # posts between base plate and heat sink
POWER = (-62.0, 91.0, -179.0, -96.0, ZB[1], ZB[1] + 50.0)               # bought box 153 x 83 x 50 mm
CONVERTER = (-81.0, 21.0, 95.0, 175.0, ZB[1], ZB[1] + 40.0)          # bought, 12 to 24 V, 15 A, 100 x 80 x 39 mm
NAV = (30.0, 122.0, 98.0, 162.0, ZB[1], ZB[1] + 34.0)   # receiver and motion sensor
ANTENNA = (195.0, 27.5, 59.0, 93.0)     # y, diameter, height, underside
FAN_AT = [(-192.5, y, FAN_Z) for y in (40.3, -40.3)]
CAMBOX = (35.0, 36.8)                   # section and length of a camera
RADAR = (76.0, 50.0, 22.0)              # room for the radar. ASSUMED, the maker gives no size
RADAR_GAP = 7.0                         # behind the skin
RADAR_OFF = 10.0                        # out of the middle of the cover, away from the camera beside it
TABS = [(200.0, 60.0), (200.0, -60.0), (0.0, 240.0), (0.0, -240.0), (118.0, 240.0), (118.0, -240.0), (-118.0, 240.0), (-118.0, -240.0), (-200.0, 100.0), (-200.0, -100.0)]
SIDES = ('C2', 'C3', 'C6', 'C7')
NAMES = dict(C0='front_left', C1='front_right', C2='left_front', C3='right_front', C6='left_rear', C7='right_rear', C4='rear')
CORNERS = dict(R1='front_left', R2='front_right', R3='rear_left', R4='rear_right')

vol = lambda s: sum(v.Volume() for v in s.vals()) if hasattr(s, 'vals') else s.Volume()


def one(*v):
    """Union in a row."""
    r = v[0]
    for q in v[1:]:
        r = r.union(q)
    return r


# ------------------------------------------------------------------ skin
def panel(q, x0, x1, grow):
    """Block in the shape of a radar cover or of the service hatch, x from the outer surface."""
    w, h = max(P.SENS[q]['size'][:2]) / 2 + grow, min(P.SENS[q]['size'][:2]) / 2 + grow
    return wp(at(bx(x0, x1, -w, w, -h, h).edges('|X').fillet(7 + min(grow, 2)), q))


@lru_cache
def skin():
    """One ring of 4 mm plastic with a rim for the dome. Lifts off upwards, all sensors stay on the base plate."""
    s = octagon(0, Z0, ZR).faces('<Z').edges().chamfer(1.5).cut(octagon(SKIN, Z0 - 1, FLANGE[0])).cut(octagon(FLANGE[1], Z0, ZR + 1))
    for q in CAM:
        s = s.cut(window(q, -8, 12, -2.2, 4)).cut(window(q, GLASS[0] - .1, 12, 0, 5)).cut(window(q, GLASS[1], 12, .5, 5.5))
    for q in RAD:
        s = s.cut(panel(q, -2.4, 9, .5)).cut(panel(q, -9, 9, -5))
    s = s.cut(bx(-A - 5, -A + SKIN + .1, -BAY, BAY, 32, 119)).cut(cyl((-A - 1, *CONN[1:]), (1, 0, 0), 19.5, 12)).cut(cyl((-A - 1, *O.NETWORK[1:]), (1, 0, 0), 7.9, 12))
    for x in (-34.0, 0.0, 34.0):                         # vents of the room beside the computer
        s = s.cut(comp([bx(x - 8, x + 8, sy * (B - 6), sy * (B + 1), 90.5, 95).edges('|Y').fillet(2.2) for sy in (1, -1)]))
    for x, y in TABS:
        w = 6.4
        t = bx(x - w, x + w, y - w, y + w, ZB[1] + .05, ZB[1] + 7)
        s = s.union(t.cut(cyl((x, y, 0), (0, 0, 1), 2.1, 80)))
    for sx in (1, -1):                                   # tongues of the base plate
        s = s.cut(comp([bx(sx * (A - 8), sx * (A + 1), sy * 150 - 19, sy * 150 + 19, Z0 - 1, ZB[1] + .3) for sy in (1, -1)]))
    return s


# ------------------------------------------------------------------ base plate, posts, air
def opening(z0, z1, d=LEAVE):
    """Room for the computer box in the base plate, d around it."""
    return bx(BOX[0] - d, BOX[1] + d, -BOX[2] - d, BOX[2] + d, z0, z1).edges('|Z').fillet(12 + d)


def strip():
    """Foam strip that closes the gap between box and base plate."""
    return opening(ZB[0] + 1, ZB[1] + 5).cut(opening(0, 60, 0))


@lru_cache
def base():
    """5 mm aluminium sheet, cut with a laser. The lid of the computer box looks through it and opens from below."""
    s = octagon(SKIN + .5, *ZB)
    s = s.union(comp([bx(sx * 200, sx * 229, sy * 150 - 18, sy * 150 + 18, *ZB).edges('|Z').fillet(3) for sx in (1, -1) for sy in (1, -1)]))
    s = s.cut(opening(0, 60))
    s = s.cut(comp([cyl((x, y, 0), (0, 0, 1), 4.2, 60) for x, y in DECK] + [cyl((x, y, 0), (0, 0, 1), 2.7, 60) for x, y in TABS]))
    s = s.cut(comp([cyl((x, sy * 150, 0), (0, 0, 1), 4.3, 60) for x in (60, -60) for sy in (1, -1)]))
    return s.cut(drains())


def drains():
    return comp([bx(x - 12, x + 12, sy * 112 - 3, sy * 112 + 3, 0, 60).edges('|Z').fillet(2.9) for x in (-150, 150) for sy in (1, -1)] + [bx(-154, -136, y - 3, y + 3, 0, 60).edges('|Z').fillet(2.9) for y in (-40, 0, 40)])


def corners():
    """Front corners cut off heat sink and cover, room for the cables of the front cameras."""
    return comp([poly([(119, sy * 153), (147, sy * 126), (170, sy * 126), (170, sy * 153)], 90, 160) for sy in (1, -1)])


@lru_cache
def heatsink():
    """Bought profile, sawn to length. Pockets for the four lidar posts."""
    x0, x1, w, z, h = SINK
    pitch = (2 * w - FINS['t']) / (FINS['n'] - 1)
    s = bx(x0, x1, -w, w, z, z + FINS['base']).union(comp([bx(x0, x1, -w + i * pitch, -w + i * pitch + FINS['t'], z + FINS['base'] - .5, z + h) for i in range(FINS['n'])]))
    return s.cut(comp([cyl((*p, z + FINS['base']), (0, 0, 1), POST_D / 2 + 1.5, 60) for p in POSTS])).cut(corners())


@lru_cache
def cover():
    """1 mm sheet over the fins, bent down at both sides."""
    x0, x1, w, z = SINK[0], SINK[1] + 1, SINK[2] + .3, SINK[3] + SINK[4]
    s = bx(x0, x1, -w - 1, w + 1, z + .1, z + 1.1).union(comp([bx(x0, x1, sy * w, sy * (w + 1), z - 24, z + 1) for sy in (1, -1)]))
    return s.cut(corners()).cut(comp([cyl((*p, z - 2), (0, 0, 1), POST_D / 2 + .4, 6) for p in POSTS]))


def _hopper(d):
    """Way of the air from the fins down to the fans, d inside the outer surface."""
    x0, x1 = -178.0 - (1 if d else 0), -107.0 + (1 if d else 0)
    y0, y1, top0, top1 = 84.0 - d, 152.5 - d, 119.0 - d, 141.5 - d
    face = lambda x, y, z0, z1: cq.Wire.makePolygon([cq.Vector(x, -y, z0), cq.Vector(x, y, z0), cq.Vector(x, y, z1), cq.Vector(x, -y, z1)], close=True)
    up = wp(cq.Solid.makeLoft([face(x0, y0, 97 + d, top0), face(x1, y1, 97 + d, top1)], True))
    return up.union(wp(cq.Solid.makeLoft([face(x0, y0, ZB[1] - (1 if d else 0), 104), face(x1, 122 - d, ZB[1] - (1 if d else 0), 104)], True)))


SPLIT = 97.0                            # the upper part of the air guide comes off, so that the computer goes past it


@lru_cache
def hopper(top=False):
    """Air guide, printed in two parts. Closed cell foam fills the gap beside the box, the cables run through slits in it."""
    s = _hopper(0).cut(_hopper(2.0))
    if top:
        return s.intersect(bx(-300, 0, -300, 300, SPLIT, 300))
    floor = bx(-178, -118, -130, 130, ZB[1], ZB[1] + 2).intersect(_hopper(0)).cut(bx(-180, -159.5, -58.5, 58.5, 0, 60)).cut(drains())
    s = s.intersect(bx(-300, 0, -300, 300, 0, SPLIT)).union(floor)
    return s.cut(comp([cyl((REAR['x'], sy * 60, REAR[k]), (0, sy, 0), 7, 90) for k in ('high', 'low') for sy in (1, -1)]))


def foam():
    """Two blocks between the box and the air guide."""
    s = comp([bx(-113, -99, sy * BOX[2], sy * 135, ZB[1], SPLIT + 1) for sy in (1, -1)])
    return wp(s).intersect(_hopper(2.0).union(bx(-107, -99, -118, 118, 0, 200))).cut(opening(0, ZB[1] + 6)).cut(bx(BOX[0], BOX[1], -BOX[2], BOX[2], 0, 200))


def shroud():
    """2 mm sheet with the two fans."""
    s = bx(-180, -178, -83.5, 83.5, ZB[1], 118.8).union(bx(-178, -160, -58, 58, ZB[1], ZB[1] + 2))
    return s.cut(comp([cyl((-190, y, z), (1, 0, 0), 38.5, 20) for _, y, z in FAN_AT] + [cyl((-190, sy * 8, 43), (1, 0, 0), 2.6, 20) for sy in (1, -1)]))


# ------------------------------------------------------------------ sensors
def camera_frame(q):
    s = P.SENS[q]
    p = np.array(s['pos'], float)
    if 'turn' in s:
        p[1] -= math.copysign(SIDE['lens'], p[1])
    return p, P.rot((0, s['rpy'][1], s.get('turn', s['rpy'][2])))


def on_camera(s, q):
    return wp(put(s, *camera_frame(q)))


def camera_point(q, x, z=0.0):
    p, R = camera_frame(q)
    return tuple(p + R @ np.array([x, 0, z]))


def upright(s, q):
    """From a frame with the direction of the camera, but level and with the height of the kit."""
    p, _ = camera_frame(q)
    return wp(put(s, (p[0], p[1], 0), P.rot((0, 0, P.SENS[q].get('turn', P.SENS[q]['rpy'][2])))))


def camera_bracket(q):
    """Bent from 2.5 mm sheet, the same blank for all seven. The upper bend gives the 3 degrees."""
    t, l, h = 2.5, CAMBOX[1] + 1, CAMBOX[0] / 2
    top = on_camera(bx(-l, -9, -17, 17, -h - t, -h), q)
    z = CAM_Z - h - l * math.tan(math.radians(-TILT['camera']))
    riser = bx(-l - t, -l, -17, 17, ZB[1], CAM_Z - h - .2 + l * math.sin(math.radians(-TILT['camera'])))
    return top.union(upright(riser.union(bx(-l - t, -l + 26, -17, 17, ZB[1], ZB[1] + t)), q))


def lidar_plate():
    return O.lidar_seat().cut(comp([cyl((*p, T.RINGS[0] - 1), (0, 0, 1), POST_D / 2 + .75, T.ZP - T.RINGS[0] + 1) for p in POSTS]))


def radar_frame(q):
    s = P.SENS[q]
    a = math.radians(s['rpy'][2])
    d = SKIN + RADAR_GAP
    e = [math.copysign(RADAR_OFF * math.sqrt(.5), v) for v in s['pos'][:2]]
    return (s['pos'][0] - d * math.cos(a) - e[0], s['pos'][1] - d * math.sin(a) + e[1], s['pos'][2]), s['rpy'][2]


def on_radar(s, q, tilt=True):
    p, y = radar_frame(q)
    return wp(put(s, p, P.rot((0, TILT['radar'] if tilt else 0, y))))


def radar_holder(q):
    d = RADAR[2]
    return radar_bracket(q).cut(on_radar(bx(-d - 9, -d + 1, -8, 8, 6, 22), q))


def radar_bracket(q):
    w, h, d = RADAR
    t = 2.5
    plate = on_radar(bx(-d - t, -d, -36, 36, -28, h / 2), q)
    p, y = radar_frame(q)
    low = wp(put(bx(-d - t, -d + 24, -22, 22, ZB[1], ZB[1] + t).union(bx(-d - t, -d, -22, 22, ZB[1], p[2] - 26)), (p[0], p[1], 0), P.rot((0, 0, y))))
    return plate.union(low)


# ------------------------------------------------------------------ cables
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


ENTRY = dict(x=-127.0, y=70.0, z=(44.0, 86.0))          # sealed cable entry in the rear wall of the computer box


def entry(sy, k, row):
    return (ENTRY['x'], sy * (9.0 + 9.0 * k), (74.0, 55.0)[row])


def lane(sy, k, row):
    """Place in the bundle below the heat sink: the innermost cable joins first."""
    return sy * (94.5 + 6.0 * k), (91.0, 82.5)[row]


def turn(sy, k, row):
    """End of a bundle: through the foam, then back to the entry of the box. The innermost cable makes the shortest way."""
    y, z = lane(sy, k, row)
    e, d = (74.0, 55.0)[row], (z - (74.0, 55.0)[row]) / 3
    ye, x = 63.0 - 9 * k, -139.0 - 6 * k
    return [(-96, y, z), (-114, y, z - 1), (-128 - 2 * k, sy * (89 + 4.5 * k), z - d), (x, sy * (78 + 3.3 * k), e + d), (x, sy * (ye + 5), e + 1), (x + 6, sy * ye, e), (ENTRY['x'], sy * ye, e)]


def cables(lidar=True):
    """Every cable from the sensor to the computer: name, diameter, points. Coax 4 mm, others 5 mm and more."""
    out = []

    def behind(q, e):
        """Point e mm behind the plug of a radar."""
        p, a = radar_frame(q)
        return tuple(np.array(put(cq.Vertex.makeVertex(-RADAR[2] - 2.5 - e, 0, 14), p, P.rot((0, 0, a))).toTuple()))
    def inward(sy, k, h):
        """Through a hole in the side of the air guide to the entry."""
        e, x = entry(sy, k, 0), REAR['x']
        return [(x, sy * 101, h), (x, sy * 78, h), (x, e[1] + sy * 14, (h + e[2]) / 2), (x + 7, e[1], e[2] + (h - e[2]) / 6), (x + 22, e[1], e[2]), e]
    for i, sy in enumerate((1, -1)):
        q = ('C0', 'C1')[i]
        y, z = lane(sy, 0, 0)
        out.append((NAMES[q], 4.0, [camera_point(q, -58), camera_point(q, -64), (124, sy * 137, 93), (111, sy * 117, 91), (92, y, z)] + turn(sy, 0, 0)))
        q = ('R1', 'R2')[i]
        y, z = lane(sy, 1, 0)
        out.append(('radar_' + CORNERS[q], 5.0, [behind(q, -2), behind(q, 9), (112, sy * 158, 88), (96, sy * 122, 90), (76, y, z)] + turn(sy, 1, 0)))
        q = ('C2', 'C3')[i]
        y, z = lane(sy, 2, 0)
        a, b = camera_point(q, -58), camera_point(q, -64)
        out.append((NAMES[q], 4.0, [a, b, (b[0] - 6, sy * 168, 94), (b[0] - 18, sy * 128, 93), (b[0] - 36, y, z)] + turn(sy, 2, 0)))
        q = ('C6', 'C7')[i]
        y, z = lane(sy, 3, 1)
        a, b = camera_point(q, -58), camera_point(q, -64)
        out.append((NAMES[q], 4.0, [a, b, (b[0] - 8, sy * 164, 91), (b[0] - 16, sy * 134, 85), (b[0] - 25, y, z)] + turn(sy, 3, 1)))
        q, h = ('R3', 'R4')[i], REAR[('low', 'high')[i]]
        out.append(('radar_' + CORNERS[q], 5.0, [behind(q, -2), behind(q, 9), (-146, sy * 142, h + 2), (-150, sy * 118, h)] + inward(sy, (1, 2)[i], h)))
    h = REAR['high']
    out.append((NAMES['C4'], 4.0, [camera_point('C4', -58), camera_point('C4', -62), (-138, 137, 96), (-150, 116, h + 1)] + inward(1, 2, h)))
    y, z = lane(1, 2, 1)
    out.append(('nav', 5.0, [(NAV[0] - 4, 130, 50), (NAV[0] - 4.6, 129.5, 60), (NAV[0] - 5, 128, 78), (14, 119, 83), (-4, y, z)] + turn(1, 2, 1)))
    if lidar:
        y, z = lane(1, 3, 0)
        out.append(('lidar', 5.0, [(-46, 0, LIDAR_Z - 30.5), (-56, 0, LIDAR_Z - 30.5), (-61, 0, LIDAR_Z - 36), (-61.5, 0, 158), (-64, 9, 147), (-72, 40, 145), (-72, 120, 144.5), (-72, 149, 145), (-72, 159, 140), (-72, 159, 98), (-74, 150, 93.5), (-78, 134, 92), (-88, y, z)] + turn(1, 3, 0)))
    # power: car connector to power box, power box to converter and back, 24 V to the computer, car network
    x, y, z = CONN
    g = POWER[0] - 10
    out.append(('car', 9.0, [(-188, y, z), (-178, y - 2, z), (-150, -128, 64), (-124, -143, 60), (-104, -154, 55), (-90, -154, 53), (g - 7, -150, 52), (g, -150, 52)]))
    out.append(('converter', 9.0, [(g, -124, 52), (g - 9, -123, 51), (-94, -110, 44), (-116, -108, 41), (-140, -84, 39), (-150, -50, 39), (-151, 50, 39), (-142, 86, 39), (-122, 104, 39), (-104, 106, 40), (CONVERTER[0] - 8, 108, 46), (CONVERTER[0], 108, 48)]))
    e = entry(-1, 4, 1)
    out.append(('power', 8.0, [(g, -104, 66), (-84, -104, 66), (-114, -104, 65), (-134, -88, 60), (-141, -60, 56), (-137, e[1] + 1, e[2]), e]))
    xn, yn, zn = O.NETWORK
    out.append(('car_network', 6.0, [(xn + 17.8, yn, zn), (xn + 27, yn + 1, zn + 1), (-175, -136, 74), (-168, -118, 74)] + inward(-1, 0, REAR['low'])))
    for i, sy in enumerate((1, -1)):
        e = entry(sy, 1, 1)
        out.append((f'fan_{i}', 3.0, [(-179.9, sy * 8, 43), (-172, sy * 8, 43.5), (-150, sy * 11, 49), (e[0] - 9, e[1], e[2]), e]))
    out.append(('drive', 4.0, [(BOX[1] + 16, 20, 66), (BOX[1] + 16, 29, 66), (BOX[1] + 17, 38, 62), (BOX[1] + 15, 42, 54.5), (BOX[1] + 12.5, 42, 52)]))
    yn, za = ANTENNA[0], ANTENNA[3]
    out.append(('antenna_left', 3.0, [(0, yn, za - 9), (-1, yn - 1, 82), (-3, yn - 10, 77), (2, yn - 18, 76), (16, 164, 77), (40, 150, 75), (NAV[1] - 40, 140, 73), (NAV[1] - 40, 140, NAV[5])]))
    out.append(('antenna_right', 3.0, [(0, -yn, za - 8), (3, -yn + 3, 85.6), (20, -174, 86.5), (98, -174, 86), (110, -150, 74), (112, -111, 50), (142, -104, 36), (165.3, -92, 34.2), (165.3, 92, 34.2), (156, 106, 36), (142, 108, 42), (NAV[1] + 6, 110, 51), (NAV[1], 110, 52)]))
    return [('cable_' + n, d, p) for n, d, p in out]


# ------------------------------------------------------------------ everything
def build(lidar=True, ctx=True):
    REG.clear()
    part = lambda n, g, s, c, rho=AL, made='sheet', **k: add(n, g, s, c, made=made, mass=vol(s) * rho, **k)
    part('housing', 'skin', skin(), 'silver', PLASTIC, 'formed')
    part('dome', 'skin', T.dome(), 'white', PLASTIC, 'formed')
    add('dome_caps', 'skin', comp(T.dome_caps()), 'white', made='printed', mass=.01)
    add('dome_posts', 'skin', comp([T.dome_post(i).cut(bx(-300, 300, -300, 300, 100, ZR)) for i in range(8)]), 'alu', mass=.05)
    seats = T.dome_seats()
    add('dome_screws', 'skin', comp([cyl((x, y, z), (0, 0, 1), 3.8, 2.4).union(cyl((x, y, z - 11), (0, 0, 1), 1.7, 11.5)) for x, y, z in seats]), 'steel', mass=.03)
    add('seam', 'skin', T.seam(), 'black', mass=.01)
    add('intake_mesh', 'skin', T.intake_mesh(), 'black', mass=.03)
    add('grille', 'skin', O.grille(), 'grey', made='printed', mass=.05)
    for n, sy in (('left', 1), ('right', -1)):
        add(f'wordmark_{n}', 'skin', O.wordmark(sy), 'grey', mass=0)
    for q in CAM:
        add(f'window_{NAMES[q]}', 'skin', window(q, *GLASS, -.3, 4.7), 'window', mass=.004)
    for q in RAD:
        s = panel(q, -2.35, 0, 0).faces('>X' if q == 'R0' else None).edges().fillet(.8) if q == 'R0' else panel(q, -2.35, 0, 0)
        add('service_hatch' if q == 'R0' else f'radar_cover_{CORNERS[q]}', 'skin', s, 'radar', made='formed', mass=vol(s) * PLASTIC)
    frame(part)
    computer(part)
    power(part)
    sensors(part, lidar)
    for n, d, p in cables(lidar):
        add(n, 'cabling', tube(p, d)[0], 'rubber', mass=.04)
    O.rails()
    hooks(part)
    for p in REG:
        if p.group == 'rails' and not p.name.startswith(('rail_caps', 'pads')):
            p.mass = vol(p.shape) * (STEEL if p.name.startswith('t_bolt') else AL)
    if not ctx:
        REG[:] = [p for p in REG if p.group != 'crossbars']
    return REG


def frame(part):
    part('base_plate', 'box', base(), 'alu')
    add('skin_screws', 'box', comp([cyl((x, y, ZB[0] - 1.6), (0, 0, 1), 4.2, 1.6).union(cyl((x, y, ZB[0] - .5), (0, 0, 1), 2.05, 9)) for x, y in TABS]), 'steel', mass=.04)
    add('box_seal', 'box', strip(), 'rubber', mass=.01)
    part('deck_posts', 'box', comp([cyl((x, y, ZB[1]), (0, 0, 1), 8, SINK[3] - ZB[1]) for x, y in DECK]), 'alu', made='turned')
    part('heat_sink', 'box', heatsink(), 'alu', made='cut')
    part('cover_sheet', 'box', cover(), 'alu')
    part('air_guide', 'box', hopper(), 'black', PLASTIC, 'printed')
    part('air_guide_top', 'box', hopper(True), 'black', PLASTIC, 'printed')
    add('cable_foam', 'box', foam(), 'rubber', mass=.01)
    part('fan_plate', 'box', shroud(), 'alu')
    for i, (x, y, z) in enumerate(FAN_AT):
        add(f'fan_{i}', 'box', rbx(x - 12.5, x + 12.45, y - 40, y + 40, z - 40, z + 40, 5, 'X').cut(cyl((x - 20, y, z), (1, 0, 0), 38, 40)), 'black', mass=.145)
        bl = [bx(x - 1.5, x + 1.5, y - 7, y + 7, z + 16, z + 36.5).rotate((x, y, z), (x, y, z + 1), 35).rotate((x, y, z), (x + 1, y, z), 360 / 7 * j) for j in range(7)]
        add(f'fan_rotor_{i}', 'box', one(cyl((x - 10, y, z), (1, 0, 0), 17, 20), *bl), 'grey', mass=0)


def drive_holder(y=0.0):
    x = BOX[1]
    return bx(x + 8, x + 24, y - 6, y + 6, ZB[1], 40).union(bx(x + 8, x + 9.95, y - 6, y + 6, 39, 64)).union(bx(x + 22.05, x + 24, y - 6, y + 6, 39, 48))


def computer(part):
    x0, x1, y, z0, z1 = BOX
    b = bx(x0, x1, -y, y, z0, z1).edges('|Z').fillet(12)
    b = b.cut(bx(x0 + 4, x1 - 4, -y + 4, y - 4, z0 + 4, z1 - FLOOR).edges('|Z').fillet(8))
    b = b.cut(bx(x0 - 5, x1 + 5, -y - 5, y + 5, z0 + 7, z0 + 8).cut(bx(x0 + 1, x1 - 1, -y + 1, y - 1, z0, z1)))         # joint of the lid
    ports = {'network_1': (74.0, 52.0, 13.5), 'network_2': (74.0, 82.0, 13.5), 'usb': (42.0, 52.0, 11.0), 'hdmi': (42.0, 82.0, 13.5)}
    b = b.cut(comp([cyl((x1 - 9, yy, z), (1, 0, 0), r, 14) for yy, z, r in ports.values()]))
    add('drive_plug', 'box', rbx(x1 + 5.1, x1 + 12.5, 36.5, 47.5, 48.8, 55.2, 1.5, 'X').union(bx(x1 - 1.9, x1 + 5.5, 37.7, 46.3, 50.3, 53.7)), 'black', mass=.005)
    add('case', 'box', b, 'silver', mass=1.02)
    add('entry', 'box', rbx(ENTRY['x'], x0, -ENTRY['y'], ENTRY['y'], *ENTRY['z'], 5, 'X').edges('<X').fillet(2), 'black', mass=.09)
    add('ports', 'box', comp([cyl((x1 - 9, yy, z), (1, 0, 0), r - .1, 14).union(cyl((x1, yy, z), (1, 0, 0), r + 1.4, 3.5)).cut(rbx(x1 - 2, x1 + 9, yy - w, yy + w, z - h, z + h, .9, 'X')) for (yy, z, r), (w, h) in zip(ports.values(), ((6.5, 5.5), (6.5, 5.5), (4.8, 2.2), (7.6, 2.8)))]), 'black', mass=.1)
    add('data_drive', 'box', rbx(x1 + 10, x1 + 22, -80, 20, 40, 95, 4, 'X').edges('>X').fillet(1.2), 'alu_dark', mass=.1)
    add('drive_holder', 'box', comp([drive_holder(yy) for yy in (-66, 6)]), 'black', made='printed', mass=.03)
    # inside: carrier board 168 x 155 mm on four spacers from the floor, module between board and floor
    c, zb = 20.0, z1 - FLOOR - PAD_T - 19.3
    add('carrier', 'boards', bx(c - 84, c + 84, -77.5, 77.5, zb - 1.6, zb), 'pcb', mass=.25)
    add('jetson_module', 'boards', rbx(c - 43.5, c + 43.5, -50, 50, zb + 4, zb + 14.8, 3), 'black', mass=.25)
    add('jetson_plate', 'boards', rbx(c - 43, c + 43, -49.5, 49.5, zb + 14.8, zb + 19.3, 4), 'alu', mass=.15)
    add('module_pad', 'boards', rbx(c - 42.5, c + 42.5, -49, 49, zb + 19.3, z1 - FLOOR, 2), 'gel', mass=.02)
    add('carrier_parts', 'boards', comp([bx(c - 42, c + 42, -46, 46, zb, zb + 4)] + [bx(c - 80, c - 58, -69 + 18 * i, -54 + 18 * i, zb, zb + 13) for i in range(4)] + [bx(c - 80, c - 64, 5 + 17 * i, 18 + 17 * i, zb, zb + 7) for i in range(4)] + [bx(c - 40 + 24 * i, c - 24 + 24 * i, 58, 74, zb, zb + 9) for i in range(5)] + [bx(c - 30 + 28 * i, c - 9 + 28 * i, -74, -60, zb, zb + 8) for i in range(4)]), 'black', mass=.08)
    add('camera_board', 'boards', bx(c + 52, c + 82, -48, 48, zb + 9, zb + 10.6).union(comp([bx(c + 56, c + 78, k * 26 - 11, k * 26 + 11, zb + 10.6, zb + 17) for k in (1, -1)])), 'pcb', mass=.05)
    add('camera_board_plug', 'boards', comp([bx(c + 62, c + 70, -25, 25, zb, zb + 9)] + [hexa((c + 67, k * 43, zb), (0, 0, 1), 5, 9) for k in (1, -1)]), 'black', mass=.01)
    add('carrier_posts', 'boards', comp([hexa((c + k * 80.5, m * 74, zb), (0, 0, 1), 5.5, z1 - FLOOR - zb) for k in (1, -1) for m in (1, -1)]), 'steel', mass=.03)
    io_board()


def io_board():
    """Own board RF-IO, 130 x 44 mm, on spacers from the floor of the computer box, behind the carrier board."""
    x0, z1 = BOX[0], BOX[4]
    x, z = x0 + 6.5, z1 - FLOOR - 8.0                   # rear edge, side with the spacers
    w, d = 130.0, 44.0
    at = lambda u, v: (x + v, u - w / 2)                 # board coordinates to the kit
    def lump(u, v, a, b, h):
        px, py = at(u, v)
        return rbx(px - b / 2, px + b / 2, py - a / 2, py + a / 2, z - 1.6 - h, z - 1.6, min(1.0, min(a, b) / 4))
    add('io_board', 'boards', rbx(x, x + d, -w / 2, w / 2, z - 1.6, z, 2), 'pcb', mass=.03)
    add('io_board_posts', 'boards', comp([hexa((*at(u, v), z), (0, 0, 1), 5.5, 8.0) for u in (4, w - 4) for v in (4, d - 4)]), 'steel', mass=.015)
    add('io_board_parts', 'boards', comp([lump(16.7 + 16.9 * i, 5, 16, 6, 10) for i in range(5)] + [lump(16.6, 39, 16, 6, 10), lump(33.4, 39, 16, 6, 10), lump(47.6, 39, 10, 6, 10), lump(61.5, 39, 16, 6, 10)]
        + [lump(75 + 7.6 * i, 39.9, 5, 5, 4) for i in range(3)] + [lump(104.1, 10, 10, 10, 13), lump(113.9, 34, 6, 10, 13), lump(109, 21.3, 16, 7, 12), lump(76.6, 22.5, 10, 11, 10), lump(96.6, 31.3, 9, 6, 2.6), lump(46, 30.6, 9, 6, 1)]), 'black', mass=.05)


def power(part):
    x0, x1, y0, y1, z0, z1 = POWER
    b = rbx(x0, x1, y0, y1, z0, z1, 8).edges('>Z').fillet(2)
    b = b.cut(rbx(x0 + 3.5, x1 - 3.5, y0 + 3.5, y1 - 3.5, z0 + 3.5, z1 - 3.5, 5)).cut(bx(x0 - 5, x1 + 5, y0 - 5, y1 + 5, z1 - 9, z1 - 8).cut(bx(x0 + 1, x1 - 1, y0 + 1, y1 - 1, 0, 200)))
    add('power_case', 'power', b, 'silver', mass=.45)
    # own board RF-PWR, 119 x 67 mm: battery studs towards the glands
    w, d, t = 119.0, 67.0, z0 + 10.6
    xb, yb = x0 + 9, (y0 + y1) / 2 - d / 2
    at = lambda x, y: (xb + w - x, yb + y)          # board coordinates, seen from above, turned by half a turn
    def lump(x, y, a, b, h):
        px, py = at(x, y)
        return rbx(px - a / 2, px + a / 2, py - b / 2, py + b / 2, t, t + h, min(1.0, min(a, b) / 4))
    holes = [at(x, y) for x in (4, w - 4) for y in (4, d - 4)]
    add('power_board', 'power', rbx(xb, xb + w, yb, yb + d, t - 1.6, t, 2), 'pcb', mass=.045)
    add('power_board_posts', 'power', comp([hexa((x, y, z0 + 3.5), (0, 0, 1), 5.5, 5.5) for x, y in holes]), 'steel', mass=.02)
    studs = [(111.5, 14), (111.5, 31.5), (50.5, 20), (50.5, 33.5)]
    add('power_parts', 'power', comp([lump(99.5, 14, 14, 10.5, 4.6), lump(99.5, 26, 14, 10.5, 4.6), lump(75.5, 20, 14, 10.5, 4.6), lump(78.5, 42, 8, 7, 2.5), lump(91, 39, 9, 6, 2.6), lump(102, 39, 9, 6, 2.6),
                                      lump(92.5, 47.5, 9, 6, 2.6), lump(58.5, 9, 9, 6, 2.6), lump(15, 27, 7, 7, 1.6), lump(100, 57.5, 10, 10, 13), lump(81, 57.5, 10, 10, 13), lump(32.5, 60, 16, 6, 10), lump(51, 60, 13, 6, 10)]), 'black', mass=.09)
    add('power_studs', 'power', comp([cyl((*at(*q), t), (0, 0, 1), 5, 4).union(cyl((*at(*q), t + 4), (0, 0, 1), 2.4, 10)) for q in studs]), 'steel', mass=.05)
    add('power_glands', 'power', comp([hexa((x0, y, z), (-1, 0, 0), 14, 5).union(cyl((x0 - 4.9, y, z), (-1, 0, 0), 5.8, 5.2)) for y, z in ((-124, 52), (-150, 52), (-104, 66))]), 'black', mass=.05)
    x0, x1, y0, y1, z0, z1 = CONVERTER
    add('converter', 'power', rbx(x0, x1, y0, y1, z0, z1, 3).edges('>Z').fillet(1), 'alu_dark', mass=.45)
    flange, gasket, plug, cable = O.connector()
    x, y, z = CONN
    add('car_connector', 'power', flange.cut(bx(-300, -A, -300, 0, 0, 200).cut(bx(-300, -A, y - 40, y + 40, 0, 200))).translate((-.8, 0, 0)).union(cyl((-A - .5, y, z), (1, 0, 0), 18.5, 22.5)), 'steel', mass=.12)
    add('car_connector_gasket', 'power', gasket.cut(cyl((-A - 9, y, z), (1, 0, 0), 18.6, 30)), 'rubber', mass=.005)
    sock, cap = O.network()
    add('network_socket', 'power', sock, 'steel', mass=.03)
    add('network_cap', 'power', cap, 'black', mass=.005)
    add('cable_plug', 'cabling', plug, 'grey', mass=.1)
    add('cable_to_car', 'cabling', cable, 'black', mass=.3)


def sensors(part, lidar):
    h, l = CAMBOX[0] / 2, CAMBOX[1] + 1
    for q in CAM:
        n = NAMES[q]
        add(f'camera_{n}', 'sensors', on_camera(bx(-l, -9, -h, h, -h, h).edges('|X').fillet(4).union(cyl((-10, 0, 0), (1, 0, 0), 14.4, 9.4)).cut(cyl((-2.5, 0, 0), (1, 0, 0), 12.4, 9)), q), 'black', mass=.09)
        k, r = (11, 24)
        g = r - math.sqrt(r * r - k * k)
        add(f'camera_{n}_lens', 'sensors', on_camera(cq.Workplane('XY').moveTo(-2.45, 0).lineTo(-2.45, k).lineTo(-g, k).radiusArc((0, 0), r).close().revolve(360, (0, 0, 0), (1, 0, 0)), q), 'glass', mass=.004)
        add(f'camera_{n}_plug', 'sensors', on_camera(bx(-58, -l - .02, -5, 5, -6, 6).edges('|X').fillet(1), q), 'blue', mass=.006)
        part(f'camera_{n}_bracket', 'sensors', camera_bracket(q), 'alu')
    w, h, d = RADAR
    for q, n in CORNERS.items():
        add(f'radar_{n}', 'sensors', on_radar(bx(-d, 0, -w / 2, w / 2, -h / 2, h / 2).edges('|X').fillet(5), q), 'graphite', mass=.15)
        part(f'radar_{n}_bracket', 'sensors', radar_holder(q), 'alu')
        add(f'radar_{n}_plug', 'sensors', on_radar(bx(-d - 7, -d, -7, 7, 8, 20), q), 'black', mass=.01)
    add('nav_box', 'sensors', rbx(*NAV, 5).edges('>Z').fillet(2), 'silver', mass=.2)
    y, dia, ha, z = ANTENNA
    for n, sy in (('left', 1), ('right', -1)):
        part(f'antenna_{n}_post', 'sensors', hexa((14, sy * y, ZB[1]), (0, 0, 1), 10, z - 3 - ZB[1]).union(rbx(-14, 20, sy * y - 9, sy * y + 9, z - 3, z, 4)).cut(cyl((0, sy * y, z - 5), (0, 0, 1), 4.2, 9)), 'alu', made='turned')
        add(f'antenna_{n}', 'sensors', cyl((0, sy * y, z), (0, 0, 1), dia / 2, ha).edges('>Z').fillet(5).union(cyl((0, sy * y, z + 1), (0, 0, -1), 4, 10)), 'black', mass=.012)
    if lidar:
        part('lidar_posts', 'sensors', comp([cyl((*p, SINK[3] + FINS['base']), (0, 0, 1), POST_D / 2, T.ZP - SINK[3] - FINS['base']) for p in POSTS]), 'alu', made='turned')
        part('lidar_plate', 'sensors', lidar_plate(), 'white', made='machined')
        for n, s, c, m in zip(('base', 'window', 'cap'), sensors_cad.lidar(), ('alu_dark', 'lidar_window', 'alu_dark'), (.3, .1, .18)):
            add('lidar_' + n, 'sensors', s, c, mass=m)
    else:
        s = cyl((0, 0, 161), (0, 0, 1), O.T.DOME_HOLE + 5, 12).edges('>Z').fillet(6).cut(cyl((0, 0, 160), (0, 0, 1), O.T.DOME_HOLE + 2.5, 10))
        part('lidar_cap_blind', 'skin', s, 'white', PLASTIC, 'printed')


def hooks(part):
    """The base plate has four tongues. Front: slide below two hooks. Rear: two knobs press them down."""
    names = {p.name: p for p in REG}
    for i, sy in enumerate((1, -1)):
        for n in (f'hook_{i}', f'hook_screw_{i}0', f'hook_screw_{i}1'):
            REG.remove(names[n])
        y, h = sy * 150, FLAT['h']
        front = rbx(214, 239, y - 22, y + 22, h, 41, 4).cut(bx(200, 229.6, y - 18.4, y + 18.4, h - 1, ZB[1] + .1))
        part(f'hook_{i}', 'mounts', front, 'grey', made='machined')
        add(f'hook_screw_{i}', 'mounts', comp([cyl((226, y + e, 41), (0, 0, 1), 4.6, 3.2).cut(hexa((226, y + e, 42.5), (0, 0, 1), 4, 3)) for e in (-12, 12)]), 'steel', mass=.02)
        rear = rbx(-239, -214, y - 22, y + 22, h, 36, 4).cut(bx(-229.6, -200, y - 18.4, y + 18.4, h - 1, ZB[1] + .1))
        part(f'clamp_{i}', 'mounts', rear, 'grey', made='machined')
        knob = cyl((-226, y, 36), (0, 0, 1), 14, 13).edges('>Z').fillet(3).cut(comp([cyl((-226 + 16 * math.cos(math.radians(60 * k)), y + 16 * math.sin(math.radians(60 * k)), 35), (0, 0, 1), 4, 20) for k in range(6)]))
        add(f'knob_{i}', 'mounts', knob, 'black', mass=.04)


def unit_parts(ps):
    return [p for p in ps if p.group not in ('crossbars', 'rails')]


# our own parts, number for drawing and order list: name, material, how it is made, shape
OWN = {
    'F-01': ('housing', 'ASA, 4 mm', 'print, formed in a series', skin),
    'F-02': ('dome', 'ASA, 3 mm', 'print, formed in a series', lambda: T.dome()),
    'F-03': ('base_plate', 'EN AW-5754, 5 mm', 'laser', base),
    'F-04': ('heat_sink', 'Fischer SK 56, 250 mm', 'saw, drill', heatsink),
    'F-05': ('cover_sheet', 'EN AW-5754, 1 mm', 'laser, bend', cover),
    'F-06': ('fan_plate', 'EN AW-5754, 2 mm', 'laser, bend', shroud),
    'F-07': ('air_guide', 'ASA', 'print', hopper),
    'F-08': ('air_guide_top', 'ASA', 'print', lambda: hopper(True)),
    'F-09': ('lidar_plate', 'EN AW-6082', 'mill, turn', lidar_plate),
    'F-10': ('grille', 'ASA', 'print', O.grille),
    'F-11': ('camera_bracket', 'EN AW-5754, 2.5 mm', 'laser, bend', lambda: camera_bracket('C0')),
    'F-12': ('radar_bracket', 'EN AW-5754, 2.5 mm', 'laser, bend', lambda: radar_holder('R1')),
    'F-13': ('drive_holder', 'ASA', 'print', drive_holder),
}


def keep(f):
    """The dome takes most of the time and changes rarely. Its parts stay in a file as long as outside.py is the same."""
    f, src = Path(f + '-dome'), (HERE / 'outside.py').stat().st_mtime
    names = ('dome', 'dome_caps', 'dome_seats', 'intake_mesh', 'seam')
    if not (f.exists() and f.stat().st_mtime > src):
        f.write_bytes(pickle.dumps({n: (lambda v: v.val() if hasattr(v, 'vals') else [q.val() if hasattr(q, 'vals') else q for q in v])(getattr(T, n)()) for n in names}))
    for n, v in pickle.loads(f.read_bytes()).items():
        setattr(T, n, lambda v=v: v)


def half(ps, y=0.0):
    """Left half for the picture of the section."""
    keep, away, out = bx(-900, 900, y, 900, -300, 600).val(), bx(-900, 900, -900, y, -300, 600).val(), []

    def cut(v):
        s = keep.intersect(v).Solids()
        return s or v.cut(away).Solids()                 # the kernel loses the dome in the first way
    for p in ps:
        s = p.shape.vals() if hasattr(p.shape, 'vals') else [p.shape]
        s = [r for q in s for v in q.Solids() if v.BoundingBox().ymax > y + .01 for r in ([v] if v.BoundingBox().ymin > y else cut(v))]
        if s:
            p.shape = comp(s)
            out.append(p)
    return out


def opened(ps):
    """Both boxes cut open at half height, for the picture of the boards."""
    for p in ps:
        if p.name in ('case', 'power_case'):
            p.shape = comp(p.shape.vals() if hasattr(p.shape, 'vals') else [p.shape]).cut(bx(-400, 400, -400, 400, ZB[1] + (30 if p.name == 'case' else 16), 400).val())
    return ps


def step(folder):
    """One STEP file for every part of our own, one for the whole unit."""
    import cadquery as cq
    folder.mkdir(exist_ok=True)
    for k, (n, _, _, f) in OWN.items():
        s = f()
        cq.exporters.export(s if hasattr(s, 'vals') else wp(s), str(folder / f'{k}-{n.replace("_", "-")}.step'))


if __name__ == '__main__':
    if '--step' in sys.argv:
        step(HERE / 'step')
        sys.exit()
    if os.environ.get('CACHE'):
        keep(os.environ['CACHE'])
    ps = build(lidar='--cap' not in sys.argv)
    if '--half' in sys.argv:
        ps = half(ps)
    if '--open' in sys.argv:
        ps = opened(ps)
    for a in sys.argv[1:]:
        if a.endswith('.glb'):
            export.write_glb(ps, a, .1, .2)
    print(f'{len(ps)} parts')
