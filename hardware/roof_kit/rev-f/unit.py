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
REAR = dict(x=-168.0, high=88.0, low=70.0, net=48.0)          # holes for cables in the sides of the air guide: high in both, low at the left, net at the right
SKIN, DOME_T = 4.0, 3.0                 # wall of the skin and of the dome
FLANGE = (117.5, 24.0)                  # inner rim of the skin that carries the dome: underside, reach from the outside
BOX = (-115.0, 160.0, 87.5, ZB[1], ZB[1] + 67.0)        # bought box 275 x 175 x 67 mm, lid below, floor above against the heat sink
FLOOR, PAD_T = 4.0, 1.0                 # floor of the box, gel pad. ASSUMED: the maker's drawing has to confirm the 4 mm
LEAVE = 2.5                             # foam strip between box and base plate
SINK = (-105.0, 145.0, 150.0, BOX[4], 40.0)             # bought profile 300 x 40 mm, 250 mm long
FINS = dict(base=10.0, t=4.0, n=26)     # number of fins ASSUMED, thickness from the weight of the profile
DECK = [(-95.0, 140.0), (-95.0, -140.0), (131.0, 122.0), (131.0, -122.0)]       # posts between base plate and heat sink
POWER = (-62.0, 91.0, -179.0, -96.0, ZB[1], ZB[1] + 50.0)               # bought box 153 x 83 x 50 mm
CONVERTER = (-81.0, 21.0, 95.0, 175.0, ZB[1], ZB[1] + 40.0)          # bought, 12 to 24 V, 15 A, 100 x 80 x 39 mm
DRIVE = (-66.0, 6.0)                     # places of the two holders of the data drive
SINK_FIX = [(-88.0, 76.0), (-88.0, -76.0), (130.0, 76.0), (130.0, -76.0), (-32.0, 63.0), (-32.0, -63.0), (72.0, 63.0), (72.0, -63.0)]      # computer box to heat sink, from inside
POWER_FIX = [(78.0, -165.0), (78.0, -110.0), (-40.0, -165.0), (-40.0, -110.0)]
NAV_FIX = [(48.0, 106.0), (104.0, 106.0), (48.0, 154.0), (104.0, 154.0)]
NAV = (30.0, 122.0, 98.0, 162.0, ZB[1], ZB[1] + 34.0)   # receiver and motion sensor
ANTENNA = (195.0, 27.5, 59.0, 93.0)     # y, diameter, height, underside
FAN_AT = [(-192.5, y, FAN_Z) for y in (40.3, -40.3)]
CAMBOX = (35.0, 36.8)                   # section and length of a camera
RADAR = (76.0, 50.0, 22.0)              # room for the radar. ASSUMED, the maker gives no size
RADAR_GAP = 7.0                         # behind the skin
RADAR_OFF = 10.0                        # out of the middle of the cover, away from the camera beside it
TABS = [(200.0, 60.0), (200.0, -60.0), (0.0, 240.0), (0.0, -240.0), (118.0, 240.0), (118.0, -240.0), (-118.0, 240.0), (-118.0, -240.0), (-200.0, 100.0), (-200.0, -100.0)]
STUD, HOOK = -224.0, 236.0              # x of the stud below a knob, of the screws of a hook
SIDES = ('C2', 'C3', 'C6', 'C7')
NAMES = dict(C0='front_left', C1='front_right', C2='left_front', C3='right_front', C6='left_rear', C7='right_rear', C4='rear')
CORNERS = dict(R1='front_left', R2='front_right', R3='rear_left', R4='rear_right')

# screws: radius of the hole for the thread, of a clear hole, of a countersink, of a round head and its height
THREAD, FREE = {3: 1.25, 4: 1.65, 5: 2.1, 6: 2.5, 8: 3.4}, {3: 1.7, 4: 2.25, 5: 2.75, 6: 3.3, 8: 4.5}
SUNK, HEAD = {3: 3.4, 4: 4.5, 5: 5.6, 6: 6.7}, {3: (2.85, 1.65), 4: (3.8, 2.2), 5: (4.75, 2.75)}
INSERT = {3: 2.0, 4: 2.8}               # hole for a brass insert that is melted into the plastic

vol = lambda s: sum(v.Volume() for v in s.vals()) if hasattr(s, 'vals') else s.Volume()


def one(*v):
    """Union in a row."""
    r = v[0]
    for q in v[1:]:
        r = r.union(q)
    return r


# ------------------------------------------------------------------ screws
def sunk(p, d, m, l):
    """Countersunk screw, p in the plane of its head, d into the material."""
    k, a = THREAD[m] - .02, SUNK[m] - .1
    return cyl(p, d, k, l).union(wp(cq.Solid.makeCone(a, k, a - k, cq.Vector(*p), cq.Vector(*d))))


def round_head(p, d, m, l):
    """Screw with a round head, p on the surface below the head."""
    return cyl(p, d, THREAD[m] - .02, l).union(cyl(p, tuple(-v for v in d), *HEAD[m]))


def insert(p, d, m, l=0):
    """Brass insert, melted into the plastic from p along d. M3 is 5.7 mm long, M4 8.1 mm, the short M3 in the camera holders 4 mm."""
    l = l or {3: 5.7, 4: 8.1}[m]
    return cyl(p, d, INSERT[m] - .02, l).cut(cyl(p, d, THREAD[m], l + 1))


def ground(q, u, v):
    """Point on the base plate, u along the direction of a camera or radar, v to its left."""
    if q in CORNERS:
        p, a = radar_frame(q)
    else:
        p, a = camera_frame(q)[0], P.SENS[q].get('turn', P.SENS[q]['rpy'][2])
    a = math.radians(a)
    return round(float(p[0] + u * math.cos(a) - v * math.sin(a)), 2), round(float(p[1] + u * math.sin(a) + v * math.cos(a)), 2)


@lru_cache
def plate_screws():
    """All screws of the base plate: name, thread, length, points, from below with a flat countersunk head or from above into a thread."""
    feet = lambda names, u, v: [ground(q, u, e) for q in names for e in (v, -v)]
    return [
        ('post_screws', 6, 80, DECK, 'below'), ('skin_screws', 4, 10, TABS, 'below'), ('radar_screws', 4, 10, feet(CORNERS, -12, 14), 'below'),
        ('antenna_screws', 5, 12, [(14.0, ANTENNA[0]), (14.0, -ANTENNA[0])], 'below'), ('drive_screws', 4, 10, [(BOX[1] + 16, y) for y in DRIVE], 'below'),
        ('bracket_screws', 4, 6, feet(CAM, -22, 11), 'above'), ('fan_plate_screws', 4, 6, [(-168.0, y) for y in (-45.0, 0.0, 45.0)], 'above'),
        ('air_guide_screws', 4, 6, [(-153.0, 90.5), (-153.0, -90.5), (-167.0, 72.0), (-167.0, -72.0)], 'above'), ('power_box_screws', 4, 8, POWER_FIX, 'above'),
        ('nav_box_screws', 4, 8, NAV_FIX, 'above'), ('connector_screws', 4, 6, [(-175.0, -102.0), (-175.0, -150.0)], 'above')]


def screw_points(name):
    return next(p for n, _, _, p, _ in plate_screws() if n == name)


UNDER = dict(bracket_screws=2.5, fan_plate_screws=2.0, air_guide_screws=2.0, power_box_screws=3.5, nav_box_screws=3.0, connector_screws=2.5)      # thickness below the head


# ------------------------------------------------------------------ skin
def panel(q, x0, x1, grow):
    """Block in the shape of a radar cover or of the service hatch, x from the outer surface."""
    w, h = max(P.SENS[q]['size'][:2]) / 2 + grow, min(P.SENS[q]['size'][:2]) / 2 + grow
    return wp(at(bx(x0, x1, -w, w, -h, h).edges('|X').fillet(7 + min(grow, 2)), q))


def hatch():
    """Screws of the service hatch, points below the hatch."""
    (x, _, z), (w, h) = P.SENS['R0']['pos'], sorted(P.SENS['R0']['size'][:2])[::-1]
    return [(x - 2.4, sy * (w / 2 - 6.5), z + sz * (h / 2 - 6.5)) for sy in (1, -1) for sz in (1, -1)]


def dome_post(i=0):
    """Post for a screw of the dome. It goes through the rim of the skin from below, a foot holds it there."""
    x, y, z = T.dome_seats()[i]
    z -= DOME_T
    s = cyl((x, y, FLANGE[0]), (0, 0, 1), 5.5, z - FLANGE[0]).union(cyl((x, y, FLANGE[0]), (0, 0, -1), 8.5, 1.5))
    return s.cut(cyl((x, y, z + 1), (0, 0, -1), INSERT[4], 9)).cut(cyl((x, y, z + 1), (0, 0, -1), THREAD[4], 13))


def service_hatch():
    return panel('R0', -2.35, 0, 0).faces('>X').edges().fillet(.8).cut(comp([cyl((x - 1, y, z), (1, 0, 0), FREE[3], 9) for x, y, z in hatch()]))


@lru_cache
def skin():
    """One ring of 4 mm plastic with a rim for the dome. Lifts off upwards, all sensors stay on the base plate."""
    s = octagon(0, Z0, ZR).faces('<Z').edges().chamfer(1.5).cut(octagon(SKIN, Z0 - 1, FLANGE[0])).cut(octagon(FLANGE[1], Z0, ZR + 1))
    room = octagon(1, ZB[1] + .6, FLANGE[0] + 1)
    for q in RAD:                                        # frame behind every cover, else the ledge would have 0.6 mm
        s = s.union(panel(q, -5, -2, 3).intersect(room))
    for q in CAM:
        s = s.cut(window(q, -8, 12, -2.2, 4)).cut(window(q, GLASS[0] - .1, 12, 0, 5)).cut(window(q, GLASS[1], 12, .5, 5.5))
    for q in RAD:
        s = s.cut(panel(q, -2.4, 9, .5)).cut(panel(q, -9, 9, -5))
    s = s.cut(bx(-A - 5, -A + SKIN + .1, -BAY, BAY, 32, 119)).cut(cyl((-A - 1, *CONN[1:]), (1, 0, 0), 24.0, 12)).cut(cyl((-A - 1, *O.NETWORK[1:]), (1, 0, 0), 14.0, 12))
    for x in (-34.0, 0.0, 34.0):                         # vents of the room beside the computer
        s = s.cut(comp([bx(x - 8, x + 8, sy * (B - 6), sy * (B + 1), 90.5, 95).edges('|Y').fillet(2.2) for sy in (1, -1)]))
    for x, y in TABS:
        w = 6.4
        t, zt = bx(x - w, x + w, y - w, y + w, ZB[1] + .05, ZB[1] + 7), ZB[1] + 7
        if abs(x) > 150:                                 # slope of 45 degrees above it, so that the skin prints upside down without support
            e = math.copysign(1, x)
            t = t.union(poly_xz([(x - e * w, zt - .1), (x + e * w, zt - .1), (x + e * w, zt + 2 * w)], y - w, y + w))
        else:
            e = math.copysign(1, y)
            t = t.union(poly_yz([(y - e * w, zt - .1), (y + e * w, zt - .1), (y + e * w, zt + 2 * w)], x - w, x + w))
        s = s.union(t.cut(cyl((x, y, 0), (0, 0, 1), INSERT[4], ZB[1] + 9)))
    for x, y, _ in T.dome_seats():                       # holes for the posts of the dome
        s = s.cut(cyl((x, y, ZR + 1), (0, 0, -1), 5.6, 12))
    s = s.cut(comp([cyl((200, y, ZR + 1), (0, 0, -1), THREAD[3], 12) for y in T.MESH_Y]))
    for p in hatch():
        s = s.union(cyl(p, (-1, 0, 0), 4.5, 7)).cut(cyl(p, (-1, 0, 0), INSERT[3], 6.7))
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
    s = s.cut(opening(0, 60)).cut(comp([rbx(-240, STUD + 4.6, sy * 150 - 4.6, sy * 150 + 4.6, 0, 60, 4.5) for sy in (1, -1)]))      # slots for the studs of the knobs
    for _, m, _, pts, side in plate_screws():
        s = s.cut(comp([csink((x, y, ZB[0]), (0, 0, 1), FREE[m], 20, SUNK[m]) if side == 'below' else cyl((x, y, 0), (0, 0, 1), THREAD[m], 60) for x, y in pts]))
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
    s = s.cut(comp([cyl((*p, z + FINS['base']), (0, 0, 1), POST_D / 2 + 1.5, 60) for p in POSTS])).cut(corners())
    s = s.cut(comp([cyl((*p, z + FINS['base'] + 1), (0, 0, -1), THREAD[6], 9.5) for p in POSTS] + [cyl((*p, z - 1), (0, 0, 1), THREAD[6], 9.5) for p in DECK]))
    return s.cut(comp([cyl((*p, z - 1), (0, 0, 1), THREAD[4], 9) for p in SINK_FIX] + [cyl((x, sy * (w + 1), COVER_FIX[1]), (0, -sy, 0), THREAD[3], 5) for x in COVER_FIX[0] for sy in (1, -1)]))


@lru_cache
def cover():
    """1 mm sheet over the fins, bent down at both sides."""
    x0, x1, w, z = SINK[0], SINK[1] + 1, SINK[2] + .3, SINK[3] + SINK[4]
    s = bx(x0, x1, -w - 1, w + 1, z + .1, z + 1.1).union(comp([bx(x0, x1, sy * w, sy * (w + 1), z - 24, z + 1) for sy in (1, -1)]))
    s = s.cut(comp([cyl((x, -200, COVER_FIX[1]), (0, 1, 0), FREE[3], 400) for x in COVER_FIX[0]]))
    return s.cut(corners()).cut(comp([cyl((*p, z - 2), (0, 0, 1), POST_D / 2 + .4, 6) for p in POSTS]))


def _hopper(d):
    """Way of the air from the fins down to the fans, d inside the outer surface."""
    x0, x1 = -178.0 - (1 if d else 0), -107.0 + (1 if d else 0)
    y0, y1, top0, top1 = 84.0 - d, 152.5 - d, 119.0 - d, 141.5 - d
    face = lambda x, y, z0, z1: cq.Wire.makePolygon([cq.Vector(x, -y, z0), cq.Vector(x, y, z0), cq.Vector(x, y, z1), cq.Vector(x, -y, z1)], close=True)
    up = wp(cq.Solid.makeLoft([face(x0, y0, 97 + d, top0), face(x1, y1, 97 + d, top1)], True))
    return up.union(wp(cq.Solid.makeLoft([face(x0, y0, ZB[1] - (1 if d else 0), 104), face(x1, 122 - d, ZB[1] - (1 if d else 0), 104)], True)))


COVER_FIX = ((-80.0, 10.0, 100.0), 127.0)        # screws of the cover sheet in the outer fins
GUIDE_FIX = [(-120.0, 145.0), (-120.0, -145.0)]  # screws that hold the upper part of the air guide on the lower one
SPLIT = 97.0                            # the upper part of the air guide comes off, so that the computer goes past it


@lru_cache
def hopper(top=False):
    """Air guide, printed in two parts. Closed cell foam fills the gap beside the box, the cables run through slits in it."""
    s = _hopper(0).cut(_hopper(2.0))
    if top:
        s = s.intersect(bx(-300, 0, -300, 300, SPLIT, 300)).union(wp(comp([bx(-125, -115, *sorted((sy * 134, sy * 150)), SPLIT, SPLIT + 5) for sy in (1, -1)])).cut(_hopper(2.0)))
        return s.cut(comp([cyl((*p, SPLIT - 1), (0, 0, 1), FREE[3], 10) for p in GUIDE_FIX]))
    floor = bx(-178, -118, -130, 130, ZB[1], ZB[1] + 2).intersect(_hopper(0)).cut(bx(-180, -159.5, -58.5, 58.5, 0, 60)).cut(drains())
    lug = wp(comp([bx(-125, -115, *sorted((sy * 105, sy * 150)), SPLIT - 8, SPLIT) for sy in (1, -1)])).cut(_hopper(2.0)).cut(comp([cyl((*p, SPLIT + 1), (0, 0, -1), INSERT[3], 7) for p in GUIDE_FIX]))
    s = s.intersect(bx(-300, 0, -300, 300, 0, SPLIT)).union(floor).union(lug)
    s = s.cut(comp([cyl((*p, ZB[1] - 1), (0, 0, 1), FREE[4], 5) for p in screw_points('air_guide_screws')]))
    return s.cut(comp([cyl((REAR['x'], sy * 60, REAR[k]), (0, sy, 0), 7, 90) for k, sy in (('high', 1), ('high', -1), ('low', 1), ('net', -1))]))


def foam():
    """Two blocks between the box and the air guide."""
    s = comp([bx(-113, -99, sy * BOX[2], sy * 135, ZB[1], SPLIT + 1) for sy in (1, -1)])
    return wp(s).intersect(_hopper(2.0).union(bx(-107, -99, -118, 118, 0, 200))).cut(opening(0, ZB[1] + 6)).cut(bx(BOX[0], BOX[1], -BOX[2], BOX[2], 0, 200))


def shroud():
    """2 mm sheet with the two fans."""
    s = bx(-180, -178, -83.5, 83.5, ZB[1], 118.8).union(bx(-178, -160, -58, 58, ZB[1], ZB[1] + 2))
    s = s.cut(comp([cyl((*p, ZB[1] - 1), (0, 0, 1), FREE[4], 5) for p in screw_points('fan_plate_screws')]))
    return s.cut(comp([cyl((-190, y, z), (1, 0, 0), 38.5, 20) for _, y, z in FAN_AT] + [cyl((-190, 0, 50), (1, 0, 0), 4.2, 20)] + [cyl((-190, *p), (1, 0, 0), FREE[4], 20) for p in fan_holes()]))


def fan_holes():
    return [(y + a, z + b) for _, y, z in FAN_AT for a in (-35.75, 35.75) for b in (-35.75, 35.75)]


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
    top = top.cut(on_camera(comp([cyl((-25, e, -h + 1), (0, 0, -1), FREE[3], 5) for e in (11, -11)]), q))
    riser = bx(-l - t, -l, -17, 17, ZB[1], CAM_Z - h - .2 + l * math.sin(math.radians(-TILT['camera'])))
    foot = bx(-l - t, -l + 26, -17, 17, ZB[1], ZB[1] + t).cut(comp([cyl((-22, e, ZB[1] - 1), (0, 0, 1), FREE[4], 5) for e in (11, -11)]))
    return top.union(upright(riser.union(foot), q))


def camera_local():
    """The bracket with x forward, the lens above x = 0."""
    x, y, _ = camera_frame('C0')[0]
    return wp(camera_bracket('C0').val().moved(cq.Location(cq.Vector(-x, -y, 0))))


CAM_BODY = (25.0, 18.6)                 # section and length of the camera. Its two M2.5 screws come from behind, their places are ASSUMED


def camera_holder():
    """Printed sleeve round the small camera, in the frame of the camera. The camera goes in from the front, two screws from behind hold it."""
    h, l, w = CAMBOX[0] / 2, CAMBOX[1] + 1, CAM_BODY[0] / 2 + .2
    s = bx(-l, -9, -h, h, -h, h).edges('|X').fillet(4).cut(bx(-l + 3, 0, -w, w, -w, w)).cut(bx(-l - 1, 0, -7, 7, -7, 7))
    s = s.cut(comp([rbx(-l - 1, 0, sy * 9.5 - 1.4, sy * 9.5 + 1.4, -2.6, 2.6, 1.3, 'X') for sy in (1, -1)]))
    return s.cut(comp([cyl((-25, e, -h - 1), (0, 0, 1), INSERT[3], 5.4) for e in (11, -11)]))


def antenna_post(sy=0.0):
    y, _, _, z = ANTENNA
    return hexa((14, sy, ZB[1]), (0, 0, 1), 10, z - 3 - ZB[1]).union(rbx(-14, 20, sy - 9, sy + 9, z - 3, z, 4)).cut(cyl((0, sy, z - 5), (0, 0, 1), 4.2, 9)).cut(cyl((14, sy, ZB[1] - 1), (0, 0, 1), THREAD[5], 10))


def camera_hood():
    """Closes the sleeve in front and keeps stray light from the lens."""
    w = CAM_BODY[0] / 2 + .1
    s = bx(-11, -8.5, -w, w, -w, w).union(cyl((-9, 0, 0), (1, 0, 0), 14.4, 8.4))
    return s.cut(cyl((-12, 0, 0), (1, 0, 0), 11.4, 13)).cut(cyl((-2.5, 0, 0), (1, 0, 0), 12.4, 9))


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
    s = radar_bracket(q).cut(on_radar(bx(-d - 9, -d + 1, -8, 8, 6, 22), q))          # hole for the plug, two for press nuts M4
    return s.cut(comp([cyl((*ground(q, -12, e), ZB[1] - 1), (0, 0, 1), 2.7, 5) for e in (14, -14)]))


def radar_local():
    """The bracket with x forward, front of the radar at x = 0."""
    (x, y, _), a = radar_frame('R1')
    return wp(put(put(radar_holder('R1'), (-x, -y, 0)), (0, 0, 0), P.rot((0, 0, -a))))


def radar_bracket(q):
    w, h, d = RADAR
    t = 2.5
    plate = on_radar(bx(-d - t, -d, -36, 36, -28, h / 2), q)
    p, y = radar_frame(q)
    e = 27 * math.sin(math.radians(-TILT['radar']))        # the plate leans back below, the upright part meets it there
    low = wp(put(bx(-d - t - e, -d + 24, -22, 22, ZB[1], ZB[1] + t).union(bx(-d - t - e, -d - e, -22, 22, ZB[1], p[2] - 26.5)), (p[0], p[1], 0), P.rot((0, 0, y))))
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


ENTRY = dict(x=-129.0, y=73.5, z=(40.5, 98.5))          # bought cable entry 147 x 58 x 14 mm in the rear wall of the computer box, cut-out 112 x 36 mm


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
    out.append(('car', 9.0, [(-168, y, z), (-160, y - 4, z), (-146, -130, 63), (-124, -143, 60), (-104, -154, 55), (-90, -154, 53), (g - 7, -150, 52), (g, -150, 52)]))
    out.append(('converter', 9.0, [(g, -124, 52), (g - 9, -123, 51), (-94, -110, 44), (-116, -108, 41), (-140, -84, 39), (-150, -50, 39), (-151, 50, 39), (-142, 86, 39), (-122, 104, 39), (-104, 106, 40), (CONVERTER[0] - 8, 108, 46), (CONVERTER[0], 108, 48)]))
    e = entry(-1, 4, 1)
    out.append(('power', 8.0, [(g, -104, 66), (-84, -104, 66), (-114, -104, 65), (-134, -88, 60), (-141, -60, 56), (-137, e[1] + 1, e[2]), e]))
    xn, yn, zn = O.NETWORK
    out.append(('car_network', 6.0, [(xn + 17.8, yn, zn), (xn + 25, yn + 2, zn - 3), (xn + 28, yn + 14, 48), (-163, -122, 46), (-166, -111, 47)] + inward(-1, 0, REAR['net'])))
    for i, sy in enumerate((1, -1)):
        e = entry(sy, 1, 1)
        out.append((f'fan_{i}', 3.0, [(-179.9, sy * 2, 50), (-172, sy * 2, 50), (-150, sy * 8, 52), (e[0] - 9, e[1], e[2]), e]))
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
    add('dome_screws', 'skin', comp([round_head(p, (0, 0, -1), 4, 10) for p in T.dome_seats()]), 'steel', mass=.015)
    part('dome_posts', 'skin', comp([dome_post(i) for i in range(8)]), 'silver', PLASTIC, 'printed')
    add('dome_inserts', 'skin', comp([insert((x, y, z - DOME_T), (0, 0, -1), 4) for x, y, z in T.dome_seats()]), 'gold', mass=.01)
    add('hatch_screws', 'skin', comp([round_head((x + 2.4, y, z), (-1, 0, 0), 3, 8) for x, y, z in hatch()]), 'steel', mass=.004)
    add('hatch_inserts', 'skin', comp([insert(p, (-1, 0, 0), 3) for p in hatch()]), 'gold', mass=.003)
    add('seam', 'skin', T.seam(), 'black', mass=.01)
    add('intake_mesh', 'skin', T.intake_mesh(), 'black', made='printed', mass=.03)
    add('mesh_screws', 'skin', comp([round_head((200, y, ZR + D.SEAM + 1.0), (0, 0, -1), 3, 6) for y in T.MESH_Y]), 'steel', mass=.002)
    add('grille', 'skin', O.grille(), 'grey', made='printed', mass=.05)
    for n, sy in (('left', 1), ('right', -1)):
        add(f'wordmark_{n}', 'skin', O.wordmark(sy), 'grey', mass=0)
    for q in CAM:
        add(f'window_{NAMES[q]}', 'skin', window(q, *GLASS, -.3, 4.7), 'window', mass=.004)
    for q in RAD:
        s = service_hatch() if q == 'R0' else panel(q, -2.35, 0, 0)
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
    for n, m, l, pts, side in plate_screws():
        s = [sunk((x, y, ZB[0]), (0, 0, 1), m, l) if side == 'below' else round_head((x, y, ZB[1] + UNDER[n]), (0, 0, -1), m, l) for x, y in pts]
        add(n, 'box', comp(s), 'steel', mass=len(pts) * m * m * l * 6e-6)
    add('skin_inserts', 'box', comp([insert((x, y, ZB[1] + .05), (0, 0, 1), 4) for x, y in TABS]), 'gold', mass=.012)
    add('box_seal', 'box', strip(), 'rubber', mass=.01)
    part('deck_posts', 'box', comp([deck_post(p) for p in DECK]), 'alu', made='turned')
    part('heat_sink', 'box', heatsink(), 'alu', made='cut')
    part('cover_sheet', 'box', cover(), 'alu')
    add('cover_screws', 'box', comp([round_head((x, sy * (SINK[2] + 1.3), COVER_FIX[1]), (0, -sy, 0), 3, 5) for x in COVER_FIX[0] for sy in (1, -1)]), 'steel', mass=.004)
    part('air_guide', 'box', hopper(), 'black', PLASTIC, 'printed')
    part('air_guide_top', 'box', hopper(True), 'black', PLASTIC, 'printed')
    add('air_guide_top_screws', 'box', comp([round_head((*p, SPLIT + 5), (0, 0, -1), 3, 10) for p in GUIDE_FIX]), 'steel', mass=.002)
    add('air_guide_inserts', 'box', comp([insert((*p, SPLIT), (0, 0, -1), 3) for p in GUIDE_FIX]), 'gold', mass=.002)
    add('cable_foam', 'box', foam(), 'rubber', mass=.01)
    part('fan_plate', 'box', shroud(), 'alu')
    for i, (x, y, z) in enumerate(FAN_AT):
        add(f'fan_{i}', 'box', rbx(x - 12.5, x + 12.45, y - 40, y + 40, z - 40, z + 40, 5, 'X').cut(cyl((x - 20, y, z), (1, 0, 0), 38, 40)).cut(comp([cyl((x + 13, y + a, z + b), (-1, 0, 0), 2.1, 11) for a in (-35.75, 35.75) for b in (-35.75, 35.75)])), 'black', mass=.145)
        bl = [bx(x - 1.5, x + 1.5, y - 7, y + 7, z + 16, z + 36.5).rotate((x, y, z), (x, y, z + 1), 35).rotate((x, y, z), (x + 1, y, z), 360 / 7 * j) for j in range(7)]
        add(f'fan_rotor_{i}', 'box', one(cyl((x - 10, y, z), (1, 0, 0), 17, 20), *bl), 'grey', mass=0)

    add('fan_screws', 'box', comp([cyl((-178, *p), (-1, 0, 0), 2.08, 10).union(cyl((-178, *p), (1, 0, 0), *HEAD[4])) for p in fan_holes()]), 'steel', mass=.016)


def deck_post(p=(0.0, 0.0)):
    """Tube below the heat sink, an M6 screw goes through it from below the base plate."""
    return cyl((*p, ZB[1]), (0, 0, 1), 8, SINK[3] - ZB[1]).cut(cyl((*p, 0), (0, 0, 1), FREE[6], 200))


def lidar_post(p=(0.0, 0.0)):
    """From the base of the heat sink to the lidar plate. M6 male thread below, M5 female thread above."""
    z = SINK[3] + FINS['base']
    return cyl((*p, z), (0, 0, 1), POST_D / 2, T.ZP - z).union(cyl((*p, z + .5), (0, 0, -1), THREAD[6] - .02, 8.5)).cut(cyl((*p, T.ZP + 1), (0, 0, -1), THREAD[5], 15))


def drive_holder(y=0.0):
    x = BOX[1]
    s = bx(x + 8, x + 24, y - 6, y + 6, ZB[1], 41).union(bx(x + 8, x + 9.95, y - 6, y + 6, 39, 64)).union(bx(x + 22.05, x + 24, y - 6, y + 6, 39, 48))
    return s.cut(cyl((x + 16, y, ZB[1] - 1), (0, 0, 1), INSERT[4], 9.6))


def computer(part):
    x0, x1, y, z0, z1 = BOX
    b = bx(x0, x1, -y, y, z0, z1).edges('|Z').fillet(12)
    b = b.cut(bx(x0 + 4, x1 - 4, -y + 4, y - 4, z0 + 4, z1 - FLOOR).edges('|Z').fillet(8))
    b = b.cut(bx(x0 - 5, x1 + 5, -y - 5, y + 5, z0 + 7, z0 + 8).cut(bx(x0 + 1, x1 - 1, -y + 1, y - 1, z0, z1)))         # joint of the lid
    ports = {'network_1': (74.0, 52.0, 13.5), 'network_2': (74.0, 82.0, 13.5), 'usb': (42.0, 52.0, 11.0), 'hdmi': (42.0, 82.0, 13.5)}
    b = b.cut(comp([cyl((x1 - 9, yy, z), (1, 0, 0), r, 14) for yy, z, r in ports.values()] + [bx(x0 - 1, x0 + 5, -56, 56, 51.5, 87.5)] + [cyl((*p, z1 + 1), (0, 0, -1), FREE[4], 7) for p in SINK_FIX]))
    add('case_screws', 'box', comp([round_head((*p, z1 - FLOOR), (0, 0, 1), 4, 10) for p in SINK_FIX]), 'steel', mass=.012)
    add('drive_plug', 'box', rbx(x1 + 5.1, x1 + 12.5, 36.5, 47.5, 48.8, 55.2, 1.5, 'X').union(bx(x1 - 1.9, x1 + 5.5, 37.7, 46.3, 50.3, 53.7)), 'black', mass=.005)
    add('case', 'box', b, 'silver', mass=1.02)
    add('entry', 'box', rbx(ENTRY['x'], x0, -ENTRY['y'], ENTRY['y'], *ENTRY['z'], 5, 'X').edges('<X').fillet(2), 'black', mass=.09)
    add('ports', 'box', comp([cyl((x1 - 9, yy, z), (1, 0, 0), r - .1, 14).union(cyl((x1, yy, z), (1, 0, 0), r + 1.4, 3.5)).cut(rbx(x1 - 2, x1 + 9, yy - w, yy + w, z - h, z + h, .9, 'X')) for (yy, z, r), (w, h) in zip(ports.values(), ((6.5, 5.5), (6.5, 5.5), (4.8, 2.2), (7.6, 2.8)))]), 'black', mass=.1)
    add('data_drive', 'box', rbx(x1 + 10, x1 + 22, -80, 20, 41, 96, 4, 'X').edges('>X').fillet(1.2), 'alu_dark', mass=.1)
    add('drive_holder', 'box', comp([drive_holder(yy) for yy in DRIVE]), 'black', made='printed', mass=.03)
    add('drive_inserts', 'box', comp([insert((x1 + 16, yy, ZB[1]), (0, 0, 1), 4) for yy in DRIVE]), 'gold', mass=.003)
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


FLANGE_FIX = (-18.0, 18.0)              # holes in the flange of the car connector, ASSUMED until the drawing of the maker is there


def connector_plate():
    """Angle of 2.5 mm sheet that carries the car connector and the network socket. It stays on the base plate when the skin comes off."""
    (x, y, z), t = CONN, 2.5
    s = bx(x, x + t, -164, -87, ZB[1], 92).edges('|X and >Z').fillet(5).union(bx(x, x + 28, -164, -87, ZB[1], ZB[1] + t))
    s = s.cut(bx(x - 1, x + 40, -94, -80, 0, ZB[1] + 6)).cut(cyl((x - 1, y, z), (1, 0, 0), 14.2, 5)).cut(cyl((x - 1, *O.NETWORK[1:]), (1, 0, 0), 8.0, 5))
    s = s.cut(comp([cyl((x - 1, y + a, z + b), (1, 0, 0), FREE[3], 5) for a in FLANGE_FIX for b in FLANGE_FIX]))
    return s.cut(comp([cyl((*p, ZB[1] - 1), (0, 0, 1), FREE[4], 5) for p in screw_points('connector_screws')]))


def power(part):
    x0, x1, y0, y1, z0, z1 = POWER
    b = rbx(x0, x1, y0, y1, z0, z1, 8).edges('>Z').fillet(2)
    b = b.cut(rbx(x0 + 3.5, x1 - 3.5, y0 + 3.5, y1 - 3.5, z0 + 3.5, z1 - 3.5, 5)).cut(bx(x0 - 5, x1 + 5, y0 - 5, y1 + 5, z1 - 9, z1 - 8).cut(bx(x0 + 1, x1 - 1, y0 + 1, y1 - 1, 0, 200)))
    add('power_case', 'power', b.cut(comp([cyl((*p, z0 - 1), (0, 0, 1), FREE[4], 6) for p in POWER_FIX])), 'silver', mass=.45)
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
    part('connector_plate', 'power', connector_plate(), 'alu')
    add('car_connector', 'power', flange.union(cyl((x - 1, y, z), (1, 0, 0), 14.0, 23)).cut(comp([cyl((x - 4, y + a, z + b), (1, 0, 0), FREE[3], 5) for a in FLANGE_FIX for b in FLANGE_FIX])), 'steel', mass=.12)
    add('car_connector_screws', 'power', comp([round_head((x - 3, y + a, z + b), (1, 0, 0), 3, 10).union(hexa((x + 2.5, y + a, z + b), (1, 0, 0), 5.5, 2.4).cut(cyl((x, y + a, z + b), (1, 0, 0), THREAD[3] - .02, 12))) for a in FLANGE_FIX for b in FLANGE_FIX]), 'steel', mass=.008)
    sock, cap = O.network()
    add('network_socket', 'power', sock, 'steel', mass=.03)
    add('network_cap', 'power', cap, 'black', mass=.005)
    add('cable_plug', 'cabling', plug, 'grey', mass=.1)
    add('cable_to_car', 'cabling', cable, 'black', mass=.3)


def sensors(part, lidar):
    h, l = CAMBOX[0] / 2, CAMBOX[1] + 1
    for q in CAM:
        n = NAMES[q]
        part(f'camera_{n}_holder', 'sensors', on_camera(camera_holder(), q), 'black', PLASTIC, 'printed')
        part(f'camera_{n}_hood', 'sensors', on_camera(camera_hood(), q), 'black', PLASTIC, 'printed')
        b = CAM_BODY[0] / 2
        add(f'camera_{n}', 'sensors', on_camera(bx(-l + 3, -l + 3 + CAM_BODY[1], -b, b, -b, b).union(cyl((-l + 20, 0, 0), (1, 0, 0), 11, l - 22.47)).cut(comp([cyl((-l + 2, sy * 9.5, 0), (1, 0, 0), 1.05, 6) for sy in (1, -1)])), q), 'black', mass=.05)
        add(f'camera_{n}_screws', 'sensors', on_camera(comp([cyl((-l, sy * 9.5, 0), (1, 0, 0), 1.03, 7).union(cyl((-l, sy * 9.5, 0), (-1, 0, 0), 2.25, 1.5)) for sy in (1, -1)] + [round_head((-25, e, -h - 2.5), (0, 0, 1), 3, 6) for e in (11, -11)] + [insert((-25, e, -h), (0, 0, 1), 3, 4) for e in (11, -11)]), q), 'steel', mass=.006)
        k, r = (11, 24)
        g = r - math.sqrt(r * r - k * k)
        add(f'camera_{n}_lens', 'sensors', on_camera(cq.Workplane('XY').moveTo(-2.45, 0).lineTo(-2.45, k).lineTo(-g, k).radiusArc((0, 0), r).close().revolve(360, (0, 0, 0), (1, 0, 0)), q), 'glass', mass=.004)
        add(f'camera_{n}_plug', 'sensors', on_camera(bx(-58, -l - .02, -5, 5, -6, 6).edges('|X').fillet(1), q), 'blue', mass=.006)
        part(f'camera_{n}_bracket', 'sensors', camera_bracket(q), 'alu')
    w, h, d = RADAR
    for q, n in CORNERS.items():
        add(f'radar_{n}', 'sensors', on_radar(bx(-d, 0, -w / 2, w / 2, -h / 2, h / 2).edges('|X').fillet(5), q), 'graphite', mass=.15)
        part(f'radar_{n}_bracket', 'sensors', radar_holder(q), 'alu')
        add(f'radar_{n}_nuts', 'sensors', comp([cyl((*ground(q, -12, e), ZB[1] + .3), (0, 0, 1), 2.68, 2.3).union(cyl((*ground(q, -12, e), ZB[1] + 2.5), (0, 0, 1), 4, 2)).cut(cyl((*ground(q, -12, e), ZB[1]), (0, 0, 1), THREAD[4], 6)) for e in (14, -14)]), 'steel', mass=.003)
        add(f'radar_{n}_plug', 'sensors', on_radar(bx(-d - 7, -d, -7, 7, 8, 20), q), 'black', mass=.01)
    add('nav_box', 'sensors', rbx(*NAV, 5).edges('>Z').fillet(2).cut(rbx(NAV[0] + 3, NAV[1] - 3, NAV[2] + 3, NAV[3] - 3, NAV[4] + 3, NAV[5] - 3, 4)).cut(comp([cyl((*p, NAV[4] - 1), (0, 0, 1), FREE[4], 6) for p in NAV_FIX])), 'silver', mass=.2)
    y, dia, ha, z = ANTENNA
    for n, sy in (('left', 1), ('right', -1)):
        part(f'antenna_{n}_post', 'sensors', antenna_post(sy * y), 'alu', made='turned')
        add(f'antenna_{n}', 'sensors', cyl((0, sy * y, z), (0, 0, 1), dia / 2, ha).edges('>Z').fillet(5).union(cyl((0, sy * y, z + 1), (0, 0, -1), 4, 10)), 'black', mass=.012)
    if lidar:
        part('lidar_posts', 'sensors', comp([lidar_post(p) for p in POSTS]), 'alu', made='turned')
        part('lidar_plate', 'sensors', lidar_plate(), 'white', made='machined')
        add('lidar_plate_screws', 'sensors', comp([sunk((*p, NECK_Z), (0, 0, -1), 5, 16) for p in POSTS]), 'steel', mass=.012)
        for n, s, c, m in zip(('base', 'window', 'cap'), sensors_cad.lidar(), ('alu_dark', 'lidar_window', 'alu_dark'), (.3, .1, .18)):
            add('lidar_' + n, 'sensors', s, c, mass=m)
    else:
        part('lidar_cap_blind', 'skin', lidar_cap(), 'white', PLASTIC, 'printed')


def lidar_cap():
    """Closes the hole of the dome in the version without lidar."""
    return cyl((0, 0, 161), (0, 0, 1), O.T.DOME_HOLE + 5, 12).edges('>Z').fillet(6).cut(cyl((0, 0, 160), (0, 0, 1), O.T.DOME_HOLE + 2.5, 10))


def rail():
    h, w, l, t = (FLAT[k] for k in 'hwlt')
    return bx(-l / 2, l / 2, -w / 2, w / 2, 0, h).edges('|X').fillet(3).cut(bx(-l, l, -w / 2 + t, w / 2 - t, t, h - t)).cut(rail_holes())


def hook():
    """Front: the tongue of the base plate slides below it. Two M5 screws into rivet nuts of the rail."""
    h = FLAT['h']
    s = rbx(214, 242, -22, 22, h, 41, 4).cut(bx(200, 229.6, -18.4, 18.4, h - 1, ZB[1] + .1))
    return s.cut(comp([cyl((HOOK, e, 0), (0, 0, 1), FREE[5], 60) for e in (-12, 12)]))


def clamp():
    """Rear: pressed on the tongue by a knob on an M8 stud."""
    h = FLAT['h']
    return rbx(-239, -214, -22, 22, h, 36, 4).cut(bx(-229.6, -200, -18.4, 18.4, h - 1, ZB[1])).cut(bx(-300, 0, -30, 30, 0, h + .3)).cut(cyl((STUD, 0, 0), (0, 0, 1), FREE[8], 60))


def rail_holes(y=0.0):
    """Holes for rivet nuts in the upper wall of a rail, M5 in front, M8 at the rear."""
    return comp([cyl((HOOK, y + e, FLAT['h'] - 5), (0, 0, 1), 3.5, 9) for e in (-12, 12)] + [cyl((STUD, y, FLAT['h'] - 5), (0, 0, 1), 5.5, 9)])


def hooks(part):
    """The base plate has four tongues. Front: slide below two hooks. Rear: two knobs press them down."""
    names = {p.name: p for p in REG}
    for i, sy in enumerate((1, -1)):
        for n in (f'hook_{i}', f'hook_screw_{i}0', f'hook_screw_{i}1'):
            REG.remove(names[n])
        y, h = sy * 150, FLAT['h']
        rail = names[f'rail_{i}']
        rail.shape = rail.shape.cut(rail_holes(y))
        part(f'hook_{i}', 'mounts', hook().translate((0, y, 0)), 'grey', made='machined')
        add(f'hook_screws_{i}', 'mounts', comp([round_head((HOOK, y + e, 41), (0, 0, -1), 5, 25).union(cyl((HOOK, y + e, h - .02), (0, 0, -1), 3.48, 9).cut(cyl((HOOK, y + e, h + 1), (0, 0, -1), THREAD[5], 12))) for e in (-12, 12)]), 'steel', mass=.02)
        part(f'clamp_{i}', 'mounts', clamp().translate((0, y, 0)), 'grey', made='machined')
        add(f'stud_{i}', 'mounts', cyl((STUD, y, h - 14), (0, 0, 1), THREAD[8] - .02, 35).union(cyl((STUD, y, h - .02), (0, 0, -1), 5.48, 14)), 'steel', mass=.02)
        knob = cyl((STUD, y, 36), (0, 0, 1), 12.5, 13).edges('>Z').fillet(3).cut(comp([cyl((STUD + 14.5 * math.cos(math.radians(60 * k)), y + 14.5 * math.sin(math.radians(60 * k)), 35), (0, 0, 1), 3.6, 20) for k in range(6)]))
        add(f'knob_{i}', 'mounts', knob.cut(cyl((STUD, y, 30), (0, 0, 1), THREAD[8], 17)), 'black', mass=.04)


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
    'F-11': ('camera_bracket', 'EN AW-5754, 2.5 mm', 'laser, bend', camera_local),
    'F-12': ('radar_bracket', 'EN AW-5754, 2.5 mm', 'laser, bend', radar_local),
    'F-13': ('drive_holder', 'ASA', 'print', drive_holder),
    'F-14': ('deck_post', 'EN AW-6082, 16 mm round', 'turn', deck_post),
    'F-15': ('lidar_post', 'EN AW-6082, 13 mm round', 'turn', lidar_post),
    'F-16': ('antenna_post', 'EN AW-6082', 'mill', antenna_post),
    'F-17': ('hook', 'EN AW-6082', 'mill', hook),
    'F-18': ('clamp', 'EN AW-6082', 'mill', clamp),
    'F-19': ('connector_plate', 'EN AW-5754, 2.5 mm', 'laser, bend', connector_plate),
    'F-20': ('camera_holder', 'ASA', 'print', camera_holder),
    'F-21': ('camera_hood', 'ASA', 'print', camera_hood),
    'F-22': ('rail', 'EN AW-6060 tube 50 x 25 x 3 mm', 'saw, drill', rail),
    'F-23': ('lidar_cap_blind', 'ASA', 'print', lidar_cap),
    'F-24': ('radar_cover', 'ASA, 2.35 mm', 'print', lambda: panel('R1', -2.35, 0, 0)),
    'F-25': ('service_hatch', 'ASA, 2.35 mm', 'print', service_hatch),
    'F-26': ('dome_post_short', 'ASA', 'print', lambda: dome_post(0)),
    'F-27': ('dome_post_long', 'ASA', 'print', lambda: dome_post(4)),
    'F-28': ('window_front', 'PMMA, 1.5 mm, clear', 'laser', lambda: window('C0', *GLASS, -.3, 4.7)),
    'F-29': ('window_side', 'PMMA, 1.5 mm, clear', 'laser', lambda: window('C2', *GLASS, -.3, 4.7)),
    'F-30': ('intake_mesh', 'ASA', 'print', lambda: T.intake_mesh()),
    'F-31': ('dome_cap', 'ASA', 'print', lambda: T.dome_caps()[0]),
}


QTY = dict(dome_cap=8, dome_post_short=4, dome_post_long=4, window_front=3, window_side=4, camera_bracket=7, camera_holder=7, camera_hood=7, radar_bracket=4, radar_cover=4, deck_post=4, lidar_post=4, drive_holder=2, antenna_post=2, hook=2, clamp=2, rail=2)      # all others once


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
