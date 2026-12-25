"""Dimensions of the pod and its plan views. Millimetres. No solids here, so that checks can import the numbers alone.

Kit frame: x forward, y left, z up, origin on the crossbar top plane, below the lidar axis.
"""
import math
import sys
from pathlib import Path

from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'cad'))
import params as P

# ------------------------------------------------------------------ outline
A, B = P.SPEC['envelope']['length_x'] / 2, P.SPEC['envelope']['width_y'] / 2      # half length, half width
CH, CORNER_R = float(P.POD['corner_cut']), float(P.POD['corner_radius'])
RAIL = dict(zip('ywhtl', map(float, (P.MOUNT['rails']['y'], *P.MOUNT['rails']['section'], P.MOUNT['rails']['length']))))
Z0, ZR = map(float, P.POD['body_z'])    # underside of the body, top of the sensor ring
WALL = float(P.POD['wall'])
WALL_UP = 3.0                           # outer wall above the lid level
ZF = Z0 + WALL                          # inner floor
ZS, ZL = map(float, P.POD['lid_z'])     # seal plane, top of the lid plate
HS = P.SPEC['thermal']['heatsink']
_l, _w = HS['base'][0] / 2, (HS['base'][1] - HS['fin_thickness']) / 2
FINS = dict(x0=HS['centre'][0] - _l, x1=HS['centre'][0] + _l, y0=HS['centre'][1] - _w, y1=HS['centre'][1] + _w,      # y0, y1: middle of the outer fins
            z1=ZL + HS['fin_height'], t=HS['fin_thickness'], p=HS['fin_pitch'])
NFIN = round((FINS['y1'] - FINS['y0']) / FINS['p']) + 1
COVER = tuple(map(float, P.POD['cover_z']))      # cover sheet over fins and fan bay
DOME = P.POD['dome']
SLOT = float(DOME['intake_slot'])       # air intake under the dome edge, in front and at both front corners
SLOT_X = float(DOME['intake_from_x'])   # the intake lies in front of this x
SEAM = .8                               # seam strip on the sensor ring
ZD = ZR + SEAM + SLOT                   # lower edge of the dome above the intake
SUP = P.POD['lidar_support']
LIDAR_Z = float(P.SENS['L0']['pos'][2]) # optical centre
NECK_Z = float(SUP['plate_top_z'])      # base of the lidar
PLATE = float(SUP['plate_t'])           # lidar plate
POST_D = float(SUP['post_d'])           # lidar posts, in pairs in line with the air, beside RK-NAV
XR, XF = map(float, P.POD['inside_x'])  # inside faces of the sealed space, rear and front
FACE = (A + B - CH) / math.sqrt(2)      # distance of the corner faces from the axis
FAN = P.SPEC['thermal']['fans']         # 14 mm behind the bay wall, 1 mm in front of the grille
FAN_X = (FAN['centre'][0] - FAN['size'][2] / 2, FAN['centre'][0] + FAN['size'][2] / 2)
FAN_Y, FAN_Z = 40.3, float(FAN['centre'][2])
BAY = 81.0                              # half width of the fan bay

# ------------------------------------------------------------------ sensors and connector
CX, CY = (A + A - CH) / 2, (B + B - CH) / 2        # middle of a corner face
ZRAD, ZCAM = float(P.SENS['R1']['pos'][2]), float(P.SENS['C0']['pos'][2])
RAD = tuple(k for k in P.SENS if k[0] == 'R')
CAM = tuple(k for k in P.SENS if k[0] == 'C')
ANT = P.antennas()
ANT_Z = ANT[0]['pos'][2] - ANT[0]['size'][2] / 2      # underside of the antennas: air passes below them
PAD = float(P.POD['radar_gap'])         # gap around a radar in its pocket
SHELF_T, STANDOFF = 2.0, 4.0            # shelf and standoffs under the camera boards
CAMP, CAMR, PULL = (-183.0, 29.0), 16.0, math.radians(35)      # cam lever: pivot (x, z), radius at the contact point, force direction from vertical

# ------------------------------------------------------------------ values that differ from spec/spec.yaml until it is updated
# (name in the spec, value there, value in this model, reason). params.py applies PENDING where the board layout is concerned.
_r = 49.5                               # the posts stand further out than in the spec, so that their screws are free beside the lidar
POSTS = [(sx * 20.0, sy * round(math.sqrt(_r ** 2 - 20 ** 2), 2)) for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1))]
CONN = (-80.0, -B, 70.0)                # connector: centre on the outside of the right side wall
PENDING = [
    ('pod.lidar_support.posts', SUP['posts'], [list(p) for p in POSTS], 'top screws of the posts must be reachable beside the lidar'),
    ('thermal.fans.centre', FAN['centre'], [FAN['centre'][0], FAN_Y, FAN_Z], 'fan bay 162 mm wide, room for the wall beside the rear cameras'),
    ('interfaces.vehicle.pos', P.SPEC['interfaces']['vehicle']['pos'], list(CONN), 'at the old place the hole cuts the R4 pocket and the fan bay'),
    *P.PENDING]

# ------------------------------------------------------------------ housing details
RIM_W, RIM_T = 16.0, 5.0                # land for the lid: width from the lid edge, thickness
LID_GAP = .6                            # between the lid edge and the walls
SEAL_AT, SEAL_W, SEAL_D, CORD = 13.2, 3.6, 2.3, 3.0      # groove in the lid: middle from the lid edge, width, depth, cord
SCREW_AT = 6.0                          # lid screws from the lid edge
R_CUT = 6.0                             # inner vertical corners, for a 12 mm cutter
R_LID = 21.0                            # outer corners of the lid. The seal keeps a radius of 7.8 mm there
WELL_T, WELL_X = 3.0, (-61.0, -1.3)    # camera well: wall, reach behind the front of the lens
WELL_W = dict(C0=14.0, C1=14.0, C2=17.0, C3=17.0, C4=13.0, C5=13.0)      # half width. The side cameras look down and need more room, the rear ones sit between fan bay and radar
WELL_TOP, WELL_R = 139.0, 7.0           # upper end of the camera wells below the caps, corner radius
LEDGE, FOOT_X = 104.0, -14.0            # seat of the camera holder: height, reach from the front of the well
CAP_T = 4.0                             # caps on the wells
WIN = dict(seat=1.7, glue=.3, t=2.0, half=16.0, r=5.0, land=11.5)      # window, from the front of the lens: seat plane, glue gap, glass, recess, free opening behind it
DRIVE_PAD, GEL = 2.1, .6


def outline(off):
    """Rounded octagon as a shapely polygon, the same one that octagon() in shape.py extrudes."""
    r = max(3.0, CORNER_R - off)
    o = off + r
    a, b, c = A - o, B - o, CH - o * (2 - math.sqrt(2))
    return Polygon([(a, b - c), (a - c, b), (-a + c, b), (-a, b - c), (-a, -b + c), (-a + c, -b), (a - c, -b), (a, -b + c)]).buffer(r, 32)


def ray(th, off):
    """Distance from the axis to the outline along the angle th."""
    return LineString([(0, 0), (400 * math.cos(th), 400 * math.sin(th))]).intersection(outline(round(off, 3))).length


def frame(sid, x0, x1, y0, y1):
    """Rectangle in the plan view, given in the frame of a sensor (x along the view direction)."""
    s = P.SENS[sid]
    c, n = math.cos(math.radians(s['rpy'][2])), math.sin(math.radians(s['rpy'][2]))
    return Polygon([(s['pos'][0] + x * c - y * n, s['pos'][1] + x * n + y * c) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))])


def spot(sid, x, y=0.0):
    """Point in the plan view, given in the frame of a sensor."""
    s = P.SENS[sid]
    c, n = math.cos(math.radians(s['rpy'][2])), math.sin(math.radians(s['rpy'][2]))
    return s['pos'][0] + x * c - y * n, s['pos'][1] + x * n + y * c


DEEP = {q: 18.0 if q == 'R0' else 14.0 for q in RAD}     # free depth behind a radar


NARROW = 34.0                           # half width of a corner pocket behind the radar, so that a wall stays beside the side cameras


def steps(sid):
    """Corner pocket in three steps, depth and half width: front half and rear half of the radar, free space behind it."""
    s = P.SENS[sid]
    w, d = max(s['size'][:2]) / 2 + PAD, s['size'][2]
    return (8.5, w), (d + PAD, w - 2), (d + DEEP[sid], NARROW)


def pocket_plan(sid, grow=0.0):
    s = P.SENS[sid]
    w, d = max(s['size'][:2]) / 2 + PAD + grow, s['size'][2]
    if sid == 'R0':
        return frame(sid, -d - DEEP[sid] - grow, 30, -w, w)
    return unary_union([frame(sid, -x - grow, 30 if i == 0 else 0, -y - grow, y + grow) for i, (x, y) in enumerate(steps(sid))])


def well_plan(sid, grow=0.0):
    """Inside of a camera well for grow = 0."""
    return frame(sid, WELL_X[0] - grow, WELL_X[1] + (20 if grow > 0 else grow), -WELL_W[sid] - grow, WELL_W[sid] + grow)


MOUTH = .05                             # front of the upper part of a well. The lens passes there when the camera comes out


def mouth_plan(sid, grow=0.0):
    """Camera well above the height of the lens, wider in front for the lens. The cap and its seal follow this line."""
    g = unary_union([rnd(well_plan(sid), convex=WELL_R), rnd(frame(sid, -14, MOUTH, -11, 11), convex=4.0)])
    return rnd(g, concave=4.0).buffer(grow, 24)


def bay_plan(grow=0.0):
    return box(-A - 5, -BAY - grow, XR - 4 + grow, BAY + grow)


def rnd(g, convex=0.0, concave=0.0):
    """Round the corners of a plan view for a cutter."""
    if concave:
        g = g.buffer(concave, 24).buffer(-concave, 24)
    if convex:
        g = g.buffer(-convex, 24).buffer(convex, 24)
    return g


def largest(g):
    return max(g.geoms, key=lambda q: q.area) if hasattr(g, 'geoms') else g


INSIDE = outline(WALL)                                   # inner face of the outer wall
WALLS_LOW = unary_union([pocket_plan(q, WALL) for q in RAD])
WET = INSIDE.difference(unary_union([WALLS_LOW, bay_plan(WALL)] + [well_plan(q, WELL_T) for q in CAM]))      # open space above the lid level
SEAT = largest(rnd(largest(rnd(WET.intersection(box(-A, -B, A, B)), convex=R_LID)), concave=5.0))        # opening for the lid
LID = SEAT.buffer(-LID_GAP, 24)
RIM_OPEN = LID.buffer(-RIM_W, 24)                       # opening inside the land
SEAL = LID.buffer(-SEAL_AT, 24)
SCREW_LINE = LID.buffer(-SCREW_AT, 24)
# Sealed space below the land. Only what a T-slot cutter reaches from above: 60 mm with a 16 mm neck through the lid opening, 30 mm with a 14 mm neck through the wells
REACH = unary_union([RIM_OPEN.buffer(22.0, 24)] + [rnd(well_plan(q), convex=WELL_R).buffer(8.0, 24) for q in CAM])
REACH = rnd(REACH, concave=15.0)
CAVITY = largest(rnd(INSIDE.intersection(box(XR, -B, XF, B)).difference(WALLS_LOW).intersection(REACH), convex=R_CUT))
