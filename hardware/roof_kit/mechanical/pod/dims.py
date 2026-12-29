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
FAN_Y, FAN_Z = float(FAN['centre'][1]), float(FAN['centre'][2])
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

# ------------------------------------------------------------------ lidar posts and connector
POSTS = [(float(x), float(y)) for x, y in SUP['posts']]                  # on a circle of radius 49.5, so that their screws are free beside the lidar
CONN = tuple(float(v) for v in P.SPEC['interfaces']['vehicle']['pos'])   # centre on the outside of the right side wall

# ------------------------------------------------------------------ housing details
RIM_W, RIM_T = 16.0, 5.0                # land for the lid: width from the lid edge, thickness
LID_GAP = .6                            # between the lid edge and the walls
SEAL_AT, SEAL_W, SEAL_D, CORD = 13.2, 3.6, 2.3, 3.0      # groove in the lid: middle from the lid edge, width, depth, cord
SCREW_AT = 6.0                          # lid screws from the lid edge
R_CUT = 6.0                             # inner vertical corners, for a 12 mm cutter
R_LID = 21.0                            # outer corners of the lid. The seal keeps a radius of 7.8 mm there
WELL_T, WELL_X = 3.0, (-61.0, -1.3)    # camera well: wall, reach behind the front of the lens
WELL_W = dict(C0=14.0, C1=14.0, C2=17.0, C3=17.0, C4=13.0, C5=13.0, C6=17.0, C7=17.0)      # half width. The side cameras look down and need more room, the rear ones sit between fan bay and radar
WELL_TOP, WELL_R = 139.0, 7.0           # upper end of the camera wells below the caps, corner radius
LEDGE, FOOT_X = 104.0, -14.0            # seat of the camera holder: height, reach from the front of the well
CAP_T = 4.0                             # caps on the wells
# window, from the front of the lens: seat plane, glue gap, glass, half width of the recess and its corner radius, half width of the pocket behind it, half width of the clear field inside the black print. The recess has a chamfer of 0.5 mm
WIN = dict(seat=2.2, glue=.3, t=2.0, half=17.2, r=5.0, land=15.0, clear=14.8)
# shift of the clear field and of the glass against the lens, seen from behind the camera: left, up. The side cameras look down, the glass of the rear ones keeps away from the fan bay
WIN_AT = {q: ((0.0, 0.0), (0.0, 0.0)) for q in CAM} | {q: ((0.0, -2.4), (0.0, -2.4)) for q in ('C2', 'C3')} | {q: ((s * 1.2, 0.0), (s * 2.1, 0.0)) for q, s in (('C4', -1), ('C5', 1))}
LENS_R = 7.6                            # barrel of the lens at its front
PUPIL = (5.0, .5)                       # demand on the lens: entrance pupil at most this far behind its front and this far off its axis
DRIVE_PAD, GEL = 2.1, 1.0               # gel over the module: nominal gap, see README.md for the measurement in every unit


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
# Sealed space below the land, in three heights, so that the cutters reach it from above. check.py cuts it again with the tools below and compares.
REACH = unary_union([RIM_OPEN.buffer(22.0, 24)] + [rnd(well_plan(q), convex=WELL_R).buffer(8.0, 24) for q in CAM])
REACH = rnd(REACH, concave=15.0)
CAVITY = largest(rnd(INSIDE.intersection(box(XR, -B, XF, B)).difference(WALLS_LOW).intersection(REACH), convex=R_CUT))
for _g, _r in ((box(-A, 150, 0, B).union(box(-A, -B, 0, -150)), 14.0), (box(0, 140, A, B).union(box(0, -B, A, -140)), 30.0)):      # these corners lie further below the land: larger radius
    CAVITY = largest(rnd(CAVITY.difference(_g).union(rnd(CAVITY, convex=_r).intersection(_g)), convex=R_CUT))
Z_MID, Z_SLOT, Z_BOSS = 60.0, 74.0, 85.0      # up to the first height the whole plan view is open, above the second one the T-slot cutters work, above the third one they go round the bosses of the lid screws
MILL = 6.0                              # radius of the end mill for the space below Z_SLOT, tilted by up to 45 degrees
SLOTS = ((30.0, 8.0, 10.0), (22.0, 5.0, 8.0), (15.0, 6.0, 8.0))      # T-slot cutters: radius of the disc, radius of the neck, height of the disc. The small one also goes down through the wells of the side cameras


def swept(free):
    """What the T-slot cutters clear in the plan view of a height. The neck stays in the opening through which the disc came down, the disc in the free space."""
    out = []
    for r, n, _ in SLOTS:
        for way in (RIM_OPEN, *(rnd(frame(q, WELL_X[0], FOOT_X, -WELL_W[q], WELL_W[q]), convex=WELL_R) for q in CAM)):
            if way.buffer(-r).is_empty:
                continue
            c = free.buffer(-r, 24).intersection(way.buffer(-n, 24))
            out += [g.buffer(r, 24) for g in (c.geoms if hasattr(c, 'geoms') else [c]) if not g.is_empty]
    return largest(unary_union(out)).buffer(0)
