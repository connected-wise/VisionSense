"""Metal frame of the working pod C2: base plate, posts, lid ring, camera posts, radar feet, fan plate and the lugs for the rails.

The model takes every place from ../../mechanical/pod, so it follows changes of the pod model when it runs again.
Set RK1_MODEL to another folder with mechanical/ and spec/ in it to use a different version of the pod model.
Coordinates are those of the pod: x forward, y left, z up, origin on the top of the crossbars below the axis of the lidar, mm.

    python c2_frame.py          builds all parts, prints their size and mass

c2_check.py proves it against the pod model, drawings.py writes STEP, DXF and the drawing.
"""
import math
import os
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
KIT = Path(os.environ.get('RK1_MODEL') or HERE.parents[1]).resolve()
for _d in ('mechanical/pod', 'mechanical/cad'):
    if str(KIT / _d) not in sys.path:
        sys.path.insert(0, str(KIT / _d))

from shape import *                                      # noqa: E402  sets the search path of the pod model
import body as Q                                         # noqa: E402
import hardware                                          # noqa: E402
import mounts as M                                       # noqa: E402
from hardware import A2, A4, CORE, Screw                 # noqa: E402
from shapely.geometry import LineString, Point           # noqa: E402

# ------------------------------------------------------------------ heights
T_PLATE, T_RING, T_SHEET, T_FAN = 8.0, 5.0, 3.0, 2.0
PB, PT = Z0, Z0 + T_PLATE                                # base plate: underside at the height of the housing floor
RB, RT = ZS - T_RING, ZS                                 # ring: its top is the seat of the lid
RELIEF = (188.0, 97.0, 3.0)                              # step below the front edge over the rails: from x, from y, depth. The edge comes down to the rails when the rear is lifted out
DEPTH = 7.0                                              # depth of all blind threads in the plate, 1 mm of metal stays below
POST_L = RB - PT

# ------------------------------------------------------------------ plan view
EDGE = 2.5                                               # plate edge behind the outline of the pod: room for the skirt of the printed walls
STRIP, FOOT_IN = 8.0, 6.0                                # width of the seal strip below the walls, reach of the wall foot inwards from its middle line
LEG = (-46.0, -24.0, 7.0)                                # foot of a camera post in the frame of its camera: from, to, half width
HEAD_W, HEAD_Z = 12.5, 96.0                              # head of a camera post: half width, underside
FRONT_CAMS, SIDE_CAMS = ('C0', 'C1', 'C4', 'C5'), ('C2', 'C3')
SEAL_FOOT = rnd(unary_union([CAVITY.buffer(-4.5)] + [frame(q, LEG[0] - 15, LEG[1] + 5.5, -LEG[2] - 5.5, LEG[2] + 5.5) for q in FRONT_CAMS]), convex=4.0, concave=4.0)      # middle line of the strip
SEAL_FOOT = largest(SEAL_FOOT)
BAND = SEAL_FOOT.buffer(STRIP / 2).difference(SEAL_FOOT.buffer(-STRIP / 2))
FREE_IN = SEAL_FOOT.buffer(-FOOT_IN)                     # inside of this line the walls have nothing on the plate
NOTCH = box(182.5, -74, 230, 74)                         # the front radar reaches 5 mm below the top of the plate
TROUGH = box(-230, -40.5, -184.5, 64.5)                  # plugs of the fans, open to the rear edge
CAR_LOW = box(-42.3, -29.3, -18.7, -5.3)                 # room below RK-CAR
PLATE_PLAN = largest(rnd(outline(EDGE).difference(NOTCH), convex=3.0, concave=3.0))

# ------------------------------------------------------------------ posts below the ring: middle of the two screws, side that looks outwards
BAR = (30.0, 12.0, 5.2, 18.0)                            # flat bar: width, thickness, screws from the inner face, distance of the screws
POST_AT = [((-60.0, 175.0), (0, 1)), ((58.0, 115.1), (0, 1)), ((140.4, 12.0), (1, 0)), ((58.0, -115.6), (0, -1)), ((36.0, -175.0), (0, -1)), ((-42.0, -175.0), (0, -1)),
           ((-97.7, -148.7), (-1, 0)), ((-131.2, 55.0), (-1, 0)), ((-111.8, 118.6), (0, 1))]      # the countersinks stay clear of the cord of the lid


def post_plan(i, grow=0.0):
    (x, y), (nx, ny) = POST_AT[i]
    w, t, e, _ = BAR
    a, b = -e - grow, t - e + grow
    h = w / 2 + grow
    u, v = sorted((a * (nx + ny), b * (nx + ny)))
    return box(x + u, y - h, x + v, y + h) if nx else box(x - h, y + u, x + h, y + v)


def post_screws(i):
    (x, y), (nx, ny) = POST_AT[i]
    d = BAR[3] / 2
    return [(x, y + d), (x, y - d)] if nx else [(x + d, y), (x - d, y)]


def post(i):
    """C2-03: flat bar with two through holes. The screws clamp ring, post and plate."""
    return prism(post_plan(i), PT, RB).cut(comp([cyl((*p, PT - 1), (0, 0, 1), 2.25, POST_L + 2) for p in post_screws(i)]))


# ------------------------------------------------------------------ things that move a little against the housing
MOVED = {(140, 20): (140, 40), (-20, -185): (-6, -178), (-90, 170): (-95, 172), (30, -175): (62, -175), (45, 120): (33, 117), (45, -110): (34, -112)}      # some bases for cable ties make room for posts
BASES = [next((v for k, v in MOVED.items() if math.dist(k, p) < 5), tuple(p)) for p in Q.BASES]
GROUND = (-72.0, -172.0)                                 # earth stud
SHIFT = {'fan_plug_0': (0, 23, 0), 'fan_plug_1': (0, 23, 0)}      # the plugs of the fans lie beside the lug for the sling

# ------------------------------------------------------------------ lugs. Working faces come from body.body_lugs()
FZ, FW = 29.0, 14.0                                      # flange of a lug: underside, half width
CB = 3.0                                                 # counterbore for the head
YH, YT = 82.0, 153.5                                     # middle of front lug and rear stop, middle of the toe
below = lambda s, *b: wp(s.val() if isinstance(s, cq.Workplane) else s).intersect(bx(*b, 0, PB))
LUG_X = {'front': [(x, YH + a) for x in (124, 140, 156) for a in (7, -7)], 'stop': [(x, YH) for x in (-165, -148)], 'toe': [(-150, YT)] + [(x, YT + a) for x in (-127, -108) for a in (6, -6)],
         'striker': [(-150, 0), (-130, 0)], 'sling': [(x, -50 + a) for x in (-170, -148) for a in (7, -7)]}


def lug(kind):
    """Left one of a pair, or the single one. Flange below the plate, screws M6 from below into blind threads of the plate."""
    if kind == 'front':
        s = below(Q.body_lugs(), 150, 205, 60, 100).union(bx(116, 167, YH - FW, YH + FW, FZ, PB))
    elif kind == 'stop':
        s = below(Q.body_lugs(), -190, -173.9, 60, 100).union(bx(-176, -139, YH - 9, YH + 9, FZ, PB)).cut(poly_xz([(-174, 0), (-183, 22.5), (-186, 28.5), (-186, 45), (-200, 45), (-200, 0)], 50, 120))
    elif kind == 'toe':
        s = below(Q.body_lugs(), -180, -125, 141, 170)
        s = s.union(wp(s.val().mirror('XZ', (0, YT, 0))), clean=False).union(bx(-140, -100, YT - 12, YT + 12, FZ, PB), clean=False)      # both sides alike: one part for left and right
    elif kind == 'striker':
        s = below(Q.striker(), -180, -159, -13, 13).union(bx(-161, -122, -12, 12, FZ, PB))
    else:
        s = below(Q.sling_lug(), -207, -181, -57, -43).union(bx(-183, -139, -50 - FW, -50 + FW, FZ, PB))
    for x, y in LUG_X[kind]:
        z = 3.0 if (kind == 'toe' and x == -150) else FZ
        s = s.cut(cyl((x, y, z - 5), (0, 0, 1), 3.3, 60).union(cyl((x, y, z - 5), (0, 0, 1), 5.5, FZ + CB - z + 5)), clean=False)
    return s


PAIRS = ('front', 'stop', 'toe')

# ------------------------------------------------------------------ holder of the connector for the car
CONN_OUT = 9.0                                           # the connector stands this much further out than in the housing: its flange is lower than the top of the plate
CONN_X = [(CONN[0] + a, -180.0) for a in (14.0, -14.0)]  # M4 from below, slots 4.5 x 8.5
CONN_FOAM = 2.0                                          # pressed foam between the holder and the printed wall
WALL_AT_CONN = CONN[1] - CONN_OUT + T_SHEET + CONN_FOAM  # outer face of the printed wall there


def conn_holder():
    """C2-15: the flange of the connector sits on this sheet, its foot on the underside of the plate. The cable does not hang on a printed wall, and the shell has earth."""
    s = angle(-CONN[1] + CONN_OUT, -1, PB - T_SHEET, CONN[2] + 24, 23.5, 23.5, -CONN[1] + CONN_OUT - 170, T_SHEET)
    s = wp(s.val().rotate((0, 0, 0), (0, 0, 1), -90).translate((CONN[0], 0, 0)))
    s = s.cut(cyl((CONN[0], CONN[1] - 30, CONN[2]), (0, 1, 0), 20.1, 30)).cut(comp([cyl((CONN[0] + a, CONN[1] - 30, CONN[2] + b), (0, 1, 0), CORE['M3'] / 2, 30) for a in (19.05, -19.05) for b in (19.05, -19.05)]))
    return s.cut(fuse([rbx(x - 2.25, x + 2.25, y - 4.25, y + 4.25, PB - 5, PB + 1, 2.2, 'Z') for x, y in CONN_X]))


# ------------------------------------------------------------------ camera posts
def cam_post(q=None):
    """C2-04: the same part for all six cameras. Two screws from above through the open well. Without q: in the upright frame of the camera, z of the pod."""
    a, b, w = LEG
    s = bx(a, b, -w, w, PT, HEAD_Z + 1).union(bx(a, WELL_X[1] - .3, -HEAD_W, HEAD_W, HEAD_Z, LEDGE).edges('|Z').fillet(6.0))
    s = s.union(bx(b - .5, b + 4, -w, w, HEAD_Z - 4, HEAD_Z + 1).cut(cyl((b + 4, -w - 1, HEAD_Z - 4), (0, 1, 0), 4.0, 2 * w + 2)))      # fillet
    for x in CAM_X:
        s = s.cut(cyl((x, 0, PT - 1), (0, 0, 1), 2.75, 80)).cut(cyl((x, 0, LEDGE - 10), (0, 0, 1), 4.75, 20))
    for p in Q.HOLD_X:
        s = s.cut(cyl((*p, LEDGE + 1), (0, 0, -1), CORE['M2.5'] / 2, 8.0))
    s = s.cut(cyl((-8.0, 0, LEDGE + 1), (0, 0, -1), 1.5, 7.0))
    return s if q is None else yaw(s.translate((0, 0, -P.SENS[q]['pos'][2])), q)


CAM_X = (-40.0, -30.0)


# ------------------------------------------------------------------ heat block below RK-CAR
BLOCK = {'drive': 6, 'p1': 7, 'p2': 8, 'p3': 9}          # numbers in body.RAISED
BLOCK_X = [(-7.5, 20.0), (18.0, -23.0), (-29.5, -45.0), (-48.25, -20.0)]


def heat_block():
    """C2-05: four steps for the gap pads of the drive and of three parts of RK-CAR."""
    s = []
    for i in BLOCK.values():
        a, b, c, d, h = Q.RAISED[i]
        s.append(bx(a, b, c, d, PT, ZF + h))
    r = {k: Q.RAISED[i] for k, i in BLOCK.items()}
    s.append(bx(r['p2'][1] - 1, r['drive'][0] + 1, r['drive'][2], r['p2'][3], PT, PT + 6))                         # bridges between the steps
    s.append(bx(r['drive'][1] - 1, r['p1'][0] + 1, r['p1'][2], r['p1'][3], PT, PT + 6))
    s.append(bx(r['p3'][0], r['p2'][0] + 1, r['p2'][3] - 10, r['p3'][2] + 1, PT, PT + 6))
    s = fuse(s)
    return s.cut(comp([cyl((*p, PT - 1), (0, 0, 1), 2.25, 40) for p in BLOCK_X])).cut(comp([cyl((*p, PT + 4), (0, 0, 1), 4.0, 40) for p in BLOCK_X])).clean()


# ------------------------------------------------------------------ sheet parts
BEND_K = .44                                             # share of the thickness where the length stays the same when it is bent, usual value for a radius equal to the thickness (from memory)


def angle(xf, side, z0, z1, half, foot, reach, t):
    """Bent sheet: upright with its outer face at x = xf, foot on z0 that goes 'reach' mm to 'side'. Radius inside t, outside 2 t. half and foot: half widths."""
    m = lambda a, b: sorted((xf + side * a, xf + side * b))
    up = bx(*m(0, t), -half, half, z0, z1).cut(comp([bx(*m(-1, t + 1), *sorted((sy * foot, sy * (half + 9))), z0 - 1, z0 + 2 * t + 2) for sy in (1, -1)])) if half > foot else bx(*m(0, t), -half, half, z0, z1)
    s = up.union(bx(*m(0, reach), -foot, foot, z0, z0 + t))
    s = s.union(bx(*m(t - .1, 2 * t), -foot, foot, z0 + t - .1, z0 + 2 * t).cut(cyl((xf + side * 2 * t, -300, z0 + 2 * t), (0, 1, 0), t, 600)))
    return s.cut(bx(*m(-.1, 2 * t), -300, 300, z0 - .1, z0 + 2 * t).cut(cyl((xf + side * 2 * t, -300, z0 + 2 * t), (0, 1, 0), 2 * t, 600)))


def radar_size(q):
    """Depth, half height, half width of the sheet, half width of the foot."""
    v = P.SENS[q]['size']
    return v[2], min(v[:2]) / 2, *((65.0, 64.0) if q == 'R0' else (33.4, 28.7))


FOOT_L, FOOT_D = 15.0, 10.5                              # reach of the foot, middle of its screws behind the radar
WINDOW = (12.0, 16.0, 13.0)                              # metal beside, below and above the opening behind the radar


def radar_foot(q):
    """C2-11, C2-12: sheet behind the radar as RK1-126 and 127, but it stands on the plate. The holes for the radar follow its drawing, which is not at hand."""
    d, h, b, f = radar_size(q)
    z0 = PT - P.SENS[q]['pos'][2]
    s = angle(-d, -1, z0, h - 1, b, f, FOOT_L, T_SHEET).cut(rbx(-d - 9, -d + 5, -b + WINDOW[0], b - WINDOW[0], -h + WINDOW[1], h - WINDOW[2], 6, 'X'))
    return wp(at(s.cut(comp([cyl((-d - FOOT_D, y, z0 - 1), (0, 0, 1), 2.25, 9) for y in NUTS[q]])), q))


def nut_strip(q):
    """C2-14: flat bar 8 x 6 mm with threads M4. Lies on the foot of the radar, the screws come from below through plate and foot."""
    d, _, _, f = radar_size(q)
    z = PT - P.SENS[q]['pos'][2] + T_SHEET
    return wp(at(bx(-d - FOOT_D - 4, -d - FOOT_D + 4, -f + 1, f - 1, z, z + 6).cut(comp([cyl((-d - FOOT_D, y, z - 1), (0, 0, 1), CORE['M4'] / 2, 9) for y in NUTS[q]])), q))


NUTS = {q: (54.0, 18.0, -18.0, -54.0) if q == 'R0' else (23.0, 6.0, -6.0, -23.0) for q in RAD}
FOOT_Y = {'R0': NUTS['R0'], 'R1': (23.0, -23.0), 'R2': (23.0, -23.0), 'R3': (23.0, 6.0), 'R4': (-6.0, -23.0)}      # screws: at the rear the toes for the levers cover the other places
radar_foot_at = lambda q: [spot(q, -P.SENS[q]['size'][2] - FOOT_D, y) for y in FOOT_Y[q]]

FAN_FOOT = [(-169.5, y) for y in (70.0, 28.0, -28.0, -70.0)]
FAN_REACH, FAN_HALF = 15.5, 77.0


def fan_plate():
    """C2-13: takes the place of the printed shroud RK1-128. Sheet in front of both fans with press nuts, its foot stands on the plate."""
    x0, t = Q.SHROUD[0], T_FAN
    s = angle(x0, 1, PT, COVER[0] - .3, BAY - .3, FAN_HALF, FAN_REACH, t)
    s = s.cut(comp([cyl((x0 - 1, sy * FAN_Y, FAN_Z), (1, 0, 0), 38, 6) for sy in (1, -1)]))
    s = s.union(fuse([cyl((x0 + t - .01, y, z), (1, 0, 0), 3.9, 3.0) for y, z, _ in M.fan_screws()]))
    s = s.cut(comp([cyl((x0 - 1, y, z), (1, 0, 0), CORE['M4'] / 2, 12) for y, z, _ in M.fan_screws()]))
    s = s.cut(comp([rbx(x0 - 1, x0 + 7, *FAN_SLOT(y), 3, 'X') for y in (45.0, -45.0)]))          # cables of the fans
    return s.cut(comp([cyl((*p, PT - 1), (0, 0, 1), 2.25, 9) for p in FAN_FOOT]))


FAN_SLOT = lambda y: (y - 4, y + 4, PT + 6.5, PT + 14)


# ------------------------------------------------------------------ ring
TABS = [post_plan(i, 2.5).intersection(LID) for i in range(len(POST_AT))]
RING_PLAN = largest(rnd(LID.difference(RIM_OPEN).union(unary_union(TABS)), concave=5.0).intersection(LID))
RING_PLAN = RING_PLAN.buffer(0)


def lid_ring():
    """C2-02: seat of the lid. Laser cut, 22 threads M4 for the lid, countersunk holes over the posts."""
    s = prism(RING_PLAN, RB, RT).cut(comp([cyl((*p, RB - 1), (0, 0, 1), CORE['M4'] / 2, 7) for p in Q.LID_X]))
    return s.cut(comp([csink((*p, RT), (0, 0, -1), 2.25, T_RING + 1, 4.0 + SINK) for i in range(len(POST_AT)) for p in post_screws(i)]))


SINK = .8                                                # the heads of the post screws lie this much below the ring


# ------------------------------------------------------------------ screws of the walls, from below into inserts in the printed foot
def wall_screws(n=18):
    """Evenly along the middle line of the strip, moved away from lugs, from the step at the front edge, from the feet of the radars, from the cable glands and from the joints of the printed quarters at x = 0 and y = 0."""
    keep = [box(*r).buffer(6.5) for r in ((116, YH - FW, 205, YH + FW), (-190, YH - 9, -138, YH + 9), (-180, YT - 12, -100, YT + 12), (-180, -13, -122, 13), (-207, -64, -139, -36))]
    keep = keep[:3] + [box(b.bounds[0], -b.bounds[3], b.bounds[2], -b.bounds[1]) for b in keep[:3]] + keep[3:]
    keep += [box(CONN[0] - 30, -230, CONN[0] + 30, -163)] + [box(RELIEF[0] - 6, min(sy * (RELIEF[1] - 6), sy * 230), 230, max(sy * (RELIEF[1] - 6), sy * 230)) for sy in (1, -1)]
    keep += [Point(p).buffer(9) for q in RAD for p in radar_foot_at(q)] + [box(-250, -14, 250, 14), box(-14, -250, 14, 250)]
    keep += [LineString([move(p, d, -6)[:2], move(p, d, 26)[:2]]).buffer(13 if m == 12 else 16) for p, d, m in Q.GL.values()]
    keep = unary_union(keep)
    line = SEAL_FOOT.exterior
    L_ = line.length
    ok = [s for s in np.arange(0, L_, 1.0) if not keep.contains(line.interpolate(s))]
    best = None
    for s0 in np.arange(0, L_ / n, 4.0):
        pts = [min(ok, key=lambda s: abs((s - s0 - i * L_ / n + L_ / 2) % L_ - L_ / 2)) for i in range(n)]
        pts = sorted(set(pts))
        gap = max((b - a) % L_ for a, b in zip(pts, pts[1:] + pts[:1])) if len(pts) == n else 1e9
        if best is None or gap < best[0]:
            best = gap, pts
    return [(p.x, p.y) for p in map(line.interpolate, best[1])], best[0]


WALL_X, WALL_GAP = wall_screws()

# ------------------------------------------------------------------ room that the frame keeps free for the printed walls: plan and heights. The split step may use all of it
STRIP_Z = (PT, PT + 2.0)                                 # EPDM strip 8 x 3 mm, pressed to 2 mm
LEDGE_Z = (RB - 6.0, RB)                                 # ledge below the ring with 3 mm of foam on it
WELL_LEGS = unary_union([frame(q, LEG[0] - 1.5, LEG[1] + 1.5, -LEG[2] - 1.5, LEG[2] + 1.5) for q in CAM])
BOARD = box(*(f(a[i] for a in Q.PWR_X) + v for f, v in ((min, -5.0), (max, 5.0)) for i in (0, 1)))      # RK-PWR with 1 mm around it, it stands lower than the foot of the walls
ROOM = {'foot of the walls': (SEAL_FOOT.buffer(STRIP / 2).difference(FREE_IN).difference(WELL_LEGS).difference(BOARD), PT, PT + 6.0),
        'bosses of the inserts': (unary_union([Point(p).buffer(4.9) for p in WALL_X]), PT, PT + 12.0),
        'pad of the wall behind the connector': (box(CONN[0] - 25, WALL_AT_CONN, CONN[0] + 25, -B + EDGE - .3), PB + 4.0, CONN[2] + 24),
        'wall beside the closed space': (CAVITY.buffer(3.0).difference(CAVITY.buffer(-1.0)).difference(WELL_LEGS), PT, RB),
        'ledge below the ring': (LID.buffer(.6).difference(LID.buffer(-10.5)).difference(unary_union([post_plan(i, 1.0) for i in range(len(POST_AT))] + [WELL_LEGS])), *LEDGE_Z)}

# ------------------------------------------------------------------ plate
THREADS = [  # blind threads from above: use, size, places, height of the mouth
    ('RK-PWR', 'M3', Q.PWR_X, PT), ('RK-NET', 'M2.5', Q.NET_X + [Q.NET_MID], PT), ('RK-CAR', 'M2', [p for p in Q.CAR_X if p != Q.CAR_PIN], PT - .4), ('RK-CAR, pin', 'M3', [Q.CAR_PIN], PT - .4),
    ('camera shelves', 'M3', [p for v in Q.SHELF_X.values() for p in v], PT - .3), ('inside fan', 'M4', [(Q.IFAN['c'][0] + a, Q.IFAN['c'][1] + b) for a in (25, -25) for b in (25, -25)], PT), ('bases for cable ties', 'M3', BASES, PT),
    ('earth stud', 'M5', [GROUND], PT), ('posts', 'M4', [p for i in range(len(POST_AT)) for p in post_screws(i)], PT), ('camera posts', 'M5', [spot(q, x) for q in CAM for x in CAM_X], PT), ('heat block', 'M4', BLOCK_X, PT),
    ('fan plate', 'M4', FAN_FOOT, PT)]
LUG_THREADS = [((x, y * sy)) for k, v in LUG_X.items() for x, y in v for sy in ((1, -1) if k in PAIRS else (1,))]      # M6 from below
FLUSH = {'radar feet': [p for q in RAD for p in radar_foot_at(q)]}                                                       # M4 countersunk from below, through holes
WALL_HOLE = (5.8, 9.8, 2.6)                              # printed walls: through hole, counterbore for the button head and its depth. 0.9 mm of play to each side, because ASA grows up to 0.8 mm more than the plate
BARS = [(x, 45.0, 45.0, 300.0) for x in (-70.0, 80.0)]          # wooden bars below the plate on the bench: x of the middle, width, height, length across the car. The lugs reach 39 mm below the plate
DRAIN = [p[:2] for p, _ in Q.DRAINS[:2]]
LIGHT = (box(-140, -90, 128, 90), 3.0)                   # pocket that only saves mass: field and depth. Full thickness stays below the lugs, at threads, posts and gap pads


def light_plan(cutter=5.0):
    keep = [Point(p).buffer(6.5) for _, _, v, _ in THREADS for p in v] + [Point(p).buffer(6.5) for p in LUG_THREADS] + [post_plan(i, 3) for i in range(len(POST_AT))]
    keep += [box(a - 3, c - 3, b + 3, d + 3) for a, b, c, d, _ in Q.RAISED] + [CAR_LOW.buffer(2), TROUGH.buffer(4)]
    g = FREE_IN.buffer(-3).intersection(LIGHT[0]).difference(unary_union(keep)).buffer(-cutter).buffer(cutter)
    return [q.simplify(.02) for q in (g.geoms if hasattr(g, 'geoms') else [g]) if q.area > 1500]


def plate():
    """C2-01: set-up 1 from above (outline, pockets, threads), set-up 2 from below (countersinks, threads for the lugs)."""
    s = prism(PLATE_PLAN, PB, PT)
    s = s.cut(comp([bx(RELIEF[0], 230, *sorted((sy * RELIEF[1], sy * 230)), PB - 5, PB + RELIEF[2]) for sy in (1, -1)]))
    for g, z in ((TROUGH, ZF), (CAR_LOW, ZF + .5)):
        a, b, c, d = g.bounds
        s = s.cut(bx(a, c, b, d, z, PT + 5).edges('|Z').fillet(3))
    s = s.cut(comp([prism(q, PT - LIGHT[1], PT + 5) for q in light_plan()]))
    for _, m, pts, z in THREADS:
        s = s.cut(comp([cyl((*p, z + .01), (0, 0, -1), CORE[m] / 2, DEPTH - (PT - z)) for p in pts]))
        if z < PT:
            s = s.cut(comp([cyl((*p, z), (0, 0, 1), 4.0, 5) for p in pts]))
    s = s.cut(comp([cyl((*p, PB - .01), (0, 0, 1), CORE['M6'] / 2, DEPTH) for p in LUG_THREADS] + [cyl((*p, PB - .01), (0, 0, 1), CORE['M4'] / 2, DEPTH) for p in CONN_X]))
    s = s.cut(comp([csink((*p, PB), (0, 0, 1), 2.25, T_PLATE + 2, 4.2) for v in FLUSH.values() for p in v]))
    s = s.cut(comp([cyl((*p, PB - 1), (0, 0, 1), WALL_HOLE[1] / 2, WALL_HOLE[2] + 1) for p in WALL_X])).cut(comp([cyl((*p, PB - 1), (0, 0, 1), WALL_HOLE[0] / 2, 20) for p in WALL_X]))
    s = s.cut(comp([cyl((*p, PB - 1), (0, 0, 1), 3.0, 20) for p in DRAIN]))
    return s


# ------------------------------------------------------------------ list
NAMES = {  # name of the part: number, text, material, made from
    'plate': ('C2-01', 'base plate', '6061', 'plate 8 mm, EN AW-6082-T6 or 6061-T6'), 'lid_ring': ('C2-02', 'lid ring', '6061', 'plate 5 mm, laser cut, EN AW-6082-T6 or 6061-T6'), 'post': ('C2-03', 'post', '6061', 'flat bar 30 x 12 mm'),
    'cam_post': ('C2-04', 'camera post', '6061', 'plate or bar 30 x 50 x 60 mm'), 'heat_block': ('C2-05', 'heat block', '6061', 'plate 15 mm'), 'lug_front': ('C2-06', 'front lug', '6061', 'bar 35 x 35 mm'),
    'lug_stop': ('C2-07', 'rear stop', '6061', 'bar 30 x 25 mm'), 'lug_toe': ('C2-08', 'toe for the lever', '6061', 'bar 45 x 30 mm'), 'lug_striker': ('C2-09', 'striker for the rear catch', '6061', 'bar 30 x 25 mm'),
    'lug_sling': ('C2-10', 'lug for the sling', '6061', 'bar 35 x 35 mm'), 'radar_foot_r0': ('C2-11', 'foot of the front radar', '5052', 'sheet 3 mm, one bend'), 'nut_strip': ('C2-14', 'nut strip for the radar feet, two lengths', '6061', 'flat bar 8 x 6 mm'), 'radar_foot': ('C2-12', 'foot of a corner radar', '5052', 'sheet 3 mm, one bend'),
    'fan_plate': ('C2-13', 'fan plate', '5052', 'sheet 2 mm, one bend'), 'conn_holder': ('C2-15', 'holder of the connector', '304', 'stainless sheet 3 mm, one bend')}


def number(n):
    """Entry of NAMES for a part of build()."""
    return NAMES[n if n in NAMES else re.sub(r'_(\d|[cr]\d)$', '', n)]


def spacers():
    """Bought spacers below boards and shelves, one compound for each kind: name, text, shape."""
    tube = lambda pts, z0, z1, ro, ri: comp([cyl((*p, z0), (0, 0, 1), ro, z1 - z0).cut(cyl((*p, z0 - 1), (0, 0, 1), ri, z1 - z0 + 2)) for p in pts])
    return [('spacer_pwr', '8 spacers M3, 2 mm, 6 mm wide', tube(Q.PWR_X, PT, Q.PWR_Z, 3.0, 1.6)), ('spacer_net', '5 spacers M2.5, 4 mm, 5 mm wide', tube(Q.NET_X + [Q.NET_MID], PT, Q.NET_Z, 2.5, 1.35)),
            ('spacer_car', '5 spacers M2 or M2.5, 8 mm, 5 mm wide', tube(Q.CAR_X, PT - .4, Q.CAR_Z, 2.5, 1.25)), ('spacer_shelf', '8 spacers M3, 10 mm, 5.5 mm wide', tube([p for v in Q.SHELF_X.values() for p in v], PT - .3, Q.SHELF_Z - SHELF_T, 2.75, 1.6)),
            ('spacer_fan', '4 spacers M4, 5 mm, 8 mm wide', tube([(Q.IFAN['c'][0] + a, Q.IFAN['c'][1] + b) for a in (25, -25) for b in (25, -25)], PT, Q.IFAN['z'][0], 4.0, 2.15))]


def screws():
    """Screws of the frame, in the form of mechanical/pod/hardware.py."""
    up, dn = (0, 0, 1), (0, 0, -1)
    v = lambda pts, z, d: [((*p, z), d) for p in pts]
    S = Screw
    lugz = lambda k: [((x, y * sy, FZ + CB), up) for x, y in LUG_X[k] for sy in ((1, -1) if k in PAIRS else (1,))]
    return [
        S('c2_lug_screws', 'lugs on the plate, from below', 'cap', 'M6', 16, [q for k in LUG_X for q in lugz(k)], 'plate', PB - FZ - CB, 8.0, 1, A2, min_engage=5.8),
        S('c2_conn_holder_screws', 'holder of the connector, from below', 'cap', 'M4', 8, v(CONN_X, PB - T_SHEET, up), 'plate', T_SHEET, 2.0, 6, A4, min_engage=4.8),
        S('c2_block_screws', 'heat block', 'cap', 'M4', 10, v(BLOCK_X, PT + 4, dn), 'plate', 4.0, 2.0, 2, A2, min_engage=5.5),
        S('c2_fan_plate_screws', 'fan plate', 'cap', 'M4', 8, v(FAN_FOOT, PT + T_FAN, dn), 'plate', T_FAN, 2.0, 2, A4, min_engage=4.8),
        S('c2_wall_screws', 'printed walls, from below', 'button', 'M4', 16, v(WALL_X, PB + WALL_HOLE[2], up), 'printed', STRIP_Z[1] - PB - WALL_HOLE[2], .6, 3, A4, min_engage=6.0),
        S('c2_ring_screws', 'ring and posts on the plate', 'csk', 'M4', 50, v([p for i in range(len(POST_AT)) for p in post_screws(i)], RT - SINK, dn), 'plate', RT - SINK - PT, 2.5, 4, A2, min_engage=4.8),
        S('c2_cam_post_screws', 'camera posts, from above through the wells', 'cap', 'M5', 50, v([spot(q, x) for q in CAM for x in CAM_X], LEDGE - 10, dn), 'plate', LEDGE - 10 - PT, 4.0, 5, A2, min_engage=5.8),
        S('c2_radar_foot_screws', 'feet of the radars, from below', 'csk', 'M4', 16, v(FLUSH['radar feet'], PB, up), 'nut_strip', T_PLATE + T_SHEET, 2.0, 9, A4, min_engage=4.8)]


def build():
    """All metal parts of the frame: name -> solid in the frame of the pod."""
    out = {'plate': plate(), 'lid_ring': lid_ring(), 'heat_block': heat_block(), 'fan_plate': fan_plate(), 'conn_holder': conn_holder()}
    out.update({f'post_{i}': post(i) for i in range(len(POST_AT))})
    out.update({f'cam_post_{q.lower()}': cam_post(q) for q in CAM})
    for k in LUG_X:
        s = lug(k)
        out.update({f'lug_{k}_{i}': mirror(s, sy) for i, sy in enumerate((1, -1))} if k in PAIRS else {f'lug_{k}': s})
    out.update({f'radar_foot_{q.lower()}': radar_foot(q) for q in RAD})
    out.update({f'nut_strip_{q.lower()}': nut_strip(q) for q in RAD})
    return out


DENS = {'6061': 2.70e-6, '5052': 2.68e-6, '304': 7.9e-6}


if __name__ == '__main__':
    tot = 0
    for n, s in build().items():
        k = s.val().Volume() * DENS[number(n)[2]]
        b = s.val().BoundingBox()
        tot += k
        print(f'{number(n)[0]} {n:18s} {k * 1e3:7.0f} g  {b.xmin:7.1f} {b.xmax:7.1f} {b.ymin:7.1f} {b.ymax:7.1f} {b.zmin:6.1f} {b.zmax:6.1f}  solids {len(s.val().Solids())} valid {s.val().isValid()}')
    print(f'total {tot:.2f} kg | wall screws every {WALL_GAP:.0f} mm at most, line {SEAL_FOOT.exterior.length:.0f} mm')
