"""RK1-101: the housing, milled from one block. Everything that touches it takes its positions from here.

Setups: 1 from above, 2 from below (lugs, underside), 3 to 9 the five radar pockets and the two sides with the windows and the connector, 10 the rear.
"""
from shape import *

# ------------------------------------------------------------------ positions of bosses, board screws in the kit frame
CAR_X = [P.c2k(*h) for h in P.HOLES['RK-CAR']]
CAR_PIN = CAR_X[1]                                       # below the SFP cage: no screw from above, a stud in the spacer stands in a hole
CAR_J2 = min(CAR_X, key=lambda p: math.dist(p, (-47, 5)))      # stands 13 mm in front of RK-PWR
_n = lambda xb, yb: P.c2k(P.LAYOUT['RK-NET']['x'][0] + xb, P.LAYOUT['RK-NET']['y'][0] + yb)
_p = lambda xb, yb: P.c2k(P.LAYOUT['RK-PWR']['x'][0] + xb, P.LAYOUT['RK-PWR']['y'][0] + yb)
NET_X = [_n(*h) for h in ((3.3, 3.3), (60.7, 3.3), (3.1, 146.8), (60.9, 146.8))]
NET_MID = _n(29.80, 63.21)                               # standoff between RK-NET and RK-CAR
PWR_X = [_p(*h) for h in ((4, 4), (49.6, 4.4), (102.4, 4.4), (156, 4), (4, 86), (49.6, 85.9), (102.4, 85.9), (156, 86))]
PWR_POST = PWR_X[7]                                      # 19 mm below the land of the lid: a hexagon spacer that a spanner turns above the parts
CAR_Z = P.CAR_BOT - 8.0                                  # lower end of the 8 mm spacers on RK-CAR
NET_Z, PWR_Z = P.NET_TOP - P.PCB_T, P.PWR_TOP - P.PCB_T
SHELF_Z = P.CAM_TOP - P.PCB_T - STANDOFF                 # top of the camera shelves
SHELF_X = {'A': [(-26.5, 124), (8, 117.5), (-12, 172), (8, 172)], 'B': [(56, -40), (56, -64), (119.5, -41), (119.5, -65)]}
IFAN = dict(c=(84.0, 36.0), z=(55.0, 80.0), p=25.0, s=60.0)      # inside fan, half the hole pitch
RAISED = [  # raised floors below the gap pads: x0, x1, y0, y1, height above the floor
    (-145, -65, -73, -13, 4), (-122, -98, -109, -72, 4), (-103.5, -88.5, 11, 35, 4), (-72, -46, 55, 81, 5), (-35, -11, 49, 75, 5), (-13, 17.5, 93, 110, 6), (-18.5, 3.5, -42, 28, 12.8),
    (5, 31, -36, -10, 18.1), (-39, -20, -58, -29.5, 16.6), (-54, -42.5, -29.5, -3, 17.6)]      # P10, P11, P12, P6, P7, P8, drive, P1, P2, P3
BASES = [(140, 20), (140, -40), (110, -100), (45, -110), (-20, -115), (-20, -185), (30, -175), (-90, 170), (45, 120), (55, 165)]     # screwed bases for cable ties, M3, in before the boards
GROUND = (-45.0, -178.0)                                 # stud for the screens and the metal of the housing
# passages: name, point on the axis in the wall, direction to the dry side, thread, length of the boss on the dry side
GL = {}
for _q in RAD:
    _s = P.SENS[_q]
    _d = _s['size'][2] + DEEP[_q]
    _y = 45.0 if _q == 'R0' else (27.0 if _q in ('R1', 'R4') else -27.0)
    _o = spot(_q, -_d, _y)
    _a = math.radians(_s['rpy'][2])
    GL[_q] = (*_o, 72.0 if _q == 'R0' else 58.0), (-math.cos(_a), -math.sin(_a), 0.0), 12
GL['fans'] = (XR - 4, 50.0, 58.0), (1.0, 0.0, 0.0), 16
_o, _a = spot('R3', -P.SENS['R3']['size'][2] - DEEP['R3'], 20.0), math.radians(P.SENS['R3']['rpy'][2])
VENT = (*_o, 72.0), (-math.cos(_a), -math.sin(_a), 0.0), 12
SHROUD_X = [(76.3, 77.0), (-76.3, 77.0), (0, 79.0), (76.3, 121.0), (-76.3, 121.0)]      # y, z: screws of the fan shroud
SHROUD = (-180.0, -178.0)


def screws_lid():
    """22 screws, evenly along the lid edge, none in the zone of the connector."""
    line = SCREW_LINE.exterior
    n, L = 22, line.length
    keep = LineString([(-104, -B), (-56, -B)]).buffer(16)

    def pts(s0):
        return [line.interpolate((s0 + i * L / n) % L) for i in range(n)]
    s0 = max((i * L / n / 60 for i in range(60)), key=lambda s: min(p.distance(keep) for p in pts(s)))
    return [(p.x, p.y) for p in pts(s0)]


LID_X = screws_lid()


def cap_screws(q):
    """Screws of the cap on a camera well, plan view."""
    w = WELL_W[q]
    return [spot(q, x, y) for x, y in ((WELL_X[0], w), (WELL_X[0], -w), (-3.8, w + .7), (-3.8, -w - .7))]


# ------------------------------------------------------------------ lugs under the body, left side (y > 0). The right side is the mirror image
def toe_z(x, deep=0.0):
    """Face of the rear toe, square to the lever force. deep: further away from the pivot."""
    return CAMP[1] - (CAMR + deep) * math.cos(PULL) + (x - CAMP[0] - (CAMR + deep) * math.sin(PULL)) * math.tan(PULL)


TOE_X, TOE_Y = (-176.0, -162.0), (147.0, 160.0)          # shoe on the toe. It passes in front of the open cam
SHOE = 5.0                                               # steel cap and laminate in the face of the toe


def toe_end():
    """Tool for the slanted end of toe and shoe. The toe swings back when the rear of the pod is lifted out."""
    z = toe_z(TOE_X[0])
    return poly_xz([(TOE_X[0] - 9, 0), (TOE_X[0] + (z - 0) * .18, 0), (TOE_X[0], z), (TOE_X[0], z + 4), (TOE_X[0] - 9, z + 4)], TOE_Y[0] - 5, TOE_Y[1] + 5)


def body_lugs():
    """Front tongue, rear stop, toe for the cam lever. All beside the rail, nothing goes into the body."""
    y0, y1 = 69.0, 95.0                                  # 26 mm wide
    front = bx(166, 180, y0, y1, 12, Z0 + 1).union(poly_xz([(179, 12), (200, 12), (200, 22.6), (180, 28), (179, 28)], y0, y1))
    rear = poly_xz([(-174, 22.5), (-183, 22.5), (-186, 28.5), (-186, Z0 + 1), (-174, Z0 + 1)], y0, y1)
    leg = bx(-162, -138, 143, 165, 3, Z0 + 1)
    foot = poly_xz([(TOE_X[0], 3), (-160, 3), (-160, toe_z(-160, SHOE)), (TOE_X[0], toe_z(TOE_X[0], SHOE))], *TOE_Y).cut(toe_end())
    s = front.union(rear).union(leg).union(foot)
    for x, d, r, a, b in ((180, 1, 3, y0, y1), (166, -1, 5, y0, y1), (-138, 1, 8, 143, 165), (-162, -1, 8, 143, 160)):       # fillets to the floor
        f = bx(min(x, x + d * r), max(x, x + d * r), a, b, Z0 - r, Z0 + 1).cut(cyl((x + d * r, a - 1, Z0 - r), (0, 1, 0), r, b - a + 2))
        s = s.union(f)
    return s


CHIN = 61.0                                              # half width, ends beside the front hooks


def chin():
    """2 mm more below the front radar, where the floor would be 1.5 mm thick."""
    g = outline(2.0).intersection(box(161, -CHIN, A, CHIN))
    return prism(rnd(g, convex=4.0), Z0 - 2, Z0 + 4.5).faces('<Z').edges().chamfer(1.5)


def sling_lug():
    s = bx(-206, -182, -56, -44, 12, Z0 + 1).edges('|Y and <Z').fillet(8)
    return s.cut(cyl((-194, -60, 29), (0, 1, 0), 7, 20))


def striker():
    """Nose for the rear catch. The ramp below pushes the hook back when the pod comes down."""
    return bx(-170, -160, -12, 12, 26, Z0 + 1).union(poly_xz([(-169, 23), (-171.5, 23), (-177.5, 28.5), (-177.5, 31), (-169, 31)], -12, 12)).union(bx(-170, -160, -12, 12, 23, 27))


RAD_X = {q: (30.0, -30.0) if q == 'R0' else (26.0, -26.0) for q in RAD}      # screws of the radar carriers
HOLD_X = [(-5.8, 9.8), (-5.8, -9.8)]                     # screws of a camera holder, in the upright camera frame


def pillar(p, r, z1, z0=ZF - 1):
    return cyl((*p, z0), (0, 0, 1), r, z1 - z0)


def body():
    s = octagon(0, Z0, ZR).faces('<Z').edges().chamfer(4).union(chin())
    # sealed space, land for the lid, opening for the lid
    s = s.cut(prism(CAVITY, ZF, ZS - RIM_T)).cut(prism(RIM_OPEN, ZS - RIM_T - 1, ZS + 1)).cut(prism(SEAT, ZS, ZR + 1))
    # open space above the lid level
    solid = [pocket_plan('R0', WALL), bay_plan(WALL)] + [well_plan(q, WELL_T) for q in CAM]
    tubes = unary_union([pocket_plan(q, WALL) for q in RAD if q != 'R0'])
    free = outline(WALL_UP).difference(unary_union(solid))
    zt = ZRAD + min(P.SENS['R1']['size'][:2]) / 2 + PAD + WALL                              # top of the corner pockets
    part = lambda g: unary_union([q for q in (g.geoms if hasattr(g, 'geoms') else [g]) if q.area > 60])
    s = s.cut(prism(part(rnd(free.difference(tubes), convex=5.0)), ZL, ZR + 1)).cut(prism(part(rnd(free, convex=5.0)), zt, ZR + 1))
    # camera wells: seat for the holder, shaft behind it, open to the sealed space
    for q in CAM:
        w = WELL_W[q]
        s = s.cut(prism(well_plan(q, WELL_T).intersection(INSIDE.buffer(-.01)), WELL_TOP, ZR + 1))
        s = s.cut(prism(rnd(well_plan(q), convex=WELL_R), LEDGE, WELL_TOP + 1))
        s = s.cut(prism(rnd(frame(q, WELL_X[0], FOOT_X, -w, w), convex=WELL_R), ZF, LEDGE + 1))
        low = frame(q, FOOT_X + 3.5, 1.0, -w, w).difference(unary_union([CAVITY.buffer(3.5)] + [pocket_plan(r, 3.5) for r in RAD]))      # pocket from below, saves weight
        low = [g for g in (low.geoms if hasattr(low, 'geoms') else [low]) if g.area > 150]
        if low:                                          # none at the side cameras, the sealed space reaches below them
            s = s.cut(prism(rnd(low[0], convex=5.0), Z0 - 1, LEDGE - 12))
        k = WIN
        s = s.cut(yaw(bx(k['seat'], 12, -k['half'], k['half'], -k['half'], k['half']).edges('|X').fillet(k['r']), q))
        s = s.cut(yaw(bx(-6, k['seat'] + 1, -k['land'], k['land'], -k['land'], k['land']).edges('|X').fillet(3), q))
        s = s.cut(prism(mouth_plan(q), P.SENS[q]['pos'][2] - 1, WELL_TOP + 1))                                   # way for the lens when the camera comes out
    for q in RAD:
        s = s.cut(pocket(q))
    s = s.cut(fan_bay())
    s = s.cut(bx(XR - 5, XR + 2.5, -BAY, BAY, ZL, ZR + 1))                                      # air from the fins to the fans, 162 x 37 mm below the cover sheet
    # trough below the fans: collects the rain, holds the plugs of the fans
    s = s.cut(rbx(-204, -186, -64, 64, ZF, 80, 5)).cut(rbx(-190, -166, 41, 64, ZF, 80, 5)).cut(rbx(-190, -166, -64, -24, ZF, 80, 5))
    # room for the plugs at the rear edge of RK-PWR
    s = s.union(bx(-172, XR - 3, -16, 38, 50, 70)).cut(rbx(-168, XR + 3, -12, 34, ZF, 66, 3))
    # bosses inside
    add_ = [bx(a, b, c, d, ZF - 1, ZF + h) for a, b, c, d, h in RAISED]
    add_ += [pillar(p, 4, CAR_Z) for p in CAR_X] + [pillar(p, 3.5, NET_Z) for p in NET_X] + [pillar(NET_MID, 3.5, NET_Z)] + [pillar(p, 4, PWR_Z) for p in PWR_X]
    add_ += [pillar(p, 4, SHELF_Z - SHELF_T) for v in SHELF_X.values() for p in v] + [pillar(p, 4, ZF + 5) for p in BASES] + [pillar(GROUND, 7, ZF + 6)]
    cx, cy, e = *IFAN['c'], IFAN['p']
    add_ += [pillar((cx + a, cy + b), 4.5, IFAN['z'][0]) for a in (e, -e) for b in (e, -e)]
    s = s.union(fuse(add_))
    for a, b, c, d, h in (RAISED[0],):                                                      # free room round the screws of RK-PWR
        for p in PWR_X:
            s = s.cut(cyl((*p, ZF), (0, 0, 1), 6.5, 12).intersect(bx(a - 1, b + 1, c - 1, d + 1, ZF, 80)).cut(cyl((*p, ZF - 1), (0, 0, 1), 4, 20)))
    keep = prism(CAVITY.buffer(2), ZS - RIM_T - 5, ZS - RIM_T + .5)
    s = s.union(fuse([pillar(p, 5, ZS - RIM_T + .5, ZS - 10) for p in LID_X]).intersect(keep))                # thread bosses below the land
    # passages with thread
    a, b = CAR_J2                                                                           # two flats on the post in front of the plug J2 of RK-PWR
    s = s.cut(bx(a - 6, a - 2.5, b - 6, b + 6, P.PWR_TOP - 1, CAR_Z + 1)).cut(bx(a - 6, a + 6, b - 6, b - 2.5, P.PWR_TOP - 1, CAR_Z + 1))
    for p, d, m in (*GL.values(), VENT):
        s = s.union(cyl(move(p, d, 2), d, {12: 10.0, 16: 11.5}[m], 6.5)).cut(cyl(move(p, d, -3), d, (m - 1.5) / 2 + .1, 16))
        s = s.cut(cyl(move(p, d, 8.55), d, 11.0, 14).intersect(bx(-A, A, -B, B, ZF, ZS - RIM_T)))      # room for the nut
    # connector: hole, bosses for its screws
    x, y, z = CONN
    s = s.union(fuse([cyl((x + a, -B + 1, z + b), (0, 1, 0), 4.5, 7) for a in (19.05, -19.05) for b in (19.05, -19.05)]).intersect(bx(-A, A, -B, B, 0, ZS - RIM_T + 2.55)))
    s = s.cut(cyl((x, -B - 1, z), (0, 1, 0), 20.1, 12))
    s = s.cut(fuse([cyl((-172.01, y, FAN_Z - 35.75), (1, 0, 0), 5.5, 2.1) for y in (FAN_Y - 35.75, 35.75 - FAN_Y)]))      # room for the inner bosses of the shroud
    # supports of the fan shroud
    for y, z in SHROUD_X:
        s = s.union(cyl((XR - 3, y, z), (-1, 0, 0), 4.5, XR - 3 - SHROUD[1]) if z < 100 else bx(SHROUD[1], XR - 5, y - math.copysign(4.5, y), math.copysign(BAY + 1, y), z - 5, z + 5))
    # bosses on the roofs of the corner pockets for the dome posts
    for x, y, _ in dome_columns()[:4]:
        s = s.union(cyl((x, y, zt - 2), (0, 0, 1), 6, ZR - zt + 2))
    # drains
    for p, r in DRAINS:
        s = s.cut(cyl(p, (0, 0, -1), r, p[2] - Z0 + 4))
    for q in RAD[1:]:                                                                       # from the lid level into the corner pockets, above the plug, beside the camera wells
        d = P.SENS[q]['size'][2] + DEEP[q]
        for v in (13.0, -13.0):
            s = s.cut(wp(at(rbx(-d - WALL - 12, -d + 3, v - 5, v + 5, ZL - ZRAD, ZL - ZRAD + 6, 2.5, 'X'), q)))
    for q in CAM:                                                                           # room for the screw heads of the caps
        for p in cap_screws(q):
            s = s.cut(cyl((*p, WELL_TOP + CAP_T), (0, 0, 1), 3.1, 4))
    s = s.union(lugs_all())
    s = s.cut(bx(29, 91, -18.5, 18.5, Z0 - 1, Z0 + .3))                                     # plate with type and serial number
    s = s.cut(drip())
    return holes(s)


def lugs_all():
    l = body_lugs()
    return l.union(mirror(l)).union(striker()).union(sling_lug())


def drip():
    """Drip groove under the edge, so that water does not creep along the underside. Open at the lugs."""
    g = outline(5.5).difference(outline(8.0))
    front = box(150, -CHIN - 2, A, CHIN + 2)
    return prism(g.difference(unary_union([front, box(150, 57, A, 110), box(150, -110, A, -57)])), Z0 - 1, Z0 + 1.2).union(prism(g.intersection(box(150, -CHIN + 6, A, CHIN - 6)), Z0 - 3, Z0 - .8))


TOP_Z = ZR                                               # highest point of the block


def dome_columns():
    """Eight posts for the dome: four on the roofs of the corner radar pockets, four on the caps of the front and rear cameras. x, y, lower end."""
    d = 11.5
    p = [(sx * (CX - d), sy * (CY - d), ZR) for sx in (1, -1) for sy in (1, -1)]
    return p + [(math.copysign(194, P.SENS[q]['pos'][0]), P.SENS[q]['pos'][1], WELL_TOP + CAP_T) for q in ('C0', 'C1', 'C4', 'C5')]


POCKET_DRAIN = {'R0': (35.0, -35.0), 'R1': (8.0, 26.0), 'R2': (-8.0, -26.0), 'R3': (1.0,), 'R4': (-1.0,)}      # across the pocket, beside the rails, the pads and the toes of the levers
DRAINS = [((-195.0, 52.0, 60.0), 3.0), ((-195.0, -30.0, 60.0), 3.0)]
for _q in RAD:
    _s = P.SENS[_q]
    for _v in POCKET_DRAIN[_q]:
        DRAINS.append(((*spot(_q, -_s['size'][2] - DEEP[_q] + 5, _v), 65.0), 3.0))


def holes(s):
    """Threads as core holes."""
    from hardware import CORE
    v = lambda p, z, m, l: cyl((*p, z + .01), (0, 0, -1), CORE[m] / 2, l)
    c = [v(p, CAR_Z, 'M2', 9) for p in CAR_X if p != CAR_PIN] + [cyl((*CAR_PIN, CAR_Z + .01), (0, 0, -1), 1.35, 9)] + [v(p, NET_Z, 'M2.5', 8) for p in NET_X + [NET_MID]] + [v(p, PWR_Z, 'M3', 8) for p in PWR_X]
    c += [v(p, SHELF_Z - SHELF_T, 'M3', 9) for q in SHELF_X.values() for p in q] + [v(p, ZF + 5, 'M3', 7) for p in BASES] + [v(GROUND, ZF + 6, 'M5', 8)]
    cx, cy, e = *IFAN['c'], IFAN['p']
    c += [v((cx + a, cy + b), IFAN['z'][0], 'M4', 10.5) for a in (e, -e) for b in (e, -e)]
    c += [v(p, ZS, 'M4', 9) for p in LID_X]
    for q in CAM:
        c += [v(p, WELL_TOP, 'M3', 10) for p in cap_screws(q)] + [v(spot(q, *p), LEDGE, 'M2.5', 8) for p in HOLD_X] + [v(spot(q, -8.0, 0), LEDGE, 'P3', 6)]
    for q in RAD:
        d, h = P.SENS[q]['size'][2], min(P.SENS[q]['size'][:2]) / 2 + PAD
        c += [cyl((*spot(q, -d - 7, y), P.SENS[q]['pos'][2] + h - 1), (0, 0, 1), 2.25, 14) for y in RAD_X[q]]      # clearance holes in the roof
    x, y, z = CONN
    c += [cyl((x + a, -B - .01, z + b), (0, 1, 0), CORE['M3'] / 2, 7.2) for a in (19.05, -19.05) for b in (19.05, -19.05)]
    c += [csink((SHROUD[1] - .01, y, z), (1, 0, 0), CORE['M4'] / 2, 10, 2.8) for y, z in SHROUD_X]
    c += [v((x, y), ZR, 'M5', 9.5) for x, y, _ in dome_columns()[:4]]
    from top import MESH_Y
    c += [v((200, y), ZR, 'M3', 8) for y in MESH_Y]
    return s.cut(comp(c))
