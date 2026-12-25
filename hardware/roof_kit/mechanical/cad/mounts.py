"""Mast, mast bridge, camera pods, radar brackets, outriggers, antenna ground plates, skin tabs."""
import math

import cadquery as cq
import numpy as np

import params as P
from util import add, at, bx, cap_screw, comp, cyl, fuse, hexa, mx, my, poly, poly_xz, put, rbx, wp

Z1 = P.LONG_Z1

# --------------------------------------------------------------------------- mast
PORTS = [(180.0, 8.1, 'NAV'), (148.0, 6.1, 'GNSS main'), (212.0, 6.1, 'GNSS heading')]    # azimuth, hole radius, use
PORT_Z = 173.0
SHELF_Z = P.NAV_TOP - P.PCB_T     # board rests here


def mast():
    """Turned from 150 mm round bar, then milled. The front carries a flat service opening for the two SMA plugs of RK-NAV."""
    z0, z1 = P.MAST_Z0, P.MAST_Z1 - P.ADAPT_T
    rb, rt, ri = P.MAST_BASE_D / 2, P.MAST_TOP_D / 2, P.MAST_BORE / 2
    prof = [(ri + 1, z0), (rb, z0), (rb, z0 + 9), (rb - 13, z0 + 10), (57, z0 + 15), (55, z0 + 30), (51.3, z0 + 46), (rt, z1), (ri, z1),
            (ri, SHELF_Z), (33, SHELF_Z), (33, SHELF_Z - 6), (ri + 1, SHELF_Z - 16)]
    s = wp(cq.Workplane('XZ').polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0)).val())
    H = P.HATCH
    core = cyl((0, 0, z0 - 1), (0, 0, 1), ri + .5, 200)
    s = s.union(bx(36, H['x1'], -H['y'], H['y'], H['z0'], H['z1']).edges('|X').fillet(7).cut(core))
    for a, r, _ in PORTS:
        d = (math.cos(math.radians(a)), math.sin(math.radians(a)), 0)
        p = lambda t: (d[0] * t, d[1] * t, PORT_Z)
        boss = cyl(p(47), d, r + 4.5, 13)
        s = s.union(boss.cut(cyl((0, 0, z0 - 1), (0, 0, 1), ri + 1, 60))).cut(cyl(p(40), d, r, 30))
    for k in range(6):
        a = math.radians(30 + 60 * k)
        s = s.cut(cyl((67 * math.cos(a), 67 * math.sin(a), z0 - 1), (0, 0, 1), 3.3, 14))
        s = s.cut(cyl((67 * math.cos(a), 67 * math.sin(a), z0 + 9), (0, 0, 1), 5.6, 30))
    for h in P.NAV_HOLES:
        x, y = P.nav2k(*h)
        s = s.union(cyl((x, y, SHELF_Z - 9), (0, 0, 1), 4.6, 9))
    s = s.cut(rbx(29.5, H['x1'] + 1, -22.5, 22.5, 244, 283, 4, 'X')).cut(bx(-43, -29.4, -10, 10, SHELF_Z - 30, SHELF_Z + 1))
    for h in P.NAV_HOLES:
        x, y = P.nav2k(*h)
        s = s.cut(cyl((x, y, SHELF_Z - 8), (0, 0, 1), 1.25, 9))                          # M3 for RK-NAV
    for y, z in HATCH_SCREWS:
        s = s.cut(cyl((H['x1'] - 8, y, z), (1, 0, 0), 1.25, 9))
    for y, z in FIN_SCREWS:
        s = s.cut(cyl(_fin_pt(y, z, 44), _fin_dir(y), 1.25, 20))
    for k in range(8):
        a = math.radians(22.5 + 45 * k)
        s = s.cut(cyl((R_AD * math.cos(a), R_AD * math.sin(a), z1 - 10), (0, 0, 1), 1.25, 11))
    # O-ring groove in the foot, 2.4 mm cord
    s = s.cut(cyl((0, 0, z0 - 1), (0, 0, 1), 54.2, 2.8).cut(cyl((0, 0, z0 - 2), (0, 0, 1), 51.0, 5)))
    for a in (0.0, 180.0):
        s = s.cut(cyl((67 * math.cos(math.radians(a)), 67 * math.sin(math.radians(a)), z0 - 1), (0, 0, 1), 2.5, 8))   # dowels 5 mm
    return s


R_AD = 47.3                       # screw circle of the adapter plate
HATCH_SCREWS = [(sy * 25.8, z) for sy in (1, -1) for z in (P.HATCH['z0'] + 5.5, P.HATCH['z1'] - 5.5)]


def hatch_cover():
    """Cover over the RK-NAV service opening, 3 mm, with a 1 mm cut gasket."""
    H = P.HATCH
    out = []
    for x0, x1 in ((H['x1'], H['x1'] + 1.0), (H['x1'] + 1.0, H['x1'] + 4.0)):
        s = bx(x0, x1, -H['y'], H['y'], H['z0'], H['z1']).edges('|X').fillet(7)
        if x1 - x0 > 2:
            s = s.faces('>X').edges().chamfer(.8)
        for y, z in HATCH_SCREWS:
            s = s.cut(cyl((x0 - 1, y, z), (1, 0, 0), 1.7, 6))
        out.append(s)
    out[0] = out[0].cut(rbx(50, 70, -22.5, 22.5, 244, 283, 4, 'X'))
    c = out[1]
    for y, z in HATCH_SCREWS:
        c = c.cut(cq.Workplane(obj=cq.Solid.makeCone(1.7, 3.4, 1.8, cq.Vector(H['x1'] + 2.2, y, z), cq.Vector(1, 0, 0))))
    return out[0], c


def lidar_plate():
    """Adapter plate. The hole pattern for the lidar is marked CONFIRM on the drawing: Ouster publishes it in the CAD file only."""
    z0, z1 = P.MAST_Z1 - P.ADAPT_T, P.MAST_Z1
    s = cyl((0, 0, z0), (0, 0, 1), P.MAST_TOP_D / 2, P.ADAPT_T).union(cyl((0, 0, z0 - 6), (0, 0, 1), P.MAST_BORE / 2 - .05, 7))
    s = s.cut(cyl((0, 0, z0 - 7), (0, 0, 1), 34, 7 + 2.5))
    s = s.cut(cyl((0, 0, z0 - 4.6), (0, 0, 1), 60, 2.6).cut(cyl((0, 0, z0 - 5), (0, 0, 1), P.MAST_BORE / 2 - 1.5, 4)))   # radial O-ring 2 mm
    for k in range(8):
        a = math.radians(22.5 + 45 * k)
        s = s.cut(cyl((R_AD * math.cos(a), R_AD * math.sin(a), z0 - 1), (0, 0, 1), 1.7, 20)).cut(cyl((R_AD * math.cos(a), R_AD * math.sin(a), z1 - 3.2), (0, 0, 1), 3.0, 5))
    for sx in (1, -1):
        for sy in (1, -1):
            s = s.cut(cyl((sx * LIDAR_PCD, sy * LIDAR_PCD, z0 - 1), (0, 0, 1), 1.7, 20)).cut(cyl((sx * LIDAR_PCD, sy * LIDAR_PCD, z0 - 1), (0, 0, 1), 3.2, 4.5))
    return s


LIDAR_PCD = 22.0                  # placeholder half spacing of the 4 x M3 lidar holes, to be confirmed against the vendor CAD


def bridge():
    """Machined plate that carries the mast over the fin duct on four posts."""
    z0, z1 = P.BRIDGE_Z0, P.BRIDGE_Z0 + P.BRIDGE_T
    s = cyl((0, 0, z0), (0, 0, 1), 84, z1 - z0)
    for sx in (1, -1):
        for sy in (1, -1):
            px, py = sx * P.POST_X, sy * P.POST_Y
            n = math.hypot(px, py); ux, uy = px / n, py / n
            vx, vy = -uy, ux
            w0, w1 = 30, 15
            pts = [(ux * 40 + vx * w0, uy * 40 + vy * w0), (px + vx * w1, py + vy * w1), (px - vx * w1, py - vy * w1), (ux * 40 - vx * w0, uy * 40 - vy * w0)]
            s = s.union(poly(pts, z0, z1)).union(cyl((px, py, z0), (0, 0, 1), 15, z1 - z0))
            a, b = 92, n - 22                                       # pocket in each arm, open to the top
            q = lambda t, w: (ux * t + vx * w, uy * t + vy * w)
            f = lambda t: w0 + (w1 - w0) * (t - 40) / (n - 40) - 5
            s = s.cut(poly([q(a, f(a)), q(b, f(b)), q(b, -f(b)), q(a, -f(a))], z0 + 4, z1 + 1).edges('|Z').fillet(4))
            s = s.cut(cyl((px, py, z0 - 1), (0, 0, 1), 4.25, 20)).cut(wp(cq.Solid.makeCone(4.2, 9.0, 4.8, cq.Vector(px, py, z1 - 4.8), cq.Vector(0, 0, 1))))
    for sy in (1, -1):                                               # tie between the arm pairs
        s = s.union(bx(-P.POST_X, P.POST_X, sy * P.POST_Y - 6, sy * P.POST_Y + 6, z0, z1).cut(comp([cyl((sx * P.POST_X, sy * P.POST_Y, z0 - 1), (0, 0, 1), 15, 20) for sx in (1, -1)])))
    for k in range(6):
        a = math.radians(30 + 60 * k)
        s = s.cut(cyl((67 * math.cos(a), 67 * math.sin(a), z0 - 1), (0, 0, 1), 2.5, 20))
    for a in (0.0, 180.0):
        s = s.cut(cyl((67 * math.cos(math.radians(a)), 67 * math.sin(math.radians(a)), z0 - 1), (0, 0, 1), 2.5, 20))
    s = s.cut(cyl((0, 0, z0 + 5), (0, 0, 1), 42, 10))              # light pocket under the mast, closed floor
    return s


def post():
    """Turned post between box ear and bridge, spigots locate it."""
    h = P.BRIDGE_Z0 - P.LID_Z0
    s = cyl((0, 0, P.LID_Z0), (0, 0, 1), 11, h)
    return s.cut(cyl((0, 0, P.LID_Z0 - 1), (0, 0, 1), 4.25, h + 2))


def post_bolt():
    z1 = P.BRIDGE_Z0 + P.BRIDGE_T
    head = wp(cq.Solid.makeCone(3.95, 8.6, 4.6, cq.Vector(0, 0, z1 - 4.7), cq.Vector(0, 0, 1))).cut(hexa((0, 0, z1 - 2.6), (0, 0, 1), 5, 5))
    return comp([head, cyl((0, 0, P.LID_Z0 - P.FLANGE_T - 9), (0, 0, 1), 3.95, 9 + P.FLANGE_T + 50 + P.BRIDGE_T - 4.7),
                 hexa((0, 0, P.LID_Z0 - P.FLANGE_T), (0, 0, -1), 13, 8).cut(cyl((0, 0, 0), (0, 0, 1), 4, 100))])


FIN_SCREWS = [(sy * 14.0, z) for sy in (1, -1) for z in (250.0, 292.0)]     # sideways position on the mast, height
FIN_W2 = 7.0                                                                # half width of the cable fin


def _fin_dir(y):
    a = math.asin(y / 50.0)
    return (-math.cos(a), math.sin(a), 0)


def _fin_pt(y, z, r):
    d = _fin_dir(y)
    return (d[0] * r, d[1] * r, z)


def _spl(pts, y0, y1, tail):
    w = cq.Workplane('XZ').workplane(offset=-y0).moveTo(*pts[0]).spline(pts[1:], includeCurrent=True)
    for q in tail:
        w = w.lineTo(*q)
    return w.close().extrude(-(y1 - y0))


LIDAR_AX_Z = P.MAST_Z1 + 6.5      # cable axis at the lidar base


def cable_fin():
    """Printed fin behind the mast. It covers the lidar cable, which bends down with a radius of 28 mm."""
    out = [(-47.5, 326.5), (-56, 325.6), (-66, 322.6), (-76, 317.0), (-84, 307.5), (-88.6, 295), (-89.6, 280), (-87.6, 262), (-84.5, 244), (-82.5, 230), (-83, 214), (-87, 198), (-93, 186)]
    s = _spl(out, -FIN_W2, FIN_W2, [(-60, 186), (-45, 230)])
    inn = [(-46, 324.0), (-56, 323.4), (-65, 320.6), (-74.5, 315.2), (-82, 306), (-86.3, 294), (-87.3, 280), (-85.3, 262), (-82.2, 244), (-80.2, 230), (-80.7, 214), (-84.7, 198), (-91, 184)]
    s = s.cut(_spl(inn, -FIN_W2 + 1.8, FIN_W2 - 1.8, [(-40, 184), (-40, 324.0)]))
    for z in (250.0, 292.0):                                                 # flanges that follow the mast
        ring = cyl((0, 0, z - 6), (0, 0, 1), 53.6, 12).cut(cyl((0, 0, z - 7), (0, 0, 1), P.MAST_TOP_D / 2 + .6, 14))
        s = s.union(ring.intersect(bx(-70, -40, -19, 19, z - 6, z + 6)).cut(bx(-90, -40, -5.2, 5.2, z - 7, z + 7)))
    s = s.cut(cyl((0, 0, 180), (0, 0, 1), P.MAST_TOP_D / 2 + .6, P.MAST_Z1 - 180)).cut(cyl((0, 0, P.MAST_Z1 - .1), (0, 0, 1), 44.1, 40))
    s = s.cut(cyl((0, 0, 180), (0, 0, 1), 52.6, 56.5))
    s = s.cut(bx(-60, -40, -6, 6, 313, 325.0))
    for y, z in FIN_SCREWS:
        s = s.cut(cyl(_fin_pt(y, z, 45), _fin_dir(y), 1.7, 20))
    return s


def pipe(pts, r, tan=None):
    """Round cable through the given points."""
    path = cq.Workplane('XY').spline([cq.Vector(*p) for p in pts], tangents=tan)
    d = path.val().tangentAt(0)
    return cq.Workplane(cq.Plane(origin=tuple(pts[0]), normal=d.toTuple())).circle(r).sweep(path)


# --------------------------------------------------------------------------- camera pods, sensor frame, view along +x
POD, POD_R = 42.0, 3.0
POD_X0, POD_X1 = -36.0, 4.9
CAV = 31.0
WALL_X = -51.0                    # distance of the mounting plane behind the pupil, same for all cameras


def _sq(x0, x1, w, r, dy=0.0, h=None):
    h = h or w
    s = bx(x0, x1, -w / 2 + dy, w / 2 + dy, -h / 2, h / 2)
    return s.edges('|X').fillet(r) if r else s


def pod(dy=0.0):
    """Machined pod. dy shifts window and shell sideways for the rear quarter cameras."""
    s = _sq(POD_X0, POD_X1, POD, POD_R, dy)
    s = s.edges('>X').chamfer(1.8)
    s = s.cut(_sq(POD_X0 - 1, -.6, CAV, 1.5))
    s = s.cut(_sq(-1, 2.01, 25, 2, dy)).cut(_sq(2.0, POD_X1 + 1, 30.4, 2.2, dy))
    s = s.cut(cyl((-3, 0, -30), (0, 0, 1), 1.5, 20)).cut(cyl((-31, 0, -30), (0, 0, 1), 1.5, 20))                      # drains
    for sy in (1, -1):
        for sz in (1, -1):
            s = s.cut(cyl((POD_X0 - 1, sy * 18.0, sz * 18.0), (1, 0, 0), 1.25, 11))
    return s


SCOOP_GAP = 2.0


def quarter_opening(sg, grow=0.0):
    """Skin opening of a rear quarter camera in its own frame. sg = 1 for C4, whose left side points inboard."""
    y0 = 28.0 + grow
    pts = [(-24 - grow, -45 * sg), (75, -45 * sg), (75, sg * (y0 + .12 * 77)), (-2, sg * y0), (-24 - grow, sg * (26 + grow))]
    return poly(pts, -23 - grow, 23 + grow).edges('|X').fillet(5 + grow)


def scoop(sid):
    """Printed funnel between the glass of a rear quarter camera and the skin."""
    import skin_surface as K
    sg = 1 if P.SENS[sid]['pos'][1] > 0 else -1
    q = quarter_opening(sg, -1.2)
    void = cq.Workplane('YZ').workplane(offset=4.6).center(5.2 * sg, 0).rect(31.4, 31.4).workplane(offset=70).center(3 * sg, 0).rect(86, 78).loft(ruled=True)
    pod_env = _sq(POD_X0 - 1, POD_X1 + .4, POD + 1.2, POD_R, 5.0 * sg)
    s = q.intersect(bx(-9, 60, -45, 45, -30, 30)).cut(void).cut(pod_env).cut(bx(-20, 5, -16.4 * sg, -60 * sg, -40, 40))
    s0 = K.PERIM / 4 + 380 if sg > 0 else -K.PERIM / 4 - 380
    inside = K.slab(np.linspace(s0 - 70, s0 + 110, 24), np.linspace(K.v_of_z(45), K.v_of_z(108), 9), .6, 22.0)
    return wp(at(s, sid)).intersect(wp(inside))




def pod_glass(dy=0.0):
    return _sq(2.4, 4.4, 30, 2, dy)


def pod_heater(dy=0.0):
    return _sq(2.05, 2.35, 29.6, 2, dy).cut(_sq(1, 3, 25.4, 2, dy))


def pod_sleeve(body):
    """Printed adapter for 25, 28 or 30 mm camera bodies."""
    return _sq(-33.0, -14.0, CAV - .3, 1.3).cut(_sq(-34, -13, body + .3, .6))


def camera_body():
    s = _sq(-32.6, -14.0, 25, 1.5)
    lens = cyl((-14, 0, 0), (1, 0, 0), 9.0, 7).union(cyl((-7, 0, 0), (1, 0, 0), 7.6, 6.6))
    fk = fuse([_sq(-41.5, -32.6, 10.6, 1), cyl((-47, 0, 0), (1, 0, 0), 4.6, 7)])
    return s, lens, fk


def wedge(pitch, ears='h'):
    """Spacer between the vertical mounting plane and the pitched pod. Yaw frame of the camera, pupil at the origin."""
    R = P.rot((0, pitch, 0))
    ext = _sq(POD_X0 - 45, POD_X0, POD, POD_R).cut(_sq(POD_X0 - 60, POD_X0 + 1, 30, 3))
    s = wp(put(ext, (0, 0, 0), R)).intersect(bx(WALL_X, 0, -60, 60, -60, 60))
    zc = WALL_X * math.tan(math.radians(-pitch)) * -1.0
    e = bx(WALL_X, WALL_X + 6, -31, 31, zc - 8, zc + 8) if ears == 'h' else bx(WALL_X, WALL_X + 6, -8, 8, zc - 31, zc + 31)
    e = e.edges('|X').fillet(6).cut(wp(put(_sq(POD_X0 - 60, POD_X0 + 1, 30, 3), (0, 0, 0), R)))
    s = s.union(e)
    for d in (25.5, -25.5):
        p = (WALL_X - 1, d, zc) if ears == 'h' else (WALL_X - 1, 0, zc + d)
        s = s.cut(cyl(p, (1, 0, 0), 2.2, 20)).cut(cyl((p[0] + 7, p[1], p[2]), (1, 0, 0), 4.0, 12))
    for sy in (1, -1):
        for sz in (1, -1):
            q = wp(put(cyl((POD_X0 - 30, sy * 18, sz * 18), (1, 0, 0), 1.7, 32), (0, 0, 0), R))
            s = s.cut(q)
    return s


POD_CFG = {   # camera: ear direction, sideways window shift
    'C0': ('h', 0), 'C1': ('h', 0), 'C2': ('v', 0), 'C3': ('v', 0), 'C4': ('v', 5.0), 'C5': ('v', -5.0), 'C6': ('h', 0)}


def yaw_put(shape, sid):
    s = P.SENS[sid]
    return put(shape, s['pos'], P.rot((0, 0, s['rpy'][2])))


# --------------------------------------------------------------------------- front radar bracket, +/-3 degrees
R0X, _, R0Z = P.SENS['R0']['pos']
R0T = P.SENS['R0']['size'][2]
PIV_X = 491.0
PIV_R = 29.0


def radar_base():
    """Fixed U bracket on the nose beam, 3 mm 5052, front radar."""
    from frame import WEB_X
    t = 3.0
    s = fuse([bx(WEB_X, WEB_X + t, -80, 80, 56, 100)] + [bx(WEB_X, 502, sy * 77, sy * 80, 17, 100) for sy in (1, -1)] + [bx(WEB_X, WEB_X + t, sy * 50, sy * 80, 17, 60) for sy in (1, -1)])
    s = s.edges('|Y and >X').fillet(5)
    s = s.cut(bx(WEB_X - 1, WEB_X + 5, -34, 34, 55, 90))
    for sy in (1, -1):
        for z in (64, 92):
            s = s.cut(cyl((WEB_X - 1, sy * 60, z), (1, 0, 0), 2.75, 6))
        s = s.cut(cyl((PIV_X, sy * 76, R0Z), (0, sy, 0), 2.6, 6))
        for sg in (1, -1):
            for a in np.linspace(-4.2, 4.2, 9):
                r = math.radians(90 * sg + a)
                s = s.cut(cyl((PIV_X + PIV_R * math.cos(r), sy * 76, R0Z + PIV_R * math.sin(r)), (0, sy, 0), 2.7, 6))
    return s


def radar_tray(ang=0.0):
    """Tilting tray, 3 mm 5052. Turns about the pivot screws; the radar face centre moves by less than 2.1 mm at 3 degrees."""
    t = 3.0
    xb = R0X - R0T
    s = fuse([bx(xb - t, xb, -76.8, 76.8, R0Z - 40, R0Z + 40)] + [bx(484, xb, sy * 73.8, sy * 76.8, R0Z - 38, R0Z + 38) for sy in (1, -1)])
    s = s.edges('|Y and <X').fillet(6)
    s = s.cut(bx(xb - 5, xb + 1, -44, 44, R0Z - 22, R0Z + 22).edges('|X').fillet(6))
    for sy in (1, -1):
        s = s.cut(cyl((PIV_X, sy * 72, R0Z), (0, sy, 0), 2.1, 8))
        for sg in (1, -1):
            s = s.cut(cyl((PIV_X, sy * 72, R0Z + sg * PIV_R), (0, sy, 0), 2.1, 8))
            s = s.cut(cyl((xb - 5, sy * 62, R0Z + sg * 32), (1, 0, 0), 2.2, 8))         # radar screws, pattern to be confirmed
    if ang:
        s = s.rotate((PIV_X, 0, R0Z), (PIV_X, 1, R0Z), -ang)
    return s


def radar_screws():
    out = []
    for sy in (1, -1):
        for z in (R0Z, R0Z + PIV_R, R0Z - PIV_R):
            out.append(cap_screw((PIV_X, sy * 80.0, z), (0, sy, 0), 5))
    return comp(out)


# --------------------------------------------------------------------------- corner radar brackets
CP_T = 3.0


def corner_plate():
    """Radar plate in the sensor frame, behind the radar. One part for all four corners."""
    x1 = -P.SENS['R1']['size'][2]
    s = bx(x1 - CP_T, x1, -50, 50, -40, 41).edges('|X').fillet(5)
    s = s.cut(bx(x1 - 5, x1 + 1, -24, 24, -16, 16).edges('|X').fillet(5))
    for y in (-40, 40):
        for z in (-32, 32):
            s = s.cut(cyl((x1 - 5, y, z), (1, 0, 0), 2.2, 8))
    for y in (-32, 32):
        s = s.cut(bx(x1 - 5, x1 + 1, y - 2.7, y + 2.7, 17, 27).edges('|X').fillet(2.6))
    return s


def corner_arm():
    """Folded arm, 3 mm 5052, front left: flange up for the radar plate, edge flange down, ear for the skin screw."""
    t = 3.0
    z0 = Z1 + 2.5                                             # sits on the nose beam flange
    R = P.rot(P.SENS['R1']['rpy'])
    pos = np.array(P.SENS['R1']['pos'], float)
    x1 = -P.SENS['R1']['size'][2] - CP_T
    fl = wp(put(bx(x1 - t, x1, -44, 44, -20, 38), pos, R)).intersect(bx(300, 600, 300, 600, z0, 150))
    pts = [(420, 282), (480, 282), (480, 330), (503.0, 460.0), (441.5, 522.0), (404, 512), (404, 440), (420, 360)]
    s = poly(pts, z0, z0 + t)
    # trim the plate at the back face of the flange
    big = wp(put(bx(x1 - t / 2, 60, -200, 200, -100, 100), pos, R))
    s = s.cut(big).union(fl)
    s = s.union(poly([(420, 366), (404, 446), (404, 520), (407, 520), (407, 446), (423, 366)], z0 - 14, z0 + .1))    # edge flange
    for x in (432, 466):
        s = s.cut(cyl((x, P.LONG_Y, z0 - 1), (0, 0, 1), 3.3, 6))
    for y in (485, 501):
        s = s.cut(cyl((414, y, z0 - 1), (0, 0, 1), 2.2, 6))                              # skin ear, front only
    s = s.cut(poly([(436, 345), (468, 345), (482, 440), (452, 470), (424, 455)], z0 - 1, z0 + t + 1).edges('|Z').fillet(8))
    for y in (-32, 32):
        s = s.cut(wp(put(cyl((x1 - 8, y, 22), (1, 0, 0), 2.6, 12), pos, R)))
    s = s.cut(wp(put(bx(x1 - 8, x1 + 1, -21, 21, -3, 15).edges('|X').fillet(5), pos, R)))
    return s


def skin_ear():
    """L bracket 2.5 mm on the front corner arm, takes the corner skin screw."""
    z0 = Z1 + 2.5 + 3.0
    s = fuse([bx(404, 424, 478, 536, z0, z0 + 2.5), bx(404, 424, 533.5, 536, z0, 82)])
    s = s.cut(cyl((414, 530, 68), (0, 1, 0), 2.75, 10))
    for y in (485, 501):
        s = s.cut(cyl((414, y, z0 - 1), (0, 0, 1), 2.2, 6))
    return s


# --------------------------------------------------------------------------- outriggers
OT = 2.5


def outrigger_side():
    """C2 bracket, left. Folded 2.5 mm. The wide flange also carries a skin tab."""
    y1 = P.SENS['C2']['pos'][1] + WALL_X
    y0 = P.LONG_Y - 19
    zc = P.SENS['C2']['pos'][2] + 51 * math.tan(math.radians(12))
    s = fuse([bx(95, 145, y0, y1, Z1, Z1 + OT), bx(95, 172, y1 - OT, y1, Z1, zc + 33), poly([(145, y1 - 40), (145, y1), (172, y1)], Z1, Z1 + OT)])
    s = s.cut(bx(146, 173, y1 - 5, y1 + 1, 80, 200)).cut(cyl((120, y1 - 5, zc), (0, 1, 0), 15, 10))
    s = s.union(bx(95, 95 + OT, 330, y1, Z1 - 14, Z1 + .1)).union(bx(145 - OT, 145, 330, y1 - 20, Z1 - 14, Z1 + .1))
    for x in (102, 138):
        s = s.cut(cyl((x, P.LONG_Y, Z1 - 1), (0, 0, 1), 2.75, 5))
    for d in (25.5, -25.5):
        s = s.cut(cyl((120, y1 - 5, zc + d), (0, 1, 0), 2.2, 10))
    s = s.cut(cyl((158, y1 - 5, 68), (0, 1, 0), 2.75, 10))
    for y in (365, 415, 465):
        s = s.cut(cyl((120, y, Z1 - 1), (0, 0, 1), 15, 6))
    return s


def outrigger_rear():
    """C4 bracket, left."""
    sp = P.SENS['C4']
    a = math.radians(sp['rpy'][2])
    d = np.array([math.cos(a), math.sin(a)]); n = np.array([-d[1], d[0]])
    c = np.array(sp['pos'][:2]) + WALL_X * d
    zc = sp['pos'][2] + 51 * math.tan(math.radians(4))
    R = P.rot((0, 0, sp['rpy'][2]))
    fl = wp(put(bx(-OT, 0, -24, 24, Z1 - zc, 33), (c[0], c[1], zc), R))
    p1, p2 = c + 24 * n, c - 24 * n
    q1, q2 = p1 - OT * d, p2 - OT * d
    s = poly([(-385, 281), (-333, 281), (-318, 420), (-292, 470), (-292, 501), (-314, 501), tuple(q2), tuple(p2), tuple(p1), (-385, 400)], Z1, Z1 + OT).union(fl)
    s = s.union(bx(-314, -292, 501 - OT, 501, Z1, Z1 + 28)).cut(cyl((-303, 495, 68), (0, 1, 0), 2.75, 10))
    s = s.union(poly([(-385, 330), (-385 + OT, 330), (-385 + OT, 398), (-385, 398)], Z1 - 14, Z1 + .1))
    s = s.union(poly([(-329.1, 330), (-322.7, 410), (-325.2, 410), (-331.6, 330)], Z1 - 14, Z1 + .1))
    s = s.cut(wp(put(cyl((-5, 0, 0), (1, 0, 0), 15, 10), (c[0], c[1], zc), R)))
    for q in (25.5, -25.5):
        s = s.cut(wp(put(cyl((-5, 0, q), (1, 0, 0), 2.2, 10), (c[0], c[1], zc), R)))
    for x in (-377, -341):
        s = s.cut(cyl((x, P.LONG_Y, Z1 - 1), (0, 0, 1), 2.75, 5))
    for x, y, r in ((-356, 362, 14), (-350, 412, 15), (-343, 462, 13)):
        s = s.cut(cyl((x, y, Z1 - 1), (0, 0, 1), r, 6))
    return s


GP_T, GP_R = 3.0, 62.0


def ant_base_z():
    a = P.antennas()[0]
    return a['pos'][2] - a['size'][2] / 2


def outrigger_antenna():
    """GNSS bracket, left. Folded 2.5 mm: longeron, riser, table."""
    zt = ant_base_z() - GP_T
    xc, yc = P.antennas()[0]['pos'][:2]
    s = fuse([bx(-130, -70, 281, 396, Z1, Z1 + OT), bx(-130, -70, 396 - OT, 396, Z1, zt), bx(-130, -70, 396 - OT, yc + 40, zt - OT, zt)])
    for x in (-130, -70 - OT):
        s = s.union(bx(x, x + OT, 330, 396, Z1 - 12, Z1 + .1)).union(bx(x, x + OT, 396 - OT, yc + 40, zt - 14, zt - .1))
        s = s.union(poly_yz_tri(x, x + OT, zt))
    for x in (-122, -78):
        s = s.cut(cyl((x, P.LONG_Y, Z1 - 1), (0, 0, 1), 2.75, 5))
        for y in (yc - 28, yc + 28):
            s = s.cut(cyl((x, y, zt - 5), (0, 0, 1), 2.2, 8))
    s = s.cut(bx(-112, -88, 392, 398, 62, 92).edges('|Y').fillet(8)).cut(cyl((-100, 358, Z1 - 1), (0, 0, 1), 15, 5)).cut(cyl((xc, yc, zt - 5), (0, 0, 1), 14, 8))
    return s


def poly_yz_tri(x0, x1, zt):
    return cq.Workplane('YZ').workplane(offset=x0).polyline([(395, Z1), (395, zt - 1), (372, Z1)]).close().extrude(x1 - x0)


def ground_plate():
    xc, yc = P.antennas()[0]['pos'][:2]
    zt = ant_base_z() - GP_T
    s = cyl((xc, yc, zt), (0, 0, 1), GP_R, GP_T)
    for x in (-122, -78):
        for y in (yc - 28, yc + 28):
            s = s.cut(cyl((x, y, zt - 1), (0, 0, 1), 1.65, 5))
    for y in (yc - 36, yc + 36):
        s = s.cut(bx(xc - 6, xc + 6, y - 2.2, y + 2.2, zt - 1, zt + 5))     # antenna screws, slotted because the pattern is to be confirmed
    return s.cut(cyl((xc - 44, yc, zt - 1), (0, 0, 1), 6, 5))


def skin_tab():
    """U bracket 2.5 mm between a mounting plane at x = 0 and the skin at x = 50."""
    t = 2.5
    s = fuse([bx(0, t, -8, 8, 0, 24), bx(0, 50, -8, 8, 0, t), bx(50 - t, 50, -8, 8, 0, 24)])
    s = s.cut(cyl((-1, 0, 13), (1, 0, 0), 2.75, 6))
    return s.cut(cyl((45, 0, 13), (1, 0, 0), 3.55, 8))


def build():
    add('mast', 'mounts', mast(), 'white', '6061', 'turned', 'RK1-M-301', note='powder coat outside, bare on both faces')
    add('lidar_adapter_plate', 'mounts', lidar_plate(), 'alu_dark', '6061', 'machined', 'RK1-M-302')
    add('mast_bridge', 'mounts', bridge(), 'alu', '6061', 'machined', 'RK1-M-303')
    pts = [(sx * P.POST_X, sy * P.POST_Y) for sx in (1, -1) for sy in (1, -1)]
    for i, (x, y) in enumerate(pts):
        add(f'mast_post_{i + 1}', 'mounts', put(post(), (x, y, 0)), 'alu', '6061', 'turned', 'RK1-M-304')
    add('mast_post_bolts', 'mounts', comp([put(post_bolt(), (x, y, 0)) for x, y in pts]), 'steel', 'stainless', mass=.150, fastener=True)
    add('mast_screws', 'mounts', comp([cap_screw((67 * math.cos(math.radians(30 + 60 * k)), 67 * math.sin(math.radians(30 + 60 * k)), P.MAST_Z0 + 9.05), (0, 0, 1), 6) for k in range(6)]), 'steel', 'stainless', fastener=True)
    add('mast_oring', 'mounts', cyl((0, 0, P.MAST_Z0), (0, 0, 1), 54, 1.8).cut(cyl((0, 0, P.MAST_Z0 - 1), (0, 0, 1), 51.2, 5)), 'rubber', 'silicone', 'cut', 'RK1-M-305')
    add('cable_fin', 'mounts', cable_fin(), 'white', 'pa12', 'printed', 'RK1-M-306')
    gk, cv = hatch_cover()
    add('nav_cover', 'mounts', cv, 'black', '6061', 'machined', 'RK1-M-307')
    add('nav_cover_gasket', 'mounts', gk, 'rubber', 'silicone', 'cut', 'RK1-M-308')
    c = pipe([(-49, 0, LIDAR_AX_Z), (-57, 0, LIDAR_AX_Z), (-76.8, 0, 311.3), (-85, 0, 291.5), (-83, 0, 262), (-78.4, 0, 232), (-79, 0, 214), (-84, 0, 196), (-96, 14, 168), (-130, 64, 152), (-168, 108, 146),
              (-214, 121, 112), (-262, 104, 82), (-276, 50, 72), (-262, 2, 72), (-241, -18, 72)], 3.4)
    add('cable_lidar', 'mounts', c, 'black', mass=.16, note='lidar cable, 0.9 m inside the kit')
    g = []
    from enclosure import gland
    for a, r, _ in PORTS:
        d = (math.cos(math.radians(a)), math.sin(math.radians(a)), 0)
        g.append(gland((60 * d[0], 60 * d[1], PORT_Z), d, 0))
    add('mast_glands', 'mounts', comp(g), 'black', mass=.030)
    p0, wcache = pod(), {}
    for sid, (ears, dy) in POD_CFG.items():
        s = P.SENS[sid]
        pd = p0 if dy == 0 else pod(dy)
        pid = 'RK1-M-311' if dy == 0 else ('RK1-M-312L' if dy > 0 else 'RK1-M-312R')
        shp = at(pd, sid)
        if dy:                                                       # trim the outer corner flush with the envelope
            sg = 1 if s['pos'][1] > 0 else -1
            shp = wp(shp).cut(bx(s['pos'][0] - 80, s['pos'][0] + 80, sg * 559.0, sg * 600, 0, 200)).val()
        add(f'pod_{sid.lower()}', 'mounts', shp, 'black', '6061', 'machined', pid, note=f'pod for {sid}')
        gl = at(pod_glass(dy), sid)
        if dy:
            gl = wp(gl).cut(bx(s['pos'][0] - 80, s['pos'][0] + 80, sg * 558.0, sg * 600, 0, 200)).val()
        add(f'pod_glass_{sid.lower()}', 'mounts', gl, 'glass', 'glass', 'cut', 'RK1-M-313')
        add(f'pod_heater_{sid.lower()}', 'mounts', at(pod_heater(dy), sid), 'orange', mass=.002)
        add(f'pod_sleeve_{sid.lower()}', 'mounts', at(pod_sleeve(25), sid), 'grey', 'pa12', 'printed', 'RK1-M-314-25')
        key = (s['rpy'][1], ears)
        wcache.setdefault(key, wedge(*key))
        add(f'pod_wedge_{sid.lower()}', 'mounts', yaw_put(wcache[key], sid), 'alu_dark', '6061', 'machined', f'RK1-M-315{ears.upper()}{abs(int(key[0])):02d}')
    for sid, pid in (('C4', 'RK1-M-316L'), ('C5', 'RK1-M-316R')):
        add(f'scoop_{sid.lower()}', 'mounts', scoop(sid), 'black', 'pa12', 'printed', pid)
    add('radar_base_r0', 'mounts', radar_base(), 'alu_dark', '5052', 'sheet', 'RK1-M-321')
    add('radar_tray_r0', 'mounts', radar_tray(), 'alu', '5052', 'sheet', 'RK1-M-322')
    add('radar_screws_r0', 'mounts', radar_screws(), 'steel', 'stainless', fastener=True)
    cp, ca = corner_plate(), corner_arm().val()
    for sid, f in (('R1', lambda s: s), ('R2', lambda s: s.mirror('XZ')), ('R3', lambda s: s.mirror('YZ')), ('R4', lambda s: s.mirror('XZ').mirror('YZ'))):
        add(f'radar_plate_{sid.lower()}', 'mounts', at(cp, sid), 'alu', '5052', 'sheet', 'RK1-M-323')
        add(f'radar_arm_{sid.lower()}', 'mounts', f(ca), 'alu_dark', '5052', 'sheet', 'RK1-M-324' + ('L' if sid in ('R1', 'R4') else 'R'))
    ear = skin_ear()
    add('skin_ear_left', 'mounts', ear, 'alu_dark', '5052', 'sheet', 'RK1-M-336')
    add('skin_ear_right', 'mounts', my(ear), 'alu_dark', '5052', 'sheet', 'RK1-M-336')
    for nm, fn, pid in (('side', outrigger_side, 'RK1-M-331'), ('rear', outrigger_rear, 'RK1-M-332'), ('antenna', outrigger_antenna, 'RK1-M-333')):
        s = fn()
        add(f'outrigger_{nm}_left', 'mounts', s, 'alu_dark', '5052', 'sheet', pid + ('' if nm == 'antenna' else 'L'))
        add(f'outrigger_{nm}_right', 'mounts', my(s), 'alu_dark', '5052', 'sheet', pid + ('' if nm == 'antenna' else 'R'))
    gp = ground_plate()
    add('ground_plate_left', 'mounts', gp, 'alu', '5052', 'cut', 'RK1-M-334')
    add('ground_plate_right', 'mounts', my(gp), 'alu', '5052', 'cut', 'RK1-M-334')
    tb = skin_tab()
    from frame import WEB_X
    Ry = lambda a: P.rot((0, 0, a))
    y1 = P.SENS['C2']['pos'][1] + WALL_X
    for i, (pos, a) in enumerate([((WEB_X, 160, 55), 0), ((WEB_X, -160, 55), 0), ((158, y1, 55), 90), ((158, -y1, 55), -90), ((-303, 501, 55), 90), ((-303, -501, 55), -90), ((-WEB_X, 160, 55), 180), ((-WEB_X, -160, 55), 180)]):
        add(f'skin_tab_{i + 1}', 'mounts', put(tb, pos, Ry(a)), 'alu_dark', '5052', 'sheet', 'RK1-M-335')
