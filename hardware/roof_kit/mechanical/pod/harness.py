"""Connector, cable to the car, camera coax, flat cables and the cables above the lid. The other wires are in mechanical/cable/."""
import body as Q
import mounts as M
import top as W
from hold import CLAMP_Z, cable_clamp_x, foot_x
from hardware import CORE
from shape import *

COAX_D, COAX_R = 3.2, 30.0              # camera coax: diameter, smallest bend radius (nine diameters)
UP_R = 25.0                             # smallest bend radius of the thin cables above the lid


def corners(pts, r):
    """Straight pieces with an arc of radius r at every corner. Returns [('line', a, b) or ('arc', a, middle, b)]. Fails when a piece is too short."""
    v = [np.array(p, float) for p in pts]
    cut, arcs = [0.0] * len(v), {}
    for i in range(1, len(v) - 1):
        a, b = v[i - 1] - v[i], v[i + 1] - v[i]
        la, lb = np.linalg.norm(a), np.linalg.norm(b)
        a, b = a / la, b / lb
        turn = math.pi - math.acos(np.clip(a @ b, -1, 1))
        if turn < 1e-3:
            continue
        cut[i] = r * math.tan(turn / 2)
        m = (a + b) / np.linalg.norm(a + b)
        arcs[i] = (v[i] + a * cut[i], v[i] + m * r * (1 / math.cos(turn / 2) - 1), v[i] + b * cut[i])
    out, p = [], v[0]
    for i in range(1, len(v)):
        free = np.linalg.norm(v[i] - v[i - 1]) - cut[i - 1] - cut[i]
        if free < -1e-6:
            raise ValueError(f'bend radius {r} does not fit between {pts[i - 1]} and {pts[i]}: {-free:.1f} mm missing')
        q = arcs[i][0] if i in arcs else v[i]
        if free > .01:
            out.append(('line', p, q))
        if i in arcs:
            out.append(('arc', *arcs[i]))
        p = arcs[i][2] if i in arcs else v[i]
    return out


def tube(pts, r, d):
    """Cable of diameter d with bend radius r."""
    vec = lambda p: cq.Vector(*map(float, p))
    s = []
    for k, *q in corners(pts, r):
        a = np.array(q[0])
        if k == 'line':
            e = q[1] - a
            s.append(cyl(tuple(a), tuple(e / np.linalg.norm(e)), d / 2, float(np.linalg.norm(e))))
        else:
            w = cq.Edge.makeThreePointArc(vec(q[0]), vec(q[1]), vec(q[2]))
            t = w.tangentAt(0)
            c = cq.Wire.makeCircle(d / 2, vec(q[0]), t)
            s.append(wp(cq.Solid.sweep(c, [], cq.Wire.assembleEdges([w]), True, False)))
    return comp(s)


def length(pts, r):
    n = 0.0
    for k, *q in corners(pts, r):
        a, b = np.array(q[0]), np.array(q[-1])
        c = np.linalg.norm(a - b)
        n += c if k == 'line' else 2 * r * math.asin(min(1, c / 2 / r))
    return n


def from_camera(q):
    """Lower end of the angled camera plug, and a point straight below it."""
    e = math.radians(-M.TILT[q])
    x, z = -53.0 * math.cos(e) - 11.0 * math.sin(e), 53.0 * math.sin(e) - 11.0 * math.cos(e)
    p = spot(q, x)
    return (*p, P.SENS[q]['pos'][2] + z), p


JACK = {'C0': (54.3, 167.16), 'C1': (54.3, 155.67), 'C2': (54.3, 144.17), 'C3': (54.3, 132.67), 'C4': (112.16, -110.0), 'C5': (100.67, -110.0)}      # rear end of the mated plugs on the camera boards
JZ = P.CAM_TOP + 3.4


def coax():
    """Points of the six camera cables: name -> points."""
    out = {}
    for q in CAM:
        a, (x, y) = from_camera(q)
        jx, jy = JACK[q]
        out[q] = [a] + [(x, y, WAY[q][0])] + WAY[q][1] + [(jx, jy, JZ)]
    return out


WAY = {  # height of the first bend below the camera, further points. The wells open into the housing below z 85 only, so the first bend lies low
    'C0': (69.0, [(95.0, 108, 70), (95.0, 167.16, JZ)]),
    'C1': (70.0, [(122, -60, 75), (129, 60, 77), (91, 96, 73), (91, 155.67, JZ)]),
    'C2': (JZ, []),
    'C3': (78.0, [(134, -98, 80.5), (134, 58, 80.5), (84.5, 83, 79), (84.5, 132.67, JZ)]),
    'C4': (72.0, [(-100, 80, 76), (-86, -118, 82), (40, -158, 78), (112.16, -158, JZ)]),
    'C5': (69.0, [(-110, -115, 74), (-56, -124, 76), (30, -146, 74), (100.67, -146, JZ)]),
}


# ------------------------------------------------------------------ flat cables, 50 ways, from the underside of RK-CAR to the top of the camera board
FFC = {'A': dict(c=P.c2k(66.0, 103.71)[0], u=(95.55, 98.6, 103.4, 106.3)), 'B': dict(c=P.c2k(205.91, 55.0)[1], u=(42.05, 44.8, 48.9, 51.3))}      # middle, start, leg up, leg down, end
FFC_L = 42.0                            # free length of the 50 mm cable


def ffc_path(which):
    """Points and bend radius. The cable stands as a narrow loop in the gap between the boards."""
    a, u1, u2, b = FFC[which]['u']
    z0, z1, r = P.CAR_BOT - 1.0, P.CAM_TOP + 1.0, min((u2 - u1) / 2, b - u2)
    zt = (FFC_L + 4 * r * (2 - math.pi / 2) - (b - a) + z0 + z1) / 2
    return [(a, 0, z0), (u1, 0, z0), (u1, 0, zt), (u2, 0, zt), (u2, 0, z1), (b, 0, z1)], r


def ffc(which):
    p, r = ffc_path(which)
    mid = []
    for k, *q in corners(p, r):
        if k == 'line':
            mid += [q[0], q[1]]
        else:
            w = cq.Edge.makeThreePointArc(*(cq.Vector(*map(float, v)) for v in q))
            mid += [np.array(w.positionAt(i / 12).toTuple()) for i in range(1, 12)]
    mid = [m for i, m in enumerate(mid) if i == 0 or np.linalg.norm(m - mid[i - 1]) > .01]
    d = [mid[min(i + 1, len(mid) - 1)] - mid[max(i - 1, 0)] for i in range(len(mid))]
    n = [np.array((-v[2], v[0])) / np.linalg.norm(v) * .15 for v in d]
    pts = [(m[0] + e[0], m[2] + e[1]) for m, e in zip(mid, n)] + [(m[0] - e[0], m[2] - e[1]) for m, e in reversed(list(zip(mid, n)))]
    s = poly_xz(pts, -13, 13)
    c = FFC[which]['c']
    return s.rotate((0, 0, 0), (0, 0, 1), 90).translate((c, 0, 0)) if which == 'A' else s.translate((0, c, 0))


# ------------------------------------------------------------------ radars: behind the gland the sheath ends, four single wires go to the plug
RAD_WIRE = dict(d=4.0, r=6.0)           # bundle of four wires of 1.6 mm, bend radius of the bundle


def radar_wires(q):
    """Points in the frame of the radar. The way over the plug, or across the pocket at the front radar, is the slack that lets a radar come out by 40 mm before its plug is opened."""
    d, (g, *_), s = P.SENS[q]['size'][2], Q.GL[q], P.SENS[q]
    y = 45.0 if q == 'R0' else (27.0 if q in ('R1', 'R4') else -27.0)
    z, back = g[2] - s['pos'][2], -d - DEEP[q]
    x = back + RAD_WIRE['r'] + (3.0 if q == 'R0' else 0.0)
    if q == 'R0':
        return [(x, 10.0, 0.0), (x, -5.0, 0.0), (x, -5.0, z), (x, y, z), (back - 6.0, y, z)]
    e = math.copysign(8.0, y)
    return [(x, e, 7.0), (x, e, 24.0), (x, y, 24.0), (x, y, z), (back - 6.0, y, z)]


def radar_cable(q):
    return wp(at(tube(radar_wires(q), RAD_WIRE['r'], RAD_WIRE['d']), q))


# ------------------------------------------------------------------ above the lid
def upper():
    """Lidar cable, RK-NAV cable, two antenna cables: name -> (points, bend radius, diameter). Diameters assumed."""
    (lx, ly), (nx, ny) = W.LID_GL
    (g0, _), (g1, _), (g2, _) = W.CUP_GL
    out = 27.0
    f, r = g0[0] + out, g1[0] - out
    return {
        'lidar_cable': ([(-59.8, 0, 226), (-59.8, 0, 152.5), (-59.8, 75, 152.5), (lx, ly, 152.5), (lx, ly, 124)], UP_R, 7.0),
        'gnss_cable_a0': ([(r, g1[1], g1[2]), (-71.0, g1[1], 168.0)], UP_R, 3.0),
        'gnss_cable_a1': ([(f, g0[1], g0[2]), (71.0, g0[1], 168.0)], UP_R, 3.0),
        'rk_nav_cable': ([(g2[0], g2[1] + out, g2[2]), (g2[0], g2[1] + out + 18, 170), (nx, ny, 152), (nx, ny, 124)], UP_R, 6.0),
    }


# ------------------------------------------------------------------ connector and cable to the car
BACK = (-108.0, -255.0, 42.0)           # end of the angled backshell


def connector():
    """TVP00QDT-25-17PA-LC with gasket: square flange outside, thread and contacts inside."""
    x, y, z = CONN
    s = bx(x - 23, x + 23, y - 3.15, y - .65, z - 23, z + 23).edges('|Y').fillet(4)
    s = s.union(cyl((x, y - 3, z), (0, -1, 0), 20.5, 20.3)).union(cyl((x, y - .7, z), (0, 1, 0), 18.5, 10.7))
    s = s.cut(cyl((x, y - 30, z), (0, 1, 0), 18.5, 18))
    s = s.cut(comp([cyl((x + a, y - 5, z + b), (0, 1, 0), 1.65, 10) for a in (19.05, -19.05) for b in (19.05, -19.05)]))
    g = bx(x - 23, x + 23, y - .64, y - .01, z - 23, z + 23).edges('|Y').fillet(4).cut(cyl((x, y - 2, z), (0, 1, 0), 19.6, 4))
    return s, g.cut(comp([cyl((x + a, y - 5, z + b), (0, 1, 0), 1.7, 10) for a in (19.05, -19.05) for b in (19.05, -19.05)]))


def plug():
    x, y, z = CONN
    s = cyl((x, y - 6.5, z), (0, -1, 0), 24, 30).cut(cyl((x, y - 5, z), (0, -1, 0), 20.6, 19)).edges('>Y or <Y').chamfer(.6)
    a = np.array(BACK) - np.array((x, y - 52, z))
    a = a / np.linalg.norm(a)
    s = s.union(cyl((x, y - 36, z), (0, -1, 0), 17, 26).edges('<Y').fillet(6)).union(cyl((x, y - 52, z), tuple(a), 14, float(np.linalg.norm(np.array(BACK) - np.array((x, y - 52, z))))))
    return s


def cable(spread=None):
    """Along the right rail and down to the roof behind the rear crossbar."""
    e = min(-498.0, foot_x(spread)[1] - 58)
    a = np.array(BACK) - np.array((CONN[0], CONN[1] - 52, CONN[2]))
    p = [BACK, (-160, -250, 14), (-262, -208, 10.5), (-300, -180.2, 13.2), (-322, -179.5, 13.5), (-390, -179.5, 13.5), (-458, -179.5, 13.5)] + ([(e + 18, -179.7, 13.0)] if e < -500 else []) + [(e, -180.5, 5), (e - 32, -187, -20), (e - 50, -200, -66)]
    if e < -500:                                         # smoother end, the drop lies further back
        p = p[:-3] + [(e, -180.5, 6), (e - 34, -186, -18), (e - 56, -198, -62)]
    return pipe([tuple(np.array(q, float)) for q in p], 10.5, tan=[cq.Vector(*(a / np.linalg.norm(a))), cq.Vector(-.3, -.3, -1)])




def cable_clamps(spread=None):
    """Sheet brackets on the outer wall of the right rail with a rubber lined clip."""
    out = []
    y0 = -(RAIL['y'] + RAIL['w'] / 2)
    for x in cable_clamp_x(spread):
        s = bx(x - 10, x + 10, y0 - 1.5, y0, 6, 39).union(bx(x - 10, x + 10, y0 - 40, y0, 26.1, 27.6))
        s = s.union(ring((x - 6, -179.5, CLAMP_Z[0]), (1, 0, 0), 14.2, 12.6, 12))
        out.append(s.cut(comp([cyl((x, y0 - 3, CLAMP_Z[1]), (0, 1, 0), 2.7, 5)])))
    return comp(out)
