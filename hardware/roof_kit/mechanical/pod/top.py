"""Everything above the seal plane: lid with fins, cover sheet, lidar support, RK-NAV cup, antenna plates, dome, intake mesh."""
from functools import lru_cache

import body as Q
from hardware import CORE
from shape import *

# ------------------------------------------------------------------ lid
COLLAR = (49.5, 53.0, 66.0)             # radii of the lidar collar: inside, outside, cooling rings
PILLARS = [(u['pos'][0] + a, v) for u in ANT for a in ((-38.0, 0.0) if u['pos'][0] > 0 else (0.0, 38.0)) for v in (-44.0, 44.0)]      # carry the cover sheet and the antenna plates
LID_GL = [(-92.0, 147.0), (-60.0, 157.0)]                # sealed passages in the lid, M16: lidar cable, RK-NAV cable to the left
LID_BOSS = [(-52, -41, -78, -43, 16.7), (-4, 3, -26.6, -19.4, 19.7), (.5, 12.5, -28.7, -16.7, 19.0), (4.5, 8.5, -24.7, -20.7, 26.6)]      # P4, P5, P14 in two steps: x0, x1, y0, y1, height


LID_CB = 4.0                            # counterbore of the lid screws: the heads lie flush, the tips end 6 mm below the seal plane


def access(p):
    """True for a lid screw below the cover sheet."""
    return cover_plan().contains(Point(p))


@lru_cache
def cover_plan():
    f = FINS
    ya, yb = f['y0'] - f['t'] / 2 - 1, f['y1'] + f['t'] / 2 + 1
    xw = -P.SENS['C4']['pos'][0] * -1 - WELL_X[0] + WELL_T + .3                         # in front of the rear camera wells
    y1 = abs(P.SENS['C4']['pos'][1]) + WELL_W['C4'] + WELL_T
    g = Polygon([(f['x1'], ya), (f['x1'], yb), (f['x0'], yb), (xw, y1), (xw, BAY - .3), (-A + 2, BAY - .3), (-A + 2, -BAY + .3), (xw, -BAY + .3), (xw, ya)])
    return g.difference(unary_union([pocket_plan(q, WALL + .3) for q in RAD]))


def lid():
    """RK1-102 with its fins. Two shapes here, one part."""
    s = prism(LID, ZS, ZL)
    f = FINS                                             # less weight below, outside the fins and the land
    thin = RIM_OPEN.buffer(-2).difference(unary_union([box(f['x0'] - 6, f['y0'] - 6, f['x1'] + 6, f['y1'] + 6)] + [Point(p).buffer(16) for p in LID_GL]))
    s = s.cut(prism(unary_union([g for g in rnd(thin, convex=6.0).geoms] if thin.geom_type != 'Polygon' else [rnd(thin, convex=6.0)]), ZS - 1, ZS + 3.5))
    mx, my = P.c2k(*P.MODULE_C)
    s = s.union(rbx(mx - 49, mx + 49, my - 42, my + 42, P.TTP_Z + GEL, ZS + 1, 3))      # pedestal over the module
    s = s.union(fuse([bx(a, b, c, d, ZS - h, ZS + 1) for a, b, c, d, h in LID_BOSS]))
    s = s.union(fuse([cyl((*p, ZS - 2.2), (0, 0, 1), 8.0, 3) for p in POSTS] + [cyl((*p, ZS - 1.8), (0, 0, 1), 5.5, 3) for p in PILLARS]))      # 2 mm of metal below the blind threads, their other end is wet
    s = s.cut(prism(SEAL.buffer(SEAL_W / 2, 24).difference(SEAL.buffer(-SEAL_W / 2, 24)), ZS - 1, ZS + SEAL_D))
    c = [cbore((*p, ZL), (0, 0, -1), 2.25, 11, 4.0, LID_CB) for p in Q.LID_X]
    c += [cyl((*p, ZL + .01), (0, 0, -1), CORE['M6'] / 2, 8.5) for p in POSTS] + [cyl((*p, ZL + .01), (0, 0, -1), CORE['M4'] / 2, 8.5) for p in PILLARS]
    c += [cyl((*p, ZS - 1), (0, 0, 1), 7.35, 14) for p in LID_GL]
    s = s.cut(comp(c))
    f = FINS
    keep = [prism(well_plan(q, WELL_T + 1), ZL - 1, 160) for q in CAM] + [cyl((*p, ZL - 1), (0, 0, 1), POST_D / 2 + 2, 60) for p in POSTS] + [cyl((*p, ZL - 1), (0, 0, 1), 5.5, 60) for p in PILLARS]
    keep += [cyl((*p, ZL - 1), (0, 0, 1), 5, 60) for p in Q.LID_X if f['x0'] - 6 < p[0] < f['x1'] + 6 and f['y0'] - 6 < p[1] < f['y1'] + 6]
    fins = [bx(f['x0'], f['x1'], y - f['t'] / 2, y + f['t'] / 2, ZL, f['z1']) for y in (f['y0'] + i * f['p'] for i in range(NFIN))]
    return s, wp(comp(fins).cut(fuse(keep).val()))


def lid_seal():
    """Cord of 3 mm in the groove, pressed flat."""
    return prism(SEAL.buffer(SEAL_W / 2 - .2, 24).difference(SEAL.buffer(.2 - SEAL_W / 2, 24)), ZS + .001, ZS + SEAL_D)


def cover():
    """RK1-103: sheet over fins and fan bay. Side sheets and lips are bent down from it. Plugs close the holes above the lid screws."""
    z0, z1 = COVER
    f = FINS
    g = cover_plan()
    ya, yb = f['y0'] - f['t'] / 2 - 1, f['y1'] + f['t'] / 2 + 1
    c4 = P.SENS['C4']['pos']
    xw, y1 = c4[0] - WELL_X[0] + WELL_T + .3, abs(c4[1]) + WELL_W['C4'] + WELL_T
    s = prism(g, z0, z1)
    for sy in (1, -1):                                   # lips along the rear camera wells
        s = s.union(bx(xw, xw + 1, sy * (BAY - .3), sy * min(y1, abs(ya) if sy < 0 else y1), WELL_TOP - 3, z0 + .5))
    s = s.union(bx(Q.SHROUD[1] + .1, Q.SHROUD[1] + 1.1, -BAY + 4, BAY - 4, z0 - 3.5, z0 + .5))      # lip in front of the fan shroud
    c = [cyl((*p, z0 - 1), (0, 0, 1), POST_D / 2 + .5, 4) for p in POSTS] + [cyl((*p, z0 - 1), (0, 0, 1), 2.2, 4) for p in PILLARS]
    c += [cyl((*p, z0 - 1), (0, 0, 1), 5.0, 4) for p in Q.LID_X if access(p)]
    s = s.cut(comp(c))
    xs = xw + 1.05                                       # behind the lips
    side = {'left': poly([(f['x0'] + 2, yb), (f['x0'], yb), (xs, y1), (xs, y1 - 1), (f['x0'], yb - 1), (f['x0'] + 2, yb - 1)], ZL + .3, z0 + .01),
            'right': bx(xs, f['x0'] + 2, ya, ya + 1, ZL + .3, z0 + .01)}
    return s, side


def cover_plugs():
    z1 = COVER[1]
    return comp([cyl((*p, z1), (0, 0, 1), 6.5, 1.2).union(cyl((*p, z1 - 2.5), (0, 0, 1), 4.8, 2.6)) for p in Q.LID_X if access(p)])


def pillar_low(p):
    """Spacer between lid and cover sheet, M4 thread at both ends."""
    return cyl((*p, ZL), (0, 0, 1), 4, COVER[0] - ZL).cut(cyl((*p, ZL - 1), (0, 0, 1), CORE['M4'] / 2, 9)).cut(cyl((*p, COVER[0] + 1), (0, 0, -1), CORE['M4'] / 2, 11))


ANT_T = 2.0                             # antenna plate
ANT_PAD = 1.0                           # acrylic foam tape between plate and antenna


def pillar_high(p):
    """Spacer between cover sheet and antenna plate, M4 stud below, M3 thread above."""
    z1 = ANT_Z - ANT_PAD - ANT_T
    return cyl((*p, COVER[1]), (0, 0, 1), 4, z1 - COVER[1]).cut(cyl((*p, z1 + 1), (0, 0, -1), CORE['M3'] / 2, 9)).union(cyl((*p, COVER[1] - 9), (0, 0, 1), CORE['M4'] / 2 - .02, 9.5))


def antenna_plate(x):
    """RK1-106: ground plate below an antenna, on four pillars above the cover sheet."""
    z1 = ANT_Z - ANT_PAD
    s = rbx(x - 46, x + 46, -54, 54, z1 - ANT_T, z1, 20)
    for p in PILLARS:
        if abs(p[0] - x) < 60:
            s = s.cut(csink((*p, z1), (0, 0, -1), 1.7, 5, 3.3))
    return s


def antenna_tape(x):
    """RK1-147: four strips of acrylic foam tape hold an antenna on its plate. The screws of the plate stay free."""
    z1 = ANT_Z - ANT_PAD
    return comp([bx(x - 34, x + 34, y - 8, y + 8, z1 + .001, ANT_Z - .001) for y in (-28, -9.5, 9.5, 28)])


# ------------------------------------------------------------------ lidar support
NAV_C = tuple((a + b) / 2 for a, b in zip(P.nav2k(0, 0), P.nav2k(60, 60)))
NAV_X = [P.nav2k(*h) for h in P.NAV_HOLES]
ZP = NECK_Z - PLATE                     # underside of the lidar plate
CUP = dict(half=33.0, wall=2.0, z0=163.0, z1=ZP - .3)    # sealed cup around RK-NAV
CUP_X = [(NAV_C[0] + s * (CUP['half'] + 4.0), 0.0) for s in (1, -1)]
CUP_GL = [((NAV_C[0] + CUP['half'] - 2, 14.0, 176.0), (1, 0, 0)), ((NAV_C[0] - CUP['half'] + 2, -16.0, 176.0), (-1, 0, 0)), ((NAV_C[0], CUP['half'] - 2, 176.0), (0, 1, 0))]      # antenna front, antenna rear, RK-NAV cable to the left
RINGS = (NECK_Z - 31.0, NECK_Z - 23.5, NECK_Z - 15.0)    # underside of the cooling rings
CABLE_SLOT = 11.0                       # width of the way for the lidar cable at the rear
DOME_HOLE = COLLAR[2] + 1.5             # the dome lifts off over the lidar and its plate


def lidar_post(p):
    """RK1-104. M6 stud below, M5 thread above."""
    return cyl((*p, ZL), (0, 0, 1), POST_D / 2, ZP - ZL).cut(cyl((*p, ZP + 1), (0, 0, -1), CORE['M5'] / 2, 15)).union(cyl((*p, ZL - 8), (0, 0, 1), CORE['M6'] / 2 - .02, 8.5))


def lidar_plate():
    """RK1-105: lidar plate, collar and three cooling rings in one part. About 400 cm2 lie in the open air. The rectangular rim below seals the RK-NAV cup."""
    ri, ro, rr = COLLAR
    s = cyl((0, 0, ZP), (0, 0, 1), rr, PLATE).edges().fillet(1.0)
    s = s.union(ring((0, 0, RINGS[0]), (0, 0, 1), ro, ri, ZP - RINGS[0] + .5))
    for z in RINGS:
        s = s.union(ring((0, 0, z), (0, 0, 1), rr, ro - .5, 2.5))
    s = s.cut(fuse([cyl((*p, RINGS[0] - 1), (0, 0, 1), POST_D / 2 + .75, ZP - RINGS[0] + 1) for p in POSTS]))        # the posts pass through the collar
    s = s.cut(rbx(-rr - 5, -ro - .3, -CABLE_SLOT / 2, CABLE_SLOT / 2, RINGS[0] - 1, NECK_Z + 1, 2))                   # lidar cable
    x, y = NAV_C
    h = CUP['half'] - CUP['wall'] - .15
    b = rbx(x - h, x + h, y - h, y + h, ZP - 7, ZP + .5, 2.85).cut(rbx(x - h + 4.5, x + h - 4.5, y - h + 4.5, y + h - 4.5, ZP - 8, ZP, 1.5))
    b = b.cut(rbx(x - h - 1, x + h + 1, y - h - 1, y + h + 1, ZP - 5, ZP - 2.4, 3.85).cut(rbx(x - h + 1.5, x + h - 1.5, y - h + 1.5, y + h - 1.5, ZP - 6, ZP, 1.35)))      # groove for the cord
    s = s.union(b)
    x0, y0 = P.nav2k(28, 45)
    x1, y1 = P.nav2k(11, 22)
    s = s.union(bx(x0, x1, y0, y1, NAV_LID + 1.0, ZP + .5))                               # block for the pad on the receiver, P13
    s = s.union(fuse([cyl((*p, NAV_LID), (0, 0, 1), 3.5, ZP - NAV_LID + .5) for p in NAV_X]))
    c = [cyl((*p, NAV_LID - .01), (0, 0, 1), CORE['M3'] / 2, 11) for p in NAV_X] + [cyl((*p, ZP - .01), (0, 0, 1), CORE['M3'] / 2, 5) for p in CUP_X]
    c += [csink((*p, NECK_Z), (0, 0, -1), 2.75, PLATE + 1, 5.6) for p in POSTS]           # countersunk M5
    for x, y in ((0, 38.0), (0, -38.0)):                 # dowel pins for the lidar, position open
        c.append(cyl((x, y, NECK_Z + .01), (0, 0, -1), 1.5, 5))
    return s.cut(comp(c))


NAV_LID = P.NAV_TOP + 10.0              # top of the metal cover on RK-NAV


def nav_cover():
    """RK1-108: metal cover over the top side of RK-NAV with the spacers and the block for the receiver inside."""
    cx, cy = NAV_C
    z = P.NAV_TOP
    s = rbx(cx - 29.8, cx + 29.8, cy - 29.8, cy + 29.8, z, NAV_LID, 3).cut(rbx(cx - 28.3, cx + 28.3, cy - 28.3, cy + 28.3, z - 1, NAV_LID - 1.5, 1.5))
    s = s.union(fuse([cyl((*p, z), (0, 0, 1), 3, NAV_LID - z) for p in NAV_X]))
    x0, y0 = P.nav2k(28, 45)
    x1, y1 = P.nav2k(11, 22)
    s = s.union(bx(x0, x1, y0, y1, z + 3.4, NAV_LID - 1))
    return s.cut(comp([cyl((*p, z - 1), (0, 0, 1), 1.7, 14) for p in NAV_X]))


def nav_cup():
    """RK1-107: sealed cup around RK-NAV below the lidar plate. The cord sits on the rim of the plate."""
    x, y = NAV_C
    a, w, z0, z1 = CUP['half'], CUP['wall'], CUP['z0'], CUP['z1']
    s = rbx(x - a, x + a, y - a, y + a, z0, z1, 5)
    s = s.union(fuse([bx(min(q[0], x), max(q[0], x), -4.5, 4.5, z1 - 4, z1).union(cyl((*q, z1 - 4), (0, 0, 1), 4.5, 4)) for q in CUP_X]))
    s = s.cut(rbx(x - a + w, x + a - w, y - a + w, y + a - w, z0 + w, z1 + 1, 3))
    s = s.cut(comp([cyl((*q, z1 - 9), (0, 0, 1), 1.7, 20) for q in CUP_X] + [cyl(move(p, d, -4), d, 6.1, 12) for p, d in CUP_GL]))
    return s.cut(cyl((x, 20, z0 - 1), (0, 0, 1), 1.5, 4))                                   # breathes through a glued membrane


# ------------------------------------------------------------------ dome
PROFILE = [  # z, offset from the outline, share of the circle, circle radius
    (ZD, .6, 0, 0), (ZD + 2.5, .85, 0, 0), (ZD + 5, 1.35, 0, 0), (ZD + 9.5, 3.6, 0, 0), (ZD + 15, 9, 0, 0), (ZD + 20.5, 18, 0, 0), (ZD + 25, 28, 0, 0), (ZD + 28, 39, .1, 150),
    (ZD + 29.6, 70, .6, 118), (ZD + 31.6, 90, 1, 84), (ZD + 34.6, 0, 1, 67), (ZD + 37.6, 0, 1, 58)]
BEAM = math.tan(math.radians(-P.SENS['L0']['fov_v'][0]))     # lowest lidar beam
CLEAR = 3.0                             # mm between the dome and the lowest beam


def dome_loops():
    """Outside of the dome as rings of points, each at one height. The lowest lidar beam trims the shoulders at the corners."""
    th, out = np.arange(144) * math.pi / 72, []
    for z, off, k, rc in PROFILE:
        cone = (LIDAR_Z - CLEAR - z) / BEAM
        r = np.array([rc if k == 1 else (1 - k) * ray(t, off) + k * rc for t in th])
        out.append((z, np.minimum(r, cone) - np.maximum(0.0, 4 - abs(r - cone)) ** 2 / 16))                  # smooth minimum
    return th, out


def loft(th, loops):
    """Smooth body through the rings, with the skirt below: 2 degrees of draft."""
    d = loops[0][1] - np.array([ray(t, PROFILE[0][1]) for t in th])
    ws = _rings(th, loops)
    low = _rings(th, [(ZR + SEAM, np.array([ray(t, .25) for t in th]) + d)])
    return wp(cq.Solid.makeLoft(ws, False).fuse(cq.Solid.makeLoft(low + ws[:1], True), tol=1e-3))


@lru_cache
def dome_solid(d=0.0):
    """Outside of the dome for d = 0, inside for d = wall thickness: every ring moves square to the surface, then back to one height."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.gp import gp_Pnt, gp_Vec
    th, loops = dome_loops()
    out = loft(th, loops)
    if not d:
        return out
    f = next(q for q in cq.Solid.makeLoft(_rings(th, loops), False).Faces() if q.geomType() != 'PLANE')
    g = BRepAdaptor_Surface(f.wrapped)
    p, du, dv = gp_Pnt(), gp_Vec(), gp_Vec()
    U, V = np.linspace(g.FirstUParameter(), g.LastUParameter(), 400, endpoint=False), np.linspace(g.FirstVParameter(), g.LastVParameter(), 260)
    R, Z, ZO, RO = (np.empty((len(V), len(th))) for _ in range(4))
    for i, v in enumerate(V):
        q = []
        for u in U:
            g.D1(u, v, p, du, dv)
            n = np.cross((du.X(), du.Y(), du.Z()), (dv.X(), dv.Y(), dv.Z()))
            n *= np.sign(n @ (p.X(), p.Y(), 60.0)) / np.linalg.norm(n)
            q.append((p.X() - d * n[0], p.Y() - d * n[1], p.Z() - d * n[2], p.Z(), math.hypot(p.X(), p.Y())))
        q = np.array(q)
        t = np.arctan2(q[:, 1], q[:, 0]) % (2 * math.pi)
        o = np.argsort(t)
        for a, b in ((R, np.hypot(q[:, 0], q[:, 1])), (Z, q[:, 2]), (ZO, q[:, 3]), (RO, q[:, 4])):
            a[i] = np.interp(th, t[o], b[o], period=2 * math.pi)
    at = [int(np.argmin(abs(ZO.mean(1) - z) + abs(RO.mean(1) - r.mean()))) for z, r in loops]      # row of every ring
    inner = []
    for j, k in enumerate(at):
        z = loops[0][0] if j == 0 else Z[k].mean()
        a, b = at[max(0, j - 1)], at[min(len(at) - 1, j + 1)]
        if loops[j][0] - z > .9 * d:                                    # nearly level: the ring keeps its place on the surface
            inner.append((z, R[k]))
            continue
        r = []
        for i in range(len(th)):
            c = Z[a:b + 1, i] - z
            x = np.nonzero(c[:-1] * c[1:] <= 0)[0]
            if len(x):
                m = x[np.argmin(abs(x + a - k))]
                w = c[m] / (c[m] - c[m + 1] + 1e-12)
                r.append(R[a + m, i] * (1 - w) + R[a + m + 1, i] * w)
            else:
                r.append(R[a + int(np.argmin(abs(c))), i])
        inner.append((z, np.array(r)))
    return loft(th, inner)


def _rings(th, loops):
    return [cq.Wire.assembleEdges([cq.Edge.makeSpline([cq.Vector(a * math.cos(t), a * math.sin(t), z) for a, t in zip(r, th)], periodic=True)]) for z, r in loops]


@lru_cache
def dome_top(d=0.0):
    """Function for the height of the dome above a point of the plan view, from its triangle mesh."""
    vs, fs = dome_solid(d).val().tessellate(.05, .1)
    v = np.array([q.toTuple() for q in vs])
    a, b, c = (v[np.array(fs)[:, i]] for i in range(3))
    det = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1])

    def top(x, y):
        with np.errstate(all='ignore'):
            u = ((x - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (y - a[:, 1])) / det
            w = ((b[:, 0] - a[:, 0]) * (y - a[:, 1]) - (x - a[:, 0]) * (b[:, 1] - a[:, 1])) / det
            ok = (abs(det) > 1e-9) & (u > -1e-6) & (w > -1e-6) & (u + w < 1 + 1e-6)
        return float((a[ok, 2] + u[ok] * (b[ok, 2] - a[ok, 2]) + w[ok] * (c[ok, 2] - a[ok, 2])).max()) if ok.any() else 0.0
    return top


SEAT_D = 4.6                            # depth of the dimples: washer, head and 1.2 mm cap
DRAFT = 5.0                             # degrees, side of a dimple against the vertical. Radii of the sheet at the seat 2 mm, not in the model


@lru_cache
def dome_seats():
    """Flat seats for the dome screws: x, y, z of the upper side of the 3 mm sheet, 4.6 mm below the lowest point of the dome round the screw."""
    f = dome_top()
    return [(x, y, round(min(f(x + 8 * math.cos(i * math.pi / 12), y + 8 * math.sin(i * math.pi / 12)) for i in range(24)) - SEAT_D, 1)) for x, y, _ in Q.dome_columns()]


def dome_post(i):
    """RK1-109: post for the dome on the roof of a corner pocket, M5 stud below, M4 thread above."""
    x, y, z = dome_seats()[i]
    z -= DOME['wall']
    s = cyl((x, y, ZR), (0, 0, 1), 5, z - ZR).union(cyl((x, y, ZR - 8), (0, 0, 1), CORE['M5'] / 2 - .02, 8.5))
    return s.cut(cyl((x, y, z + 1), (0, 0, -1), CORE['M4'] / 2, 10.5))


def dome():
    """RK1-110. Eight dimples take the screws, caps close them flush."""
    t = DOME['wall']
    out, inn = dome_solid(), dome_solid(t)
    k = math.tan(math.radians(DRAFT))                    # the dimples open upward, so that the sheet leaves the tool
    cone = lambda x, y, z, r: wp(cq.Solid.makeCone(r, r + 40 * k, 40, cq.Vector(x, y, z), cq.Vector(0, 0, 1)))
    s = out.cut(inn, tol=1e-3).union(fuse([cone(x, y, z - t, 11) for x, y, z in dome_seats()]).intersect(out))
    s = s.cut(fuse([cone(x, y, z, 8) for x, y, z in dome_seats()])).cut(comp([cyl((x, y, z - 9), (0, 0, 1), 3, 20) for x, y, z in dome_seats()]))
    s = s.cut(cyl((0, 0, ZR + 30), (0, 0, 1), DOME_HOLE, 60))
    return s.cut(bx(SLOT_X, A + 5, -B - 5, B + 5, ZR - 1, ZD))


def dome_caps():
    """Plastic caps on the dome screws, flush with the dome."""
    out = dome_solid()
    return [cyl((x, y, z + SEAT_D - 1.2), (0, 0, 1), 7.85, 40).intersect(out).union(ring((x, y, z), (0, 0, 1), 7.85, 6.85, SEAT_D - 1)) for x, y, z in dome_seats()]


def intake_mesh():
    """RK1-111: frame with wire mesh in the intake, between seam strip and dome edge. Lifts out after the dome.
    Bars of 1.6 mm every 8 mm stand for the mesh, 80 % open."""
    g = outline(1.0).difference(outline(2.6)).intersection(box(SLOT_X + .6, -B, A, B))
    f = prism(g, ZR + SEAM, ZR + SEAM + 1.0).union(prism(g, ZD - 1.2, ZD - .2))
    o = outline(1.8).exterior
    p = [o.interpolate(i * 8.0) for i in range(int(o.length // 8))]
    f = f.union(fuse([cyl((q.x, q.y, ZR + SEAM + .5), (0, 0, 1), .8, SLOT - 1.2) for q in p if q.x > SLOT_X + 1.5]))
    tab = [bx(196, 209, y - 5, y + 5, ZR + SEAM, ZR + SEAM + 1.0) for y in MESH_Y]
    return f.union(fuse(tab)).cut(comp([cyl((200, y, ZR), (0, 0, 1), 1.7, 5) for y in MESH_Y]))


MESH_Y = (75.75, -75.75)                # screws of the mesh frame, in the wall between the front pocket and the camera wells


def seam():
    return octagon(1.2, ZR, ZR + SEAM).cut(octagon(WALL_UP + .2, ZR - 1, ZR + 2))
