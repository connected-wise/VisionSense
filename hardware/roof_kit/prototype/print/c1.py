"""C1, the fit model: all parts of the pod as prints, dummies for boards and sensors. For a table and a parked car only."""
import math

import numpy as np

import printer as pr
from pieces import *
from solids import *

S1, SHELL, DUMMY, DOME, TALL = 'C1', 'C1 shell', 'C1 dummy', 'C1 dome', 'C1 tall'
FL, FR, BL, BR = 'A', 'B', 'C', 'D'                     # front left, front right, rear left, rear right
WHERE = dict(A='front left', B='front right', C='rear left', D='rear right')


CHANGES = []            # (name of the CAD part, reason, volume): places where a print differs from the CAD part on purpose
SCREWS = []             # (count, screw, what it holds): screws of C1 that the road pod does not have


def changed(part, why, *volumes):
    CHANGES.append((part, why, join(list(volumes))))


def modules():
    import body
    import dims
    import hold
    import mounts
    import top
    return body, dims, hold, mounts, top


# ------------------------------------------------------------------ housing
def lug_screws():
    """Screws of the lugs: name -> [(x, y, z of the head, direction, size, length)]. M4 from below cut their thread into the housing, M3 from above into the lug."""
    return dict(
        tongue=[(172.5, 76.5, 12.0, 1, 'M4', 40, 0), (172.5, 87.5, 12.0, 1, 'M4', 40, 0)],
        stop=[(-180.0, 74.0, 22.5, 1, 'M4', 30, 0), (-180.0, 90.0, 22.5, 1, 'M4', 30, 0)],
        toe=[(-144.0, 149.0, 3.0, 1, 'M4', 40, 9.0), (-144.0, 160.0, 3.0, 1, 'M4', 40, 9.0)],
        striker=[(-165.0, 8.0, 23.0, 1, 'M3', 25, 2.0), (-165.0, -8.0, 23.0, 1, 'M3', 25, 2.0)],          # through the whole floor of 4 mm. 20 would hold on 3 mm only
        sling=[(-202.5, -50.0, 46.0, -1, 'M3', 12, 0), (-185.5, -50.0, 46.0, -1, 'M3', 12, 0)])


def housing_whole(P):
    """The housing with the changes that all printed pieces share."""
    Q, D, H, M, W = modules()
    m = P['pod_body'].mesh()
    tp = box(29, -18.5, D.Z0, 91, 18.5, D.Z0 + .31)
    m = m + tp                                                                                            # no recess for the type plate: it would lie on the build plate
    changed('pod_body', 'no recess for the type plate', tp)
    for x, y, _ in W.dome_seats()[:4]:
        m = redrill(m, (x, y, D.ZR), 'z', pr.SELF_CUT['M5'], pr.SELF_CUT['M4'], 9.5, -1)                  # long M4 screws hold the dome in C1
        changed('pod_body', 'holes for the dome screws made for M4', cyl((x, y, D.ZR + 1), 2.4, -11.5))
    m, off, _ = tidy(m, 60.0, D.ZR, .8)
    changed('pod_body', 'standing skins thinner than 0.8 mm left out', *off)
    return m


def housing(P):
    Q, D, H, M, W = modules()
    m = housing_whole(P)
    top, low = m.split_by_plane((0, 0, 1), D.Z0)
    lugs = {}
    for c in low.decompose():
        x0, y0, z0, x1, y1, z1 = c.bounding_box()
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        n = ('chin' if x1 - x0 > 45 else 'tongue') if cx > 0 else 'toe' if abs(cy) > 120 else 'striker' if abs(cy) < 10 else 'sling' if cy < 0 and x0 < -200 else 'stop'
        lugs[n, 1 if cy >= 0 else -1] = c
    for s in (1, -1):
        i = 0 if s > 0 else 1
        lugs['toe', s] = join([lugs['toe', s], P[f'pod_shoe_{i}'].mesh(), P[f'pod_shoe_pad_{i}'].mesh()])
    tools, cores, holes = [], [], []
    for n, L in lug_screws().items():
        for x, y, z, sg, size, length, sink in L:
            for s in ((1, -1) if (n, -1) in lugs and (n, 1) in lugs else (1,)):
                hole = screw_hole((x, s * y, z), sg, size, D.Z0 - z if sg > 0 else z - D.Z0, sink=sink)
                core = cyl((x, s * y, z + sg * sink), pr.SELF_CUT[size] / 2, sg * length)
                k = (n, s) if (n, s) in lugs else next(q for q in lugs if q[0] == n)
                if sg > 0:
                    lugs[k] -= hole
                    cores.append(core)
                    holes.append(hole)
                else:
                    tools.append(hole ^ box(-300, -300, D.Z0, 300, 300, 200))
                    lugs[k] -= core
                    holes.append(core)
    top = top - join(tools + cores)
    changed('pod_body', 'screws that hold the lugs', *tools, *cores, *holes)
    # quarters
    cx, cf, cr = pr.best_seams()
    st, LG = pr.JOINT['step'], pr.JOINT['step']['length']
    t, zt, zb = st['thick'], D.ZR, D.ZF + 1
    laps = [((cx, s * D.B - (t if s > 0 else 1), zb), (cx + LG, s * D.B + (1 if s > 0 else t), zt), -1) for s in (1, -1)]
    rear, front = halves(top, 'x', cx, laps)
    xf = D.pocket_plan('R0', D.WALL).bounds[0]                                                            # rear face of the wall behind the front radar
    fr, fl = halves(front, 'y', cf, [((xf + D.WALL - t, cf - LG, zb), (xf + D.WALL + .2, cf, D.ZR - 3), 1)])
    xb = D.bay_plan().bounds[2]
    br, bl = halves(rear, 'y', cr, [((xb - .2, cr, zb + 3), (xb + t, cr + LG, D.ZS - D.RIM_T - 1), -1)])
    q = {FL: fl, FR: fr, BL: bl, BR: br}
    # keys from below
    near = [((p[0], p[1]), r) for p, r in Q.DRAINS]
    keys = []
    for axis, c, lo, hi, a, b in (('x', cx, max(cf, cr) + 12, D.B - 8, BL, FL), ('x', cx, -D.B + 8, min(cf, cr) - 12, BR, FR), ('y', cf, cx + 8, xf - 6, FR, FL), ('y', cr, -D.A + 10, cx - 8, BR, BL)):
        places, ang = key_places(top, axis, c, lo, hi, D.Z0, keep=near)
        for p in places:
            w = key_pocket(p, ang, D.Z0)
            q[a], q[b] = q[a] - w, q[b] - w
            keys.append((p, ang))
            changed('pod_body', 'pockets for bow tie keys in the underside', w)
    out = []
    for k, v in q.items():
        out.append(Piece(S1, 'RK1-101', k, f'housing, {WHERE[k]}', v, SHELL, src=['pod_body'], support=True, group='housing', plate='housing ' + WHERE[k], faces='tb'))
    first = key_piece().rotate((0, 0, keys[0][1])).translate((*keys[0][0], D.Z0))
    more = []
    for p, a in keys[1:]:
        M4 = spin_z(a - keys[0][1])
        M4[:, 3] = np.array([*p, D.Z0]) - M4[:, :3] @ np.array([*keys[0][0], D.Z0])
        more.append(M4)
    c = lugs.pop(('chin', 1), None) or lugs.pop(('chin', -1))
    s = lambda n: next(v for k, v in lugs.items() if k[0] == n)
    small = dict(group='housing', plate='housing small parts')
    out += [
        Piece(S1, 'RK1-101', 'E', 'front tongue', lugs['tongue', 1], SHELL, down=(0, 1, 0), more=equal([lugs['tongue', 1], lugs['tongue', -1]]), src=['pod_body'], **small, note='2 M4 x 40 countersunk from below'),
        Piece(S1, 'RK1-101', 'F', 'rear stop lug', lugs['stop', 1], SHELL, down=(0, 1, 0), more=equal([lugs['stop', 1], lugs['stop', -1]]), src=['pod_body'], **small, note='2 M4 x 30 countersunk from below'),
        Piece(S1, 'RK1-101', 'G', 'toe for the lever, left', lugs['toe', 1], SHELL, down=(0, -1, 0), src=['pod_body', 'pod_shoe_0', 'pod_shoe_pad_0'], **small, note='2 M4 x 40 countersunk from below'),
        Piece(S1, 'RK1-101', 'H', 'toe for the lever, right', lugs['toe', -1], SHELL, down=(0, 1, 0), src=['pod_body', 'pod_shoe_1', 'pod_shoe_pad_1'], **small, note='2 M4 x 40 countersunk from below'),
        Piece(S1, 'RK1-101', 'J', 'nose for the rear catch', s('striker'), SHELL, down=(0, 1, 0), src=['pod_body'], **small, note='2 M3 x 25 countersunk from below'),
        Piece(S1, 'RK1-101', 'K', 'lug for the sling', s('sling'), SHELL, down=(0, 1, 0), src=['pod_body'], **small, note='2 M3 x 12 countersunk from the fan bay. For the fit only, never for a load'),
        Piece(S1, 'RK1-101', 'L', 'plate below the front radar', c, SHELL, src=['pod_body'], down=UP, **small, note='thin double sided tape. It covers the seam of the two front quarters'),
        Piece(S1, 'RK1-101', 'X', 'bow tie key', first, SHELL, more=more, text=False, **small, note='from below into the floor')]
    return out


# ------------------------------------------------------------------ dome
def dome_quarters(P):
    """Four quarters with a half step in the middle of the wall. Outside the front goes over the rear and the left side over the right side.
    The surfaces in the middle of the wall come from the CAD model, moved square to the outside."""
    m = P['pod_dome'].mesh()
    outer, inner = m - P['@dome out'].mesh(), m ^ P['@dome in'].mesh()
    L, e, F = pr.JOINT['step']['length'], .3, 600.0

    def cell(sx, sy, a, b):
        """Quarter of the plan. a: place of the cut for the front and the left side, b: for the other side."""
        x, y = (a, F) if sx > 0 else (-F, b), (a, F) if sy > 0 else (-F, b)
        return box(x[0], y[0], 0, x[1], y[1], 400)
    q = {}
    for k, sx, sy in ((FL, 1, 1), (FR, 1, -1), (BL, -1, 1), (BR, -1, -1)):
        c0, c1 = cell(sx, sy, 0, 0), cell(sx, sy, -L, -L - e)
        q[k] = join([inner ^ c0, outer ^ c1, m ^ c0 ^ c1])
    return q


FLAT = f"cut flat by {pr.DOME_STAND['sink']:g} mm where it stands on the plate"


def skirt_down(k):
    """Direction square to the side skirt of a dome quarter. The skirt has 2 degrees of draft."""
    a = math.radians(pr.DOME_STAND['tilt'])
    return 0, math.cos(a) * (1 if k in (FL, BL) else -1), math.sin(a)


def dome(P):
    out = [Piece(S1, 'RK1-110', k, f'dome, {WHERE[k]}', v, DOME, down=skirt_down(k), sink=pr.DOME_STAND['sink'], src=['pod_dome'], support=True, group='dome', plate='dome ' + WHERE[k].split()[0], faces='f' if k in (FL, BL) else 'k') for k, v in dome_quarters(P).items()]
    changed('pod_dome', FLAT, *[v for p in out for v in p.cut_off()])
    return out


# ------------------------------------------------------------------ helpers
def tool(p, d, size, length, sink=0.0, head='csk'):
    """Free hole with a countersunk seat from the point p along the direction d."""
    d = np.asarray(d, float)
    return place(screw_hole((0, 0, 0), 1, size, length, head, sink), p, (0, 0, 1) if abs(d[2]) < .9 else (1, 0, 0), d)


def rod(p, d, r, length):
    d = np.asarray(d, float)
    return place(cyl((0, 0, 0), r, length), p, (0, 0, 1) if abs(d[2]) < .9 else (1, 0, 0), d)


def tube(p, r, bore, z0, z1):
    return cyl((*p[:2], z0), r, z1 - z0) - cyl((*p[:2], z0 - 1), bore, z1 - z0 + 2)


def free_line(points, k, lo, hi, want):
    """Place between lo and hi with the best distance to the points (x, y, radius) or boxes (x, y, half length, half width) in the direction k, near the value want."""
    c = np.arange(lo, hi + .01, .5)
    d = [min(abs(q[k] - v) - q[2 if len(q) == 3 else 2 + k] for q in points) for v in c]
    i = max(range(len(c)), key=lambda i: min(d[i], 14.0) - .03 * abs(c[i] - want))
    return float(c[i]), d[i]


def pose(sid):
    import params
    s = params.SENS[sid]
    return np.column_stack([np.asarray(params.rot(s['rpy']), float).reshape(3, 3), s['pos']])


def to_sensor(a, b):
    """3 x 4 matrix that brings a part of the sensor a to the place of the sensor b."""
    A, B = pose(a), pose(b)
    R = B[:, :3] @ A[:, :3].T
    return np.column_stack([R, B[:, 3] - R @ A[:, 3]])


def meshes(P, *names):
    return join([P[n].mesh() for n in names])


def one_body(m, steps=(.12, .35)):
    """Joins bodies that only touch, with a copy that is moved by a few tenths of a millimetre."""
    c = sorted(m.decompose(), key=lambda q: -q.volume())
    out = c[0]
    for q in c[1:]:
        n = len(join([out, q]).decompose())
        t = [join([out, q, q.translate(tuple(e * s * np.eye(3)[k]))]) for e in steps for k in range(3) for s in (1, -1)]
        out = min(t, key=lambda x: (len(x.decompose()), x.volume())) if n > 1 else join([out, q])
    return out


def dowels(a, b, points, d, r=1.0, depth=4.0):
    """Holes for short pieces of filament 1.75 mm that keep two glued pieces in line."""
    t = join([rod(np.asarray(p, float) - np.asarray(d, float) * depth, d, r, 2 * depth) for p in points])
    return a - t, b - t


# ------------------------------------------------------------------ lid, fins, cover sheet
def lid(P):
    Q, D, H, M, W = modules()
    m = P['pod_lid'].mesh()
    pts = [(*p, 5.7) for p in Q.LID_X] + [(*p, 4.6) for p in D.POSTS] + [(*p, 2.0) for p in W.PILLARS] + [(*p, 7.6) for p in W.LID_GL]
    towers = [((a + b) / 2, (c + d) / 2, (b - a) / 2, (d - c) / 2) for a, b, c, d, _ in W.LID_BOSS if b - a < 15 and d - c < 15]       # slim towers below the lid stay whole
    pts += towers
    cx, _ = free_line(pts, 0, -30, 30, 0)
    ya, _ = free_line([p for p in pts if p[0] > cx - 14], 1, -45, 45, 25)
    yb, _ = free_line([p for p in pts if p[0] < cx + 14 and abs(p[1] - ya) > 0], 1, -45, 45, -25)
    if abs(ya - yb) < 16:
        yb, _ = free_line([p for p in pts if p[0] < cx + 14], 1, -60, ya - 16, -30)
    holes = []
    for p in D.POSTS:                                    # smooth pins of the printed lidar posts
        m = m - cyl((*p, D.ZL), 4.0 + pr.FIT['press'], -8.4)
        holes.append(cyl((*p, D.ZL + 1), 4.2, -9.6))
    changed('pod_lid', 'smooth holes of 8.2 mm for the pins of the printed lidar posts', *holes)
    rear, front = halves(m, 'x', cx)
    fr, fl = halves(front, 'y', ya)
    br, bl = halves(rear, 'y', yb)
    q = {FL: fl, FR: fr, BL: bl, BR: br}
    x0, y0, _, x1, y1, _ = m.bounding_box()
    keep = [((p[0], p[1]), p[2]) for p in pts if len(p) == 3]
    keys = []
    for axis, c, lo, hi, a, b in (('x', cx, ya + 10, y1 - 6, BL, FL), ('x', cx, y0 + 6, yb - 10, BR, FR), ('x', cx, yb + 8, ya - 8, BL, FR), ('y', ya, cx + 8, x1 - 6, FR, FL), ('y', yb, x0 + 6, cx - 8, BR, BL)):
        if hi - lo < 24:
            continue
        places, ang = key_places(m, axis, c, lo, hi, D.ZL, up=-1, keep=keep)
        for p in places:
            w = key_pocket(p, ang, D.ZL, -1)
            q[a], q[b] = q[a] - w, q[b] - w
            keys.append((p, ang, w))
    changed('pod_lid', 'pockets for bow tie keys in the top face', *[w for *_, w in keys])
    out = [Piece(S1, 'RK1-102', k, f'lid, {WHERE[k]}', v, SHELL, down=UP, src=['pod_lid'], group='lid', plate='lid and cover', faces='t', brim=0) for k, v in q.items()]
    k0 = key_piece().rotate((0, 0, keys[0][1])).translate((*keys[0][0], D.ZL - pr.JOINT['key']['thick']))
    more = []
    for p, a, _ in keys[1:]:
        M4 = spin_z(a - keys[0][1])
        M4[:, 3] = np.array([*p, 0.0]) - M4[:, :3] @ np.array([*keys[0][0], 0.0])
        more.append(M4)
    out.append(Piece(S1, 'RK1-102', 'X', 'bow tie key', k0, SHELL, more=more, text=False, group='lid', plate='lid and cover', brim=0, note='same key as in the floor of the housing, from above into the lid'))
    # fins, every fourth one, in one block on thin strips
    f = D.FINS
    keep = join([prism(D.well_plan(c, D.WELL_T + 1), D.ZL - 1, 160) for c in D.CAM] + [cyl((*p, D.ZL - 1), D.POST_D / 2 + 2, 60) for p in D.POSTS] + [cyl((*p, D.ZL - 1), 5.5, 60) for p in W.PILLARS]
                + [cyl((*p, D.ZL - 1), 5, 60) for p in Q.LID_X if f['x0'] - 6 < p[0] < f['x1'] + 6 and f['y0'] - 6 < p[1] < f['y1'] + 6])
    fin = P['pod_fins'].mesh()
    ys = [f['y0'] + i * f['p'] for i in range(0, D.NFIN, 4)]
    block = join([fin ^ box(-300, y - f['t'], 0, 300, y + f['t'], 300) for y in ys])
    n = 9
    xs = [f['x0'] + 5 + i * (f['x1'] - f['x0'] - 10) / (n - 1) for i in range(n)]
    strip = lambda x, w=5: box(x - w, f['y0'] - f['t'] / 2, D.ZL, x + w, f['y0'] + (D.NFIN - 1) * f['p'] + f['t'] / 2, D.ZL + 1.2) - keep
    block = join([block] + [strip(x) for x in xs])
    for _ in range(20):                                  # more strips until all fins hang together
        c = sorted(block.decompose(), key=lambda q: -q.volume())
        if len(c) == 1:
            break
        a = c[-1].bounding_box()
        block = join([block, strip((a[0] + a[3]) / 2, 3)])
    cc = cover_cut()
    block = block - box(cc - 12, -300, D.COVER[0] - 1.9, cc + 12, 300, 200)
    changed('pod_fins', 'only every fourth fin, on thin strips. Outer size and the free places round posts, spacers and screws stay. Notch below the joint of the cover', box(f['x0'] - 1, f['y0'] - 2, D.ZL, f['x1'] + 1, f['y1'] + 2, f['z1'] + 1))
    out.append(Piece(S1, 'RK1-102', 'F', 'fins of the lid', block, DUMMY, src=['pod_fins'], group='lid', plate='fins', text=False, note='every fourth fin. Double sided tape on the lid', brim=4))
    # cover sheet
    m = join([P['pod_lid_cover'].mesh(), box_grow(P['pod_lid_side_left'].mesh(), D.COVER[0] + .2), box_grow(P['pod_lid_side_right'].mesh(), D.COVER[0] + .2)])
    rear, front = halves(m, 'x', cc)
    out += [Piece(S1, 'RK1-103', a, f'cover sheet, {t}', v, SHELL, down=UP, src=['pod_lid_cover', 'pod_lid_side_left', 'pod_lid_side_right'], group='lid', plate='lid and cover', faces='t', brim=0)
            for a, t, v in (('A', 'front', front), ('B', 'rear', rear))]
    g = shadow(front + rear).buffer(-4)
    g = g.intersection(__import__('shapely').box(cc - 10, -300, cc + 10, 300))
    out.append(Piece(S1, 'RK1-103', 'C', 'strip below the joint of the cover sheet', prism(g, D.COVER[0] - 1.6, D.COVER[0]), SHELL, group='lid', plate='lid and cover', brim=0, note='glue or double sided tape'))
    return out


def box_grow(m, z):
    """Side sheets reach into the cover sheet, so that they become one piece."""
    x0, y0, z0, x1, y1, z1 = m.bounding_box()
    return join([m, Manifold.extrude(m.slice(z1 - .05), z - z1 + .1).translate((0, 0, z1 - .1))])


def cover_cut():
    Q, D, H, M, W = modules()
    pts = [(*p, D.POST_D / 2 + 10.5) for p in D.POSTS] + [(*p, 14.0) for p in W.PILLARS] + [(*p, 15.0) for p in Q.LID_X if W.access(p)]
    return free_line(pts, 0, -75, 10, -35)[0]


# ------------------------------------------------------------------ posts, spacers, lidar support, antennas, dome screws
def supports(P):
    Q, D, H, M, W = modules()
    from hardware import CORE
    g = dict(group='supports', plate='posts and mounts')
    sup = dict(group='supports', plate='small parts, supported')
    tall = dict(group='supports', plate='tall parts')
    out = []
    names = lambda r, n: [f'{r}_{i}' for i in range(n)]
    ps = []
    for p in D.POSTS:
        ps.append(cyl((*p, D.ZL), D.POST_D / 2, W.ZP - D.ZL) + cyl((*p, D.ZL - 7.8), 4.0, 8.3) - cyl((*p, W.ZP + .5), pr.SELF_CUT['M5'] / 2, -16))
        changed('lidar_post_0', 'smooth pin of 8 mm in place of the M6 stud', *[cyl((*q, D.ZL - 9), 6, 9) for q in D.POSTS], *[cyl((*q, W.ZP + .5), 2.7, -17) for q in D.POSTS])
    out.append(Piece(S1, 'RK1-104', '', 'lidar post', ps[0], TALL, down=UP, more=equal(ps), src=names('lidar_post', 4), text=False, **tall, note='pin into the lid with a drop of glue'))
    low = [redrill(P[n].mesh(), (*p, D.COVER[0]), 'z', pr.SELF_CUT['M4'], pr.SELF_CUT['M3'], 11.5, -1) for n, p in zip(names('pod_lid_spacer', 8), W.PILLARS)]
    changed('pod_lid_spacer_0', 'M3 thread at the upper end', *[cyl((*p, D.COVER[0] + 1), 2.4, -14) for p in W.PILLARS])
    out.append(Piece(S1, 'RK1-112', '', 'spacer below the cover sheet', low[0], TALL, down=DOWN, more=equal(low), src=names('pod_lid_spacer', 8), text=False, **tall, note='set screw M4 x 16 into the lid, hole of 2.6 mm on top'))
    z1 = W.ANT_Z - W.ANT_PAD - W.ANT_T
    high = [tube(p, 4, pr.HOLE['M3'] / 2, D.COVER[1], z1) for p in W.PILLARS]
    changed('gnss_post_0', 'sleeve without stud and thread', *[cyl((*p, D.COVER[1] - 10), 3, 30) for p in W.PILLARS])
    out.append(Piece(S1, 'RK1-113', '', 'spacer below an antenna plate', high[0], SHELL, more=equal(high), src=names('gnss_post', 8), text=False, **g))
    SCREWS.append((8, 'ISO 10642 M3 x 20', 'antenna plate through its spacer and the cover sheet into the lower spacer, in place of M3 x 8'))
    seats = W.dome_seats()
    dp = [tube(s, 5, pr.HOLE['M4'] / 2, D.ZR, s[2] - D.DOME['wall']) for s in seats[:4]]
    changed('pod_dome_post_0', 'sleeve without stud and thread', *[cyl((s[0], s[1], D.ZR - 9), 3.2, 30) for s in seats[:4]])
    out.append(Piece(S1, 'RK1-109', '', 'dome post', dp[0], SHELL, more=equal(dp), src=names('pod_dome_post', 4), text=False, **g))
    SCREWS.append((4, 'ISO 7380-1 M4 x 25', 'dome through the four corner posts into the housing, in place of M4 x 12'))
    ant = [P[n].mesh() for n in ('gnss_plate_a0', 'gnss_plate_a1')]
    out.append(Piece(S1, 'RK1-106', '', 'antenna plate', ant[0], SHELL, more=equal(ant), src=['gnss_plate_a0', 'gnss_plate_a1'], **g))
    # lidar plate with the space between the cooling rings filled
    m = P['lidar_plate'].mesh()
    r = Manifold.extrude(m.slice(W.RINGS[0] + 2), D.NECK_Z - 1.5 - W.RINGS[0]).translate((0, 0, W.RINGS[0]))
    ring = r ^ (cyl((0, 0, W.RINGS[0]), W.COLLAR[2], 40) - cyl((0, 0, W.RINGS[0] - 1), W.COLLAR[1] - .5, 42))
    changed('lidar_plate', 'grooves between the cooling rings filled', ring)
    out.append(Piece(S1, 'RK1-105', '', 'lidar plate', m + ring, SHELL, down=UP, src=['lidar_plate'], **g))
    out.append(Piece(S1, 'RK1-107', '', 'cup of RK-NAV', P['rk_nav_housing'].mesh(), SHELL, src=['rk_nav_housing'], support=True, **sup, note='support only below the two ears'))
    out.append(Piece(S1, 'RK1-108', '', 'cover of RK-NAV', P['rk_nav_cover'].mesh(), SHELL, down=UP, src=['rk_nav_cover'], **g))
    plugs = P['pod_lid_plugs'].mesh().decompose()
    out.append(Piece(S1, 'RK1-134', '', 'plug in the cover sheet', plugs[0], SHELL, down=UP, more=equal(plugs), src=['pod_lid_plugs'], text=False, **g))
    return out


# ------------------------------------------------------------------ cameras, radars, inside brackets, fan bay, intake
def mounts_(P):
    Q, D, H, M, W = modules()
    g = dict(group='mounts', plate='posts and mounts')
    sup = dict(group='mounts', plate='small parts, supported')
    out = []
    for pid, a, b, d, t in (('RK1-116', 'c0', 'c4', (0, 1, 0), '4 degrees'), ('RK1-117', 'c1', 'c5', (0, 1, 0), '0 degrees'), ('RK1-118', 'c2', 'c3', (1, 0, 0), '12 degrees')):
        m = [P[f'camera_{q}_holder'].mesh() for q in (a, b)]
        out.append(Piece(S1, pid, '', f'camera holder, {t}', m[0], SHELL, down=d, more=equal(m), src=[f'camera_{a}_holder', f'camera_{b}_holder'], support=True, faces='btfklr', **sup))
    seats = W.dome_seats()
    for pid, qs, t in (('RK1-121', ('C0', 'C1'), 'front'), ('RK1-122', ('C4', 'C5'), 'rear'), ('RK1-123', ('C2', 'C3'), 'side')):
        ms, ts = [], []
        z = D.WELL_TOP + D.CAP_T
        for q in qs:
            m = P[f'pod_lid_cap_{q.lower()}'].mesh()
            if pid != 'RK1-123':
                x, y, zs = seats[dict(C0=4, C1=5, C4=6, C5=7)[q]]
                m = m ^ box(-300, -300, 0, 300, 300, z)
                m = m + (cyl((x, y, D.WELL_TOP), 5, D.CAP_T) ^ box(-300, -300, 0, 300, 300, z)) - tool((x, y, D.WELL_TOP), UP, 'M4', 9)
                changed(f'pod_lid_cap_{q.lower()}', 'post as a separate piece, countersunk hole below it', cyl((x, y, D.WELL_TOP - 1), 5.2, 30))
                ts.append(tube((x, y), 5, pr.SELF_CUT['M4'] / 2, z, zs - D.DOME['wall']))
            ms.append(m)
        eq = [same(ms[0], ms[1])]
        srcs = [f'pod_lid_cap_{q.lower()}' for q in qs]
        if eq[0] is not None:
            out.append(Piece(S1, pid, 'A' if ts else '', f'cap of a {t} camera well', ms[0], SHELL, down=UP, more=eq, src=srcs, **g))
        else:
            for k, m, s, w in zip('AC', ms, srcs, ('left', 'right')):
                out.append(Piece(S1, pid, k, f'cap of the {t} camera well, {w}', m, SHELL, down=UP, src=[s], **g))
        if ts:
            out.append(Piece(S1, pid, 'B', f'post on a {t} cap', ts[0], SHELL, more=equal(ts), src=srcs, text=False, **g, note=f'{zs - D.DOME["wall"] - z:.1f} mm long. Countersunk M4 x 10 from below through the cap, the screw of the dome cuts its thread from above'))
    SCREWS.append((4, 'ISO 10642 M4 x 10', 'posts on the caps of the front and rear camera wells, from below'))
    # carriers of the radars: ribs carry the nuts
    for q, n in (('R0', 1), ('R1', 4)):
        ms = []
        for sid in [f'R{i}' for i in (range(1, 5) if n == 4 else (0,))]:
            T = pose(sid)
            d, h = D.P.SENS[sid]['size'][2], min(D.P.SENS[sid]['size'][:2]) / 2 + D.PAD
            rib = join([box(-d - 7, y - 3.9, h - 5, -d - 1, y + 3.9, h - 1) - cyl((-d - 7, y, h - 9), pr.SELF_CUT['M4'] / 2, 12) for y in Q.RAD_X[sid]]).transform(T)
            changed(f'radar_carrier_{sid.lower()}', 'the bosses of the two nuts reach down to the sheet', rib)
            ms.append(P[f'radar_carrier_{sid.lower()}'].mesh() + rib)
        nose = pose('R0' if n == 1 else 'R1')[:, 0]
        out.append(Piece(S1, 'RK1-126' if n == 1 else 'RK1-127', '', 'carrier of the front radar' if n == 1 else 'carrier of a corner radar', ms[0], SHELL, down=nose, more=[to_sensor('R1', f'R{i}') for i in (2, 3, 4)] if n == 4 else (),
                         src=[f'radar_carrier_r{i}' for i in (range(1, 5) if n == 4 else (0,))], **g))
    for k in 'ab':
        out.append(Piece(S1, 'RK1-131' if k == 'a' else 'RK1-132', '', f'camera shelf {k.upper()}', P[f'cam_shelf_{k}'].mesh(), SHELL, src=[f'cam_shelf_{k}'], **g))
    m = P['fan_shroud'].mesh()
    for y, z, _ in M.fan_screws():
        m = m + (cyl((Q.SHROUD[0], y, z), 3.4, 8.4, 'x'))
        m = m - cyl((Q.SHROUD[0] - 1, y, z), pr.SELF_CUT['M4'] / 2, 12, 'x')
    m = m ^ box(-300, -D.BAY + .3, 0, 300, D.BAY - .3, 300)
    changed('fan_shroud', 'self cut holes of 3.5 mm in place of the inserts', *[cyl((Q.SHROUD[0] - 1, y, z), 3.5, 12, 'x') for y, z, _ in M.fan_screws()])
    out.append(Piece(S1, 'RK1-128', '', 'fan shroud', m, SHELL, down=(-1, 0, 0), src=['fan_shroud'], **g))
    out.append(Piece(S1, 'RK1-129', '', 'rear grille', P['rear_grille'].mesh(), SHELL, down=(-1, 0, 0), src=['rear_grille'], **g))
    for j, (k, t, v) in enumerate(mesh_pieces(P)):
        out.append(Piece(S1, 'RK1-111', k, t, v, SHELL, src=['pod_seam_mesh'], text=False, **g, note='a drop of glue at the ends'))
    w = [P[f'window_c{i}'].mesh() for i in range(6)]
    out.append(Piece(S1, 'RK1-119', '', 'camera window, dummy', w[0], DUMMY, down=(1, 0, 0), more=equal(w), src=[f'window_c{i}' for i in range(6)], text=False, group='mounts', plate='dummies', note='tape on the rim'))
    n = numbered(P, 'bezel_c')                           # some states of the model have no frames
    if n:
        b = [P[k].mesh() for k in n]
        out.append(Piece(S1, 'RK1-120', '', 'window frame', b[0], SHELL, down=(1, 0, 0), more=equal(b), src=n, text=False, **g))
    return out


def mesh_pieces(P):
    """The intake frame in three pieces, cut in the middle between two bars near y = 104 on each side."""
    m = P['pod_seam_mesh'].mesh()
    out = []
    Q, D, H, M, W = modules()
    mid = m.slice((D.ZR + D.SEAM + 1.0 + D.ZD - 1.2) / 2)
    ys = sorted(float(np.mean(np.asarray(p)[:, 1])) for p in mid.to_polygons())
    c = {}
    for s in (1, -1):
        y = sorted(ys, key=lambda v: abs(v - s * 104))[:2]
        c[s] = sum(y) / 2
    r, a = m.split_by_plane((0, 1, 0), c[1])[1], m.split_by_plane((0, 1, 0), c[1])[0]
    f, b = r.split_by_plane((0, 1, 0), c[-1])
    return [('A', 'intake grille, front', f), ('B', 'intake grille, left corner', a), ('C', 'intake grille, right corner', b)]


CAP_PLACE = ('corner front left', 'corner front right', 'corner rear left', 'corner rear right', 'camera front left', 'camera front right', 'camera rear left', 'camera rear right')


def dome_caps(P, stage=S1, job=SHELL, plate='posts and mounts'):
    """The caps in the order 1 to 8 as the dome screws in the model: corners front left, front right, rear left, rear right, then the camera caps in the same order."""
    ms = [P[f'pod_dome_cap_{i}'].mesh() for i in range(8)]
    out, left = [], list(range(8))
    for k in 'ABCDEFGH':
        if not left:
            break
        i = left.pop(0)
        more, src = [], [f'pod_dome_cap_{i}']
        for j in left[:]:
            M4 = same(ms[i], ms[j], .012)
            if M4 is not None:
                more.append(M4)
                src.append(f'pod_dome_cap_{j}')
                left.remove(j)
        n = 'ABCDEFGH'.index(k) + 1                      # notches in the lower rim in place of a number
        b = ms[i].bounding_box()
        c, r = ((b[0] + b[3]) / 2, (b[1] + b[4]) / 2, b[2]), (b[3] - b[0]) / 2
        cut = [box(r - 2.4, -.5, -.1, r + 1, .5, .7).rotate((0, 0, 200 + 16 * j)).translate(c) for j in range(n)]
        for M4 in [np.eye(3, 4)] + more:
            changed(src[0], 'notches in the lower rim, so that the four kinds can be told apart', *[q.transform(M4) for q in cut])
        out.append(Piece(stage, 'RK1-114', k, 'cap for a dome screw', ms[i] - join(cut), job, more=more, src=src, text=False, group='dome', plate=plate, note=f"no text. {n} notch{'es' if n > 1 else ''} in the lower rim, for {' and '.join(CAP_PLACE[int(q[-1])] for q in src)}"))
    return out


# ------------------------------------------------------------------ rails with their parts
def rail_cuts():
    Q, D, H, M, W = modules()
    f = [(x, 0, 5.2) for x, _ in H.rail_holes()] + [(x, 0, 5.4) for x, _ in H.TIE_B] + [(x, 0, 3.6) for x in H.CLAMP_X] + [(x, 0, 3.2) for x in (-470, 0, 470)]
    e = D.RAIL['l'] / 2
    ok = [float(v) for v in np.arange(-e + 100, e - 100, .5) if all(abs(v - x) > r + 36 for x, _, r in f)]          # room for the plug
    return tuple(min(ok, key=lambda v: abs(v - w)) for w in (-.26 * 2 * e, .046 * 2 * e, .28 * 2 * e))


def rails(P):
    Q, D, H, M, W = modules()
    Y0, Y1, h = H.Y0, H.Y1, D.RAIL['h']
    ym, L = (Y0 + Y1) / 2, 35.0
    tubes = lambda t: dict(group='rails', plate=f'rail tubes {t}')
    cuts = rail_cuts()
    out, plugs = [], []
    for i, s, side in ((0, 1, 'left'), (1, -1, 'right')):
        m = P[f'rail_{i}'].mesh()
        ws = []
        for x, z in H.TIE_B:                             # screws cut their thread, no rivet nuts
            m = redrill(m, (x, s * Y0, z), 'y', 9.0, pr.SELF_CUT['M6'], 3.0, s)
            ws.append(cyl((x, s * (Y0 - 1), z), 4.7, s * 5, 'y'))
        for x in H.CLAMP_X:
            m = redrill(m, (x, s * Y1, H.CLAMP_Z[1]), 'y', 7.0, pr.SELF_CUT['M5'], 3.0, -s)
            ws.append(cyl((x, s * (Y1 + 1), H.CLAMP_Z[1]), 3.7, -s * 5, 'y'))
        changed(f'rail_{i}', 'self cut holes in place of the rivet nuts', *ws)
        ts = []
        for c in cuts:
            for e in (1, -1):
                for y, d in ((Y0, 1), (Y1, -1)):
                    ts.append(tool((c + e * 18, s * y, h / 2), (0, s * d, 0), 'M3', 3.5))
            p = box(c - L, s * ym - 16.6, D.RAIL['t'] + .4, c + L, s * ym + 16.6, h - D.RAIL['t'] - .4)
            p = p - box(c - L - 1, s * ym - 10.6, h / 2 - 10.6, c + L + 1, s * ym + 10.6, h / 2 + 10.6)
            p = p - join([cyl((c + e * 18, s * ym - 20, h / 2), pr.SELF_CUT['M3'] / 2, 40, 'y') for e in (1, -1)])
            plugs.append(p)
        changed(f'rail_{i}', 'countersunk holes of the joints', *ts)
        m = m - join(ts)
        for k, c in zip('DCB', cuts):
            lo, m = halves(m, 'x', c)
            out.append(Piece(S1, 'RK1-201L' if s > 0 else 'RK1-201R', k, f'rail tube, {side}', lo, TALL, down=(-1, 0, 0), src=[f'rail_{i}'], faces='klrf', brim=10, **tubes(side)))
        out.append(Piece(S1, 'RK1-201L' if s > 0 else 'RK1-201R', 'A', f'rail tube, {side}', m, TALL, down=(-1, 0, 0), src=[f'rail_{i}'], faces='klrf', brim=10, **tubes(side)))
    SCREWS.append((4 * len(plugs), 'ISO 10642 M3 x 12', 'joints of the rail tubes'))
    r = P['rail_sleeves_0'].mesh().decompose() + P['rail_sleeves_1'].mesh().decompose()
    g = dict(group='rails', plate='rail parts')
    tall = dict(group='rails', plate='tall parts')
    out.append(Piece(S1, 'RK1-201', 'X', 'plug in a joint of the rail tube', plugs[0], TALL, down=(-1, 0, 0), more=equal(plugs), **tall))
    sup = dict(group='rails', plate='small parts, supported')
    out.append(Piece(S1, 'RK1-221', '', 'sleeve in the rail', r[0], TALL, down=(0, 1, 0), more=equal(r), src=['rail_sleeves_0', 'rail_sleeves_1'], text=False, **tall))
    n = numbered(P, 'foot_')
    f = [P[k].mesh() for k in n]
    out.append(Piece(S1, 'RK1-202', '', 'clamp foot', f[0], SHELL, down=(1, 0, 0), more=equal(f), src=n, **g))
    for i, s, side in ((0, 1, 'left'), (1, -1, 'right')):
        q = 'L' if s > 0 else 'R'
        out.append(Piece(S1, 'RK1-203' + q, '', f'front hook, {side}', meshes(P, f'hook_{i}', f'hook_liner_{i}'), SHELL, down=(0, s, 0), src=[f'hook_{i}', f'hook_liner_{i}'], **g, note='with its liner in one piece'))
        n = [k for k in (f'rear_stop_{i}', f'stop_shim_{i}', f'stop_liner_{i}') if k in P]
        out.append(Piece(S1, 'RK1-205' + q, '', f'rear stop, {side}', meshes(P, *n), SHELL, down=(0, s, 0), src=n, **g, note='with its liner in one piece'))
        base, lever = P[f'clamp_{i}'].mesh(), P[f'lever_{i}'].mesh()
        a = P[f'stop_pin_{i}'].mesh().bounding_box()
        hole = cyl(((a[0] + a[3]) / 2, s * (Y1 - .1), (a[2] + a[5]) / 2), (a[3] - a[0]) / 2 + pr.FIT['press'], s * (base.bounding_box()[4] - base.bounding_box()[1] + .2), 'y')
        cam = P[f'cam_{i}'].mesh().rotate((90, 0, 0))    # its section along the pin, wider by the gap
        b = lever.bounding_box()
        y0, y1 = (b[1] - 1, cam.bounding_box()[5] + pr.FIT['glue']) if s > 0 else (cam.bounding_box()[2] - pr.FIT['glue'], b[4] + 1)
        nest = Manifold.extrude(cam.slice(s * (min(abs(b[1]), abs(b[4])) + 3)).offset(pr.FIT['glue'], JoinType.Round), y1 - y0).translate((0, 0, y0)).rotate((-90, 0, 0))
        changed(f'clamp_{i}', 'hole for the stop pin 0.2 mm wider', hole)
        changed(f'lever_{i}', 'seat of the cam 0.2 mm wider on each side', nest)
        out.append(Piece(S1, 'RK1-207' + q, '', f'lever base, {side}', base - hole, SHELL, down=(0, -s, 0), src=[f'clamp_{i}'], **g))
        out.append(Piece(S1, 'RK1-210' + q, '', f'lever, {side}', lever - nest, SHELL, down=(0, -s, 0), sink=.3, src=[f'lever_{i}'], support=True, **sup))
        changed(f'lever_{i}', 'boss 0.3 mm lower, so that the arm lies on the plate too', *out[-1].cut_off())
        out.append(Piece(S1, 'RK1-211' + q, '', f'lever catch, {side}', P[f'lever_catch_{i}'].mesh(), SHELL, down=(0, s, 0), src=[f'lever_catch_{i}'], support=True, text=False, brim=8, **sup))
        out.append(Piece(S1, 'RK1-215' + q, '', f'end plate of the tie, {side}', meshes(P, f'tie_plate_{i}', f'tie_plate_pad_{i}'), SHELL, down=(0, s, 0), src=[f'tie_plate_{i}', f'tie_plate_pad_{i}'], **g, note='with its insulation in one piece'))
    x, z = D.CAMP
    pins, discs = [], []
    for s in (1, -1):
        e = Y1 + 30.05
        pins.append(cyl((x, s * (Y1 - 3), z), 7.9, s * 3, 'y') + cyl((x, s * (Y1 - .5), z), 4.8, s * (e - Y1 + .5), 'y') - cyl((x, s * e, z), pr.SELF_CUT['M3'] / 2, -s * 13, 'y'))
        discs.append(cyl((x, s * e, z), 8, s * 2.1, 'y') - cyl((x, s * (e - 1), z), pr.HOLE['M3'] / 2, s * 5, 'y'))
    changed('lever_pin_0', 'pin of 9.6 mm with a washer and a screw in place of the ring in a groove', *[cyl((x, s * (Y1 - 4), z), 9, s * 44, 'y') for s in (1, -1)])
    out.append(Piece(S1, 'RK1-208', 'A', 'lever pin', pins[0], SHELL, down=(0, -1, 0), more=equal(pins) if same(*pins) is not None else [turn_x()], src=['lever_pin_0', 'lever_pin_1'], text=False, **g))
    out.append(Piece(S1, 'RK1-208', 'B', 'washer on the lever pin', discs[0], SHELL, down=(0, -1, 0), more=equal(discs), src=['lever_pin_0', 'lever_pin_1'], text=False, **g))
    SCREWS.append((2, 'ISO 7380-1 M3 x 12', 'washers on the lever pins'))
    st = [P[f'stop_pin_{i}'].mesh() for i in (0, 1)]
    out.append(Piece(S1, 'RK1-212', '', 'stop pin', st[0], TALL, down=(0, 1, 0), more=equal(st), src=['stop_pin_0', 'stop_pin_1'], text=False, **tall, note='glue. Better a metal pin of 6 x 35 mm'))
    c = [P[f'cam_{i}'].mesh() for i in (0, 1)]
    M4 = same(*c)
    if M4 is not None:
        out.append(Piece(S1, 'RK1-209', '', 'cam', c[0], SHELL, down=(0, -1, 0), more=[M4], src=['cam_0', 'cam_1'], **g))
    else:
        out += [Piece(S1, 'RK1-209', q, f'cam, {t}', m, SHELL, down=(0, -s, 0), src=[f'cam_{i}'], text='209' + q, **g) for i, (q, t, m, s) in enumerate((('L', 'left', c[0], 1), ('R', 'right', c[1], -1)))]
    out.append(Piece(S1, 'RK1-214', '', 'rear tie', P['rear_tie'].mesh(), SHELL, src=['rear_tie'], **g))
    out.append(Piece(S1, 'RK1-217', '', 'rear catch with its tab', one_body(meshes(P, 'rear_catch', 'rear_catch_tab')), SHELL, down=(0, 1, 0), src=['rear_catch', 'rear_catch_tab'], support=True, **sup, note='a rubber band takes the place of the spring'))
    c = P['rail_caps_0'].mesh().decompose() + P['rail_caps_1'].mesh().decompose()
    out.append(Piece(S1, 'RK1-220', '', 'rail end cap', c[0], SHELL, down=(1, 0, 0) if c[0].bounding_box()[0] > 0 else (-1, 0, 0), more=equal(c), src=['rail_caps_0', 'rail_caps_1'], **g))
    c = P['cable_clamps'].mesh().decompose()
    out.append(Piece(S1, 'RK1-222', '', 'cable clamp', c[0], SHELL, down=(1, 0, 0), more=equal(c), src=['cable_clamps'], text=False, **g))
    c = P['pads_0'].mesh().decompose() + P['pads_1'].mesh().decompose()
    out.append(Piece(S1, 'RK1-219', '', 'pad on the rail', c[0], SHELL, more=equal(c), src=['pads_0', 'pads_1'], text=False, **g, note='double sided tape. Rubber in the working pod'))
    return out


def turn_x():
    """Turn by 180 degrees about x."""
    return np.column_stack([np.diag([1.0, -1.0, -1.0]), np.zeros(3)])


# ------------------------------------------------------------------ dummies
def board(P, name, parts, pid, title, both=False, drop=()):
    """Board with its parts. Mating plugs that hang in the air are left out, the real ones go there. Bodies that stand over the edge get material below, down to the board."""
    import shapely
    pcb = P[name].mesh()
    b = pcb.bounding_box()
    z0, z1 = b[2], b[5]
    area = shapely.Polygon(shadow(pcb).exterior)
    fill, away = [], []
    bodies = [c for n in parts for c in P[n].mesh().decompose()]
    m = max(join([pcb] + bodies).decompose(), key=lambda c: c.volume())
    for c in bodies:
        q = c.bounding_box()
        o = shadow(c).difference(area)
        if (c - m).volume() > .5 * c.volume():
            away.append(c)
        elif q[2] >= z0 and o.area > 2 and (c - m).volume() < .5 * c.volume():
            fill.append(prism(o.buffer(.001), z0, (q[2] + q[5]) / 2))
    if away:
        changed(name, 'plugs and cards that hang in the air are left out, the real ones go there', *away)
    if fill:
        changed(name, 'parts that stand over the edge of the board reach down to its underside', *fill)
        m = join([m] + fill)
    g = dict(group='dummies', plate='dummies')
    src = [name] + list(parts)
    if not both:
        return [Piece(S1, pid, '', title, m ^ box(-300, -300, z0, 300, 300, 400), DUMMY, src=src, faces='bt', **g)]
    up, lo = m.split_by_plane((0, 0, 1), (z0 + z1) / 2)
    return [Piece(S1, pid, 'A', title + ', upper half', up, DUMMY, src=src, faces='bt', **g), Piece(S1, pid, 'B', title + ', lower half', lo, DUMMY, down=UP, src=src, faces='bt', **g, note='glue below the upper half, screws through the holes keep both in line')]


def dummies(P):
    Q, D, H, M, W = modules()
    g = dict(group='dummies', plate='dummies')
    out = [Piece(S1, 'RK1-301', '', 'lidar, dummy', meshes(P, 'lidar_base', 'lidar_window', 'lidar_cap'), DUMMY, src=['lidar_base', 'lidar_window', 'lidar_cap'], support=True, faces='b', **g)]
    out.append(Piece(S1, 'RK1-302', '', 'front radar, dummy', meshes(P, 'radar_r0', 'radar_r0_housing'), DUMMY, down=pose('R0')[:, 0], src=['radar_r0', 'radar_r0_housing'], faces='tb', **g))
    out.append(Piece(S1, 'RK1-303', '', 'corner radar, dummy', meshes(P, 'radar_r1', 'radar_r1_housing'), DUMMY, down=pose('R1')[:, 0], more=[to_sensor('R1', f'R{i}') for i in (2, 3, 4)], src=[f'radar_r{i}{e}' for i in (1, 2, 3, 4) for e in ('', '_housing')], faces='tb', **g))
    out.append(Piece(S1, 'RK1-304', 'A', 'plug of the front radar, dummy', P['radar_r0_plug'].mesh(), DUMMY, down=pose('R0')[:, 0], src=['radar_r0_plug'], **g, note='tape. Take it off when the real plug is there'))
    out.append(Piece(S1, 'RK1-304', 'B', 'plug of a corner radar, dummy', P['radar_r1_plug'].mesh(), DUMMY, down=pose('R1')[:, 0], more=[to_sensor('R1', f'R{i}') for i in (2, 3, 4)], src=[f'radar_r{i}_plug' for i in (1, 2, 3, 4)], **g, note='tape. Take it off when the real plug is there'))
    cams = [to_sensor('C1', f'C{i}') for i in (0, 2, 3, 4, 5)]
    src = [f'camera_c{i}{e}' for i in (1, 0, 2, 3, 4, 5) for e in ('', '_lens')]
    out.append(Piece(S1, 'RK1-305', '', 'camera with lens, dummy', meshes(P, 'camera_c1', 'camera_c1_lens'), DUMMY, down=DOWN, more=cams, src=src, support=True, **g))
    out.append(Piece(S1, 'RK1-306', '', 'angled coax plug of a camera, dummy', one_body(P['camera_c1_plug'].mesh()), DUMMY, down=(0, 1, 0), more=cams, src=[f'camera_c{i}_plug' for i in (1, 0, 2, 3, 4, 5)], text=False, support=True, **g))
    a = [P[f'gnss_a{i}'].mesh() for i in (0, 1)]
    out.append(Piece(S1, 'RK1-307', '', 'antenna, dummy', a[0], DUMMY, more=equal(a), src=['gnss_a0', 'gnss_a1'], faces='b', **g))
    out += board(P, 'rk_car', ['rk_car_parts_black', 'rk_car_parts_grey', 'rk_car_parts_steel'], 'RK1-401', 'board RK-CAR, dummy', True)
    out.append(Piece(S1, 'RK1-401', 'C', 'Jetson module with its plate, dummy', meshes(P, 'jetson_module', 'jetson_transfer_plate'), DUMMY, src=['jetson_module', 'jetson_transfer_plate'], **g))
    out += board(P, 'rk_net', ['rk_net_parts_black', 'rk_net_parts_grey', 'rk_net_parts_steel'], 'RK1-402', 'board RK-NET, dummy')
    out += board(P, 'rk_pwr', ['rk_pwr_parts_black', 'rk_pwr_parts_steel', 'rk_pwr_parts_grey'], 'RK1-403', 'board RK-PWR, dummy')
    k = [board(P, f'rk_cam4_{q}', [f'rk_cam4_{q}_parts_{c}' for c in ('steel', 'black', 'grey')], 'RK1-404', 'board RK-CAM4, dummy')[0] for q in 'ab']
    a, b = (p.m.transform(p.matrix) for p in k)
    a0, b0 = (max(join([P[f'rk_cam4_{q}'].mesh()] + [P[f'rk_cam4_{q}_parts_{c}'].mesh() for c in ('steel', 'black', 'grey')]).decompose(), key=lambda c: c.volume()) for q in 'ab')
    M4 = same(a0, b0)
    if M4 is None:
        raise ValueError('the two camera boards are not equal')
    k[0].more, k[0].src = [M4], k[0].src + k[1].src
    out.append(k[0])
    out += board(P, 'rk_nav', ['rk_nav_parts_grey', 'rk_nav_parts_black', 'rk_nav_parts_steel', 'rk_nav_parts_gold'], 'RK1-405', 'board RK-NAV, dummy', True)
    # fans: struts and hub go down to the face that lies on the plate
    xa, xb = D.FAN_X
    f = []
    for n in ('fan_left', 'fan_right'):
        m = P[n].mesh()
        c = Manifold.extrude(m.rotate((0, -90, 0)).slice(xb - 2.5), 3.0).rotate((0, 90, 0))                # plan of frame, struts and hub, from x = 0 to 3
        c = c.translate((xb - 3.0 - c.bounding_box()[0], 0, 0))
        f.append(m + c)
        changed(n, 'struts and hub reach down to the face of the frame, no blades', c, P[n + '_rotor'].mesh())
    out.append(Piece(S1, 'RK1-308', '', 'main fan, dummy', f[0], DUMMY, down=(1, 0, 0), more=equal(f), src=['fan_left', 'fan_right'], faces='tb', **g))
    m = P['fan_inside'].mesh()
    z0 = Q.IFAN['z'][0]
    c = Manifold.extrude(m.slice(z0 + 2), 2.0).translate((0, 0, z0))
    changed('fan_inside', 'hub reaches down to the face of the frame', c)
    out.append(Piece(S1, 'RK1-309', '', 'inside fan, dummy', m + c, DUMMY, src=['fan_inside'], faces='bt', **g))
    p = [P[f'fan_plug_{i}'].mesh() for i in (0, 1)]
    out.append(Piece(S1, 'RK1-317', '', 'plug pair of a fan, dummy', p[0], DUMMY, down=(0, -1, 0), more=equal(p), src=['fan_plug_0', 'fan_plug_1'], text=False, brim=8, **g))
    # car connector, cut at the back of its flange
    m = P['connector'].mesh()
    y = -D.B - .64
    front, back = m.split_by_plane((0, 1, 0), y)[::-1]
    x, _, z = D.CONN
    front, back = dowels(front, back, [(x + 9, y, z), (x - 9, y, z)], (0, 1, 0))
    changed('connector', 'two holes for pieces of filament', *[rod((x + s * 9, y - 5, z), (0, 1, 0), 1.1, 10) for s in (1, -1)])
    out.append(Piece(S1, 'RK1-310', 'A', 'car connector, dummy, outside', front, DUMMY, down=(0, 1, 0), src=['connector'], **g, note='only until the real connector is there'))
    out.append(Piece(S1, 'RK1-310', 'B', 'car connector, dummy, inside', back, DUMMY, down=(0, -1, 0), src=['connector'], **g, note='glue, two short pieces of filament keep it in line'))
    out.append(Piece(S1, 'RK1-311', '', 'plug of the car cable, dummy', P['cable_plug'].mesh(), DUMMY, down=(0, 1, 0), src=['cable_plug'], support=True, text=False, **g, note='take the real plug when it is there'))
    # spacers of the boards
    s = [tube(p, 3.0, 1.3, Q.CAR_Z, Q.CAR_Z + 8) for p in Q.CAR_X]
    changed('rk_car_spacers', 'round, with a smooth hole', *[cyl((*p, Q.CAR_Z - .1), 3.2, 8.2) for p in Q.CAR_X])
    out.append(Piece(S1, 'RK1-330', '', 'spacer below RK-CAR', s[0], DUMMY, more=equal(s), src=['rk_car_spacers'], text=False, **g, note='the real ones come with the carrier'))
    p = Q.NET_MID
    import params
    out.append(Piece(S1, 'RK1-133', '', 'spacer between RK-NET and RK-CAR', tube(p, 2.8, pr.HOLE['M2.5'] / 2, params.NET_TOP, params.CAR_BOT), DUMMY, src=['rk_net_spacer'], text=False, **g))
    changed('rk_net_spacer', 'sleeve without stud and thread', cyl((*p, params.NET_TOP - 8), 3.2, 40))
    SCREWS.append((1, 'ISO 4762 M2.5 x 20', 'RK-CAR and RK-NET through their spacer into the floor'))
    return out


def screws():
    SCREWS[:0] = [(4, 'ISO 10642 M4 x 40', 'front tongues'), (4, 'ISO 10642 M4 x 30', 'rear stop lugs'), (4, 'ISO 10642 M4 x 40', 'toes for the levers'), (2, 'ISO 10642 M3 x 25', 'nose for the rear catch'), (2, 'ISO 10642 M3 x 12', 'lug for the sling')]
    return SCREWS


def pieces(P):
    CHANGES.clear()
    SCREWS.clear()
    out = expand(housing(P) + dome(P) + lid(P) + supports(P) + mounts_(P) + dome_caps(P) + rails(P) + dummies(P))
    screws()
    return out
