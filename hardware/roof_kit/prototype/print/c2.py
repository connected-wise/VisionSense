"""C2, the working pod: the walls round the metal frame, the dome and the small parts that stay printed. ASA. The walls keep water and wind out, they carry nothing else.

The walls are the housing of the pod model above the seal strip, without everything that the metal frame does: seat of the lid, bosses, floor. All places come from ../frame/c2_frame.py and from the pod model."""
import hashlib
import math
import pickle
import re
from pathlib import Path

import numpy as np

import printer as pr
from c1 import BL, BR, FL, FLAT, FR, WHERE, dome_caps, dome_quarters, mesh_pieces, modules, rod, skirt_down, tool
from pieces import *
from solids import *

S2, WALL, SMALL, DOME = 'C2', 'C2 wall', 'C2 small', 'C2 dome'
CHANGES, SCREWS = [], []
FRAME = HERE.parent / 'frame'
GONE = r'pod_body|wordmark_.*|type_plate|fan_shroud.*|fan_inserts|fan_foam|radar_carrier.*|radar_pad.*|tie_bases|tie_base_screws|ground_stud|coax_c\d|.*_screws.*|pod_shoe.*|@.*|pod_dome|sling.*|cable|pod_seam.*|rear_grille|window_.*|bezel_.*|lift_plugs'      # not there in C2, soft, or sits on the wall
J = pr.JOINT['tongue']
RIB, AXIS_X, FLANGE = J['rib'], J['screw_axis'], J['flange']


def changed(part, why, *volumes):
    CHANGES.append((part, why, join(list(volumes))))


def frame_model():
    """Module c2_frame and the meshes of its parts, kept in the cache folder."""
    sys.path.insert(0, str(FRAME))
    import c2_frame as F
    f = Path(CACHE) / f'frame-{hashlib.sha256((stamp() + (FRAME / "c2_frame.py").read_text()).encode()).hexdigest()[:16]}.pkl' if CACHE else None
    if f and f.exists():
        return F, {k: closed(*v) for k, v in pickle.loads(f.read_bytes()).items()}
    B = {k: solid(v, .1, .3) for k, v in F.build().items()}
    if f:
        for old in f.parent.glob('frame-*.pkl'):
            old.unlink()
        f.write_bytes(pickle.dumps({k: arrays(v) for k, v in B.items()}))
    return F, B


def obstacles(P, F, B):
    """Everything that stands beside the walls in C2: name -> mesh."""
    Q, *_ = modules()
    up = {r'connector.*|cable_plug': (0, -F.CONN_OUT, 0), r'(pod_gland|radar_cable)_r[1-4]': (0, 0, 4), 'pod_gland_fans': (0, 0, 8)} | {k: v for k, v in F.SHIFT.items()}
    out = dict(B)
    for n, p in P.items():
        if p.group in ('rails', 'crossbars') or re.fullmatch(GONE, n):
            continue
        out[n] = p.mesh().translate(next((v for k, v in up.items() if re.fullmatch(k, n)), (0, 0, 0)))
    return out


def dry_side(D):
    """Plan of the pod without the pockets that are open to the outside."""
    import shapely
    return D.outline(0.0).difference(shapely.union_all([D.pocket_plan(q, 0.0) for q in D.RAD] + [D.bay_plan(0.0)]))


def filled(g):
    import shapely
    return shapely.union_all([shapely.Polygon(q.exterior) for q in getattr(g, 'geoms', [g]) if q.geom_type == 'Polygon'])


def areas_list(g):
    return [q for q in getattr(g, 'geoms', [g]) if q.geom_type == 'Polygon']


def boss(p, d, r, length, low):
    """Boss on the dry side of a wall whose outer face is at p, with a slope of 45 degrees below it that starts at the height low or above."""
    p, d = np.asarray(p, float), np.asarray(d, float)
    b = rod(p + d * .8, d, r, length - .8)
    z = max(low, p[2] - r - length)
    side, q = np.cross((0, 0, 1), d), p * (1, 1, 0) + np.array([0, 0, z])
    block = lambda u: place(box(-r * .8, .8, 0, r * .8, u, 1), q, side, (0, 0, 1))
    c = block(1.6)
    if (c.bounding_box()[0] + c.bounding_box()[3]) / 2 * d[0] + (c.bounding_box()[1] + c.bounding_box()[4]) / 2 * d[1] < q @ d:      # the block must lie on the dry side
        side = -side
        c = block(1.6)
    return Manifold.batch_hull([b, c if z > low else block(max(1.6, length - (p[2] - r - low)))])


def walls_whole(P, F, B):
    """The ring of walls in one piece."""
    Q, D, H, M, W = modules()
    import shapely
    z0, zr = F.STRIP_Z[1], D.ZR                          # underside of the foot, top of the ring
    prs = lambda g, a, b: prism(g, a, b)
    m = P['pod_body'].mesh() ^ box(-300, -300, z0, 300, 300, 300)
    dry = dry_side(D)
    m -= join([prs(D.pocket_plan(q, 0.0), z0 - 1, z0 + 3) for q in D.RAD])      # floors of the radar pockets: the metal plate lies there
    passages = [(np.array(p, float) + (0, 0, {'fans': 8.0}.get(k, 0.0 if k in ('R0', 'vent') else 4.0)), np.array(d, float), t, np.array(p, float)) for k, (p, d, t) in {**Q.GL, 'vent': Q.VENT}.items()]
    for p, d, t, old in passages:                        # old holes shut
        m += rod(old + d * .01, d, t / 2 + .6, 3.9) ^ box(-300, -300, z0, 300, 300, 300)
    for x, z in getattr(Q, 'LIFT_X', []):                # threads for the carrying grips: a printed wall must not carry the pod
        for s in (1, -1):
            m += rod(np.array((x, s * (D.B - .01), z)), np.array((0.0, -s, 0.0)), 4.6, 2.9)
    x, y, z = D.CONN
    pad = box(x - 25, F.WALL_AT_CONN, z0, x + 25, -D.B + 4, z + 24)
    m = m - box(x - 25, -D.B - 5, z0 - 1, x + 25, -D.B + 12, D.ZS - D.RIM_T) + pad
    # the closed space: walls of 3 mm, no bosses. The ring takes the place of the seat for the lid
    pockets = shapely.union_all([D.pocket_plan(q, 0.0) for q in D.RAD if q != 'R0'])
    m -= prs(F.CAVITY.buffer(D.WALL - pr.LIMIT['wall_wet']).difference(pockets.buffer(D.WALL + .5)).union(F.CAVITY), z0 - 1, F.RB)
    m -= prs(filled(F.RING_PLAN).buffer(.6), F.RB - .01, F.RT + .01)
    m -= join([prs(F.frame(q, F.LEG[0] - 1.0, D.WELL_X[1] + .4, -F.HEAD_W - .6, F.HEAD_W + .6), F.HEAD_Z - .6, D.LEDGE + .1) for q in D.CAM])
    # the feet of the corner radars reach up to 1.9 mm behind their pocket: the wall makes room there and gets thicker inside
    back = shapely.union_all([D.frame(q, -D.P.SENS[q]['size'][2] - D.DEEP[q] - 2.1, -D.P.SENS[q]['size'][2] - D.DEEP[q] + .1, -F.radar_size(q)[3] - 1, F.radar_size(q)[3] + 1) for q in D.RAD if q != 'R0'])
    m += prs(F.CAVITY.buffer(.1).difference(F.CAVITY.buffer(-.8)).intersection(back.buffer(6)), z0, z0 + 12)
    m -= prs(back, z0 - 1, z0 + 8)
    # fan bay: the fan plate stands on the metal, the supports of the shroud go
    bay = box(-300, -D.BAY + .01, z0 - 1, D.XR - 4.01, D.BAY - .01, zr + 1)
    room = box(-172, -16, 50, D.XR - 3, 38, 70)          # room for the plugs of RK-PWR
    m -= bay - room
    m += join([cyl((-172.0, v, D.FAN_Z - 35.75), 5.6, 2.2, 'x') for v in (D.FAN_Y - 35.75, 35.75 - D.FAN_Y)]) ^ room      # recess for the shroud shut
    # foot, ledge below the ring
    legs = F.WELL_LEGS
    foot = F.SEAL_FOOT.buffer(6.0).intersection(dry).difference(shapely.union_all([F.FREE_IN, legs, back, F.BOARD, F.box(x - 25, -D.B - 9, x + 25, -D.B + 3)]))
    m += prs(foot, z0, z0 + 4)
    small = [shapely.Polygon(i) for g in areas_list(plan(m, z0 + .5)) for i in g.interiors]
    small = [g for g in small if g.area < 80]            # rests of the old holes in the land
    if small:
        m += prs(shapely.union_all(small).buffer(.1), z0, z0 + 4)
    seat = F.LID.buffer(D.LID_GAP)
    posts = shapely.union_all([F.post_plan(i, 1.0) for i in range(len(F.POST_AT))])
    deep, zt = 9.0, F.LEDGE_Z[0] + 4.0
    ledge = seat.difference(F.LID.buffer(-deep)).difference(shapely.union_all([posts, legs]))
    hang = seat.buffer(3.0).difference(seat.buffer(-.5)).difference(shapely.union_all([posts, legs, *[D.rnd(D.frame(q, D.WELL_X[0], D.FOOT_X, -D.WELL_W[q], D.WELL_W[q]), convex=D.WELL_R) for q in D.CAM]]))
    m += prs(ledge, F.LEDGE_Z[0], zt)
    gaps = F.CAVITY.buffer(D.WALL).intersection(dry).difference(seat.buffer(-.5))      # narrow gaps between the round corners of the lid and the wall
    gaps = shapely.union_all([g for g in getattr(gaps, 'geoms', [gaps]) if g.area < 150])
    if not gaps.is_empty:
        m += prs(gaps, F.LEDGE_Z[0], F.RB + .5)
    m += prs(hang.intersection(dry), F.LEDGE_Z[0], F.RB + .5)
    steps = 22
    beside, h = plan(m, F.LEDGE_Z[0] - 6), deep / steps            # slope of 45 degrees below the ledge, where a wall stands behind it
    wide = seat.buffer(1.7).intersection(dry).difference(F.LID.buffer(-deep)).difference(shapely.union_all([posts, legs]))
    slope = []
    for i in range(steps):
        t = (i + 1) * h
        g = wide.intersection(beside.buffer(t)).difference(seat.buffer(-t - .5))
        if not g.is_empty:
            slope.append(prs(g, F.LEDGE_Z[0] - deep + i * h, F.LEDGE_Z[0] - deep + (i + 1) * h + .02))
    m = join([m, *slope])
    # screws from below, passages, connector
    ins = pr.INSERT['M4']
    m = join([m] + [cyl((*p, z0), ins['hole'] / 2 + ins['wall'], 10.0) for p in F.WALL_X] + [boss(p, d, {12: 10.0, 16: 11.5}[t], 8.5, z0) for p, d, t, _ in passages])
    cut = [cyl((*p, z0 - .01), ins['hole'] / 2, ins['length'] + 1.0) for p in F.WALL_X] + [cyl((*p, z0 - .01), ins['hole'] / 2 + .5, .5, 'z', ins['hole'] / 2) for p in F.WALL_X]
    cut += [rod(p - d * 6, d, (t - 1.5) / 2 + .1, 24) for p, d, t, _ in passages] + [rod(p - d * 9, d, {12: 9.8, 16: 13.0}[t], 9.0) for p, d, t, _ in passages] + [rod(p + d * 8.5, d, {12: 8.4, 16: 12.2}[t], 14.0) for p, d, t, _ in passages]      # hole for the thread, room for the hexagon outside and the nut inside
    yf = F.WALL_AT_CONN
    slot = Manifold.batch_hull([box(x - 15, yf - 1, z - 13, x + 15, -D.B + 14, z + 7), box(x - 8, yf - 1, z + 13, x + 8, -D.B + 14, z + 14)])
    cut += [cyl((x, yf - 1, z), 20.25, 6.5, 'y'), slot] + [cyl((x + a, yf - 1, z + b), 2.0, 6.0, 'y') for a in (19.05, -19.05) for b in (19.05, -19.05)]
    for sx, sy, _ in W.dome_seats()[:4]:                 # M5 inserts for the dome posts
        i5 = pr.INSERT['M5']
        cut += [cyl((sx, sy, zr + .01), i5['hole'] / 2, -i5['length'] - 1.0), cyl((sx, sy, zr + .01), i5['hole'] / 2 + .5, -.5, 'z', i5['hole'] / 2)]
    # groove below the outer edge: water drips off and does not creep to the strip
    edge = F.outline(1.4).difference(F.outline(2.9)).intersection(dry)
    cut.append(prs(edge, z0 - 1, z0 + 1.0))
    cut += [prs(shadow(B[f'radar_foot_r{i}'] ^ box(-300, -300, z0 - 1, 300, 300, z0 + 8)).buffer(.4), z0 - 1, z0 + 8) for i in range(1, 5)]
    m = tidy(m - join(cut), z0 + 2.0, zr, .8, 1.6)[0]
    return m


def seams(P, F, B, obs, m):
    """Places of the four seams: name -> (axis, place, z from, z to of the rib). As near to the middle as the parts beside the wall allow."""
    Q, D, H, M, W = modules()
    z1 = F.LEDGE_Z[0] + 3.5
    side = dict(left=('x', 1, D.B), right=('x', -1, D.B), front=('y', 1, 165.0), rear=('y', -1, 164.0))
    side['front'] = ('y', 1, D.pocket_plan('R0', 0.0).bounds[0])
    side['rear'] = ('y', -1, D.WALL - D.XR)
    near = [(n, o) for n, o in obs.items() if n != 'plate']
    glands = [np.array(p[:2]) for p, *_ in (*Q.GL.values(), Q.VENT)]
    out = {}
    for name, (ax, s, face) in side.items():
        k = 'xy'.index(ax)
        best = None
        for v in sorted(np.arange(-60, 60.5, 2.5), key=abs):
            at = np.zeros(2)
            at[k], at[1 - k] = v, s * face
            if min(math.hypot(*(np.array(p) - at)) for p in F.WALL_X if abs(p[1 - k] - s * face) < 30) < 14.0 or min(math.hypot(*(g - at)) for g in glands) < 26:
                continue
            if name == 'right' and D.CONN[0] - 45 < v < D.CONN[0] + 45:
                continue
            lo, hi = [0, 0, F.STRIP_Z[1]], [0, 0, z1]
            lo[k], hi[k] = v - 12, v + 12
            lo[1 - k], hi[1 - k] = sorted((s * (face + .3), s * (face + 8)))
            if (box(*lo, *hi) ^ m).volume() > 1:         # the wall is not flat here
                continue
            for a in (F.STRIP_Z[1], 60.0, 66.0):
                lo, hi = [0, 0, a], [0, 0, z1]
                lo[k], hi[k] = v - 13, v + 13
                lo[1 - k], hi[1 - k] = sorted((s * (face - 3.5), s * (face - RIB - .8)))
                t = box(*lo, *hi)
                if all((t ^ o).volume() < 1 for _, o in near):
                    cost = abs(v) + 1.5 * (a - F.STRIP_Z[1])
                    if best is None or cost < best[0]:
                        best = cost, (ax, float(v), a, z1, s, face)
                    break
        if best is None:
            raise ValueError(f'no place for the seam in the {name} wall')
        out[name] = best[1]
    return out


def tongue(ax, c, s, face, a, b, grow=0.0):
    """Tongue across the seam: from 1 mm before it to 5 mm behind it."""
    t, L = (J['groove'], J['depth']) if grow else (J['thick'], J['length'])
    u = sorted((s * (face - J['axis'] - t / 2), s * (face - J['axis'] + t / 2)))
    lo, hi = [0, 0, a - .4 * bool(grow)], [0, 0, b + .4 * bool(grow)]
    k = 'xy'.index(ax)
    lo[k], hi[k] = c - 1, c + L
    lo[1 - k], hi[1 - k] = u
    return box(*lo, *hi)


def walls(P):
    Q, D, H, M, W = modules()
    F, B = frame_model()
    obs = obstacles(P, F, B)
    m = walls_whole(P, F, B)
    S = seams(P, F, B, obs, m)
    zr, st = D.ZR, pr.JOINT['step']
    big = 400.0
    c = {k: v[1] for k, v in S.items()}
    cells = {FL: (c['left'], big, c['front'], big), FR: (c['right'], big, -big, c['front']), BL: (-big, c['left'], c['rear'], big), BR: (-big, c['right'], -big, c['rear'])}
    q = {k: m ^ box(a, y0, 0, b, y1, 300) for k, (a, b, y0, y1) in cells.items()}
    low = {'left': BL, 'right': BR, 'front': FR, 'rear': BR}      # piece on the lower side of the seam: it carries the tongue and the lap
    high = {'left': FL, 'right': FR, 'front': FL, 'rear': BL}
    g = pr.FIT['key']
    for name, (ax, v, a, b, s, face) in S.items():
        k = 'xy'.index(ax)
        L, U = low[name], high[name]
        # lap in the outer half of the wall above the closed space
        lo, hi = [0, 0, F.RB], [0, 0, zr + 1]
        lo[k], hi[k] = v, v + st['length']
        lo[1 - k], hi[1 - k] = sorted((s * (face + .5), s * (face - st['thick'])))
        lap = [(lo, hi)]
        if a > F.STRIP_Z[1] + .1:                        # and below the ribs where they start higher
            lap.append(([lo[0], lo[1], F.STRIP_Z[1] - 1], [hi[0], hi[1], a]))
        if name == 'front':                              # and in the roof over the front radar, that is only 2 mm thick
            r = [face - .5, v, zr - 1.0], [D.A + 1, v + st['length'], zr + 1]
            lap = [([lo[0], lo[1], F.RB], [hi[0], hi[1], zr - 3.0]), r, *lap[1:]]
        for lo_, hi_ in lap:
            t = box(*lo_, *hi_) ^ m
            e = np.array([g, g, g])
            e[k] = .3
            w = box(*(np.array(lo_) - e * (np.arange(3) != k)), *(np.array(hi_) + e))
            q[L], q[U] = q[L] + t, q[U] - w
        # ribs, tongue, screws
        def rib(d0, d1):
            lo, hi = [0, 0, a], [0, 0, b]
            lo[k], hi[k] = sorted((v + d0, v + d1))
            lo[1 - k], hi[1 - k] = sorted((s * (face - 1.0), s * (face - RIB)))
            return box(*lo, *hi)
        q[L], q[U] = q[L] + rib(-FLANGE[0], 0), q[U] + rib(0, FLANGE[1])
        ta, tb = a + (1.2 if a <= F.STRIP_Z[1] + .1 else .0), b
        q[L] += tongue(ax, v, s, face, ta, tb - .4)
        q[U] -= tongue(ax, v, s, face, ta, tb - .4, 1) ^ box(*[(-big, v - .01)[i == k] for i in range(2)], 0, big, big, 300)
        n = 2 if b - a > 30 else 1
        zs = [b - 8.5, max(a + 7.5, b - 8.5 - J['pitch'])][:n]
        for z in zs:
            p = np.zeros(3)
            p[k], p[1 - k], p[2] = v, s * (face - AXIS_X), z
            d = np.zeros(3)
            d[k] = 1.0
            i4 = pr.INSERT['M4']
            q[L] -= rod(p - d * 40, d, pr.HOLE['M4'] / 2, 41)
            q[U] -= join([rod(p - d * .01, d, i4['hole'] / 2, i4['length'] + 1.0), place(cyl((0, 0, 0), i4['hole'] / 2 + .4, .4, 'z', i4['hole'] / 2), p - d * .01, (0, 0, 1), d)])
        SCREWS.append((n, 'ISO 4762 M4 x 16 with washer', f'joint of the walls, {name}'))
        SCREWS.append((n, 'insert M4 x 8.1', f'joint of the walls, {name}'))
    SCREWS.append((len(F.WALL_X), 'insert M4 x 8.1', 'foot of the walls, for the screws of the frame from below'))
    SCREWS.append((4, 'insert M5 x 9.5', 'top of the walls, for the four corner posts of the dome'))
    out = []
    for k, v in q.items():
        d = sorted(v.decompose(), key=lambda x: -x.volume())
        for x in d[1:]:
            if x.volume() > 60:
                raise ValueError(f'wall {WHERE[k]} has a loose body of {x.volume():.0f} mm3 at {np.round(x.bounding_box(), 1)}')
        out.append(Piece(S2, 'RK1-101', k, f'walls, {WHERE[k]}', d[0], WALL, src=['pod_body'], support=True, group='walls', plate='wall ' + WHERE[k], faces='tklfr', spin=0))
    return out


def dome(P):
    out = [Piece(S2, 'RK1-110', k, f'dome, {WHERE[k]}', v, DOME, down=skirt_down(k), sink=pr.DOME_STAND['sink'], src=['pod_dome'], support=True, group='dome', plate='dome ' + WHERE[k].split()[0], faces='f' if k in (FL, BL) else 'k') for k, v in dome_quarters(P).items()]
    changed('pod_dome', FLAT, *[v for p in out for v in p.cut_off()])
    return out


def small(P):
    g = dict(group='small', plate='small parts')
    out = [Piece(S2, 'RK1-129', '', 'rear grille', P['rear_grille'].mesh(), SMALL, down=(-1, 0, 0), src=['rear_grille'], **g)]
    n = numbered(P, 'bezel_c')                           # some states of the model have no frames
    if n:
        b = [P[k].mesh() for k in n]
        out.append(Piece(S2, 'RK1-120', '', 'window frame', b[0], SMALL, down=(1, 0, 0), more=equal(b), src=n, text=False, **g))
    out += [Piece(S2, 'RK1-111', k, t, v, SMALL, src=['pod_seam_mesh'], text=False, **g, note='only until the metal mesh is there') for k, t, v in mesh_pieces(P)]
    return out + dome_caps(P, S2, SMALL, 'small parts')


def pieces(P):
    CHANGES.clear()
    SCREWS.clear()
    return expand(walls(P) + dome(P) + small(P))
