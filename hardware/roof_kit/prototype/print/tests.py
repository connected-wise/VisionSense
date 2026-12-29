"""The four test prints of settings.md. Sizes come from TESTS in printer.py. T1 is made in CadQuery, because it is also written as STEP."""
import math

import numpy as np

import printer as pr
from c1 import modules, skirt_down
from pieces import *
from solids import *

S = 'T'
KEYG = pr.JOINT['key']


def rounded(x0, y0, x1, y1, r):
    import shapely
    return shapely.box(x0 + r, y0 + r, x1 - r, y1 - r).buffer(r, 16)


# ------------------------------------------------------------------ T1 fit coupon
def coupon(kind):
    """Two halves (y below and above the seam) as CadQuery solids. kind: PETG has the half step of C1, ASA the tongue of C2."""
    import cadquery as cq
    T = pr.TESTS['T1']
    X, Y, Z = T['size']
    c = T['content']
    fl, ys, h = c['floor'], Y / 2, c['joint_height']
    bx = lambda x0, x1, y0, y1, z0, z1: cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
    cy = lambda x, y, z, r, l: cq.Workplane('XY', origin=(x, y, z)).circle(r).extrude(l)
    wall = 4.0
    a = bx(0, X, 0, ys, 0, fl).union(bx(0, wall, 0, ys, 0, fl + h))
    b = bx(0, X, ys, Y, 0, fl).union(bx(0, wall, ys, Y, 0, fl + h))
    if kind == 'PETG':                                   # outer tongue of half b goes over the cut
        s, g = pr.JOINT['step'], pr.FIT['key']
        b = b.union(bx(0, s['thick'], ys - s['length'], ys, fl, fl + h))
        a = a.cut(bx(-1, s['thick'] + g, ys - s['length'] - .3, ys + 1, fl - g, fl + h + 1))
    else:
        J = pr.JOINT['tongue']
        f0, f1 = J['flange']
        a = a.union(bx(wall - 1, J['rib'], ys - f0, ys, 0, fl + h))
        b = b.union(bx(wall - 1, J['rib'], ys, ys + f1, 0, fl + h))
        t = lambda w, l, e: bx(J['axis'] - w / 2, J['axis'] + w / 2, ys - .5, ys + l, 1.2 - e, fl + h + 1)
        a = a.union(t(J['thick'], J['length'], 0).intersect(bx(0, X, 0, Y, 0, fl + h - 1)))
        b = b.cut(t(J['groove'], J['depth'], .4).intersect(bx(0, X, ys, Y, 0, 99)))
        i = pr.INSERT['M4']
        for z in (fl + h - 7, fl + h - 7 - J['pitch']):
            hole = lambda r, y0, l: cq.Workplane('XZ', origin=(J['screw_axis'], y0 + l, z)).circle(r).extrude(l)
            a = a.cut(hole(pr.HOLE['M4'] / 2, ys - f0 - 1, f0 + 2))
            b = b.cut(hole(i['hole'] / 2, ys - .01, i['length'] + pr.INSERT_SPARE))
        for k, y0, y1 in (('a', 4, 18), ('b', 52, 66)):  # two faces that need support: one on Support for ABS, one on ASA with a gap
            t = bx(wall - .5, wall + 12, y0, y1, 22, 25)
            a, b = (a.union(t), b) if k == 'a' else (a, b.union(t))
    bow = [(-KEYG['length'] / 2, -KEYG['head'] / 2), (0, -KEYG['neck'] / 2), (KEYG['length'] / 2, -KEYG['head'] / 2), (KEYG['length'] / 2, KEYG['head'] / 2), (0, KEYG['neck'] / 2), (-KEYG['length'] / 2, KEYG['head'] / 2)]
    kx = [30 + i * 24 for i in range(3)]
    for x, g in zip(kx, c['key_gaps']):
        p = np.asarray(CrossSection([np.array(bow)]).offset(g, JoinType.Miter, 4.0).to_polygons()[0])
        w = cq.Workplane('XY', origin=(x, ys, -1)).polyline([(-q, r) for r, q in p]).close().extrude(KEYG['depth'] + 1)
        a, b = a.cut(w), b.cut(w)
    x = 26.0
    for m, d in c['bosses']:
        i = pr.INSERT[m]
        a = a.union(cy(x, 9, 0, d / 2, fl + c['boss_height'])).cut(cy(x, 9, fl + c['boss_height'] - i['length'] - pr.INSERT_SPARE, i['hole'] / 2, 20))
        x += 20
    for i, d in enumerate(c['holes']):
        b = b.cut(cy(26 + i * 11, ys + 28, -1, d / 2, 9))
    for i, m in enumerate(c['self_cut']):
        b = b.union(cy(92, ys + 15 + i * 12, 0, 3.5, fl + 5)).cut(cy(92, ys + 15 + i * 12, fl + 5 - 8, pr.SELF_CUT[m] / 2, 9))
    q = pr.CORD[c['groove']['cord']]
    r, L = c['groove']['radius'], c['groove']['length'] - math.pi / 2 * c['groove']['radius']
    y0, x1 = ys + 21, 24 + L - 4
    g = bx(24, x1, y0 - q['width'] / 2, y0 + q['width'] / 2, fl - q['depth'], fl + 1)
    ring = cq.Workplane('XY', origin=(x1, y0 - r, fl - q['depth'])).circle(r + q['width'] / 2).circle(r - q['width'] / 2).extrude(9).intersect(bx(x1, x1 + 30, y0 - r, y0 + 30, 0, 9))
    b = b.cut(g).cut(ring)
    return a, b


def t1(kind):
    c = pr.TESTS['T1']['content']
    k = 'P' if kind == 'PETG' else 'S'
    job = dict(PETG='C1 shell', ASA='C2 wall')[kind]
    ys = pr.TESTS['T1']['size'][1] / 2
    out = []
    for letter, s, t in zip('AB', coupon(kind), ('bosses', 'holes and groove')):
        m = solid(s, .02, .12)
        if letter == 'A':
            for i, g in enumerate(c['key_gaps']):        # number of the gap beside its pocket, on top
                n, *_ = text(f'{g:.2f}'[1:], 4.0, 1.4)
                m = m - n.translate((30 + i * 24, ys - 9.5, c['floor'] - .4))
        else:
            for i, d in enumerate(c['holes']):
                n, *_ = text(f'{d:g}', 3.2, 1.4)
                m = m - n.translate((26 + i * 11, ys + 32.8, c['floor'] - .4))
        out.append(Piece(S, f'T1{k}', letter, f'fit coupon {kind}, {t}', m, job, spin=0, text=False, group='T1', plate=f'T1 fit coupon {kind}', support=kind == 'ASA',
                         note='shelf on the wall: one on Support for ABS, one on ASA with a gap of 0.2 mm' if kind == 'ASA' and letter == 'A' else ''))
    at = [np.column_stack([spin_z(0)[:, :3], (0, i * 20.0, 0)]) for i in range(3)]
    out.append(Piece(S, f'T1{k}', 'X', 'bow tie key', key_piece(), job, more=at[1:], text=False, group='T1', plate=f'T1 fit coupon {kind}', brim=None, note='the same key goes into all three pockets'))
    return out


# ------------------------------------------------------------------ T2 long corner
def t2():
    Q, D, H, M, W = modules()
    import shapely
    T, c = pr.TESTS['T2'], pr.TESTS['T2']['content']
    A, B = D.A, D.B
    q = shapely.box(0, 0, A + 1, B + 1)
    o = D.outline(0.0).intersection(q)
    wall = o.difference(D.outline(c['wall']))
    e = c['bar']
    floor = o.difference(D.outline(c['flange'])).union(shapely.box(0, 0, A, e)).union(shapely.box(0, 0, e, B)).intersection(o)
    m = prism(floor, 0, c['floor']) + prism(wall, 0, c['height'])
    b = []
    for ax, (u, v) in c['marks'].items():                # blocks: their outer faces are the measuring faces
        for p0, p1 in ((u, u + 8), (v - 8, v)):
            b.append(box(p0, 3, 1, p1, e - 3, c['floor'] + 8) if ax == 'x' else box(3, p0, 1, e - 3, p1, c['floor'] + 8))
    m = join([m, *b])
    for ax, (u, v) in c['marks'].items():
        n, *_ = text(f'{v - u} mm', 6.0, 1.4)
        n = n if ax == 'x' else n.rotate((0, 0, 90))
        m = m - n.translate(((u + v) / 2, e / 2, c['floor'] - .4) if ax == 'x' else (e / 2, (u + v) / 2, c['floor'] - .4))
    return [Piece(S, 'T2', '', 'long corner', m, T['job'][0], spin=0, text=False, group='T2', plate='T2 long corner', note='measure between the outer faces of the blocks: ' + ' and '.join(f'{v - u} mm' for u, v in c['marks'].values()))]


# ------------------------------------------------------------------ T3 leak box
def t3():
    T, c, J = pr.TESTS['T3'], pr.TESTS['T3']['content'], pr.JOINT['tongue']
    X, Y, Z = T['size']
    a, w, fl, land = X / 2, c['wall'], c['floor'], c['land']
    H = Z - c['lid']
    r = 4.0
    m = prism(rounded(-a, -a, a, a, r), 0, H) - prism(rounded(-a + w, -a + w, a - w, a - w, 1.0), fl, H + 1)
    ring = rounded(-a, -a, a, a, r)
    hole = lambda e: rounded(-a + e, -a + e, a - e, a - e, max(r, 9.0) if e > 8 else 1.0)
    n = 24                                               # land for the lid on a slope of 45 degrees
    d = land - w
    steps = [prism(ring.difference(hole(w + d * (i + 1) / n)), H - 5 - d + d * i / n, H - 5 - d + d * (i + 1) / n + .02) for i in range(n)]
    m = join([m, *steps, prism(ring.difference(hole(land)), H - 5, H)])
    p = a - c['edge']
    i4 = pr.INSERT['M4']
    corners = [(sx * p, sy * p) for sx in (1, -1) for sy in (1, -1)]
    m = join([m] + [prism(rounded(min(x, math.copysign(a - 1, x)) - 6 * (x > 0), min(y, math.copysign(a - 1, y)) - 6 * (y > 0), max(x, math.copysign(a - 1, x)) + 6 * (x < 0), max(y, math.copysign(a - 1, y)) + 6 * (y < 0), 2.0), fl - 1, H) for x, y in corners])
    m = m - join([cyl((x, y, H + .01), i4['hole'] / 2, -i4['length'] - pr.INSERT_SPARE) for x, y in corners])
    # joint in the plane y = 0 round walls and floor
    f0, f1 = J['flange']
    inner = lambda e: box(-a + e, -99, e, a - e, 99, 99)
    rib = lambda y0, y1: (box(-a + 1, y0, 1, a - 1, y1, H) - inner(J['rib']))
    A = (m ^ box(-99, -99, -9, 99, 0, 99)) + rib(-f0, 0)
    B_ = (m ^ box(-99, 0, -9, 99, 99, 99)) + rib(0, f1)

    def loop(t, l, y0, top):
        return box(-a + J['axis'] - t / 2, y0, J['axis'] - t / 2, a - J['axis'] + t / 2, l, top) - inner(J['axis'] + t / 2)
    A = A + loop(J['thick'], J['length'], -1, H - 1.0)
    B_ = B_ - loop(J['groove'], J['depth'], -.01, H - .6)
    s = J['screw_axis']
    pts = [(sx * (a - s), z) for sx in (1, -1) for z in (H - 15, s)] + [(sx * (a - s) / 3, s) for sx in (1, -1)]
    for x, z in pts:                                     # the heads are inside, like in the pod
        A = A - cyl((x, -f0 - 1, z), pr.HOLE['M4'] / 2, f0 + 2, 'y') - cyl((x, -f0 - 22, z), 4.7, 22, 'y')
        B_ = B_ - cyl((x, -.01, z), i4['hole'] / 2, i4['length'] + pr.INSERT_SPARE, 'y')
    # lid with the groove of the lid of the pod
    q = pr.CORD[c['cord']]
    L = prism(rounded(-a, -a, a, a, r), H, Z)
    e = c['seal_at']
    line = rounded(-a + e, -a + e, a - e, a - e, 7.8)
    L = L - prism(line.buffer(q['width'] / 2).difference(line.buffer(-q['width'] / 2)), H - 1, H + q['depth'])
    L = L - join([cyl((x, y, H - 1), pr.HOLE['M4'] / 2, 20) for x, y in corners])
    g = dict(group='T3', plate='T3 leak box')
    return [Piece(S, 'T3', 'A', 'leak box, half with tongue', A, T['job'][0], spin=0, faces='tfklr', **g, note=f'{len(pts)} M4 x 16 with washer hold the halves together'), Piece(S, 'T3', 'B', 'leak box, half with groove', B_, T['job'][0], spin=0, faces='tfklr', **g, note=f'{len(pts)} + 4 inserts M4 x 8.1'),
            Piece(S, 'T3', 'C', 'leak box, lid', L, T['job'][0], down=UP, spin=0, faces='tb', **g, note='cord 3.0 mm, 4 M4 x 12')]


# ------------------------------------------------------------------ T4 dome sample
def t4(P):
    T = pr.TESTS['T4']
    x0, x1, y0, y1 = T['content']['box']
    m = P['pod_dome'].mesh() ^ box(x0, y0, 0, x1 + 9, y1 + 9, 400)
    m = max(m.decompose(), key=lambda q: q.volume())
    return [Piece(S, 'T4', '', 'dome sample', m, T['job'][0], down=skirt_down('A'), sink=pr.DOME_STAND['sink'], src=['pod_dome'], support=True, group='T4', plate='T4 dome sample', text=False, note='front left corner of the dome with one screw seat')]


def step_files(folder):
    """STEP of the joint coupon, both kinds. The numbers engraved in the print are left out."""
    import cadquery as cq
    out = []
    for k in pr.TESTS['T1']['material']:
        a = cq.Assembly(name=f'T1-{k}')
        for n, s in zip('AB', coupon(k)):
            a.add(s, name=f'T1-{k}-{n}')
        f = folder / f'T1-fit-coupon-{k}.step'
        a.export(str(f), exportType='STEP')
        out.append(f)
    return out


def pieces(P):
    return t1('PETG') + t1('ASA') + t2() + t3() + t4(P)
