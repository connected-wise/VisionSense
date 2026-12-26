"""Sheets of the large made parts: RK1-DR-03 housing, 04 lid, 05 dome, 06 lidar plate and posts."""
from collections import defaultdict

from common import *

import body as Q
import hardware as HW
import top as W
import mounts as M
from dims import *
import numpy as np
from shape import bx, move

STEP_NOTE = 'The 3D file is the reference for every shape without a dimension here, with a tolerance of ±0.2 mm to the datums on machined faces.'


# ---------------------------------------------------------------- RK1-DR-03 housing
def _housing_holes(d):
    """All vertical holes of the housing in groups, read from the solid. Groups are found by position from the lists in body.py."""
    b = d['pod_body']
    hs = holes(b, (0, 0, 1), 12)
    cx, cy, e = *Q.IFAN['c'], Q.IFAN['p']
    near = lambda pts: lambda h: any(math.dist(h['c'][:2], p[:2]) < .3 for p in pts)
    grp = [('A', 'lid', Q.LID_X), ('B', 'RK-CAR', [p for p in Q.CAR_X if p != Q.CAR_PIN]), ('C', 'RK-NET and its middle spacer', Q.NET_X + [Q.NET_MID]), ('D', 'RK-PWR', Q.PWR_X),
           ('E', 'camera shelves', Q.SHELF_X['A'] + Q.SHELF_X['B']), ('F', 'cable tie bases', Q.BASES), ('G', 'inside fan', [(cx + a, cy + f) for a in (e, -e) for f in (e, -e)]),
           ('H', 'caps of the camera wells', [p for q in CAM for p in Q.cap_screws(q)]), ('J', 'camera holders', [spot(q, *p) for q in CAM for p in Q.HOLD_X]), ('K', 'pins of the camera holders', [spot(q, -8.0, 0) for q in CAM]),
           ('L', 'dome posts', [c[:2] for c in Q.dome_columns()[:4]]), ('M', 'intake mesh', [(200, y) for y in W.MESH_Y]), ('N', 'earth stud', [Q.GROUND]), ('P', 'stud of RK-CAR below the SFP cage', [Q.CAR_PIN]),
           ('R', 'screws of the radar carriers, from above', [spot(q, -P.SENS[q]['size'][2] - 7, y) for q in RAD for y in Q.RAD_X[q]]), ('S', 'drains', [p for p, _ in Q.DRAINS])]
    out = []
    for g, use, pts in grp:
        row = []
        for p in pts:
            c = [h for h in hs if math.dist(h['c'][:2], p[:2]) < .05]
            if not c:
                raise ValueError(f'no hole in the housing at {p} for {use}')
            h = min(c, key=lambda q: abs(q['r'] - {'R': 2.25, 'S': 3.0}.get(g, HW.CORE.get('M4') / 2)) if g in 'RS' else q['r'])
            row.append((p[0], p[1], h))
        out.append((g, use, row))
    return out


def _depth(h):
    return h['hi'] - h['lo']


def _behind(shape, g, row):
    """Smallest thickness of metal below the blind holes of a group, for a table. A hole that opens into something below it is named with 0."""
    t = metal_behind(shape, [((h['c'][0], h['c'][1], h['lo']), h['r']) for _, _, h in row], (0, 0, -1))
    m = min([q for q in t if q > .05] or [0])
    bad = [f'{g}{i + 1}' for i, q in enumerate(t) if q <= .05]
    return (f'{m:.1f}' if m < 9.95 else 'over 10') + (f'; {", ".join(bad)}: 0' if bad else '')


TIP = 'The 3D file has flat hole bottoms. A drill tip of 118° is 0.3 x the drill diameter longer: M3 0.8 mm, M4 1.0 mm, M6 1.5 mm. '


def _spec(g, row):
    """Text for the size of a group of holes."""
    r = row[0][2]['r']
    t = thread_of(r)
    if g == 'K':
        return 'Ø3 H7', num(2 * r)
    if g == 'P':
        return 'Ø2.7', num(2 * r)
    return (t if t else f'Ø{num(2 * r)}'), num(2 * r)


def _lugs(d):
    """Boxes of the lugs on the left side, from the solid that body.py makes."""
    l = shape_of(Q.body_lugs())
    cut = lambda *b: l.intersect(shape_of(bx(*b))).BoundingBox()
    return dict(front=cut(100, 300, 0, 120, 0, Z0 - 6), stem=cut(100, 300, 0, 120, 29, Z0 - 6), rear=cut(-300, -100, 0, 120, 0, Z0 - 1), toe=cut(-300, -100, 140, 200, 0, Z0 - 9), leg=cut(-300, -100, 140, 200, Z0 - 13, Z0 - 9),
                shape=l)


def body_tight(d):
    """The table of tight tolerances of the housing. One table, the marks stand on all sheets of the housing."""
    g = _lugs(d)
    gel = GEL
    px = [P.SPEC['sensors']['camera']['lenses'][n]['fov_h'] / 1920 for n in ('wide', 'long_range')]
    tilt = math.degrees(math.atan(.05 / 25.4))
    return [
        ('Land for the lid, z 96, datum A', ('flat', '0.1', '', 'Ra 1.6, bare'), 'The cord seals on its inner edge. The outer part must touch metal, it carries the heat of lid and floor (3 K in the box, 7 K at the floor).'),
        (f'Land to the bosses of RK-CAR, {num(ZS - Q.CAR_Z)}', '±0.1', f'Sets the {num(gel)} mm gel gap above the module. The lid must not press on the module: measure the gap in every unit, see RK1-DR-02.'),
        ('Raised floors below the gap pads to the bosses of their board', '±0.1', 'Pads of 1 to 4 mm. A floor that is too high bends the board, one that is too low costs cooling.'),
        ('Seats of the camera holders, z 104', ('par', '0.05', 'A', 'height ±0.1'), f'0.05 over 25 mm turns a camera by {num(tilt)}°, that is {num(tilt / px[0], 0)} pixels of the wide and {num(tilt / px[1], 0)} of the long range lens. Calibration removes the rest.'),
        ('Seats of the windows', ('flat', '0.05', ''), 'Glue gap 0.3 ±0.1. An uneven gap leaks or breaks the glass.'),
        (f'Front lugs: width {num(g["front"].ylen)} on the left, {num(g["front"].ylen - 2 * Q.LUG_PLAY)} on the right, taper {num(math.degrees(math.atan((28 - 22.6) / 20)), 0)}°, stop face', ('prof', '0.1', 'A B C', 'width 0 / -0.1'), 'Both hooks must carry at the same time. Channel in the hook 26.4 between the liners. Only the left lug guides across the car.'),
        (f'Stop face of the front lugs to the rear face of the rear lugs, {num(g["front"].xmax - g["rear"].xmin)}', '±0.1', 'Gap behind the rear lugs 0.5 when the pod is locked, set with shims in every unit.'),
        (f'Faces of the two rear toes, {num(math.degrees(PULL), 0)}° to A', ('prof', '0.1', 'A B C'), 'The cam presses here with 1200 N down. Shims in steps of 0.05 mm take up the rest, both levers must have the same force.'),
        ('Face around the hole for the connector, 46 x 46', ('flat', '0.1', '', 'Ra 1.6'), 'Gasket of 0.64 mm.'),
        ('Upper opening of the six camera wells', ('prof', '0.1', 'A B C', 'Ra 1.6'), 'Radial seal: cord 1.8 mm in a gap of 1.3 mm, pressed by 28 %. 0.1 mm changes that by 6 %.'),
        ('Threads M2 for RK-CAR', ('pos', 'Ø0.1', 'A B C'), 'The screw passes a spacer with 2.05 mm bore, that is 0.05 mm of play. All other threads: position Ø0.2.')]


def body_above(d):
    s = sheet(3, 'Housing, seen from above', 1, 7, '1:2', 'RK1-101')
    b = d['pod_body']
    v = View(s, 'above', .5, (142, 157))
    v.solids(b, w=.28)
    S = P.SENS
    v.h((-A, 0, 0), (A, 0, 0), 18, tol='±0.2')
    v.h((A - CH, B, 0), (A, 0, 0), 11.5)
    x2, w = S['C2']['pos'][0], WELL_W['C2']
    v.h((x2 - w, B, 0), (x2 + w, B, 0), 5)
    v.h((0, B, 0), (x2 - w, B, 0), 5)
    v.v((0, -B, 0), (0, B, 0), -12, tol='±0.2')
    v.v((A, -B + CH, 0), (A, B - CH, 0), 18)
    yc, w = S['C0']['pos'][1], WELL_W['C0']
    v.v((A, yc - w, 0), (A, yc + w, 0), 5)
    v.v((A, 0, 0), (A, yc, 0), 11.5)
    yr = S['C4']['pos'][1]
    v.v((-A, 0, 0), (-A, yr, 0), -5.5)
    x0, y0, x1, y1 = SEAT.bounds
    v.h((x0, -B, 0), (x1, -B, 0), -6, pre='opening for the lid ')
    x0, y0, x1, y1 = CAVITY.bounds
    v.h((x0, -B, 0), (x1, -B, 0), -12.5, pre='sealed space above the floor ')
    v.h((-A, -B, 0), (XR - 4, -B, 0), -19, pre='fan bay ', shift=22)
    s.view_label(142, 281, 'Seen from above, front of the car at right')
    s.leader(v.p(-A + CORNER_R * .33, -B + CH - 4, 0), (27, 78), f'8x R{num(CORNER_R)}', anchor='l')
    for t, p, q in (('T1', (-20, -187, ZS), (-20, -165)), ('T3', (-105, -43, 0), (-105, -5)), ('T4', (*spot('C1', -8, 9), 0), (118, -58)), ('T4', (*spot('C2', -8, 9), 0), (60, 150)), ('T10', (*spot('C0', -45, WELL_W['C0']), 0), (125, 65)),
                    ('T11', (*Q.CAR_X[4], 0), (8, 55)), ('T3', (-8, 0, 0), (32, 4))):
        s.flag_at(t, v.p(*q, 0), v.p(*p))
    c0 = 276
    y = part_table(s, d, c0, 284, 131, ['101'])
    s.notes(c0, y - 4, 131, [
        STEP_NOTE,
        'Datum A: land for the lid, z 96. Datum B: middle between the two outer faces 400 apart, y 0. Datum C: middle between the two outer faces 420 apart, x 0. All x, y, z on these sheets count from the kit origin.',
        'Mill the top side first, then the underside from the finished land. Ten setups, see body.py in the folder pod.',
        f'Inner vertical corners R{num(R_CUT)} or larger. The sealed space goes below the land in four heights, z {num(ZF)}, {num(Z_MID)}, {num(Z_SLOT)}, {num(Z_BOSS)}. cutters.py in the folder pod checks the reach: 12 mm mill, 3+2 axes, tilted up to 45°, and T-slot cutters. A rest of 7 cm³ in thin layers stays as metal, no part needs that room.',
        'Coating: hard anodised inside and outside. Mask the land for the lid, the seat of the earth stud and all threads. Powder coat only on the outer faces, not in pockets, wells and window recesses, not on the lugs.',
        'Water tightness of the sealed space: no pores or cracks in the walls. Leak test after machining is recommended, its limit is not set yet.',
        'T marks: table on sheet 2. Holes and threads: sheets 6 and 7.'])
    return s


def body_below(d):
    s = sheet(3, 'Housing, seen from below', 2, 7, '1:2', 'RK1-101')
    v = View(s, 'below', .5, (143, 157))
    v.solids(d['pod_body'], w=.28)
    g = _lugs(d)
    f, r, t, l, st = g['front'], g['rear'], g['toe'], g['leg'], g['stem']
    v.h((f.xmax, 0, 0), (0, 0, 0), 5)
    v.h((0, 0, 0), (r.xmin, 0, 0), 5)
    v.h((f.xmax, 0, 0), (r.xmin, 0, 0), 11.5, tol='±0.1')
    v.h((l.xmin, 0, 0), (l.xmax, 0, 0), -5.5)
    v.h((0, 0, 0), (l.xmin, 0, 0), -12)
    for a, b, o in ((-f.ymax, -f.ymin, 5), (-f.ymin, f.ymin, 5), (-f.ymax, f.ymax, 11.5)):
        v.v((f.xmax, a, 0), (f.xmax, b, 0), o)
    for a, b, o in ((-l.ymax, -l.ymin, -5), (-l.ymin, l.ymin, -5), (-l.ymax, l.ymax, -11.5)):
        v.v((l.xmin, a, 0), (l.xmin, b, 0), o)
    s.view_label(143, 281, 'Seen from below, front of the car at right')
    n = shape_of(Q.striker()).BoundingBox()
    k = shape_of(Q.sling_lug()).BoundingBox()
    s.leader(v.p(n.xmin + 2, n.ymin + 3, 0), (92, 172), [f'nose for the rear catch', f'{num(n.ylen)} wide, see sheet 5'], anchor='l')
    s.leader(v.p(k.xmin + 6, k.ymin + 6, 0), (76, 197), ['lug for the sling', f'{num(k.ylen)} wide'], anchor='l')
    s.leader(v.p(60, 0, 0), (158, 132), ['recess for the type plate', 'RK1-137, 0.3 deep'], anchor='l', head='dot')
    s.leader(v.p(20, B - 6.7, 0), (143, 72), ['drip groove 2.5 wide, 1.2 deep, open at the lugs'], anchor='l')
    s.leader(v.p(*Q.DRAINS[8][0][:2], 0), (84, 92), [f'{len(Q.DRAINS)}x drain, group S'], anchor='l')
    for m, p, q in (('T6', (190, 82), (150, 60)), ('T6', (190, -82), (150, -60)), ('T7', (-186, 82), (-130, 78)), ('T8', (-169, 153), (-120, 150)), ('T8', (-169, -153), (-120, -150))):
        s.flag_at(m, v.p(*q, 0), v.p(*p, 0))
    tight(s, 272, 284, 136, body_tight(d))
    return s


def _clip(v, u0, u1, w0, w1):
    """Rectangle on paper from view coordinates (right, up) of the model."""
    a, b = v.pp(u0, w0), v.pp(u1, w1)
    return box(min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1]))


def body_sections(d):
    s = sheet(3, 'Housing, sections', 3, 7, '1:2 and details', 'RK1-101')
    b = [('pod_body', d['pod_body'])]
    # A-A along the car
    ya = -22.0
    v = View(s, 'right', .5, (146, 212), (0, ya, 42))
    v.section(b, (0, ya, 0), spacing=2.2, style=lambda n: dict(angle=45), w_behind=.18)
    z0 = v.box[0]
    v.v((-A, 0, Z0), (-A, 0, ZR), -6)
    v.v((A, 0, Z0), (XF, 0, ZF), 5, out=1)
    v.v((A, 0, Z0), (XF, 0, ZS), 11.5, tol='±0.1')
    v.v((A, 0, Z0), (XF, 0, ZR), 18)
    v.h((-A, 0, ZR), (XR - 4, 0, ZR), 5)
    v.h((XR - 4, 0, ZR), (XR, 0, ZR), 5, out=1)
    v.h((XR, 0, ZF), (XF, 0, ZF), -6)
    p0 = P.SENS['R0']
    s.view_label(146, 281, 'Section A-A', f'cut at y = {num(ya)}, front at right')
    # B-B across
    xb = -19.0
    q = View(s, 'front', .5, (146, 110), (xb, 0, 42))
    q.section(b, (xb, 0, 0), spacing=2.2, style=lambda n: dict(angle=45), w_behind=.18)
    q.v((0, -B, Z0), (0, -B, ZR), -6)
    q.v((0, B, ZS - RIM_T), (0, B, ZS), 5, out=1)
    q.v((0, B, Z0), (0, B, ZS), 11.5, tol='±0.1')
    q.h((0, -B, ZR), (0, -B + WALL_UP, ZR), 5, out=1)
    q.h((0, B, ZR), (0, SEAT.bounds[3], ZR), 5, out=1)
    q.h((0, -B, 0), (0, -B + WALL, 0), -6, out=-1)
    q.h((0, -RIM_OPEN.bounds[3], 0), (0, RIM_OPEN.bounds[3], 0), -6)
    s.view_label(146, 179, 'Section B-B', f'cut at x = {num(xb)}, seen from the front')
    # detail: land at a lid screw
    p = min(Q.LID_X, key=lambda c: math.dist(c, (26.7, 189.4)))
    e = View(s, 'front', 2, (326, 226), (p[0], B - 14, ZS))
    c = _clip(e, B - 40, B + 1, ZS - 17, ZS + 14)
    e.section(b, (p[0], 0, 0), spacing=2.6, style=lambda n: dict(angle=45), clip=c)
    y0 = RIM_OPEN.bounds[3]
    yl = LID.bounds[3]
    e.h((0, y0, ZS), (0, SEAT.bounds[3], ZS), 6)
    e.h((0, SEAT.bounds[3], ZS), (0, B, ZS), 12.5, tol='', out=1)
    e.h((0, p[1], ZS), (0, B, ZS), -6)
    e.v((0, y0, ZS - RIM_T), (0, y0, ZS), -6)
    h = [z for z in holes(b[0][1], (0, 0, 1), 12) if math.dist(z['c'][:2], p) < .1][0]
    e.v((0, p[1], ZS), (0, p[1], ZS - _depth(h)), 0, at=e.box[2] + 6, d=1)
    s.leader(e.p(0, p[1] + h['r'], ZS - 5), (e.box[2] + 14, e.p(0, 0, ZS + 5)[1]), [f'{thread_of(h["r"])}, core Ø{num(2 * h["r"])}', '6 mm of thread', 'or more'], anchor='l')
    s.flag_at('T1', (e.p(0, y0 + 5, 0)[0], e.p(0, 0, ZS + 8)[1]), e.p(0, y0 + 5, ZS))
    datum(s, e.p(0, y0 + 9, ZS), (e.p(0, y0 + 9, 0)[0], e.p(0, 0, ZS + 9)[1]), 'A')
    s.view_label(326, 281, 'Land for the lid at a screw, 2:1', f'cut at x = {num(p[0], 1)}')
    # camera well
    y1 = P.SENS['C1']['pos'][1]
    w = View(s, 'right', 1, (322, 106), (175, y1, 90))
    c = _clip(w, 132, A + 1, Z0 - 1, ZR + 1)
    w.section(b, (0, y1, 0), spacing=2.6, style=lambda n: dict(angle=45), clip=c, w_behind=.2)
    w.v((A, 0, Z0), (150, 0, LEDGE), 6, tol='±0.1')
    w.v((A, 0, Z0), (150, 0, WELL_TOP), 13)
    w.h((P.SENS['C1']['pos'][0] + WELL_X[0], 0, ZR), (P.SENS['C1']['pos'][0] + WIN['seat'], 0, ZR), 5)
    s.flag_at('T4', (w.p(178, 0, 0)[0], w.p(0, 0, 124)[1]), w.p(196, 0, LEDGE))
    s.flag_at('T5', (w.p(190, 0, 0)[0], w.p(0, 0, 134)[1]), w.p(P.SENS['C1']['pos'][0] + WIN['seat'], 0, 134))
    s.flag_at('T10', (w.p(160, 0, 0)[0], w.p(0, 0, 124)[1]), w.p(P.SENS['C1']['pos'][0] + WELL_X[0], 0, 130))
    s.view_label(318, 177, 'Well of camera C1, 1:1', f'cut at y = {num(y1)}')
    s.notes(24, 72, 190, [f'T2: land to the bosses of RK-CAR {num(ZS - Q.CAR_Z)} ±0.1. T3: raised floors to the bosses of the same board ±0.1. Table on sheet 2.', f'Floor {num(ZF - Z0)}, outer walls {num(WALL)}, {num(WALL_UP)} above the lid level. Around wells, radar pockets and fan bay {num(WELL_T)} to {num(WALL)}.',
                          'Raised floors, bosses and their heights: table on sheet 7.'])
    return s


def body_sides(d):
    s = sheet(3, 'Housing, sides', 4, 7, '1:2.5', 'RK1-101')
    b, k, S = d['pod_body'], .4, P.SENS
    zc = S['C0']['pos'][2]
    hw = WIN['half']
    pw, ph = max(S['R0']['size'][:2]) / 2 + PAD, min(S['R0']['size'][:2]) / 2 + PAD
    # front
    f = View(s, 'front', k, (108, 218), (0, 0, 42))
    f.solids(b, w=.25)
    f.h((A, -pw, 0), (A, pw, 0), 5)
    f.h((A, S['C1']['pos'][1], 0), (A, S['C0']['pos'][1], 0), 11.5, pre='middle of the windows ')
    f.v((A, B, Z0), (A, B, zc), 5)
    f.v((A, 0, S['R0']['pos'][2] - ph), (A, 0, S['R0']['pos'][2] + ph), 11.5)
    f.v((A, 0, Z0), (A, 0, S['R0']['pos'][2]), 18, pre='middle ')
    s.view_label(108, 281, 'Seen from the front')
    # left
    l = View(s, 'left', k, (318, 218), (0, 0, 42))
    l.solids(b, w=.25)
    x2 = S['C2']['pos'][0]
    l.h((x2 + hw, B, 0), (x2 - hw, B, 0), 5)
    l.h((x2, B, 0), (0, B, 0), 11.5)
    zw = zc + WIN_AT['C2'][0][1]                        # the windows of C2 and C3 sit lower than the camera
    l.v((A, 0, zw - hw), (A, 0, zw + hw), -5)
    l.v((A, 0, Z0), (A, 0, zw), -11.5)
    s.view_label(318, 281, 'Seen from the left side, front at left')
    s.leader(l.p(Q.LIFT_X[1][0], B, Q.LIFT_X[1][1]), (l.p(-52, 0, 0)[0], l.p(0, 0, 21)[1]), ['4x M8 for the grips, group V on', 'sheet 7, 2 on each side'], anchor='r', head='dot')
    s.leader(l.p(Q.SIDE_DRAIN[1], B, ZL + 2), (l.p(-20, 0, 0)[0], l.p(0, 0, 63)[1]), [f'{2 * len(Q.SIDE_DRAIN)}x slot 16 x 4.5, drain', 'of the lid level'], anchor='l')
    s.leader(l.p(x2 - hw + 1, B, zw - 8), (l.p(50, 0, 0)[0], l.p(0, 0, 113)[1]), ['6x recess for a window', f'{num(2 * hw)} x {num(2 * hw)}, R{num(WIN["r"])}, seat {num(A - S["C0"]["pos"][0] - WIN["seat"], 1)} deep', f'opening {num(2 * WIN["land"])} x {num(2 * WIN["land"])}, R3'], anchor='l')
    s.flag_at('T5', (l.p(142, 0, 0)[0], l.p(0, 0, 150)[1] + 4), l.p(x2 + 13, 0, zc + 13))
    # rear
    r = View(s, 'rear', k, (108, 138), (0, 0, 42))
    r.solids(b, w=.25)
    r.h((-A, BAY, 0), (-A, -BAY, 0), 5)
    yw = S['C4']['pos'][1] - WIN_AT['C4'][0][0]
    r.h((-A, yw, 0), (-A, -yw, 0), 11.5, pre='middle of the windows ')
    r.v((-A, 0, Z0), (-A, 0, FAN_Z - 42), 5)
    p = Q.GL['fans'][0]
    s.leader(r.p(-A, p[1], p[2]), (r.p(0, 62, 0)[0], r.p(0, 0, -8)[1]), [f'M16 x 1.5 through, y {num(p[1])}, z {num(p[2])}'], anchor='l', head='dot')
    s.leader(r.p(-A, Q.SHROUD_X[2][0], Q.SHROUD_X[2][1]), (r.p(0, -52, 0)[0], r.p(0, 0, -8)[1]), [f'{len(Q.SHROUD_X)}x M4, group U on sheet 7'], anchor='l', head='dot')
    s.view_label(108, 198, 'Seen from the rear')
    # right
    q = View(s, 'right', k, (318, 138), (0, 0, 42))
    q.solids(b, w=.25)
    x, _, z = CONN
    q.h((x, 0, 0), (0, 0, 0), 5)
    q.h((0, 0, 0), (S['C3']['pos'][0], 0, 0), 5)
    q.v((-A, 0, Z0), (-A, 0, z), -5)
    s.leader(q.p(x + 20.1 * .7, -B, z + 20.1 * .7), (q.p(-34, 0, 0)[0], q.p(0, 0, 113)[1]), ['Ø40.2 through', '4x M3 on a square of', '38.1, see RK1-DR-10'], anchor='l')
    s.flag_at('T9', (q.p(-134, 0, 0)[0], q.p(0, 0, 150)[1] + 4), q.p(x - 21, 0, z + 14))
    s.view_label(318, 198, 'Seen from the right side, front at right')
    # corner
    e = 1 / math.sqrt(2)
    c = View(s, ((e, e, 0), (-e, e, 0)), .5, (70, 52), (*S['R1']['pos'][:2], S['R1']['pos'][2]))
    u = c.uv(S['R1']['pos'])
    w, h = max(S['R1']['size'][:2]) / 2 + PAD, min(S['R1']['size'][:2]) / 2 + PAD
    c.solids(b, w=.25, clip=_clip(c, u[0] - 57, u[0] + 57, Z0 - 5, ZR + 1))
    s.view_label(70, 88, 'Seen square to corner R1, 1:2')
    pt = lambda y_, z_: tuple(np.array(S['R1']['pos']) + np.array((-e, e, 0)) * y_ + np.array((0, 0, z_)))
    c.h(pt(-w, 0), pt(w, 0), -4.5)
    c.v(pt(0, -h), pt(0, h), 5)
    c.v((A, 0, Z0), pt(0, 0), -5)
    y = s.notes(116, 90, 104, [
        f'Pocket of a corner radar: {num(2 * w)} x {num(2 * h)}, R8 at the mouth, {num(S["R1"]["size"][2] + DEEP["R1"])} deep, in three steps. Behind the radar {num(2 * NARROW)} wide. The same at R2, R3 and R4.',
        f'Pocket of the front radar: {num(2 * pw)} x {num(2 * ph)}, R8, {num(S["R0"]["size"][2] + DEEP["R0"])} deep.',
        'Walls of the pockets are 1 mm away from the radars. The radars are placed by their carriers, not by the pocket.'], size=2.75)
    return s


def body_lugs_sheet(d):
    s = sheet(3, 'Housing, lugs', 5, 7, '2:1 and 1.5:1', 'RK1-101')
    b = d['pod_body']
    g = _lugs(d)
    f, st, r, t, l = g['front'], g['stem'], g['rear'], g['toe'], g['leg']
    low = shape_of(cq.Workplane(obj=b).intersect(bx(-230, 230, -210, 210, -5, Z0 + 3)))
    # front lug
    v = View(s, 'right', 2, (86, 205), (185, 82, 26))
    c = _clip(v, 164, 206, 2, Z0 + 2)
    lug = shape_of(cq.Workplane(obj=low).intersect(bx(150, 210, 60, 110, -5, Z0 + 3)))
    v.solids(lug, w=.35, clip=c)
    v.h((st.xmin, 0, 0), (st.xmax, 0, 0), 5)
    v.h((st.xmax, 0, 0), (f.xmax, 0, 0), 5)
    v.v((f.xmax, 0, f.zmin), (f.xmax, 0, Z0), 5)
    vx = sorted({(round(q.X, 3), round(q.Z, 3)) for q in g['shape'].Vertices() if q.X > 178}, key=lambda q: -q[1])
    lo = min(z for x_, z in vx if abs(x_ - f.xmax) < .01 and z > f.zmin + 1)
    up = max(z for x_, z in vx if abs(x_ - st.xmax) < .01 and z < 30)
    v.v((f.xmax, 0, lo), (f.xmax, 0, Z0), 11.5)
    v.v((f.xmin, 0, up), (f.xmin, 0, Z0), -5)
    an = math.degrees(math.atan2(up - lo, f.xmax - st.xmax))
    s.leader(v.p(192, 0, up + (lo - up) * .6), (v.p(203, 0, 0)[0] - 32, v.p(0, 0, 14)[1]), [f'{num(an, 0)}° to datum A'], anchor='l')
    s.flag_at('T6', (v.p(186, 0, 0)[0], v.p(0, 0, 37)[1]), v.p(186, 0, up + (lo - up) * .3))
    s.view_label(86, 262, 'Front lug, 2:1', 'seen from the right side, front at right. Same profile left and right')
    # end view
    e = View(s, 'front', 2, (202, 205), (185, 82, 26))
    e.solids(lug, w=.35, clip=_clip(e, 62, 102, 2, Z0 + 2))
    e.h((0, f.ymin, 0), (0, f.ymax, 0), 5, tol='0 / -0.1')
    s.text(202, e.box[1] - 6, f'left lug at y {num(f.ymin)} to {num(f.ymax)}, right lug at y {num(-f.ymax + Q.LUG_PLAY)} to {num(-f.ymin - Q.LUG_PLAY)}', T_NOTE, 'c')
    s.view_label(202, 262, 'Front lug, 2:1', 'seen from the front')
    # rear lug and toe
    w = View(s, 'left', 2, (324, 205), (-168, 160, 26))
    rear = shape_of(cq.Workplane(obj=low).intersect(bx(-220, -125, 140, 170, -5, Z0 + 3)))
    w.solids(rear, w=.35, clip=_clip(w, 138, 196, 0, Z0 + 2))
    w.h((l.xmax, 0, 0), (l.xmin, 0, 0), 5)
    w.h((l.xmin, 0, 0), (t.xmin, 0, 0), 5)
    w.v((l.xmax, 0, t.zmin), (l.xmax, 0, Z0), -5)
    z1 = [Q.toe_z(x, Q.SHOE) for x in Q.TOE_X]
    w.v((t.xmin, 0, z1[0]), (t.xmin, 0, Z0), 5)
    w.v((l.xmin, 0, z1[1] if len(z1) > 1 else 0), (l.xmin, 0, Z0), 12)
    s.leader(w.p(-172, 0, Q.toe_z(-172, Q.SHOE)), (w.p(-190, 0, 0)[0] + 8, w.p(0, 0, 7)[1]), [f'{num(math.degrees(PULL), 0)}° to datum A'], anchor='l')
    s.flag_at('T8', (w.p(-186, 0, 0)[0], w.p(0, 0, 24)[1]), w.p(-168, 0, Q.toe_z(-168, Q.SHOE)))
    s.view_label(324, 262, 'Rear toe for the lever, 2:1', f'seen from the left side, front at left. Leg y {num(l.ymin)} to {num(l.ymax)}, foot y {num(Q.TOE_Y[0])} to {num(Q.TOE_Y[1])}')
    # rear lug, nose, sling lug at 1:1
    items = [('Rear lug', (-195, -165, 60, 110), 82, f'y {num(r.ymin)} to {num(r.ymax)}, two pieces, mirrored'), ('Nose for the rear catch', (-185, -150, -14, 14), 0, 'y -12 to 12'), ('Lug for the sling', (-212, -176, -58, -42), -50, 'y -56 to -44')]
    X = 58
    for n, bb, yc, sub in items:
        sh = shape_of(cq.Workplane(obj=low).intersect(bx(bb[0], bb[1], bb[2], bb[3], -5, Z0 + 3)))
        q = View(s, 'right', 1.5, (X, 92), ((bb[0] + bb[1]) / 2, yc, 26))
        q.solids(sh, w=.35, clip=_clip(q, bb[0] + 1, bb[1] - 1, 0, Z0 + 2))
        o = shape_of({'Rear lug': cq.Workplane(obj=g['shape']).intersect(bx(-300, -100, 0, 120, -5, Z0)), 'Nose for the rear catch': Q.striker(), 'Lug for the sling': Q.sling_lug()}[n]).BoundingBox()
        q.v((bb[1], 0, o.zmin), (bb[1], 0, Z0), 5)
        q.h((o.xmin, 0, 0), (o.xmax, 0, 0), -5.5)
        s.text(X, q.box[1] - 16, f'x {num(o.xmin)} to {num(o.xmax)}', T_NOTE, 'c')
        if n == 'Rear lug':
            q.h((-186, 0, 0), (-174, 0, 0), 5)
            s.flag_at('T7', (q.p(-196, 0, 0)[0], q.p(0, 0, 35)[1]), q.p(-186, 0, 35))
        if n == 'Lug for the sling':
            q.dia((-194, 0, 29), 7, (q.p(-206, 0, 0)[0] - 4, q.p(0, 0, 42)[1] + 3), anchor='r')
            q.v((bb[0], 0, 29), (bb[0], 0, Z0), -5)
        s.view_label(X, 140, n + ', 1.5:1', sub)
        X += 66
    s.notes(228, 140, 178, ['The lugs carry the pod. Alloy and temper of the certificate must be EN AW-6061-T6, no welding, no repair by filler.', 'Fillets to the floor as in the 3D file: R3 in front and R5 behind the front lug, R8 at the leg of the toe. Do not make them smaller.', 'No powder coat on the lugs. Hard anodised faces keep their size within the tolerance: count half of the layer of 25 µm as growth.', f'The foot of the toe gets the shoe RK1-138 and RK1-139 glued on its face, {num(Q.SHOE)} mm thick, see RK1-DR-07.'])
    return s


def _covered(groups):
    """Note on holes that cover each other in the view from above: at different heights, or an error of the model."""
    h = [(f'{g}{i + 1}', q) for g, _, row in groups for i, (_, _, q) in enumerate(row)]
    free, bad = [], []
    for i, (n, p) in enumerate(h):
        for m, q in h[:i]:
            if math.dist(p['c'][:2], q['c'][:2]) < p['r'] + q['r']:
                (bad if min(p['hi'], q['hi']) > max(p['lo'], q['lo']) + .01 else free).append(f'{m} and {n}')
    out = [f'{", ".join(free)} cover each other only in this view. They go through different walls.'] if free else []
    return out + ([f'Error in this state of the model: {", ".join(bad)} cut each other.'] if bad else [])


def body_holes(d):
    s = sheet(3, 'Housing, holes from above', 6, 7, '1:2', 'RK1-101')
    b = d['pod_body']
    v = View(s, 'above', .5, (133, 160))
    v.solids(b, w=.18, smooth=False, color='#8a8a8a')
    groups = _housing_holes(d)
    items = []
    for g, use, row in groups:
        for i, (x, y, h) in enumerate(row):
            px, py = v.p(x, y, 0)
            s.circle(px, py, h['r'] * .5, .25, BLACK, fill='#ffffff', tag='hole')
            items.append((px, py, f'{g}{i + 1}', h['r'] * .5))
    place_labels(s, items, size=2.45)
    v.axis((-A, 0, 0), (A, 0, 0), 5)
    v.axis((0, -B, 0), (0, B, 0), 5)
    s.view_label(133, 281, 'Seen from above, front of the car at right', '')
    s.text(133, 275.5, 'Positions: sheet 7', T_NOTE, 'c')
    rows = []
    for g, use, row in groups:
        t, c = _spec(g, row)
        hs = [h for _, _, h in row]
        dp, z = {num(_depth(h), 1) for h in hs}, {num(h['hi'], 1) for h in hs}
        deep = 'through' if g in 'RS' else ' / '.join(sorted(dp))
        rows.append((g, len(row), t, f'Ø{c}', deep, _behind(b, g, row) if g not in 'RS' else '', ' / '.join(sorted(z)) if g not in 'RS' else '', use))
    y = s.table(254, 284, [('Group', 12, 'c'), ('Qty', 9, 'c'), ('Size', 13), ('Drill', 13), ('Depth', 15, 'c'), ('Metal below', 21, 'c'), ('Top at z', 15, 'c'), ('For', 54)], rows, 2.75, row_h=4.6)
    y = s.notes(254, y - 5, 150, [
        'Size with M: thread to ISO 965 6H, drill diameter as in the 3D file. Depth is the depth of the drilled hole, the thread ends 1.5 pitches above its bottom. Chamfer 0.3 x 45°.',
        'Position of all threads Ø0.2 to A, B, C. Group B Ø0.1, see T11 on sheet 2. Group K: reamed.',
        f'Below the threads in the floor at least 2 mm of metal must stay. The deepest holes end {num(min(h["lo"] for g, _, r in groups if g in "BCDEFGNP" for _, _, h in r) - Z0, 1)} mm above the underside. Do not drill deeper: a hole through the floor opens the sealed space.',
        TIP + 'Where the metal below is under 3 mm, use a drill with a flat end and check the depth.',
        'No oil or chips in blind holes before coating.', *_covered(groups), *(['Error in this state of the model: a hole with 0 metal below it opens into a space below. See RK1-DR-10 for the hole at the connector.'] if any(';' in r[5] for r in rows) else [])], size=2.8)
    return s


def _side_holes(d):
    """Threads that do not run along z: connector, fan shroud, cable glands, membrane."""
    from paper import num as n
    rows = []
    b = d['pod_body']
    h = [q for q in holes(b, (0, 1, 0), 3) if q['c'][1] < -B + 12]
    for a, c in ((19.05, 19.05), (19.05, -19.05), (-19.05, 19.05), (-19.05, -19.05)):
        p = (CONN[0] + a, CONN[2] + c)
        m = [q for q in h if math.dist((q['c'][0], q['c'][2]), p) < .05][0]
        rows.append(('T', n(p[0]), n(-B), n(p[1]), 'along +y', thread_of(m['r']), n(m['hi'] - m['lo'], 1), 'connector'))
    h = holes(b, (1, 0, 0), 3)
    for y, z in Q.SHROUD_X:
        m = [q for q in h if math.dist(q['c'][1:], (y, z)) < .05 and q['c'][0] < -140][0]
        rows.append(('U', n(Q.SHROUD[1]), n(y), n(z), 'along +x', thread_of(m['r']), n(m['hi'] - m['lo'], 1), 'fan shroud, countersunk to Ø5.6'))
    for sy in (1, -1):
        h = [q for q in holes(b, (0, 1, 0), 4) if q['c'][1] * sy > B - 25]
        for x, z in Q.LIFT_X:
            m = [q for q in h if math.dist((q['c'][0], q['c'][2]), (x, z)) < .05][0]
            rows.append(('V', n(x), n(sy * B), n(z), f'along {"-" if sy > 0 else "+"}y', thread_of(m['r']), n(m['hi'] - m['lo'], 1), 'carrying grips, blind'))
    for k, (p, a, m) in [*Q.GL.items(), ('membrane', Q.VENT)]:
        r = (m - 1.5) / 2 + .1
        m_ = [q for q in holes(b, a, 9) if abs(q['r'] - r) < .02 and math.dist(np.array(q['c']) - np.array(a) * (np.array(q['c']) @ np.array(a)), np.array(p) - np.array(a) * (np.array(p) @ np.array(a))) < .1]
        if not m_:
            raise ValueError(f'no passage {k} in the housing')
        rows.append(('W', n(p[0], 1), n(p[1], 1), n(p[2], 1), f'yaw {n(math.degrees(math.atan2(a[1], a[0])), 0)}°', f'M{m} x 1.5', 'through', {'fans': 'gland of the fans', 'membrane': 'pressure membrane'}.get(k, f'gland of radar {k}')))
    return rows


def body_table(d):
    s = sheet(3, 'Housing, positions of the holes', 7, 7, 'none', 'RK1-101')
    rows = [(f'{g}{i + 1}', num(x), num(y)) for g, use, row in _housing_holes(d) for i, (x, y, h) in enumerate(row)]
    n = -(-len(rows) // 5)
    cols = [('Hole', 11), ('x', 14, 'r'), ('y', 14, 'r')]
    for i in range(5):
        s.table(24 + i * 43, 284, cols, rows[i * n:(i + 1) * n], 2.75, row_h=4.2, bold_first=True)
    s.text(242, 281, 'Threads in the sides', 3.4, bold=True)
    side = _side_holes(d)
    y = s.table(242, 278, [('', 7, 'c'), ('x', 15, 'r'), ('y', 15, 'r'), ('z', 13, 'r'), ('Direction', 19), ('Size', 20), ('Depth', 16, 'c'), ('For', 60)], side, 2.75, row_h=4.3, bold_first=True)
    s.text(242, y - 7, 'Raised floors and bosses, heights of their tops', 3.4, bold=True)
    pads = ['P10', 'P11', 'P12', 'P6', 'P7', 'P8', 'drive', 'P1', 'P2', 'P3']
    rf = [(p, f'{num(a)} to {num(b)}', f'{num(c)} to {num(e)}', num(ZF + h, 1), f'{num(h, 1)}') for p, (a, b, c, e, h) in zip(pads, Q.RAISED)]
    y = s.table(242, y - 10, [('Pad', 13), ('x', 32), ('y', 32), ('Top at z', 18, 'r'), ('Above floor', 20, 'r')], rf, 2.75, row_h=4.3, bold_first=True)
    s.notes(24, 284 - (n + 1) * 4.2 - 8, 195, [
        'x and y in mm from the kit origin: lidar axis, x to the front, y to the left. The values come from the solid.',
        f'Tops of the bosses: RK-CAR z {num(Q.CAR_Z)}, RK-NET z {num(Q.NET_Z)}, RK-PWR z {num(Q.PWR_Z)}, camera shelves z {num(Q.SHELF_Z - SHELF_T)}, inside fan z {num(Q.IFAN["z"][0])}. All within ±0.1 to each other and to datum A.',
        'Boss below RK-CAR in front of the plug J2 of RK-PWR: two flats, see the 3D file.'], size=2.8)
    return s


# ---------------------------------------------------------------- RK1-DR-04 lid
def _lid(d):
    return group([d['pod_lid'], d['pod_fins']])


def _lid_holes(d):
    hs = holes(d['pod_lid'], (0, 0, 1), 9)

    def at(p, big=False):
        c = [h for h in hs if math.dist(h['c'][:2], p) < .05]
        if not c:
            raise ValueError(f'no hole in the lid at {p}')
        return (max if big else min)(c, key=lambda h: h['r'])
    g = [('A', 'housing', Q.LID_X), ('B', 'lidar posts', POSTS), ('C', 'spacers of the cover sheet', W.PILLARS), ('D', 'cable glands', W.LID_GL)]
    return [(k, use, [(*p, at(p)) for p in pts], at(pts[0], True)) for k, use, pts in g]


def lid_above(d):
    s = sheet(4, 'Lid with fins, seen from above', 1, 2, '1:2', 'RK1-102')
    v = View(s, 'above', .5, (126, 157))
    sh = _lid(d)
    v.solids(sh, w=.22)
    b, f = sh.BoundingBox(), FINS
    v.h((b.xmin, 0, 0), (b.xmax, 0, 0), 12, tol='±0.1')
    v.v((0, b.ymin, 0), (0, b.ymax, 0), -17, tol='±0.1')
    yf0, yf1 = f['y0'] - f['t'] / 2, f['y1'] + f['t'] / 2
    v.h((f['x0'], yf1, 0), (f['x1'], yf1, 0), 5.5, pre='fins ')
    v.v((f['x0'], yf0, 0), (f['x0'], yf1, 0), -10, pre='fins ')
    v.v((f['x0'], yf0, 0), (f['x0'], 0, 0), -4)
    v.h((f['x0'], b.ymin, 0), (0, b.ymin, 0), -5.5)
    px = sorted({abs(p[0]) for p in W.PILLARS})
    items = []
    g = _lid_holes(d)
    for k, use, row, _ in g:
        for i, (x, y, h) in enumerate(row):
            px_, py_ = v.p(x, y, 0)
            items.append((px_, py_, f'{k}{i + 1}', (4.0 if k == 'A' else h['r'] + 3) * .5))
    place_labels(s, items, size=2.45)
    x, y = v.p(0, 0, 0)
    s.line([(x - 4, y), (x + 4, y)], .3, RED, top=True), s.line([(x, y - 4), (x, y + 4)], .3, RED, top=True)
    s.text(126, v.box[1] - 13, 'Red cross: kit origin, axis of the lidar', 2.7, 'c')
    s.view_label(126, 281, 'Seen from above, front of the car at right')
    y = part_table(s, d, 232, 284, 176, ['102'])
    rows = []
    for k, use, row, big in g:
        t = thread_of(row[0][2]['r'])
        if k == 'A':
            size, dp = f'Ø{num(2 * row[0][2]["r"])} with counterbore Ø{num(2 * big["r"])}, {num(W.LID_CB)} deep', 'through'
        elif k == 'D':
            size, dp = 'M16 x 1.5', 'through'
        else:
            size, dp = f'{t}, drill Ø{num(2 * row[0][2]["r"])}', num(_depth(row[0][2]), 1)
        rows.append((k, len(row), size, dp, _behind(sh, k, row) if k in 'BC' else '', use))
    y = s.table(232, y - 4, [('Group', 12, 'c'), ('Qty', 10, 'c'), ('Size', 60), ('Depth', 18, 'c'), ('Metal below', 22, 'c'), ('For', 54)], rows, 2.75, row_h=4.6)
    pos = [(f'{k}{i + 1}', num(x), num(y_)) for k, use, row, _ in g for i, (x, y_, h) in enumerate(row)]
    n = -(-len(pos) // 4)
    for i in range(4):
        y1 = s.table(232 + i * 44.5, y - 4, [('Hole', 11), ('x', 15, 'r'), ('y', 15, 'r')], pos[i * n:(i + 1) * n], 2.75, row_h=4.15, bold_first=True)
    y = y - 4 - (n + 1) * 4.15
    s.notes(232, y - 4, 176, [
        STEP_NOTE,
        f'{NFIN} fins, {num(f["t"])} ±0.1 thick, {num(f["z1"] - ZL)} high, pitch {num(f["p"])}, cut with a disc cutter along x. They are left out round the posts, spacers, screws and camera wells.',
        f'Blank: at least {num(math.ceil((b.ylen + 5) / 5) * 5)} x {num(math.ceil((b.xlen + 5) / 5) * 5)} x {num(math.ceil(f["z1"] - shape_of(sh).BoundingBox().zmin + 2))} mm for this part.',
        'Black anodised, 10 to 15 µm. Bare or chromated: underside outside of the groove, counterbores of the screws, face of the pedestal.',
        TIP + 'Where the metal below is under 3 mm, use a drill with a flat end and check the depth: a hole through the lid opens the sealed space.',
        'T marks: table on sheet 2.'])
    return s


def lid_tight():
    ht = ZS - (P.TTP_Z + GEL)
    tilt = math.degrees(math.atan(.05 / (2 * POSTS[0][1])))
    return [
        ('Underside outside of the groove', ('flat', '0.1', '', 'Ra 1.6, bare'), 'Metal contact with the land of the housing carries heat. It is also the reference A of the lid.'),
        (f'Groove for the cord, radius of its middle line {num(R_LID - SEAL_AT)} at the outer corners', f'{num(SEAL_W)} ±0.05 wide\n{num(SEAL_D)} ±0.05 deep\nRa 1.6', f'Cord {num(CORD)} mm, pressed by {num((1 - SEAL_D / CORD) * 100, 0)} %. 0.05 mm changes that by {num(5 / CORD, 1)} %. No joint of the cord in a corner.'),
        (f'Pedestal above the module, {num(ht)} below the seal face', ('par', '0.05', 'A', f'{num(ht)} ±0.1, Ra 1.6'), f'Gel gap {num(GEL)} mm at nominal height. 0.1 mm more costs about 0.2 K at 130 W, 0.1 mm less raises the force on the module.'),
        ('Bosses for the pads P4, P5 and P14', '±0.1', 'Pads of 1 and 2 mm. P14 cools the converter U11, the part that limits the power.'),
        ('Four seats and threads M6 of the lidar posts', ('pos', 'Ø0.1', 'A', 'seats: 0.05 in one plane'), f'0.05 mm over {num(2 * POSTS[0][1], 1)} mm turns the lidar by {num(tilt)}°, that is {num(100 * math.tan(math.radians(tilt)) * 1000, 0)} mm at 100 m.'),
        ('22 holes for the lid screws', ('pos', 'Ø0.2', 'A'), 'Hole 4.5 for M4. The other half of the play belongs to the threads in the housing.')]


def lid_below(d):
    s = sheet(4, 'Lid with fins, underside and details', 2, 2, '1:2 and details', 'RK1-102')
    l, sh = d['pod_lid'], _lid(d)
    v = View(s, 'below', .5, (126, 157))
    v.solids(l, w=.28)
    mx, my = P.c2k(*P.MODULE_C)
    v.h((mx - 49, -my + 42, 0), (mx + 49, 0, 0), 11.5, pre='pedestal ')
    v.h((0, 0, 0), (mx + 49, 0, 0), 5)
    v.v((v.uv((1, 0, 0))[0], my - 42, 0), (0, my + 42, 0), -6, pre='pedestal ')
    v.v((0, 0, 0), (0, my - 42, 0), -6)
    s.text(*v.p(mx, my + 3, 0), 'pedestal', T_NOTE, 'c')
    s.flag('T3', *v.p(mx, my - 12, 0))
    for p, bb in zip(('P4', 'P5', 'P14'), W.LID_BOSS):
        q = v.p((bb[0] + bb[1]) / 2, (bb[2] + bb[3]) / 2, 0)
        to = {'P4': (-88, -78), 'P5': (-30, -59), 'P14': (52, -52)}[p]
        s.leader(q, v.p(*to, 0), [f'boss for {p}, {num(bb[4])} high'] if p != 'P14' else [f'boss for P14, {num(bb[4])} high,', f'then 4 x 4 to {num(W.LID_BOSS[3][4])}'], anchor='l' if p != 'P4' else 'r', head='dot') if p != 'P4' else s.leader(q, v.p(-60, -104, 0), [f'boss for P4, {num(bb[4])} high'], anchor='l', head='dot')
    s.flag_at('T1', v.p(152, 124, 0), v.p(140, 100, 0))
    s.leader(v.p(20, -112, 0), v.p(-62, -146, 0), ['pocket 3.5 deep, saves weight', '4 places, R6'], anchor='l', head='dot')
    s.view_label(126, 281, 'Seen from below, front of the car at right')
    c0 = 226
    tight(s, c0, 284, 182, lid_tight())
    # details
    p = min(Q.LID_X, key=lambda c: math.dist(c, (26.7, 189.4)))
    e = View(s, 'front', 4, (268, 158), (p[0], LID.bounds[3] - 9, ZS + 4))
    ye = LID.bounds[3]
    c = _clip(e, ye - 19, ye + 1, ZS - 2, ZL + 3)
    e.section([('lid', l)], (p[0], 0, 0), spacing=2.6, style=lambda n: dict(angle=45), clip=c, behind=True, w_behind=.18)
    e.h((0, ye, ZL), (0, p[1], ZL), 5)
    e.h((0, ye, 0), (0, SEAL.bounds[3], 0), -11.5)
    e.h((0, SEAL.bounds[3] - SEAL_W / 2, ZS), (0, SEAL.bounds[3] + SEAL_W / 2, ZS), -5)
    e.v((0, SEAL.bounds[3], ZS), (0, SEAL.bounds[3], ZS + SEAL_D), -5, out=1)
    e.v((0, ye, ZS), (0, ye, ZL), 5)
    s.flag_at('T2', (e.box[0] - 6, e.box[3] + 5), e.p(0, SEAL.bounds[3] - SEAL_W / 2, ZS + SEAL_D))
    s.view_label(268, 192, 'Edge with groove and screw, 4:1', '')
    # fins
    f = View(s, 'front', 1.5, (358, 150), (60, FINS['y1'] - 22, ZL + 12))
    c = _clip(f, FINS['y1'] - 43, FINS['y1'] + 4, ZS - 10, FINS['z1'] + 1)
    f.section([('lid', l), ('fins', d['pod_fins'])], (60, 0, 0), spacing=2.4, style=lambda n: dict(angle=45), clip=c, thin=.3, behind=False)
    f.h((0, FINS['y1'], 0), (0, FINS['y1'] - FINS['p'], 0), 5, out=1)
    f.h((0, FINS['y1'] - 4 * FINS['p'] - FINS['t'] / 2, 0), (0, FINS['y1'] - 4 * FINS['p'] + FINS['t'] / 2, 0), 5, out=-1)
    f.v((0, FINS['y1'], ZL), (0, FINS['y1'], FINS['z1']), 5)
    f.v((0, FINS['y1'], ZS), (0, FINS['y1'], ZL), 5)
    s.view_label(358, 197, 'Fins, 1.5:1', '')
    # section
    q = View(s, 'right', .5, (310, 78), (0, -22.6, ZS + 10))
    q.section([('lid', l), ('fins', d['pod_fins'])], (0, -22.6, 0), spacing=2, style=lambda n: dict(angle=45), w_behind=.16, thin=.2)
    q.v((LID.bounds[0], 0, ZS), (LID.bounds[0], 0, FINS['z1']), -5)
    q.v((LID.bounds[2], 0, ZS), (mx + 49, 0, ZS - 8.8), 5, text=num(ZS - P.TTP_Z - GEL), out=1)
    q.v((LID.bounds[2], 0, ZS), (6.5, 0, ZS - W.LID_BOSS[3][4]), 12)
    s.view_label(310, 109, 'Section along the car, 1:2', 'cut at y = -22.6 through P5 and P14, front at right')
    return s


# ---------------------------------------------------------------- RK1-DR-05 dome
def beam_gap(d):
    """Smallest distance between the dome and the cone of the lowest lidar beam, from a fine mesh of the dome."""
    vs, _ = d['pod_dome'].tessellate(.05, .1)
    a = math.radians(-P.SENS['L0']['fov_v'][0])
    return min((LIDAR_Z - math.hypot(p.x, p.y) * math.tan(a) - p.z) * math.cos(a) for p in vs)


def dome_above(d):
    s = sheet(5, 'Dome, seen from above', 1, 2, '1:2', 'RK1-110')
    v = View(s, 'above', .5, (143, 158))
    sh = d['pod_dome']
    v.solids(sh, w=.3, loft=sh, mesh=True)
    b = bounds(sh)
    v.h((b.xmin, 0, 0), (b.xmax, 0, 0), 11.5, d=1)
    v.v((0, b.ymin, 0), (0, b.ymax, 0), -12, d=1)
    st = W.dome_seats()
    v.h((st[4][0], st[4][1], 0), (st[6][0], st[6][1], 0), 5)
    v.h((st[0][0], -B, 0), (st[2][0], -B, 0), -6)
    v.v((A, st[0][1], 0), (A, st[1][1], 0), 11.5)
    v.v((A, st[4][1], 0), (A, st[5][1], 0), 5)
    v.v((-A, st[6][1], 0), (-A, st[7][1], 0), -5)
    s.leader(v.p(-W.DOME_HOLE * .77, -W.DOME_HOLE * .64, 0), v.p(-40, 4, 0), [f'Ø{num(2 * W.DOME_HOLE)} ±0.5'], anchor='l')
    s.leader(v.p(st[1][0] - 8 * .7, st[1][1] + 8 * .7, 0), v.p(70, -84, 0), ['8x seat Ø16 with hole Ø6', 'see sheet 2'], anchor='l')
    s.flag_at('T3', v.p(-120, 120, 0), v.p(st[2][0], st[2][1], 0))
    v.axis((-A, 0, 0), (A, 0, 0), 3)
    v.axis((0, -B, 0), (0, B, 0), 3)
    s.view_label(143, 281, 'Seen from above, front of the car at right')
    c0 = 276
    y = part_table(s, d, c0, 284, 131, ['110', '114'])
    s.notes(c0, y - 4, 131, [
        'The 3D file is the reference for the shape. Profile of the outer face ±1 mm, except where T1 is tighter.',
        f'Draft 2° at the skirt. Texture on the outside, tool marks inside are allowed. Minimum wall after forming 2.5 mm, see T2.',
        'Datums for trimming and checking: B and C as on RK1-DR-03, from the eight seats. Clamp the dome on a fixture with eight posts.',
        'White. The heat estimate counts on a light colour, a dark dome is not allowed.',
        'The caps RK1-114 come in three shapes, left and right mirrored. Their tops follow the dome. Eight solids are in the 3D file in the kit frame.'])
    return s


def dome_details(d):
    s = sheet(5, 'Dome, sections and details', 2, 2, '1:2 and details', 'RK1-110, RK1-114')
    sh = d['pod_dome']
    gap = beam_gap(d)
    v = View(s, 'right', .5, (137, 232), (0, 0, 168))
    v.section([('dome', sh)], (0, 0, 0), spacing=1.4, style=lambda n: dict(angle=45), thin=.1, w_behind=.2)
    b = bounds(sh)
    v.v((-A, 0, b.zmin), (-A, 0, b.zmax), -6, d=1)
    v.v((A, 0, ZD), (A, 0, b.zmax), 6, d=1)
    v.v((A, 0, b.zmin), (A, 0, ZD), 6, d=1, out=-1)
    v.h((SLOT_X, 0, b.zmin), (b.xmax, 0, ZD), -6, d=1)
    v.h((-W.DOME_HOLE, 0, b.zmax), (W.DOME_HOLE, 0, b.zmax), 5)
    s.view_label(137, 281, 'Section along the car, 1:2', f'cut at y = 0, front at right. Lower edge z {num(b.zmin, 1)}')
    # seat
    x, y, z = W.dome_seats()[1]
    n = np.array((x, y, 0)) / math.hypot(x, y)
    t = np.cross((0, 0, 1), n)
    cap = d['pod_dome_cap_1']
    post = d['pod_dome_post_1']
    scr = d['pod_dome_screws']
    e = View(s, (tuple(-t), tuple(n)), 2, (80, 150), (x, y, z - 2))
    u0, w0 = e.uv((x, y, z))
    c = _clip(e, u0 - 24, u0 + 24, z - 17, z + 14)
    e.section([('dome', sh), ('cap', cap), ('post', post), ('scr', shape_of(cq.Workplane(obj=scr).intersect(bx(x - 9, x + 9, y - 9, y + 9, z - 30, z + 20))))], (x, y, 0), spacing=2, clip=c, thin=.3, behind=False,
              style=lambda m: dict(dome=dict(angle=45), cap=dict(angle=-45, spacing=1.4), post=dict(angle=-45), scr=dict(spacing=0, fill='#d8d8d8'))[m])
    pt = lambda r, zz: tuple(np.array((x, y, 0)) + n * r + np.array((0, 0, zz)))
    e.h(pt(-8, z), pt(8, z), 5, pre='Ø')
    e.h(pt(-3, z), pt(3, z), -5, pre='Ø')
    e.v(pt(-11, z - 3), pt(-11, z), -5, out=1)
    e.v(pt(11, z), pt(11, z + W.SEAT_D), 5)
    s.leader(e.p(pt(-6, z + 3.5)), (e.p(pt(-17, 0))[0], e.p(pt(0, z + 14))[1] + 4), 'cap RK1-114', head='dot', anchor='r')
    s.leader(e.p(pt(3.5, z - 9)), (e.p(pt(12, 0))[0], e.p(pt(0, z - 14))[1]), 'dome post RK1-109', head='dot', anchor='l')
    s.view_label(80, 198, 'Seat of a dome screw, 2:1', 'cut from the axis outward, outside at right')
    # edge at the intake
    g = View(s, 'right', 2, (196, 148), (195, 60, ZD + 8))
    c = _clip(g, 180, 212, ZR - 2, ZD + 22)
    seam, body = d['pod_seam'], d['pod_body']
    g.section([('dome', sh), ('seam', seam), ('body', body), ('mesh', d['pod_seam_mesh'])], (0, 60, 0), clip=c, thin=.3, behind=False, spacing=2, style=lambda m: dict(dome=dict(angle=45), seam=dict(solid=True), body=dict(angle=-45, spacing=2.6), mesh=dict(solid=True))[m])
    g.v((A, 0, ZR + SEAM), (A, 0, ZD), 6, tol='±1')
    s.flag_at('T4', (g.p(188, 0, 0)[0], g.p(0, 0, ZD + 2)[1]), g.p(A - 2, 0, ZD))
    s.view_label(196, 198, 'Edge over the intake, 2:1', 'cut at y = 60')
    # table of the profile
    rows = [(num(z, 1), num(o, 2) if k < 1 else '', f'{k * 100:.0f} %' if k else '', num(r) if k else '') for z, o, k, r in W.PROFILE]
    s.table(24, 105, [('z', 16, 'r'), ('Offset from the outline', 38, 'r'), ('Share of a circle', 28, 'r'), ('Radius of the circle', 32, 'r')], rows, 2.75, row_h=4.2)
    s.text(24, 107, 'Rings of the outer face', 3.4, bold=True)
    y = tight(s, 252, 284, 156, [
        ('Outer face inside of the shoulders, up to the hole', ('prof', '1.0', 'B C', f'not higher than +{num(gap - 2.0, 1)}'), f'The lowest lidar beam (-22°) passes {gap:.1f} mm above the dome, 2.0 mm must stay. A dome that is higher cuts the beam.'),
        ('Wall', f'{num(DOME["wall"])} nominal\n2.5 minimum', 'Stiffness of the free edge over the intake and the load on the screw seats, 230 N each.'),
        ('Eight holes Ø6 and their seats', ('pos', 'Ø1.0', 'B C', 'seat height ±0.3'), 'M4 in a hole of 6 leaves 1 mm at each side. ASA grows by 0.9 mm on 200 mm when hot.'),
        ('Trimmed edge, all round', '±0.5', f'The seam strip is {num(SEAM)} mm thick. Edge over the intake {num(SLOT)} ±1 mm above the strip: 8 mm instead of 12 costs 0.7 K at the module.'),
        ('Hole in the middle', f'Ø{num(2 * W.DOME_HOLE)} ±0.5', f'The lidar plate, Ø{num(2 * W.COLLAR[2])}, passes when the dome comes off.')])
    s.notes(252, y - 5, 156, [f'Between the rings the face is a smooth loft. The lowest lidar beam trims the shoulders at the corners, {num(W.CLEAR)} mm below the cone.', f'Smallest distance to the cone of the lowest beam in the 3D model: {gap:.1f} mm, limit 2.0.'], title='', size=2.8, numbered=False)
    return s


# ---------------------------------------------------------------- RK1-DR-06 lidar plate, posts, cup
def lidar_plate(d):
    s = sheet(6, 'Lidar plate with collar', 1, 2, '1:1', 'RK1-105')
    sh = d['lidar_plate']
    v = View(s, 'above', 1, (96, 197))
    v.solids(sh, w=.32)
    r = W.COLLAR[2]
    v.h((-r, 0, 0), (r, 0, 0), 12, pre='Ø')
    v.h((POSTS[2][0], POSTS[2][1], 0), (POSTS[0][0], POSTS[0][1], 0), 5.5, tol='±0.05')
    v.v((0, POSTS[1][1], 0), (0, POSTS[0][1], 0), 5, tol='±0.05')
    v.v((-r, -W.CABLE_SLOT / 2, 0), (-r, W.CABLE_SLOT / 2, 0), -5)
    v.v((0, -38, 0), (0, 38, 0), 11.5)
    c = [h for h in holes(sh, (0, 0, 1), 4) if math.dist(h['c'][:2], POSTS[1]) < .05]
    s.leader(v.p(POSTS[1][0] + 4, POSTS[1][1] - 4, 0), v.p(38, -62, 0), [f'4x Ø{num(2 * min(h["r"] for h in c))}, countersunk 90° to Ø11.2', 'for M5'], anchor='l')
    s.leader(v.p(-1.2, 37.2, 0), v.p(-13, 16, 0), ['2x Ø3, 5 deep, pins of', 'the lidar, place open'], anchor='l')
    s.flag_at('T1', v.p(-40, -28, 0), v.p(-28, -14, 0))
    s.flag_at('T3', v.p(-46, 54, 0), v.p(*[q for q in POSTS[2]], 0))
    s.view_label(96, 281, 'Seen from above, front at right')
    w = View(s, 'below', 1, (258, 197))
    w.solids(sh, w=.32)
    nx, ny = W.NAV_C
    hb = W.CUP['half'] - W.CUP['wall'] - .15
    w.h((nx - hb, 0, 0), (nx + hb, 0, 0), 5.5)
    w.h((0, 0, 0), (nx, 0, 0), -5, out=1)
    w.h((W.CUP_X[1][0], 0, 0), (W.CUP_X[0][0], 0, 0), 12)
    w.v((0, -hb, 0), (0, hb, 0), 5)
    w.v((0, W.NAV_X[1][1], 0), (0, W.NAV_X[0][1], 0), -5)
    w.h((W.NAV_X[2][0], 0, 0), (W.NAV_X[0][0], 0, 0), -11.5)
    s.leader(w.p(*W.NAV_X[1], 0), w.p(44, -56, 0), ['4x M3, 11 deep'], anchor='l', head='dot')
    s.leader(w.p(*W.CUP_X[0], 0), w.p(59, 40, 0), ['2x M3, 5 deep'], anchor='l', head='dot')
    s.flag_at('T4', w.p(-38, -44, 0), w.p(nx - hb + 1, -20, 0))
    s.view_label(258, 281, 'Seen from below, front at right')
    # section through two posts and the block
    q = View(s, 'right', 1, (96, 88), (0, 0, 207))
    q.section([('p', sh)], (0, -9.0, 0), spacing=2.2, style=lambda n: dict(angle=45), thin=.2, w_behind=.2)
    q.v((-r, 0, W.RINGS[0]), (-r, 0, NECK_Z), -6)
    q.v((r, 0, W.ZP), (r, 0, NECK_Z), 5, tol='', out=1)
    for i, z in enumerate(W.RINGS):
        q.v((r, 0, z), (r, 0, NECK_Z), 11.5 + 5.5 * i)
    q.h((-W.COLLAR[0], 0, 0), (W.COLLAR[0], 0, 0), -5, pre='Ø')
    q.h((-W.COLLAR[1], 0, 0), (W.COLLAR[1], 0, 0), -11, pre='Ø')
    s.view_label(96, 122, 'Section along the car', 'cut at y = -9, front at right')
    # rim detail
    e = View(s, 'right', 4, (217, 86), (nx + hb - 3, 0, W.ZP - 2))
    c_ = _clip(e, nx + hb - 8, nx + hb + 4, W.ZP - 8.5, W.ZP + 3)
    e.section([('p', sh)], (0, -9.0, 0), spacing=2.4, style=lambda n: dict(angle=45), clip=c_, thin=.2, behind=False)
    e.v((nx + hb, 0, W.ZP - 7), (nx + hb, 0, W.ZP), 5)
    e.v((nx + hb - 1.5, 0, W.ZP - 5), (nx + hb - 1.5, 0, W.ZP - 2.4), 11.5)
    e.h((nx + hb - 1.5, 0, 0), (nx + hb, 0, 0), -5, out=-1)
    e.h((nx + hb - 4.5, 0, 0), (nx + hb, 0, 0), -11)
    s.view_label(215, 122, 'Rim with groove, 4:1')
    y = part_table(s, d, 338, 284, 70, ['105'])
    tl = math.degrees(math.atan(.05 / (2 * POSTS[0][1])))
    s.notes(338, y - 4, 70, ['Hole pattern of the lidar: not at hand, M3 from below. Add it before this part is made.', STEP_NOTE, 'Visible faces white, thread and top face masked.', 'T marks: table on sheet 2.'], size=2.75)
    return s


def posts(d):
    s = sheet(6, 'Posts, spacers and cup', 2, 2, '1:1 and 2:1', 'RK1-104, 107, 109, 112, 113, 133')
    ax = ((0, -1, 0), (0, 0, 1))

    def turned(name, x, y, k, title, th, up=0):
        sh = d[name] if name != 'pod_lid_spacer_0' else d[name]
        b = sh.BoundingBox()
        c = ((b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2)
        v = View(s, ax, k, (x, y), c)
        v.section([('p', sh)], c, spacing=2.0, style=lambda n: dict(angle=45), thin=.1, w_behind=.2)
        v.axis((c[0], c[1], b.zmin), (c[0], c[1], b.zmax), 3)
        s.view_label(x, v.box[3] + (13 if up == 0 else up), title)
        return v, b, c
    # lidar post
    v, b, c = turned('lidar_post_0', 96, 256, 1, 'RK1-104, lidar post, 1:1', None)
    r = POST_D / 2
    v.h((c[0], c[1] , ZL), (c[0], c[1], W.ZP), 5, tol='±0.05')
    v.h((c[0], c[1], b.zmin), (c[0], c[1], ZL), 5)
    s.dim(v.p(c[0] + r, c[1], W.ZP), v.p(c[0] - r, c[1], W.ZP), v.box[2] + 6, f'Ø{num(2 * r)}', 'v')
    h = [q for q in holes(d['lidar_post_0'], (0, 0, 1), 4)][0]
    v.h((c[0], c[1], h['lo']), (c[0], c[1], W.ZP), -5)
    s.text(v.box[0] - 4.5, v.p(c)[1] - 1, 'M6', T_DIM, 'r')
    s.text(v.box[2] + 10, v.p(c)[1] - 1, 'M5', T_DIM, 'l')
    s.flag_at('T2', (v.p(c[0], c[1], 120)[0], v.box[1] - 7), (v.p(c[0], c[1], ZL)[0], v.p(c[0], c[1], ZL)[1] - r))
    # dome post
    v, b, c = turned('pod_dome_post_0', 205, 256, 2, 'RK1-109, dome post, 2:1', None)
    v.h((c[0], c[1], ZR), (c[0], c[1], b.zmax), 5)
    v.h((c[0], c[1], b.zmin), (c[0], c[1], ZR), 5)
    s.dim(v.p(c[0] + 5, c[1], b.zmax), v.p(c[0] - 5, c[1], b.zmax), v.box[2] + 6, 'Ø10', 'v')
    h = [q for q in holes(d['pod_dome_post_0'], (0, 0, 1), 4)][0]
    v.h((c[0], c[1], h['lo']), (c[0], c[1], b.zmax), -5)
    s.text(v.box[0] - 4.5, v.p(c)[1] - 1, 'M5', T_DIM, 'r')
    s.text(v.box[2] + 10, v.p(c)[1] - 1, 'M4', T_DIM, 'l')
    # spacer below the cover
    v, b, c = turned('pod_lid_spacer_0', 85, 214, 2, 'RK1-112, spacer below the cover sheet, 2:1', None)
    v.h((c[0], c[1], b.zmin), (c[0], c[1], b.zmax), 5, tol='±0.1')
    s.dim(v.p(c[0] + 4, c[1], b.zmax), v.p(c[0] - 4, c[1], b.zmax), v.box[2] + 6, 'Ø8', 'v')
    hh = sorted(holes(d['pod_lid_spacer_0'], (0, 0, 1), 4), key=lambda q: q['lo'])
    v.h((c[0], c[1], b.zmin), (c[0], c[1], hh[0]['hi']), -5)
    v.h((c[0], c[1], hh[-1]['lo']), (c[0], c[1], b.zmax), -5)
    s.text(v.box[0] - 4.5, v.p(c)[1] - 1, 'M4', T_DIM, 'r')
    s.text(v.box[2] + 10, v.p(c)[1] - 1, 'M4', T_DIM, 'l')
    # spacer below the antenna plate
    v, b, c = turned('gnss_post_0', 205, 214, 2, 'RK1-113, spacer below the antenna plate, 2:1', None)
    v.h((c[0], c[1], COVER[1]), (c[0], c[1], b.zmax), 5, tol='±0.1')
    v.h((c[0], c[1], b.zmin), (c[0], c[1], COVER[1]), 5)
    s.dim(v.p(c[0] + 4, c[1], b.zmax), v.p(c[0] - 4, c[1], b.zmax), v.box[2] + 6, 'Ø8', 'v')
    h = [q for q in holes(d['gnss_post_0'], (0, 0, 1), 4)][0]
    v.h((c[0], c[1], h['lo']), (c[0], c[1], b.zmax), -5)
    s.text(v.box[0] - 4.5, v.p(c)[1] - 1, 'M4', T_DIM, 'r')
    s.text(v.box[2] + 10, v.p(c)[1] - 1, 'M3', T_DIM, 'l')
    # spacer between RK-NET and RK-CAR
    v, b, c = turned('rk_net_spacer', 85, 172, 3, 'RK1-133, spacer RK-NET to RK-CAR, 3:1', None)
    v.h((c[0], c[1], P.NET_TOP), (c[0], c[1], b.zmax), 5, tol='±0.05')
    v.h((c[0], c[1], b.zmin), (c[0], c[1], P.NET_TOP), 5)
    h = [q for q in holes(d['rk_net_spacer'], (0, 0, 1), 4)][0]
    v.h((c[0], c[1], h['lo']), (c[0], c[1], b.zmax), -5)
    s.text(v.box[0] - 4.5, v.p(c)[1] - 1, 'M2.5', T_DIM, 'r')
    s.text(v.box[2] + 5, v.p(c)[1] - 1, 'M2.5, hexagon 4.5', T_DIM, 'l')
    # cup
    cup = d['rk_nav_housing']
    nx, ny = W.NAV_C
    a = W.CUP['half']
    v = View(s, 'above', 1, (72, 100), (nx, ny, 0))
    v.solids(cup, w=.32)
    v.h((nx - a, 0, 0), (nx + a, 0, 0), 5)
    v.h((W.CUP_X[1][0], 0, 0), (W.CUP_X[0][0], 0, 0), -5)
    v.v((0, -a, 0), (0, a, 0), 5)
    s.leader(v.p(W.CUP_X[1][0], W.CUP_X[1][1] + 1.7, 0), (v.box[0] - 5.2, v.p(0, 14, 0)[1]), '2x Ø3.4', anchor='l')
    s.view_label(72, 151, 'RK1-107, cup round RK-NAV, 1:1', 'seen from above, front at right')
    q = View(s, 'right', 1, (180, 100), (nx, 0, (W.CUP['z0'] + W.CUP['z1']) / 2))
    q.section([('c', cup)], (0, 0, 0), spacing=2, style=lambda n: dict(angle=45), thin=.2, w_behind=.25)
    q.v((nx + a, 0, W.CUP['z0']), (nx + a, 0, W.CUP['z1']), 12)
    q.v((nx + a, 0, W.CUP['z0']), (nx + a, 0, W.CUP_GL[0][0][2]), 5)
    q.h((nx - a, 0, 0), (nx - a + W.CUP['wall'], 0, 0), -5, out=-1)
    s.view_label(180, 137, 'Section, 1:1', 'cut at y = 0')
    gl = W.CUP_GL
    y1 = s.notes(24, 60, 196, [f'Three holes for glands M12 x 1.5, Ø{num(12.2)}: front y {num(gl[0][0][1])}, rear y {num(gl[1][0][1])}, left x {num(gl[2][0][0])}, all at z {num(gl[0][0][2])}. One hole Ø3 in the floor at y 20 for a glued membrane.', 'Studs are part of the turned pieces. Threads 6g and 6H. The upper 5 mm inside of the cup seal on the cord of the lidar plate: Ra 1.6.'], size=2.75)
    y = parts_short(s, d, 252, 284, 156, ['104', '107', '109', '112', '113', '133'], 2.6)
    tl = math.degrees(math.atan(.05 / (2 * POSTS[0][1])))
    s.text(252, y - 7, 'T marks of both sheets', 3.4, bold=True)
    tight(s, 252, y - 9, 156, [
        ('Plate: top face, base of the lidar, datum A', ('flat', '0.05', '', 'Ra 1.6, bare'), 'The heat of the lidar goes through this face, up to 22 W. A bent base strains the lidar.'),
        ('Posts: length, four pieces of one set', f'{num(W.ZP - ZL)} ±0.05\nset within 0.03', f'0.05 mm over {num(2 * POSTS[0][1], 1)} mm turns the lidar by {num(tl)}°, {num(100 * math.tan(math.radians(tl)) * 1000, 0)} mm at 100 m. Calibration removes a constant angle, not one that changes with the seat.'),
        ('Plate: four countersunk holes', ('pos', 'Ø0.1', 'A'), 'The countersinks centre the plate. A wrong pitch bends the posts.'),
        ('Plate: rim and groove for the cup', '±0.05\nRa 1.6', 'Radial cord seal of the space round RK-NAV.')], title='', size=2.7)
    return s


def sheets(d):
    return {'03-1': lambda: body_above(d), '03-2': lambda: body_below(d), '03-3': lambda: body_sections(d), '03-4': lambda: body_sides(d), '03-5': lambda: body_lugs_sheet(d), '03-6': lambda: body_holes(d), '03-7': lambda: body_table(d),
            '04-1': lambda: lid_above(d), '04-2': lambda: lid_below(d), '05-1': lambda: dome_above(d), '05-2': lambda: dome_details(d), '06-1': lambda: lidar_plate(d), '06-2': lambda: posts(d)}
