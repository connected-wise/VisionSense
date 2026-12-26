"""Sheets of the parts on the car and of the sheet metal parts: RK1-DR-07 rails, RK1-DR-08 sheet metal."""
from common import *

import body as Q
import hardware as HW
import hold as HO
import top as W
from dims import *
from shapely.ops import unary_union

IT = '3D file: all shapes without a dimension here, tolerance ±0.2 mm.'
MIR = 'Drawn for the left side of the car. The right part (R) is the mirror image.'
S45 = lambda n: dict(angle=45)


def part(s, shape, d, k, at, title='', sub='', label=8.0, clip=None, hidden=False, w=VISIBLE, origin=None, smooth=True):
    """Outside view of one part with its middle at the paper point at."""
    shape = shape_of(shape)
    b = shape.BoundingBox()
    v = View(s, d, k, at, origin or ((b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2))
    v.solids(shape, hidden, w=w, clip=clip, smooth=smooth)
    if title:
        s.view_label(at[0], v.box[3] + label + (4.2 if sub else 0), title, sub)
    return v, b


def edges(v):
    x0, y0, x1, y1 = v.box
    return box(x0, y0, x1, y1).exterior


def cut(s, parts, d, k, at, plane, title='', sub='', label=8.0, clip=None, origin=None, **kw):
    g = group([p for _, p in parts]).BoundingBox()
    v = View(s, d, k, at, origin or ((g.xmin + g.xmax) / 2, (g.ymin + g.ymax) / 2, (g.zmin + g.zmax) / 2))
    if clip:                                           # rectangle around at, half width and half height on paper
        clip = box(at[0] - clip[0], at[1] - clip[1], at[0] + clip[0], at[1] + clip[1])
    v.section(parts, plane, clip=clip, **{'style': S45, 'spacing': 2.0, 'w_behind': .22, **kw})
    if title:
        s.view_label(at[0], v.box[3] + label + (4.2 if sub else 0), title, sub)
    return v, g


# ---------------------------------------------------------------- RK1-DR-07
def assembly(d):
    s = sheet(7, 'Rails, assembly', 1, 8, '1:4', 'RK1-201 to 225')
    ps = [p.shape for p in d.parts.values() if p.group == 'rails']
    X = 148
    t = View(s, 'above', .25, (X, 208))
    t.solids(ps, w=.22)
    L, fx, k = RAIL['l'] / 2, P.SPREAD / 2, .25
    y0, y1 = HO.Y0, HO.Y1
    t.wide(-L, L, 20.5, to=y1)
    t.wide(-fx, fx, 15, to=y1 + 24, suf=f', from {num(HO.SPREADS[0])} to {num(HO.SPREADS[2])}, the clamps slide on the rail')
    t.high(-y0, y0, 5, '±0.3', to=L)
    t.high(-y1, y1, 11.5, to=L)
    xd = X - 74
    for a, b in ((y1 + 14, y0 - 14), (y0 - 14, 14 - y0), (14 - y0, -y1 - 14)):
        t.high(a, b, 0, to=-fx + 14, at=xd)
    t.ordinate([(x, 0, 0) for x in (*HO.CLAMP_X, CAMP[0], *HO.HOOK_X, HO.PAD_X[0])], (0, 0, 0), -1, 9)
    s.view_label(X, 281.5, 'Seen from above, front of the car at right')
    v = View(s, 'right', k, (X, 113))
    v.solids(ps, w=.22)
    v.high(0, RAIL['h'], 5)
    v.high(d['t_bolt_0'].BoundingBox().zmin, 0, 5, out=-1)
    v.high(0, d['pads_0'].BoundingBox().zmax, 11.5)
    s.view_label(X, 131, 'Seen from the right side')

    def bal(n, name, at, dx=0, dy=0):
        c = d[name].Solids()[0].BoundingBox()
        s.balloon(n, at, t.p((c.xmin + c.xmax) / 2 + dx, (c.ymin + c.ymax) / 2 + dy, 0))
    for a in (('201', 'rail_1', (X + 62, 195), 250), ('202', 'foot_1', (X + 78, 218), -18), ('203', 'hook_0', (X + 38, 222)), ('205', 'rear_stop_0', (X - 40, 218)), ('207', 'clamp_0', (X - 40, 261), 15), ('210', 'lever_0', (X - 54, 261), 25, -5),
              ('211', 'lever_catch_0', (X - 68, 261), -20), ('214', 'rear_tie', (X - 24, 200), 0, -30), ('215', 'tie_plate_0', (X - 24, 218), 5), ('217', 'rear_catch', (X - 24, 210)), ('218', 'rear_catch_tab', (X - 64, 212), -15),
              ('219', 'pads_0', (X + 18, 237)), ('220', 'rail_caps_0', (X + 110, 248)), ('222', 'cable_clamps', (X - 100, 158))):
        bal(*a)
    s.table(290, 284, [('RK1-', 12), ('Name', 45), ('Qty', 9, 'c'), ('Sheet', 11, 'c'), ('Material', 41)], [
        (n, d.name(n), d.qty(n), sh, d.rows[n][3]) for n, sh in (('201', 3), ('202', 3), ('203L', 4), ('203R', 4), ('204', 4), ('205L', 4), ('205R', 4), ('206', 4), ('207L', 5), ('207R', 5), ('208', 5), ('209', 5), ('210L', 6), ('210R', 6), ('211L', 6), ('211R', 6), ('212', 5),
                                                                 ('214', 7), ('215', 7), ('216', 7), ('217', 7), ('218', 7), ('219', 7), ('220', ''), ('221', 3), ('222', ''), ('223', 7), ('224', 8), ('225', 4))], 2.6, bold_first=True)
    m = sum(p.kg() for p in d.parts.values() if p.group == 'rails')
    s.notes(24, 92, 190, [
        f'Mass on the car {m:.2f} kg with screws. Screws and torques: RK1-DR-09, step 0.',
        f'The rear tie and the setting gauge RK1-224 in both front hooks set the {num(2 * y0)} ±0.3 mm between the rails. Tighten the clamps RK1-202 only while the gauge lies in the hooks. Twist of the two rails 0.5 mm or less from front to rear, set by this drawing.',
        f'The clamps go on the rail before the hooks and slide to every crossbar distance from {num(HO.SPREADS[0])} to {num(HO.SPREADS[2])} mm. Drawn for {num(P.SPREAD)} mm. No hole is drilled on the car.',
        'The T-bolts follow the crossbar of the car. Drawn: M8 with a 60 mm nut for a slot of 22 mm, an assumption.',
        'The cable clamps RK1-222 sit on the right rail in two of the three rivet nuts at x -322, -390 and -458: those that stay free beside the clamp of the rear crossbar. Both rails have the nuts.',
        'The plastic parts RK1-204, 206, 138, 216 and 219 insulate the pod from the car. Do not leave them out and do not replace them by metal.'], size=2.8)
    return s


def function(d):
    """Hook, lever and catch with the pod locked."""
    s = sheet(7, 'Rails, holding points with the pod locked', 2, 8, '1:1', 'RK1-201 to 225')
    body = d['pod_body']
    st = {'pod_body': dict(angle=45, spacing=3.0, fill='#eef2f6'), 'hook_liner_0': dict(solid=True), 'stop_liner_0': dict(solid=True), 'stop_shim_0': dict(solid=True), 'pads_0': dict(solid=True), 'pod_shoe_pad_0': dict(angle=-45, spacing=1.1)}
    sty = lambda n: st.get(n, dict(angle=-45, spacing=1.8))
    low = shape_of(cq.Workplane(obj=body).intersect(cq.Workplane().box(460, 420, 60).translate((0, 0, 28))))
    P_ = lambda *n: [(q, d[q] if q != 'pod_body' else low) for q in n]
    # front hook
    y = 82.0
    v, _ = cut(s, P_('pod_body', 'hook_0', 'hook_liner_0'), 'right', 1, (72, 236), (0, y, 0), clip=(42, 27), origin=(190, y, 25), style=sty)
    s.view_label(72, 281, 'Front hook, left side', f'cut at y = {num(y)}, front at right')
    s.balloon('203', (120, 247), v.p(208, y, 30))
    s.balloon('204', (120, 238), v.p(200.6, y, 18))
    s.balloon('101', (120, 257), v.p(195, y, 45.5))
    v.wide(180, 200, -6, to=(22, 10), text='20 lug')
    # rear stop
    v, _ = cut(s, P_('pod_body', 'rear_stop_0', 'stop_liner_0', 'stop_shim_0'), 'right', 1, (190, 236), (0, y, 0), clip=(38, 27), origin=(-198, y, 25), style=sty)
    s.view_label(190, 281, 'Rear stop, left side', f'cut at y = {num(y)}, front at right')
    v.wide(-186.5, -186, -6, '±0.1', out=1)
    s.balloon('205', (145, 226), v.p(-205, y, 28))
    s.balloon('206', (145, 216), v.p(-187, y, 23))
    s.balloon('225', (145, 236), v.p(-187.75, y, 36))
    # lever
    y = 153.0
    v, _ = cut(s, P_('pod_body', 'cam_0', 'pod_shoe_0', 'pod_shoe_pad_0', 'lever_pin_0', 'clamp_0', 'stop_pin_0'), 'left', 1, (322, 236), (0, y, 0), clip=(52, 27), origin=(-190, y, 25), style=sty)
    s.view_label(322, 281, 'Lever, left side, closed', f'cut at y = {num(y)} through the cam, seen from outside, front at left')
    s.balloon('209', (380, 226), v.p(-181, y, 22))
    s.balloon('139', (262, 224), v.p(-167, y, Q.toe_z(-167, 1.5)))
    s.balloon('138', (262, 214), v.p(-168.5, y, Q.toe_z(-168.5, 4)))
    s.balloon('208', (380, 236), v.p(-185, y, 31))
    s.balloon('212', (380, 246), v.p(-205, y, 20))
    cx, cz = CAMP
    a = math.radians(-90 + 35)
    # force
    g = math.radians(180 + 55)                         # on paper: down and to the front, front at left
    q = v.p(cx + 16 * math.sin(PULL), y, cz - 16 * math.cos(PULL))
    e = (q[0] + 17 * math.cos(g), q[1] + 17 * math.sin(g))
    s.line([q, e], .35, RED, tag='force', top=True)
    s.line([(e[0] - .7 * 2.2 * math.cos(g - .35), e[1] - 2.2 * math.sin(g - .35)), e, (e[0] - 2.2 * math.cos(g + .35), e[1] - 2.2 * math.sin(g + .35))], .35, RED, tag='force', top=True)
    s.text(e[0] + 2.2, e[1] - 2.2, '1200 N down, 35° forward', 2.8, 'l', color=RED, mask=True)
    # clamp foot
    x = 380.0
    v, _ = cut(
        s, P_('rail_0', 'foot_0', 't_bolt_0', 't_bolt_1', 'crossbar_0'), 'front', 1, (82, 134), (x, 0, 0), clip=(56, 36), origin=(x, 120, 10), style=sty, thin=.5)
    s.view_label(82, 180, 'Clamp over the rail on a crossbar', f'cut at x = {num(x)}, seen from the front')
    s.balloon('201', (30, 164), v.p(x, 101.5, 32))
    s.balloon('202', (134, 158), v.p(x, HO.Y1 + HO.FOOT['play'] + 3, 30))
    v.high(0, RAIL['h'], 6)
    # rear catch
    v, _ = cut(s, P_('pod_body', 'rear_catch', 'rear_catch_tab', 'rear_tie', 'rear_catch_spring'), 'right', 1, (220, 134), (0, 0, 0), clip=(52, 26), origin=(-192, 0, 25), style=sty)
    s.view_label(220, 180, 'Rear catch, closed', 'cut at y = 0, front at right')
    s.balloon('217', (166, 158), v.p(-181, 0, 28))
    s.balloon('218', (166, 118), v.p(-225, 0, 9.5))
    s.balloon('214', (277, 122), v.p(-157, 0, 12))
    s.balloon('223', (277, 132), v.p(-172, 0, 13.5))
    # hook in cross section
    x = 190.0
    v, _ = cut(s, P_('pod_body', 'hook_0', 'hook_liner_0', 'rail_0'), 'front', 1, (346, 134), (x, 0, 0), clip=(46, 26), origin=(x, 104, 25), style=sty, thin=.5)
    s.view_label(346, 180, 'Front hook across', f'cut at x = {num(x)}, seen from the front')
    v.wide(69, 95, -6, to=12, text='lug 26 in 26.4, right side 24 in 26.4', shift=0)
    s.notes(24, 92, 190, [
        'Lock: front lugs into the hooks with the rear raised by about 6°, push forward, lower the rear until the catch 217 snaps, close both levers until their catches 211 snap.',
        f'The cam stands {num(HO.OVER)}° behind its dead centre when closed. Shims RK1-149 in steps of 0.05 mm below the laminate 138 set the force. Target 1200 N down for each lever, calculated. Measure it at the end of the arm, see the README of mechanical.',
        'The rear catch hooks over the nose of the housing. A load upward pulls it tighter, because its pivot lies in front of the nose.',
        'The left front lug guides the pod with 0.2 mm on each side. The right one is 2 mm narrower, so two rails that are not quite 200 mm apart do not wedge the pod.',
        'Free gap of 0.5 mm at the rear stop, set with the shims 225 and 228: the pod touches the stop only when it is hit from behind.'], size=2.85)
    return s


def rail(d):
    s = sheet(7, 'Rail and clamp', 3, 8, '1:3, details 1:1', 'RK1-201, 202, 221')
    r = d['rail_0']
    k = 1 / 3
    X = 187
    L = RAIL['l'] / 2
    v, b = part(s, r, 'left', k, (X, 252))
    s.view_label(X, 281, 'RK1-201, rail of the left side, seen from outside, 1:3', 'front at left. The right rail is the mirror image')
    v.wide(L, -L, 5)
    v.high(0, RAIL['h'], 6)
    w, b = part(s, r, 'right', k, (X, 214))
    s.view_label(X, 230, 'The same rail, seen from inside, front at right')
    # labels of the holes
    side = []
    for i, x in enumerate(HO.HOOK_X):
        side += [(f'A{2 * i + j + 1}', x, z) for j, z in enumerate(HO.ROWS)]
    n = len(side)
    for i, x in enumerate(HO.STOP_X):
        side += [(f'A{n + 2 * i + j + 1}', x, z) for j, z in enumerate(HO.ROWS)]
    hs = holes(r, (0, 1, 0), 9)

    def at(x, z, inner):
        c = [h for h in hs if abs(h['c'][0] - x) < .05 and abs(h['c'][2] - z) < .05 and ((h['c'][1] < RAIL['y']) == inner)]
        if not c:
            raise ValueError(f'no hole in the rail at {x}, {z}')
        return 2 * c[0]['r']
    rows = [(t, num(x), num(z), f'Ø{num(at(x, z, True))}', f'Ø{num(at(x, z, False))}', 'sleeve') for t, x, z in side]
    rows += [(f'B{i + 1}', num(x), num(z), f'Ø{num(at(x, z, True))}', '', 'rivet nut M6') for i, (x, z) in enumerate(HO.TIE_B)]
    rows += [('C1', num(CAMP[0]), num(CAMP[1]), '', f'Ø{num(at(*CAMP, False))}', 'head of the pin')]
    rows += [(f'D{i + 1}', num(x), num(HO.CLAMP_Z[1]), '', f'Ø{num(at(x, HO.CLAMP_Z[1], False))}', 'rivet nut M5') for i, x in enumerate(HO.CLAMP_X)]
    pos = {t: (float(x), float(z)) for t, x, z, *_ in rows}
    place_labels(s, [(*v.p(x, HO.Y1, z), t, 3.4 if t == 'C1' else 1.8) for t, (x, z) in pos.items() if t[0] != 'B'], size=2.45, avoid=edges(v))
    place_labels(s, [(*w.p(x, HO.Y0, z), t, 1.9 if t[0] == 'B' else 1.2) for t, (x, z) in pos.items() if t[0] in 'AB'], size=2.45, avoid=edges(w))
    h = len(rows) // 2 + 1
    s.text(24, 196, 'Holes in the side walls, x from the middle of the rail, z from its lower face', 3.4, bold=True)
    c = [('Hole', 10), ('x', 14, 'r'), ('z', 10, 'r'), ('Inner wall', 17, 'c'), ('Outer wall', 17, 'c'), ('For', 22)]
    for i in range(2):
        yb = s.table(24 + i * 94, 193, c, rows[i * h:(i + 1) * h], 2.7, row_h=4.3, bold_first=True)
    # section
    x, zs = HO.HOOK_X[0], HO.ROWS[1]
    q, _ = cut(s, [('rail', r), ('sl', shape_of(cq.Workplane(obj=d['rail_sleeves_0'])))], 'front', 1.5, (250, 150), (x, 0, 0), behind=False, thin=.2, origin=(x, 120, 20))
    s.view_label(250, 197, 'Section at a sleeve, 1.5:1', f'cut at x = {num(x)}')
    q.wide(HO.Y0, HO.Y1, 5)
    q.wide(HO.Y0, HO.Y0 + RAIL['t'], -6, out=-1)
    q.wide(HO.Y0 + RAIL['t'], HO.Y1, -6, text=f'{num(RAIL["w"] - RAIL["t"])} sleeve RK1-221', d=2)
    q.high(0, zs, -6)
    s.leader(q.p(x, 122, zs - 5), (q.p(0, 119, 0)[0], q.p(0, 0, 9)[1]), 'Ø10 x 1.8', anchor='r')
    # clamp
    f, F = d['foot_0'], HO.FOOT
    fx = HO.foot_x()[0]
    y0, y1 = HO.Y0 - F['play'], HO.Y1 + F['play']
    a, b = part(s, f, 'front', 1, (78, 92), origin=(fx, 120, 23))
    s.view_label(78, 137, 'RK1-202, clamp over the rail, 1:1', 'seen along the rail')
    a.wide(b.ymin, b.ymax, 11)
    a.wide(y0, y1, 5, '+0.2')
    a.wide(HO.Y0 - F['bolt'], HO.Y1 + F['bolt'], -5, to=F['z'])
    a.high(F['z'], RAIL['h'], -5, '-0.2')
    a.high(F['z'], b.zmax, 5)
    a.high(F['z'], F['z'] + F['t'], 11, out=1)
    s.leader(a.p(0, y1 + F['t'] - 1.4, b.zmax - 1.4), (a.box[2] + 6, a.box[3] + 2), 'R5', anchor='l')
    g, b = part(s, f, 'above', 1, (172, 77), origin=(fx, 120, 0))
    s.view_label(172, 137, 'Seen from above', 'front of the car at right')
    g.wide(b.xmin, b.xmax, 5)
    g.high(HO.Y0 - F['bolt'], HO.Y1 + F['bolt'], 5, to=fx)
    s.leader(g.p(fx + 3.2, HO.Y1 + F['bolt'] - 3.2, 0), (g.box[2] + 16, g.p(0, 120, 0)[1]), '2x Ø9', anchor='l')
    y = parts_short(s, d, 292, 200, 116, ['201', '202', '221'], 2.5)
    s.notes(292, y - 4, 116, ['Drill both walls in one setup, sleeve holes from outside. Position of all holes Ø0.2 to the outer faces and to the middle of the length.', f'The clamp has no hole in the rail. It ends {num(F["z"])} mm above the crossbar, so the bolts press the rail on the bar. Room of 0.3 mm on each side of the rail.',
                               'Three drains Ø6 in the lower wall at x -470, 0, 470. End caps RK1-220 are stock parts.', 'Deburr inside: the sleeves must seat on the inner wall. Straightness 1 mm over the length. Then anodise.'], size=2.75)
    return s


def hook_stop(d):
    s = sheet(7, 'Front hook and rear stop', 4, 8, '1.5:1', 'RK1-203 to 206, 225, 228')
    h = d['hook_0']
    k = 1.5
    y = 82.0
    v, b = cut(s, [('h', h)], 'right', k, (72, 226), (0, y, 0))
    s.view_label(72, 281, 'RK1-203L, front hook, 1.5:1', f'cut at y = {num(y)}, front at right')
    v.wide(b.xmin, b.xmax, 5)
    v.wide(201, b.xmax, -5, to=10)
    v.wide(180.8, 201, -5, to=(28, 10))
    v.high(b.zmin, b.zmax, -5)
    zs = sorted(round(q.Z, 3) for q in h.Vertices() if abs(q.X - 201) < .01 and 10 < q.Z < 35)
    v.high(b.zmin, zs[-1], 5, to=(None, 201))
    an = math.degrees(math.atan(5.4 / 20))
    s.leader(v.p(192, y, zs[-1] + 9 * .27), (v.p(192, 0, 0)[0], v.p(0, 0, 14)[1]), [f'{num(an, 0)}°'], anchor='l')
    s.flag_at('T1', (v.p(176, 0, 0)[0], v.p(0, 0, 20)[1]), v.p(185, y, zs[-1] + 16 * .27))
    s.flag_at('T1', (v.p(209, 0, 0)[0], v.p(0, 0, 17)[1]), v.p(201, y, 15))
    e, b = part(s, h, 'rear', k, (164, 226))
    s.view_label(164, 281, 'Seen from the rear')
    e.wide(b.ymax, b.ymin, 5)
    e.wide(96.2, 67.8, -5, '±0.1', to=3)
    e.wide(b.ymax, 96.2, -5, to=3, out=-1)
    s.flag_at('T2', (e.p(0, 82, 0)[0], e.p(0, 0, 14)[1]), e.p(0, 67.8, 14))
    f, b = part(s, h, 'left', k, (256, 226))
    s.view_label(256, 281, 'Seen from outside, front at left')
    f.wide(HO.HOOK_X[1], HO.HOOK_X[0], 5, to=HO.ROWS[1])
    f.wide(b.xmax, HO.HOOK_X[1], 5, to=HO.ROWS[1], out=1)
    f.high(HO.ROWS[0], HO.ROWS[1], -5, to=HO.HOOK_X[1])
    f.high(b.zmin, HO.ROWS[0], -5, out=-1)
    s.leader(f.p(HO.HOOK_X[1] - 1.8, 0, HO.ROWS[1] - 1.8), (f.p(196, 0, 0)[0], f.p(0, 0, 20)[1]), ['2x M6', 'through'], anchor='l')
    s.leader(f.p(HO.HOOK_X[0], 0, HO.ROWS[0] - 3.2), (f.box[2] - 18, f.box[1] - 7), ['2x Ø6.4, countersunk 90°', 'to Ø12.4 from inside'], anchor='r')
    # stop
    r = d['rear_stop_0']
    v, b = part(s, r, 'rear', k, (72, 142))
    s.view_label(72, 187, 'RK1-205L, rear stop, 1.5:1', 'seen from the rear')
    v.wide(b.ymax, b.ymin, 5)
    v.wide(b.ymax, 82, -5)
    v.high(b.zmin, b.zmax, -5)
    v.high(b.zmin, 16, 5)
    f, b = part(s, r, 'left', k, (164, 142))
    s.view_label(164, 187, 'Seen from outside, front at left')
    f.wide(b.xmax, b.xmin, 11)
    f.wide(HO.STOP_X[1], HO.STOP_X[0], 5, to=HO.ROWS[1])
    f.high(HO.ROWS[0], HO.ROWS[1], 5, to=HO.STOP_X[0])
    f.high(b.zmin, HO.ROWS[0], 5, out=-1)
    f.wide(b.xmax, HO.STOP_X[1], -5, to=HO.ROWS[0])
    s.leader(f.p(HO.STOP_X[1] - 1.8, 0, HO.ROWS[1] - 1.8), (f.p(-206, 0, 0)[0] - 12, f.p(0, 0, 20)[1]), '4x M6, 17 deep', anchor='l')
    s.flag_at('T3', (f.box[0] - 8, f.p(0, 0, 24)[1]), (f.box[0], f.p(0, 0, 24)[1]))
    # liners
    l = d['hook_liner_0']
    v, b = part(s, l, 'right', k, (238, 146))
    s.view_label(238, 187, 'RK1-204, liner of the hook', '4 pieces, seen from inside, 1.5:1')
    v.wide(b.xmin, b.xmax, 5)
    v.high(b.zmin, b.zmax, -5, d=1)
    s.text(238, v.box[1] - 5, f'All pieces {num(HO.LINER)} mm POM, {num(b.ylen)} wide', 2.75, 'c')
    m = d['stop_liner_0'].BoundingBox()
    s.text(238, v.box[1] - 10, f'RK1-206, liner of the stop: {num(m.ylen)} x {num(m.zlen)} x {num(m.xlen)} mm POM', 2.75, 'c')
    s.text(238, v.box[1] - 15, 'RK1-225 and 228, shims behind it:', 2.75, 'c')
    s.text(238, v.box[1] - 19, 'same outline, steel, 0.5 mm nominal', 2.75, 'c')
    y = parts_short(s, d, 299, 284, 109.5, ['203L', '204', '205L', '206', '225', '228'], 2.5)
    y = tight(s, 299, y - 5, 109.5, [
        ('Taper and stop face of the hook', ('prof', '0.1', '', 'to the face on the rail'), 'Both hooks must carry at the same time. The pod sits without play in x and z only here.'),
        (f'Channel {num(28.4)}', '±0.1', 'With two liners of 1.0 the left lug of 26 has 0.4 of play in total, the right lug of 24 has 2.4. Only the left one guides.'),
        ('Front face of the stop', ('perp', '0.1', '', 'to the face on the rail'), 'Gap behind the lug 0.5 ±0.1 in every unit, set with shims below the liner: measure with a feeler gauge with the pod locked.')], size=2.6)
    s.notes(24, 98, 190, [MIR, IT, 'Datum of both parts: the face on the rail (y 100) and the lower edge z 3.', 'Glue the liners into the channel after anodising. The glued joint only carries the liners, not the pod.',
                          'Round the edges of the channel at the entry with R1, so that the liners are not cut.'], size=2.85)
    return s


def lever_base(d):
    s = sheet(7, 'Lever base, cam, pins and shoe', 5, 8, '1.5:1 and 2:1', 'RK1-207, 208, 209, 212, 138, 139')
    c = d['clamp_0']
    cx, cz = CAMP
    v, b = part(s, c, 'left', 1.5, (76, 232))
    s.view_label(76, 281, 'RK1-207L, lever base, 1.5:1', 'seen from outside, front at left')
    v.wide(b.xmax, b.xmin, 11)
    v.wide(b.xmax, cx, 5, to=cz)
    v.wide(cx, HO.STOP_PIN[0], -11, '±0.05', to=(cz, HO.STOP_PIN[1]))
    v.wide(HO.STOP_X[1], HO.STOP_X[0], -5, to=HO.ROWS[0])
    v.wide(cx, HO.STOP_X[1], -5, to=(cz, HO.ROWS[0]))
    v.high(b.zmin, b.zmax, -11)
    v.high(b.zmin, cz, -5, to=cx)
    v.high(b.zmin, HO.STOP_PIN[1], 5, to=HO.STOP_PIN[0])
    v.high(HO.ROWS[0], HO.ROWS[1], 11, to=HO.STOP_X[0])
    s.leader(v.p(cx - 1.5, 0, cz - 4.8), v.p(cx - .8, 0, 17), 'Ø10 H7', anchor='l', size=2.9)
    s.leader(v.p(HO.STOP_PIN[0] + 2.9, 0, HO.STOP_PIN[1] - .8), v.p(-197.5, 0, 18.6), 'Ø6 H7', anchor='r', size=2.9)
    s.flag('T1', v.p(HO.STOP_PIN[0], 0, 0)[0] + 6, v.box[1] - 11)
    e, b = part(s, c, 'front', 1.5, (140, 232))
    e.wide(b.ymin, b.ymax, 5)
    e.wide(b.ymin, b.ymin + 5, -5, out=1)
    s.text(107, v.box[1] - 18, '4x Ø6.4, countersunk 90° to Ø12.4 from outside. Corners R5', 2.8, 'c')
    # pin
    p = d['lever_pin_0']
    q, b = part(s, p, 'above', 1.5, (190, 234))
    s.view_label(190, 281, 'RK1-208, lever pin, 1.5:1', 'with its washer and retaining ring')
    y1 = HO.Y1
    q.high(b.ymin, y1, -5, out=-1)
    q.high(y1, b.ymax, -5)
    q.wide(cx - 8, cx + 8, -5, pre='Ø')
    q.wide(cx - 5, cx + 5, 5, pre='Ø', suf=' r6')
    q.high(y1, y1 + 31.2, 5, to=cx + 8)
    s.text(190, q.box[1] - 11, 'groove for ring DIN 471 10 x 1', 2.75, 'c')
    # cam
    a = d['cam_0']
    n, b = part(s, a, 'left', 2, (72, 138), origin=(cx, 153, cz - 3))
    s.view_label(72, 178, 'RK1-209, cam, 2:1', 'seen from outside in the closed position')
    n.dia((cx, 0, cz), 5.05, (n.box[0] - 6, n.box[3] - 2), anchor='r')
    g = math.radians(90 + 35 + 8)
    dirn = (math.sin(PULL + math.radians(HO.OVER)), -math.cos(PULL + math.radians(HO.OVER)))      # x, z of the nose in the closed position
    tip = (cx + CAMR * dirn[0], cz + CAMR * dirn[1])
    s.line([n.p(cx, 0, cz), n.p(tip[0], 0, tip[1])], THIN, tag='dim')
    s.arrow(*n.p(tip[0], 0, tip[1]), -dirn[0], dirn[1])
    s.leader(n.p(cx + 13 * dirn[0], 0, cz + 13 * dirn[1]), (n.box[0] - 6, n.box[1] + 2), f'R{num(CAMR)} ±0.05', head=None, anchor='r')
    s.leader(n.p(cx + 11 * dirn[0] + 4.2, 0, cz + 11 * dirn[1] - 2.7), (n.box[0] - 6, n.box[1] - 5), f'nose R{num(HO.NOSE)}', anchor='r')
    s.leader(n.p(cx - 8.9, 0, cz - 1.5), (n.box[2] + 5, n.p(0, 0, cz - 8)[1]), 'R9', anchor='l')
    s.flag_at('T2', (n.p(cx, 0, 0)[0] + 4, n.box[1] - 6), n.p(tip[0] - 1.4, 0, tip[1] - .2))
    m, b = part(s, a, 'above', 2, (146, 138), origin=(cx, 156.6, cz))
    s.view_label(146, 178, 'Seen from above')
    m.high(147.2, 159.8, 5)
    m.high(159.8, b.ymax, 5)
    m.wide(cx - 7, cx + 7, 5, suf=' square', tol='-0.05')
    # shoe
    u, b = part(s, group([d['pod_shoe_0'], d['pod_shoe_pad_0']]), 'left', 2, (214, 138))
    s.view_label(214, 178, 'RK1-139 on 138, shoe, 2:1', 'seen from outside, front at left')
    sh = d['pod_shoe_0'].BoundingBox()
    u.wide(b.xmax, b.xmin, 5, d=1)
    s.text(214, u.box[1] - 5, f'{num(b.ylen)} wide. 35° to the floor', 2.75, 'c')
    s.leader(u.p(-168, 0, Q.toe_z(-168, 1.4)), (u.box[2] + 4, u.box[1] + 10), 'steel cap 3 mm, 139', head='dot', anchor='l', size=2.8)
    s.leader(u.p(-172, 0, Q.toe_z(-172, 4.0)), (u.box[2] + 4, u.box[1] + 3), 'laminate 2 mm, 138', head='dot', anchor='l', size=2.8)
    b = d['stop_pin_0'].BoundingBox()
    y = parts_short(s, d, 262, 284, 146, ['207L', '208', '209', '212', '138', '139'], 2.6)
    tight(s, 262, y - 5, 146, [
        ('Holes for lever pin and stop pin, their distance', 'Ø10 H7, Ø6 H7\n22 ±0.05', 'Press fits. The distance sets the end position of the lever: 0.1 mm is 0.25°, the cam must stay behind its dead centre.'),
        ('Nose of the cam', f'R{num(CAMR)} ±0.05\nRa 0.8, 50 HRC', 'Its height sets the preload together with the shims. Line contact on the steel cap.'),
        ('Steel cap, both faces', ('par', '0.05', '', 'Ra 0.8 outside'), 'Even contact over the width of the cam, 12.6 mm.')], size=2.65)
    s.notes(24, 90, 190, [MIR, f'Press the pins in and keep the coating whole: lever pin from behind, stop pin RK1-212 (Ø{num(b.xlen)} x {num(b.ylen)}) flush with the back.', 'The cam sits free on the pin, bore 10.1. Grease it. A wave washer below the ring gives the friction that holds the open lever.',
                          'Fits H7, r6 and the tolerance of the pin distance are set by this drawing. They are not in the design notes.', 'The shoe is glued to the toe of the housing. Dimensions of the slope: 3D file.'], size=2.85)
    return s


def lever(d):
    s = sheet(7, 'Lever and lever catch', 6, 8, '1.5:1', 'RK1-210, 211')
    cx, cz = CAMP
    a = d['lever_0']
    v, b = part(s, a, 'left', 1.5, (104, 238))
    s.view_label(104, 281, 'RK1-210L, lever, 1.5:1', 'seen from outside in the closed position, front at left')
    v.wide(b.xmax, b.xmin, 5)
    v.wide(cx, b.xmin, -5, to=(cz, None))
    v.high(cz - 6, cz + 6, 5)
    v.wide(cx, HO.CATCH_P[0], -11, to=(cz, HO.CATCH_P[1]))
    s.leader(v.p(HO.CATCH_P[0], 0, HO.CATCH_P[1]), (v.p(-222, 0, 0)[0], v.p(0, 0, 14)[1]), ['M4 through,', f'{num(HO.CATCH_P[1] - cz)} above the middle'], head='dot', anchor='l')
    w, b = part(s, a, 'above', 1.5, (104, 172))
    s.view_label(152, 200, 'Seen from above')
    w.high(162, 170, -5)
    w.high(b.ymin, b.ymax, 5)
    w.wide(-215 - 18, b.xmin, 5, text='32 handle')
    q, b2 = cut(s, [('l', a)], 'left', 1.5, (222, 238), (0, 163.0, 0), clip=(32, 24), origin=(cx, 163, cz))
    s.view_label(222, 281, 'Cut through the square', 'y = 163, seen from outside')
    q.wide(cx + 7.05, cx - 7.05, 5, '+0.05', to=cz + 7)
    s.flag_at('T1', (q.box[0] - 6, q.box[1] + 6), q.p(cx + 7.05, 0, cz - 4))
    # catch
    c = d['lever_catch_0']
    u, b = part(s, c, 'left', 1.5, (104, 112))
    s.view_label(104, 147, 'RK1-211L, lever catch, 1.5:1', 'seen from outside, front at left')
    px, pz = HO.CATCH_P
    u.wide(b.xmax, b.xmin, 5)
    u.high(b.zmin, b.zmax, 5)
    u.wide(px, b.xmin, -5, to=(pz, None))
    s.leader(u.p(px - 1.5, 0, pz + 1.5), (u.p(-225, 0, 0)[0], u.p(0, 0, 31)[1]), 'Ø4.2', anchor='l')
    s.flag_at('T2', (u.p(-193, 0, 0)[0], u.p(0, 0, 20)[1]), u.p(HO.STOP_PIN[0] - 1.4, 0, HO.STOP_PIN[1] - 3.3))
    z, b = part(s, c, 'above', 1.5, (222, 112))
    s.view_label(222, 147, 'Seen from above')
    z.high(170.3, 173.3, 5, out=1)
    z.high(b.ymin, b.ymax, -5)
    y = parts_short(s, d, 270, 284, 138, ['210L', '211L'], 2.6)
    y = tight(s, 270, y - 5, 138, [
        ('Square seat of the lever', '14.1 +0.05\non 14.0 -0.05', 'The arm turns the cam without play. Loose arms feel broken and wear.'),
        ('Hook of the catch below the stop pin', ('pos', '0.2', '', 'to the hole Ø4.2'), 'It must snap with the lever fully closed and must not hold the arm above its end position.')], size=2.65)
    s.notes(270, y - 6, 138, [MIR, IT, f'The heel on the hub meets the stop pin when the lever is open by {num(HO.OPEN)}°. It is part of the lever, its angle is in the 3D file.', 'The arm sits on the square of the cam. The retaining ring on the pin holds both.',
                              'Bend the catch from 3 mm sheet with R3 inside. The spring force must be set with samples.', 'Colour: lever orange, grip of the catch red. The open lever shows its orange side.'], size=2.8)
    return s


def tie(d):
    s = sheet(7, 'Rear tie and rear catch', 7, 8, '1:1 and 1.5:1', 'RK1-214 to 219, 223')
    a = d['rear_tie']
    px, pz = HO.CP
    turnd = ((0, 0, 1), (0, -1, 0))                    # seen from above, front of the car up
    v, b = part(s, a, turnd, 1, (128, 254))
    s.view_label(128, 281, 'RK1-214, rear tie, seen from above, front of the car up, 1:1')
    v.wide(b.ymax, b.ymin, -11, '±0.1')
    v.wide(11.5, -11.5, -5, to=b.xmin)
    v.high(b.xmin, b.xmax, 5)
    v.high(b.xmin, px, -5)
    v.high(px + 6.5, b.xmin, 0, to=-11.5, at=v.p(0, -20, 0)[0])
    f, b = part(s, a, 'rear', 1, (128, 214))
    f.high(b.zmin, b.zmax, 5)
    f.high(b.zmin, pz, -5)
    s.text(128, f.box[3] + 2.4, 'seen from the rear', 2.8, 'c')
    e, b = part(s, a, 'left', 1.5, (258, 252))
    s.view_label(258, 281, 'Seen from the left end, 1.5:1')
    e.wide(-154, -174, -5, to=13.5)
    e.wide(b.xmax, -154, -5, to=13.5, out=1)
    s.leader(e.p(-174 - 1.5, 0, 13.5 - 2), (e.box[2] + 4, e.box[1] - 1), ['4x M6, 20 deep', '2 at each end'], anchor='l')
    s.flag_at('T1', (v.box[0] - 8, v.p(-157, 0, 0)[1]), (v.box[0], v.p(-157, 0, 0)[1]))
    # plate
    p = d['tie_plate_0']
    q, b = part(s, p, 'right', 1.5, (66, 154))
    s.view_label(66, 196, 'RK1-215, end plate, 1.5:1', 'seen from inside, front at right')
    q.wide(b.xmin, b.xmax, 5)
    q.high(b.zmin, b.zmax, -10)
    q.wide(HO.TIE_B[0][0], HO.TIE_B[1][0], -11, to=HO.TIE_B[0][1])
    q.wide(-174, -154, -5, to=13.5)
    q.high(b.zmin, 13.5, 5, to=-154)
    q.high(b.zmin, HO.TIE_B[1][1], 11, to=-152)
    s.leader(q.p(HO.TIE_B[0][0] - 4.1, 0, HO.TIE_B[0][1] + .8), (q.box[0] + 7, q.box[3] - 9), '2x Ø8.4', anchor='r', size=2.8)
    s.text(24, q.box[1] - 17, f'{num(b.ylen)} mm thick. 2x Ø6.4, countersunk 90° to Ø12.4 from the rail side', 2.75)
    s.text(24, q.box[1] - 21.5, 'RK1-216: same outline, 1 mm laminate, bushes Ø8.2 / Ø6.4 in the upper holes', 2.75)
    # hook
    h = d['rear_catch']
    r, b = part(s, h, 'right', 1.5, (162, 156))
    s.view_label(162, 196, 'RK1-217, catch hook, 1.5:1', 'seen from the right, front at right')
    r.wide(b.xmin, px, -11, to=(None, pz))
    r.high(b.zmin, b.zmax, -5)
    r.high(pz, 31.3, 5, '±0.1', to=(px, -172))
    r.wide(b.xmin, -172, 5)
    r.wide(b.xmin, -178.2, -5, out=1)
    r.dia((px, 0, pz), 3.05, (r.box[2] + 6, r.box[1] - 3), anchor='l')
    s.flag_at('T2', (r.p(-168, 0, 0)[0] + 2, r.p(0, 0, 37)[1] + 1), r.p(-174, 0, 31.3))
    g, b = part(s, h, 'rear', 1.5, (214, 156))
    g.wide(b.ymax, b.ymin, 5)
    # tab
    t = d['rear_catch_tab']
    u, b = part(s, t, 'right', 1.5, (296, 156))
    s.view_label(296, 196, 'RK1-218, release tab, 1.5:1', 'seen from the right, front at right')
    u.wide(b.xmin, b.xmax, 5, d=1)
    u.high(b.zmin, b.zmax, 5)
    u.high(b.zmin, b.zmin + 3, -5, out=1)
    s.text(296, u.box[1] - 5, f'{num(b.ylen)} wide. Fixed to the hook with 2x M3, place free', 2.75, 'c')
    y = parts_short(s, d, 24, 104, 190, ['214', '215', '216', '217', '218', '219', '223'], 2.55)
    s.notes(222, 116, 186, ['Rubber pads RK1-219: 32 x 28 x 2 mm on the rails, two on each rail.', 'Screw holes between hook 217 and tab 218: not in the 3D model yet.', IT], size=2.8)
    tight(s, 222, 93, 186, [
        ('Length of the tie', ('perp', '0.05', '', '190 ±0.1'), 'With the end plates of 4 mm and the laminate of 1 mm it sets the 200 ±0.3 mm between the rails.'),
        ('Face of the hook below the nose to its bore', '17.8 ±0.1', 'Clearance to the nose of the housing. Too short: the hook does not snap. Too long: the pod can lift.')], size=2.65)
    return s


# ---------------------------------------------------------------- RK1-DR-08
def cover(d):
    s = sheet(8, 'Cover sheet', 1, 3, '1:2', 'RK1-103')
    c = group([d['pod_lid_cover'], d['pod_lid_side_left'], d['pod_lid_side_right']])
    v = View(s, 'above', .5, (138, 176))
    v.solids(d['pod_lid_cover'], w=.32)
    b = d['pod_lid_cover'].BoundingBox()
    f = FINS
    v.wide(b.xmin, b.xmax, 17, '±0.3')
    v.high(b.ymin, b.ymax, 12, '±0.3')
    v.wide(b.xmin, 0, 11)
    v.wide(0, b.xmax, 11)
    y1 = abs(P.SENS['C4']['pos'][1]) + WELL_W['C4'] + WELL_T
    xw = P.SENS['C4']['pos'][0] - WELL_X[0] + WELL_T + .3
    v.wide(b.xmin, f['x0'], 5, to=(BAY - .3, b.ymax))
    v.wide(b.xmin, xw, -5, to=(-BAY + .3, None))
    v.high(-BAY + .3, BAY - .3, -5)
    v.high(0, b.ymax, 5)
    s.leader(v.p((xw + f['x0']) / 2, (y1 + b.ymax) / 2, 0), v.p(xw - 8, b.ymax - 6, 0), f'{num(f["x0"] - xw)} x {num(b.ymax - y1)}', anchor='r')
    items = []
    hs = holes(d['pod_lid_cover'], (0, 0, 1), 8)
    G = [('A', 'lidar posts', POSTS), ('B', 'spacers', W.PILLARS), ('C', 'keys for the lid screws, closed with plugs RK1-134', [p for p in Q.LID_X if W.access(p)])]
    rows, use = [], []
    for k, u, pts in G:
        r = [next(h for h in hs if math.dist(h['c'][:2], p) < .05) for p in pts]
        use.append((k, len(pts), f'Ø{num(2 * r[0]["r"])}', u))
        for i, p in enumerate(pts):
            items.append((*v.p(*p, 0), f'{k}{i + 1}', r[0]['r'] * .5))
            rows.append((f'{k}{i + 1}', num(p[0]), num(p[1])))
    place_labels(s, items, size=2.45, avoid=unary_union([LineString(q['rings'][0]) for q in s.paths if q['tag'] == 'model' and len(q['rings'][0]) < 12]))
    x, y = v.p(0, 0, 0)
    s.line([(x - 4, y), (x + 4, y)], .3, RED, top=True), s.line([(x, y - 4), (x, y + 4)], .3, RED, top=True)
    s.view_label(138, 281, 'Seen from above, front of the car at right')
    s.text(138, 276.5, 'Red cross: kit origin, axis of the lidar', 2.75, 'c')
    w, b = part(s, c, 'right', .5, (138, 84), origin=(-43, 0, 125))
    s.text(138, w.box[3] + 4, 'Seen from the right side, front at right', T_NOTE, 'c')
    w.high(b.zmin, b.zmax, -5)
    w.high(COVER[0], COVER[1], 5, out=1)
    w.wide(d['pod_lid_side_right'].BoundingBox().xmin, d['pod_lid_side_right'].BoundingBox().xmax, -5)
    r, b = part(s, c, 'rear', .5, (138, 42), origin=(0, 18, 125))
    s.text(138, r.box[3] + 4, 'Seen from the rear', T_NOTE, 'c')
    e = d['pod_lid_cover'].BoundingBox()
    r.high(e.zmin, e.zmax, 5)
    r.wide(BAY - 4, -BAY + 4, -5, to=(COVER[0] - 3, COVER[0] - 3))
    s.text(138, r.box[1] - 10, f'Lip in front of the fan shroud, {num(3.5)} below the sheet. Lips beside the rear camera wells, {num(e.zlen - 1)} below the sheet', 2.75, 'c')
    y = part_table(s, d, 276, 284, 132, ['103'])
    y = s.table(276, y - 4, [('Group', 13, 'c'), ('Qty', 10, 'c'), ('Hole', 16), ('For', 93)], use, 2.75)
    n = -(-len(rows) // 3)
    y0 = y - 4
    for i in range(3):
        y = min(y, s.table(276 + i * 45, y0, [('Hole', 12), ('x', 15, 'r'), ('y', 15, 'r')], rows[i * n:(i + 1) * n], 2.75, row_h=4.2, bold_first=True))
    s.notes(276, y - 4, 132, [
        'Sheet 1 mm. Bend radius inside 1 mm. The 3D model shows sharp bends.',
        'Lips and side sheets: bend them from the main sheet where the flat pattern allows it, rivet the others with flat rivets of 2.4 mm. No head may stand into the channel of the fins. The shop makes the flat pattern.',
        f'The sheet closes the channel above the fins: gap to the tips of the fins {num(COVER[0] - FINS["z1"])} mm, set by the spacers RK1-112. Seams wider than 1 mm let air pass beside the fins.',
        'Tolerance of the outline ±0.3, of the holes to each other ±0.2. No tight tolerance is needed: all holes have 0.4 mm or more of play.',
        'The weight of the antennas goes through the spacers, not through the sheet.'], size=2.75)
    return s


def plates(d):
    s = sheet(8, 'Antenna plate, camera shelves, RK-NAV cover', 2, 3, '1:1', 'RK1-106, 131, 132, 108')
    a = d['gnss_plate_a1']
    x0 = P.SENS['A1']['pos'][0]
    v, b = part(s, a, 'above', 1, (84, 212))
    s.view_label(84, 281, 'RK1-106, antenna plate, 1:1', 'front plate, seen from above, front at right. The rear one is turned by 180°')
    v.wide(b.xmin, b.xmax, 5)
    v.high(b.ymin, b.ymax, 11)
    ps = [p for p in W.PILLARS if abs(p[0] - x0) < 60]
    xs, ys = sorted({p[0] for p in ps}), sorted({p[1] for p in ps})
    v.wide(xs[0], xs[1], -5, to=ys[0])
    v.wide(b.xmin, xs[0], -5, to=(None, ys[0]))
    v.high(ys[0], ys[1], 5, to=xs[1])
    s.leader(v.p(xs[0] + 2.3, ys[1] - 2.3, 0), v.p(xs[0] + 14, 24, 0), ['4x Ø3.4, countersunk', '90° to Ø6.6 for M3'], anchor='l')
    s.text(84, v.box[1] - 10.5, f'{num(b.zlen)} mm thick, corners R20. Holes for the antenna: open', 2.8, 'c')
    X = 188
    for w_, name, num_, y in (('A', 'cam_shelf_a', '131', 218), ('B', 'cam_shelf_b', '132', 128)):
        c = d[name]
        q, b = part(s, c, 'above', 1, (X, y))
        s.view_label(X, q.box[3] + 13, f'RK1-{num_}, camera shelf {w_}, 1:1')
        q.wide(b.xmin, b.xmax, 5)
        q.high(b.ymin, b.ymax, 5)
        import inside
        ho = inside.cam_holes(w_)
        items = [(*q.p(*p, 0), f'M{i + 1}', 2.8) for i, p in enumerate(ho)] + [(*q.p(*p, 0), f'S{i + 1}', 1.7) for i, p in enumerate(Q.SHELF_X[w_])]
        place_labels(s, items, size=2.5, avoid=edges(q))
        x3, y3 = q.p(*ho[3], 0)
        e = 1 if x3 < q.p(sum(h[0] for h in ho) / len(ho), 0, 0)[0] else -1      # the flag stands inside the outline
        s.flag_at('T2', (x3 + 12 * e, y3 - 13), (x3 + 1.6 * e, y3 - 1.8))
        rows = [(f'M{i + 1}', num(p[0] - b.xmin), num(p[1] - b.ymin)) for i, p in enumerate(ho)] + [(f'S{i + 1}', num(p[0] - b.xmin), num(p[1] - b.ymin)) for i, p in enumerate(Q.SHELF_X[w_])]
        s.table(X + 47, y + 34, [('Hole', 11), ('x', 13, 'r'), ('y', 13, 'r')], rows, 2.7, row_h=4.2, bold_first=True)
    n = d['rk_nav_cover']
    v, b = part(s, n, 'below', 1, (62, 94))
    s.view_label(62, 140, 'RK1-108, cover of RK-NAV, 1:1', 'seen from below, front at right')
    v.wide(b.xmin, b.xmax, 5)
    v.high(b.ymin, b.ymax, -5)
    v.wide(W.NAV_X[2][0], W.NAV_X[0][0], -5, to=25)
    v.high(-25, 25, 5, to=W.NAV_X[0][0])
    cx, cy = W.NAV_C
    e, b = cut(s, [('n', n)], 'right', 1, (62, 41), (0, cy + 2.5, 0), thin=.2)
    e.high(b.zmin, b.zmax, -5)
    e.high(b.zmax - 1.5, b.zmax, 5, out=1)
    s.flag_at('T1', (e.box[2] + 22, e.box[1] + 2), (e.p(8, 0, 0)[0], e.p(0, 0, P.NAV_TOP + 3.4)[1]))
    s.text(62, e.box[1] - 5, 'Cut through the block for the receiver', 2.75, 'c')
    y = parts_short(s, d, 280, 284, 128, ['106', '131', '132', '108'], 2.55)
    y = tight(s, 280, y - 5, 128, [
        ('Block of the RK-NAV cover to its rim', '3.4 ±0.1', 'Gap pad P13 on the receiver, 1.0 mm pressed from 1.5.'),
        ('Tops of the four spacers of a shelf', ('flat', '0.2', '', 'height 4.0 ±0.1'), 'Pad P9 between shelf and board, 4 mm pressed from 5.')], size=2.65)
    s.notes(280, y - 5, 128, ['x and y of the shelves count from the lower left corner of the view. M: press-in spacer M3 x 4 from above, for the board. S: hole Ø3.4 for the screws into the bosses of the housing.', 'The notch of a shelf leaves room for the solder pins of the camera jacks.',
                              'Cover of RK-NAV: milled, 1.5 mm walls, conductive chromate only, it is part of the screening. Four holes Ø3.4 through the spacers.', 'The antenna plate is the ground plane of its antenna: no paint between plate and antenna. It is fixed with foam tape RK1-147.', IT], size=2.75)
    return s


def carriers(d):
    s = sheet(8, 'Carriers of the radars', 3, 3, '1:1', 'RK1-126, 127')
    up = ((0, 0, 1), (0, 1, 0))                        # seen from above, radar at the bottom
    for q, num_, X, Y, X2, X3, Y3 in (('R0', '126', 100, 214, 196, 318, 176), ('R1', '127', 70, 96, 134, 318, 128)):
        u = P.SENS[q]
        c = d[f'radar_carrier_{q.lower()}'].translate(cq.Vector(*[-t for t in u['pos']])).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -u['rpy'][2])
        v, b = part(s, c, 'front', 1, (X, Y))
        s.view_label(X, v.box[3] + 17, f'RK1-{num_}, {d.name(num_).lower()}, 1:1', 'seen from the radar')
        w_ = b.ylen / 2 - 12
        h = min(u['size'][:2]) / 2
        v.wide(b.ymin, b.ymax, 5)
        v.high(b.zmin, b.zmax, 5)
        v.wide(-w_, w_, 0, to=-6, at=v.p(0, 0, -6)[1])
        v.high(-h + 14, h - 14, 0, to=w_ - 9, at=v.p(0, w_ - 9, 0)[0])
        v.high(b.zmin, -h + 14, -5, to=(None, -w_ + 9))
        e, b = part(s, c, 'right', 1, (X2, Y))
        s.text(X2, e.box[3] + 13, 'Side view', T_NOTE, 'c')
        e.wide(b.xmin, b.xmax, 5)
        e.high(b.zmax - 2, b.zmax, 5, out=1)
        t, b = part(s, c, up, 1, (X3, Y3))
        ys = Q.RAD_X[q]
        t.wide(ys[1], ys[0], 5)
        d0 = u['size'][2]
        t.high(b.xmin, -d0 - 7, -5, to=(None, ys[1]))
        s.text(X3, t.box[3] + 13, f'RK1-{num_} seen from above, radar at the bottom, 2x M4', T_NOTE, 'c')
    y = parts_short(s, d, 284, 284, 124, ['126', '127'], 2.55)
    s.notes(284, y - 5, 124, ['Sheet 2 mm, bend radius inside 2 mm. The 3D model shows a sharp bend. The shop makes the flat pattern.', 'Two press nuts M4 for sheet from 1.4 mm, in the flange, thread from above. The screws come through the roof of the pocket.',
                              'Holes for the radar: open. Its hole pattern is not at hand. Do not cut the sheet before it is added.', 'Bend 90° ±0.5°: the calibration takes the rest. The radar must keep 1 mm to its pocket on all sides.', IT], size=2.8)
    return s


def kit(d):
    """Setting gauge and carrying grip. They belong to the kit and do not stay on the car."""
    s = sheet(7, 'Setting gauge and carrying grip', 8, 8, '1:2', 'RK1-224, 226, 227, 337, 338')
    k = d.kit
    g = k['gauge'].shape
    turnd = ((0, 0, 1), (0, -1, 0))                    # seen from above, front of the car up
    v, b = part(s, g, turnd, .5, (92, 236))
    s.view_label(92, 281, 'RK1-224, setting gauge, 1:2', 'seen from above, front of the car up')
    v.wide(95.1, -95.1, 11.5, '-0.1')
    v.wide(68.9, -68.9, 5, '+0.1')
    v.wide(b.ymax, b.ymin, -5, '-0.1')
    v.high(b.xmin, b.xmax, 5, '±0.1')
    v.high(b.xmin, 181, -5)
    s.text(92, v.box[1] - 13, f'{num(b.zlen)} mm thick. Three holes Ø24 save weight, their place is free', 2.75, 'c')
    p = k['grip_0'].shape
    q, b = part(s, p, 'left', .5, (92, 142))
    s.view_label(92, 192, 'RK1-226, plate of the carrying grip, 1:2', 'seen from outside, front at left')
    x, z = Q.LIFT_X[0]
    q.wide(x, -x, -5, to=z)
    q.wide(b.xmax, b.xmin, -11)
    q.wide(66, -66, 5, to=176)
    q.high(z, 176, 5, to=(-x, -66))
    q.high(b.zmin, b.zmax, 11.5)
    q.high(z, 111, -5, to=(x, 60))
    s.leader(q.p(-66 - 4.6, 0, 176 + 4.6), (q.box[2] - 18, q.box[3] + 7), '2x Ø13 for a shackle', anchor='l')
    s.leader(q.p(-x - 3.2, 0, z - 3.2), (q.box[2] + 8, q.box[1] - 6), '2x Ø9', anchor='l')
    s.leader(q.p(60 - 2.4, 0, 111 + 2.4), (q.p(34, 0, 0)[0], q.p(0, 0, 150)[1]), ['2x Ø6.6 for the', 'handle, countersunk', 'from the pod side'], anchor='l')
    w = View(s, 'front', .5, (222, 142), (0, B, (b.zmin + b.zmax) / 2))
    near = shape_of(cq.Workplane(obj=d['pod_body']).intersect(cq.Workplane().box(300, 60, 60).translate((0, B - 20, 80))))
    w.section([('pod_body', near), ('grip_0', p), ('grip_pad_0', k['grip_pad_0'].shape), ('grip_screws', shape_of(cq.Workplane(obj=k['grip_screws'].shape).intersect(cq.Workplane().box(400, 100, 60).translate((0, B, 80)))))], (Q.LIFT_X[0][0], 0, 0), style=lambda n: dict(solid=True) if 'pad' in n else dict(angle=-45, spacing=1.2) if n == 'pod_body' else dict(angle=45, spacing=1.6), w_behind=.2)
    w.solids(k['grip_handle_0'].shape, w=.25)
    s.view_label(222, 192, 'Grip on the left wall, 1:2', f'cut at x = {num(Q.LIFT_X[0][0])}, seen from the front')
    y = parts_short(s, d, 284, 284, 124, ['224', '226', '227', '337', '338'], 2.55)
    s.notes(284, y - 5, 124, [
        'Gauge: lay it in both front hooks from above, push it against their stops, then tighten the four clamps on the crossbars. It sets the distance of the rails and brings both hooks to the same x. Take it out.',
        'Two grips, left and right, only while the pod is carried. In use the plug screws RK1-337 close the four threads M8, 5 Nm (chosen, not calculated), so nothing stands out of the 420 x 400 mm outline.',
        'Two persons carry the pod by the handles. On the roof a third person or a hoist helps until a trial has shown that two are enough.',
        f'Hoist: four shackles in the holes at x ±66, y ±{num(HO.GRIP_Y + 2.5)}, z 176, long slings or a spreader that keep off the dome.',
        'Screws of the plate: M8 x 20, 10 Nm, 12 mm of thread or more. Do not use longer ones: the thread is blind and must stay closed.',
        'Load of the grips: see strength.md. Calculated, not tested.'], size=2.8)
    return s


def sheets(d):
    return {'07-1': lambda: assembly(d), '07-2': lambda: function(d), '07-3': lambda: rail(d), '07-4': lambda: hook_stop(d), '07-5': lambda: lever_base(d), '07-6': lambda: lever(d), '07-7': lambda: tie(d), '07-8': lambda: kit(d),
            '08-1': lambda: cover(d), '08-2': lambda: plates(d), '08-3': lambda: carriers(d)}
