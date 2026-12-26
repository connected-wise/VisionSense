"""Load carrying frame: longerons, cross members, joint plates, nose and tail beams, feet, tether lugs."""
import math

import cadquery as cq

import params as P
from util import add, bx, cyl, cap_screw, comp, fuse, hexa, mx, my, poly, poly_xz, put, rbx, slot_y

T, W = P.TUBE, P.TWALL
Z0, Z1 = P.LONG_Z0, P.LONG_Z1
ZC = (Z0 + Z1) / 2
FOOT_HOLES = [250 + P.FOOT_PITCH * k for k in range(8)]     # x of the foot bolt holes, mirrored to the rear
JOINT_X = 30.0                                              # joint plate bolts either side of the cross member
BEAM_BOLTS = (432.0, 466.0)


def tube_x(x0, x1, yc, z0):
    o = bx(x0, x1, yc - T / 2, yc + T / 2, z0, z0 + T).edges('|X').fillet(3.0)
    return o.cut(bx(x0 - 1, x1 + 1, yc - T / 2 + W, yc + T / 2 - W, z0 + W, z0 + T - W))


def tube_y(y0, y1, xc, z0):
    o = bx(xc - T / 2, xc + T / 2, y0, y1, z0, z0 + T).edges('|Y').fillet(3.0)
    return o.cut(bx(xc - T / 2 + W, xc + T / 2 - W, y0 - 1, y1 + 1, z0 + W, z0 + T - W))


OUTRIG_X = {'C2': (102.0, 138.0), 'A0': (-122.0, -78.0), 'C4': (-377.0, -341.0)}


def longeron():
    """Left longeron in kit coordinates. The right one is the same part turned about the x axis of the car."""
    y = P.LONG_Y
    s = tube_x(-P.LONG_L / 2, P.LONG_L / 2, y, Z0)
    for x in FOOT_HOLES:
        for sx in (1, -1):
            s = s.cut(cyl((sx * x, y - 25, ZC), (0, 1, 0), 4.25, 50))
    for xc in (P.CM_FRONT_X, P.CM_REAR_X):
        for dx in (-JOINT_X, 0, JOINT_X):
            s = s.cut(cyl((xc + dx, y, Z0 - 1), (0, 0, 1), 3.3, T + 2))
    for x in BEAM_BOLTS:
        for sx in (1, -1):
            s = s.cut(cyl((sx * x, y, Z1 - 5), (0, 0, 1), 4.55, 8))     # M6 rivet nuts, top wall only
    for pair in OUTRIG_X.values():
        for x in pair:
            s = s.cut(cyl((x, y, Z1 - 5), (0, 0, 1), 3.55, 8))          # M5 rivet nuts
    for dx in (-14, 14):
        s = s.cut(cyl((-120 + dx, y - 25, ZC), (0, 1, 0), 4.25, 50))    # tether lug
    return s


def cross_member(xc):
    y = P.LONG_Y - T / 2
    s = tube_y(-y, y, xc, Z0)
    for sy in (1, -1):
        for yy in (y - 16, y - 44):
            s = s.cut(cyl((xc, sy * yy, Z0 - 1), (0, 0, 1), 3.3, T + 2))
        s = s.cut(cyl((xc, sy * 130, Z0 - 1), (0, 0, 1), 4.25, T + 2))   # compute box bracket
    return s


def joint_plate(xc):
    """T shaped plate, 4 mm, over and under each joint."""
    y = P.LONG_Y
    pts = [(xc - 44, y + 18), (xc + 44, y + 18), (xc + 44, y - 18), (xc + 18, y - 44), (xc + 18, y - T / 2 - 58),
           (xc - 18, y - T / 2 - 58), (xc - 18, y - 44), (xc - 44, y - 18)]
    s = poly(pts, 0, 4).edges('|Z').fillet(5)
    for p in [(xc + d, y) for d in (-JOINT_X, 0, JOINT_X)] + [(xc, y - T / 2 - 16), (xc, y - T / 2 - 44)]:
        s = s.cut(cyl((*p, -1), (0, 0, 1), 3.3, 6))
    return s


WEB_X = 477.0                      # front face of the nose beam web
BEAM_T = 2.5
BEAM_TOP = 101.0


def end_beam():
    """Folded nose beam, 2.5 mm 5052: flange on the longerons, web up, short return. The tail beam is the same part turned round."""
    t, L = BEAM_T, 318.0
    s = fuse([bx(420, WEB_X, -L, L, Z1, Z1 + t), bx(WEB_X - t, WEB_X, -L, L, Z1, BEAM_TOP),
              bx(452, WEB_X, -165, 165, BEAM_TOP - t, BEAM_TOP)])
    s = s.cut(poly([(400, -262), (400, 262), (443, 236), (443, -236)], Z1 - 1, Z1 + t + 1))      # weight cut in the lower flange
    for sy in (1, -1):
        for x in BEAM_BOLTS:
            s = s.cut(cyl((x, sy * P.LONG_Y, Z1 - 1), (0, 0, 1), 3.3, 6))
        for z in (64, 92):
            s = s.cut(cyl((WEB_X - 5, sy * 60, z), (1, 0, 0), 2.75, 10))                          # radar bracket M5
        s = s.cut(bx(WEB_X - 6, WEB_X + 1, sy * 178, sy * 262, 66, 90).edges('|X').fillet(6))     # air and weight
        s = s.cut(cyl((WEB_X - 5, sy * 160, 68), (1, 0, 0), 2.75, 10))                            # skin tab
    for yc in (-120, 0, 120):                                                                     # C1, C6, C0 and their coax
        s = s.cut(cyl((WEB_X - 5, yc, 84), (1, 0, 0), 14, 10))
        for dy in (-25.5, 25.5):
            s = s.cut(cyl((WEB_X - 5, yc + dy, 84), (1, 0, 0), 2.2, 10))
    return s


# --------------------------------------------------------------------------- foot
FOOT_IN = 12.0                     # first usable bolt position inboard of the T-bolt line


def foot():
    """Front left foot, T-bolt line at x = 0, longeron axis at y = 0, crossbar plane z = 0. Slots point to the rear."""
    a, b = FOOT_IN, FOOT_IN + 2 * P.FOOT_PITCH
    base = rbx(-36, 36, -57, 57, 2, Z0, 8)
    tail = bx(-82, 0, -27, 27, 4, Z0)
    ch = [bx(-82, 24, sy * 20.4, sy * 27, Z0 - .01, 46).edges('|Y and >Z').fillet(10) for sy in (1, -1)]
    s = fuse([base, tail] + ch)
    for sy in (1, -1):
        s = s.cut(cyl((0, sy * 42, 0), (0, 0, 1), 4.5, 20))
        s = s.cut(cyl((0, sy * 42, Z0 - 1.5), (0, 0, 1), 9.0, 5))                     # seat for the washer
        s = s.cut(slot_y(-b, -a, ZC, 8.6, sy * 19, sy * 30) if sy > 0 else slot_y(-b, -a, ZC, 8.6, -30, -19))
        for x0, x1 in ((-31, -8), (8, 31)):
            s = s.cut(bx(x0, x1, sy * 31, sy * 52, 1, 8).edges('|Z').fillet(4))       # pockets from below
    s = s.cut(bx(-76, -8, -17, 17, 1, 8).edges('|Z').fillet(5)).cut(bx(8, 31, -17, 17, 1, 8).edges('|Z').fillet(5))
    return s


def foot_pad():
    s = rbx(-36, 36, -57, 57, 0, 2, 8)
    for sy in (1, -1):
        s = s.cut(cyl((0, sy * 42, -1), (0, 0, 1), 4.5, 5))
    return s


def t_bolt():
    return comp([bx(-9.5, 9.5, -14, 14, -11.5, -6.5).union(cyl((0, 0, -7), (0, 0, 1), 4, 33)),
                 cyl((0, 0, Z0 - 1.5), (0, 0, 1), 8.5, 1.6).cut(cyl((0, 0, 0), (0, 0, 1), 4.05, 20)),
                 hexa((0, 0, Z0 + .1), (0, 0, 1), 13, 8).cut(cyl((0, 0, 0), (0, 0, 1), 4.05, 30))])


def cross_bolt():
    """M8 x 65 through both cheeks and the longeron with an inner sleeve."""
    return comp([cyl((0, -27, 0), (0, 1, 0), 3.95, 62), hexa((0, -27, 0), (0, -1, 0), 13, 5.3), hexa((0, 27, 0), (0, 1, 0), 13, 8).cut(
        cyl((0, 20, 0), (0, 1, 0), 4, 40)), cyl((0, -16.9, 0), (0, 1, 0), 6, 33.8).cut(cyl((0, -20, 0), (0, 1, 0), 4.1, 40))])


def ubolt_plate():
    """Accessory for square and round bars: the foot bolts to the plate, four U-bolts hold the bar."""
    s = rbx(-62, 62, -70, 70, -8, 0, 10)
    for sy in (1, -1):
        s = s.cut(cyl((0, sy * 42, -9), (0, 0, 1), 4.5, 10)).cut(cyl((0, sy * 42, -9), (0, 0, 1), 8.6, 6.2))
        for sx in (1, -1):
            c = bx(sx * 17, sx * 27, sy * 14 - 4.5, sy * 14 + 4.5, -9, 1)
            for x in (17, 27):
                c = c.union(cyl((sx * x, sy * 14, -9), (0, 0, 1), 4.5, 10))
            s = s.cut(c)
            c = bx(sx * 17, sx * 27, sy * 62 - 4.5, sy * 62 + 4.5, -9, 1)
            for x in (17, 27):
                c = c.union(cyl((sx * x, sy * 62, -9), (0, 0, 1), 4.5, 10))
            s = s.cut(c)
        s = s.cut(bx(-48, -34, sy * 6, sy * 58, -9, 1).edges('|Z').fillet(5)).cut(bx(34, 48, sy * 6, sy * 58, -9, 1).edges('|Z').fillet(5))
    return s


def tether_lug():
    """4 mm stainless lug on the outside of the longeron, hole for a 4 mm wire rope with shackle."""
    y = P.LONG_Y + T / 2
    s = bx(-142, -98, y, y + 4, Z0 + 4, Z1 - 4).edges('|Y').fillet(4)
    s = s.union(bx(-134, -106, y, y + 34, Z0 + 4, Z0 + 8).edges('|Z and >Y').fillet(10))
    for dx in (-14, 14):
        s = s.cut(cyl((-120 + dx, y - 1, ZC), (0, 1, 0), 4.25, 10))
    return s.cut(cyl((-120, y + 21, Z0), (0, 0, 1), 6.5, 12))


def foot_bolt_pair(T_pos):
    """Longeron hole pair used for a T-bolt line at x = T_pos: both holes must fall into the cheek slot."""
    lo, hi = T_pos - FOOT_IN - 2 * P.FOOT_PITCH, T_pos - FOOT_IN
    ok = [h for h in FOOT_HOLES if lo - .3 <= h <= hi + .3]
    return ok[-2:] if len(ok) >= 2 else None


def crossbar():
    """Generic aero bar with T slot, 80 x 30 mm, top at z = 0, axis along y."""
    w, h, L = P.BAR_W, P.BAR_H, P.BAR_L / 2
    o = (cq.Workplane('XZ').moveTo(-w / 2, -h * .52).spline([(-w * .30, -2.6), (-w * .10, 0)], includeCurrent=True).lineTo(w * .10, 0)
         .spline([(w * .33, -4.2), (w / 2, -h * .60)], includeCurrent=True).spline([(w * .25, -h * .95), (0, -h), (-w * .32, -h * .93), (-w / 2, -h * .52)],
                                                                                   includeCurrent=True).close().extrude(L, both=True))
    o = o.cut(bx(-5.5, 5.5, -L - 1, L + 1, -6, 1)).cut(bx(-10.5, 10.5, -L - 1, L + 1, -13, -5.8))
    for x0, x1 in ((-30, -15), (15, 29)):
        o = o.cut(bx(x0, x1, -L - 1, L + 1, -h + 6, -9.5).edges('|Y').fillet(3))
    return o.cut(bx(-11, 11, -L - 1, L + 1, -h + 4, -16).edges('|Y').fillet(3))


def bar_tower():
    """Generic roof foot of the crossbar, for the picture only."""
    s = cq.Workplane('XY').workplane(offset=-85).rect(96, 60).workplane(offset=60).rect(74, 74).loft()
    return s


def build():
    y = P.LONG_Y
    left = longeron()
    add('longeron_left', 'frame', left, 'alu', '6061', 'cut', 'RK1-M-101')
    add('longeron_right', 'frame', my(left), 'alu', '6061', 'cut', 'RK1-M-101')
    add('cross_member_front', 'frame', cross_member(P.CM_FRONT_X), 'alu', '6061', 'cut', 'RK1-M-102')
    add('cross_member_rear', 'frame', cross_member(P.CM_REAR_X), 'alu', '6061', 'cut', 'RK1-M-102')
    n = 0
    screws = []
    for xc in (P.CM_FRONT_X, P.CM_REAR_X):
        jp = joint_plate(xc)
        for sy in (1, -1):
            j = jp if sy > 0 else cq.Workplane(obj=my(jp))
            for z in (Z1, Z0 - 4):
                n += 1
                add(f'joint_plate_{n}', 'frame', j.translate((0, 0, z)), 'alu', '6061', 'cut', 'RK1-M-103')
            for p in [(xc + d, y) for d in (-JOINT_X, 0, JOINT_X)] + [(xc, y - T / 2 - 16), (xc, y - T / 2 - 44)]:
                screws.append(cap_screw((p[0], sy * p[1], Z1 + 4), (0, 0, 1), 6))
    add('frame_screws', 'frame', comp(screws), 'steel', 'stainless', mass=.0, fastener=True)
    b = end_beam()
    add('nose_beam', 'frame', b, 'alu_dark', '5052', 'sheet', 'RK1-M-104')
    add('tail_beam', 'frame', mx(b), 'alu_dark', '5052', 'sheet', 'RK1-M-104')
    f, fp, tb, cb = foot(), foot_pad(), t_bolt(), cross_bolt()
    for sx, nx in ((1, 'front'), (-1, 'rear')):
        for sy, ny in ((1, 'left'), (-1, 'right')):
            X = P.SPREAD / 2
            g = lambda s: put(s if sx > 0 else mx(s), (sx * X, sy * y, 0))
            add(f'foot_{nx}_{ny}', 'frame', g(f), 'alu_dark', '6061', 'machined', 'RK1-M-105')
            add(f'foot_pad_{nx}_{ny}', 'frame', g(fp), 'rubber', 'epdm', 'cut', 'RK1-M-106')
            add(f't_bolts_{nx}_{ny}', 'frame', comp([put(tb, (sx * X, sy * y + d, 0)) for d in (42, -42)]), 'steel', 'stainless', mass=.080, fastener=True)
            pair = foot_bolt_pair(X)
            add(f'foot_bolts_{nx}_{ny}', 'frame', comp([put(cb, (sx * h, sy * y, ZC)) for h in pair]), 'steel', 'stainless', mass=.090, fastener=True)
    lug = tether_lug()
    add('tether_lug_left', 'frame', lug, 'steel', 'stainless', 'sheet', 'RK1-M-107')
    add('tether_lug_right', 'frame', my(lug), 'steel', 'stainless', 'sheet', 'RK1-M-107')
    bar, tw = crossbar(), bar_tower()
    for sx, nx in ((1, 'front'), (-1, 'rear')):
        add(f'crossbar_{nx}', 'crossbars', put(bar if sx > 0 else mx(bar), (sx * P.SPREAD / 2, 0, 0)), 'black', mass=0.0)
        L = P.BAR_L / 2
        add(f'crossbar_{nx}_caps', 'crossbars', comp([rbx(sx * P.SPREAD / 2 - 41, sx * P.SPREAD / 2 + 41, s * L, s * (L + 6), -31, .5, 3, 'Y') for s in (1, -1)]), 'rubber', mass=0.0)
        add(f'crossbar_{nx}_towers', 'crossbars', comp([put(tw, (sx * P.SPREAD / 2, s * 545, -.0)) for s in (1, -1)]), 'black', mass=0.0)


ACCESSORIES = {'RK1-M-108_ubolt_adapter_plate': ubolt_plate}
