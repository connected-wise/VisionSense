"""Wet fin duct: fans, inlet plenum, duct lid, rear outlet duct."""
import cadquery as cq
import numpy as np

import params as P
import skin_surface as K
from util import add, bx, comp, cyl, fuse, mx, poly_xz, rbx, wp

X_FAN0, X_FAN1 = P.FAN_X - P.FAN_T / 2, P.FAN_X + P.FAN_T / 2
TOP = 137.0                       # inside top of the duct over the fins
HW = P.DUCT_W / 2                 # inside half width at the fins
PW = P.FAN_Y + P.FAN / 2 + .5     # inside half width at the fans
REAR_LOUVRE = (-425.0, -285.0, 96.0)   # x0, x1, half width of the deck outlet


def fan():
    s = rbx(X_FAN0, X_FAN1, -40, 40, P.FAN_Z - 40, P.FAN_Z + 40, 4, 'X')
    s = s.cut(cyl((X_FAN0 - 1, 0, P.FAN_Z), (1, 0, 0), 38.2, P.FAN_T + 2))
    for sy in (1, -1):
        for sz in (1, -1):
            s = s.cut(cyl((X_FAN0 - 1, sy * 35.75, P.FAN_Z + sz * 35.75), (1, 0, 0), 2.2, P.FAN_T + 2))
    hub = cyl((X_FAN0 + 1, 0, P.FAN_Z), (1, 0, 0), 17, P.FAN_T - 3)
    bl = []
    for k in range(7):
        b = bx(-9.5, 9.5, 16, 37.0, -.8, .8).rotate((0, 0, 0), (0, 1, 0), 38).translate((P.FAN_X, 0, 0)).rotate((0, 0, 0), (1, 0, 0), k * 360 / 7)
        bl.append(b.translate((0, 0, P.FAN_Z)))
    st = [bx(X_FAN0 + .2, X_FAN0 + 2.2, -1.5, 1.5, 0, 39).rotate((0, 0, 0), (1, 0, 0), a).translate((0, 0, P.FAN_Z)) for a in (45, 135, 225, 315)]
    return s, fuse([hub] + bl), st


def fan_guard():
    """Finger guard on the inlet side, rings and spokes."""
    x = X_FAN1 + .2
    r = [cyl((x, 0, P.FAN_Z), (1, 0, 0), q + 1, 2).cut(cyl((x - 1, 0, P.FAN_Z), (1, 0, 0), q - 1, 4)) for q in (12, 20, 28, 37)]
    sp = [bx(x, x + 2, -1.2, 1.2, 11, 52).rotate((0, 0, 0), (1, 0, 0), a).translate((0, 0, P.FAN_Z)) for a in (45, 135, 225, 315)]
    tips = [cyl((x, sy * 35.75, P.FAN_Z + sz * 35.75), (1, 0, 0), 4.5, 2).cut(cyl((x - 1, sy * 35.75, P.FAN_Z + sz * 35.75), (1, 0, 0), 2.2, 4)) for sy in (1, -1) for sz in (1, -1)]
    return fuse(r + sp + tips)


def _loft(secs):
    w = cq.Workplane('YZ').workplane(offset=secs[0][0])
    x = secs[0][0]
    for i, (xx, hw, z0, z1) in enumerate(secs):
        if i:
            w = w.workplane(offset=xx - x); x = xx
        w = w.center(0, 0).moveTo(-hw, z0).lineTo(hw, z0).lineTo(hw, z1).lineTo(-hw, z1).close()
    return w.loft(ruled=True)


def inlet_plenum():
    """Printed transition from the two fans to the fin channel."""
    t = 2.5
    xs = [X_FAN0 - 4, 168.0, P.FIN_X1 + 1.0]
    lo, hi = P.FAN_Z - 40.5, P.FAN_Z + 40.5
    zf = P.BOX_Z1 + .2
    top = TOP
    outer = _loft([(xs[0], PW + t, lo - t, hi + t - 1.0), (xs[1], HW - 6 + t, zf, top + t - 1.0), (xs[2], HW + t, zf, top + t - 1.0)])
    inner = _loft([(xs[0] + .01, PW, lo, hi - 1.0), (xs[1], HW - 6, zf + t, top - 1.0), (xs[2] - .01, HW, zf + t, top - 1.0)])
    s = outer.cut(inner)
    fl = bx(X_FAN0 - 4, X_FAN0, -PW - t - 3, PW + t + 3, lo - t, hi + t)
    for sy in (1, -1):
        fl = fl.cut(cyl((X_FAN0 - 6, sy * P.FAN_Y, P.FAN_Z), (1, 0, 0), 38.5, 10))
        for dy in (-35.75, 35.75):
            for sz in (1, -1):
                fl = fl.cut(cyl((X_FAN0 - 6, sy * P.FAN_Y + dy, P.FAN_Z + sz * 35.75), (1, 0, 0), 2.3, 10))
    s = s.union(fl)
    s = s.union(bx(P.FIN_X1 + 14, P.FIN_X1 + 28, -HW - 12, -HW + 1, zf, zf + 3)).union(bx(P.FIN_X1 + 14, P.FIN_X1 + 28, HW - 1, HW + 12, zf, zf + 3))
    for sy in (1, -1):                                    # legs to the front cross member
        leg = bx(P.CM_FRONT_X + 4, P.CM_FRONT_X + 18, sy * 50 - 9, sy * 50 + 9, P.LONG_Z1 + .2, 92)
        s = s.union(leg.cut(outer))
        s = s.cut(cyl((P.FIN_X1 + 21, sy * (HW + 7), zf - 1), (0, 0, 1), 2.3, 6))
    return s


def duct_lid():
    """Folded 1.5 mm cover over the fins with feet on the box lid."""
    t = P.DUCT_T
    x0, x1 = P.FIN_X0 - 1, P.FIN_X1 + .5
    z = P.BOX_Z1 + .05
    o = bx(x0, x1, -HW - t, HW + t, z, TOP + t).cut(bx(x0 - 1, x1 + 1, -HW, HW, z - 1, TOP))
    for sy in (1, -1):
        f = bx(x0, x1, sy * HW, sy * (HW + 13), z, z + t)
        for x in (x0 + 15, (x0 + x1) / 2, x1 - 15):
            f = f.cut(cyl((x, sy * (HW + 7.5), z - 1), (0, 0, 1), 2.3, 5))
        o = o.union(f)
    return o


def skin_inner_z(x, d=P.SKIN_T):
    return float(np.nanmin(K.height([x, x], [0.0, HW], d)))


def outlet_duct():
    """Printed duct from the fins to the deck louvres. Floor falls to two drain holes, then rises to the skin."""
    t = 2.5
    xa, xb, xc = P.FIN_X0 - 2.0, REAR_LOUVRE[1] + 12, REAR_LOUVRE[0] - 12
    zf, zt = P.BOX_Z1 + .2, TOP + t - 1
    xm = P.BOX_X0 - P.FLANGE_W - 2
    top = [(x, skin_inner_z(x) - 9.5) for x in np.linspace(xb, xc, 6)]
    outer = [(xa, zf), (xm, zf), (xm, zf - 3.0), (-235, zf - 3.0), (xc, top[-1][1] - 9), (xc, top[-1][1])] + top[::-1][1:] + [(xb, zt), (xa, zt)]
    inner = [(xa + 1, zf + t), (xm - t, zf + t), (xm - t, zf - .5), (-235, zf - .5), (xc + t, top[-1][1] - 6.0), (xc + t, top[-1][1] + 5)] + \
            [(x, z + 5) for x, z in top[::-1][1:]] + [(xb - t, zt + 40), (xb - t, zt - t), (xa + 1, zt - t)]
    s = poly_xz(outer, -HW - t, HW + t).cut(poly_xz(inner, -HW, HW))
    # flange with a foam strip under the skin
    for sy in (1, -1):
        s = s.cut(cyl((xm - 12, sy * 80, zf - 10), (0, 0, 1), 4, 20))
        s = s.union(cyl((xm - 12, sy * 80, zf - 13), (0, 0, 1), 6, 11).cut(cyl((xm - 12, sy * 80, zf - 14), (0, 0, 1), 4, 20)))
        tab = bx(xa - 22, xa - 8, sy * (HW + t - .5), sy * (HW + 14), zf, zf + 3).cut(cyl((xa - 15, sy * (HW + 8.5), zf - 1), (0, 0, 1), 2.3, 6))
        s = s.union(tab)
    return s


def outlet_foam():
    xb, xc = REAR_LOUVRE[1] + 12, REAR_LOUVRE[0] - 12
    top = [(x, skin_inner_z(x) - 9.4) for x in np.linspace(xb, xc, 6)]
    pts = top + [(x, z + 2.6) for x, z in top[::-1]]
    o = poly_xz(pts, -HW - 2.5, HW + 2.5).cut(bx(xc + 2.5, xb - 2.5, -HW, HW, 60, 200))
    return o


def build():
    f, rot, st = fan()
    for sy, n in ((1, 'left'), (-1, 'right')):
        add(f'fan_{n}', 'box', comp([f.translate((0, sy * P.FAN_Y, 0))] + [q.translate((0, sy * P.FAN_Y, 0)) for q in st]), 'black', mass=.110)
        add(f'fan_{n}_rotor', 'box', rot.translate((0, sy * P.FAN_Y, 0)), 'grey', mass=.040)
        add(f'fan_{n}_guard', 'box', fan_guard().translate((0, sy * P.FAN_Y, 0)), 'steel', mass=.020)
    add('duct_inlet_plenum', 'box', inlet_plenum(), 'black', 'pa12', 'printed', 'RK1-M-211')
    add('duct_lid', 'box', duct_lid(), 'alu', '5052', 'sheet', 'RK1-M-212')
    add('duct_outlet', 'box', outlet_duct(), 'black', 'pa12', 'printed', 'RK1-M-213')
    add('duct_outlet_seal', 'box', outlet_foam(), 'rubber', mass=.010, made='cut', pid='RK1-M-214')
