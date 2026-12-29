"""Cabin unit: two part housing for RK-CAB with stop switch, marker button, status lights and the M12 control connector.

Own frame: x along the 100 mm board side, y along the 70 mm side (top view, y up), z up. Not part of the roof assembly.
"""
import cadquery as cq

import params as P
from boards import BD, generic
from util import Part, bx, cap_screw, comp, cyl, fuse, hexa, rbx, wp

W, D = P.SPEC['boards']['RK-CAB']['size']
WALL = 2.5
CX, CY = 6.0, 26.0                # board corner offset from the inside of the housing: right side, connector side
IN = (W + 12.0, D + 34.0)         # inside length and depth
HB, HL = 20.0, 22.0               # height of base and lid
BZ = WALL + 5.0                   # underside of the board


def b2c(xb, yb):
    """Board coordinates (x right, y down) to the housing frame. The connector edge (y = 0) looks to the rear wall."""
    return WALL + CX + xb, WALL + 8.0 + (D - yb)


def shell(z0, z1, open_top):
    X, Y = IN[0] + 2 * WALL, IN[1] + 2 * WALL
    s = rbx(0, X, 0, Y, z0, z1, 9)
    if open_top:
        s = s.faces('<Z').edges().chamfer(1.2)
        s = s.cut(rbx(WALL, X - WALL, WALL, Y - WALL, z0 + WALL, z1 + 1, 6.5))
    else:
        s = s.faces('>Z').edges().fillet(2.5)
        s = s.cut(rbx(WALL, X - WALL, WALL, Y - WALL, z0 - 1, z1 - WALL, 6.5))
    return s


def holes():
    d = BD.get('RK-CAB')
    h = [q for q in (d['holes'] if d else []) if q[3].startswith('H')]
    return [(q[0], q[1]) for q in h] or [(4, 4), (96, 4), (4, 66), (96, 66)]


REAR = [(24, 'M12'), (52, 'CAN'), (78, 'IGN')]


def base():
    X, Y = IN[0] + 2 * WALL, IN[1] + 2 * WALL
    s = shell(0, HB, True)
    for h in holes():
        x, y = b2c(*h)
        s = s.union(cyl((x, y, WALL - .5), (0, 0, 1), 4.0, 5.5)).cut(cyl((x, y, WALL + .5), (0, 0, 1), 1.25, 10))
    for x in (7.5, X - 7.5):
        for y in (7.5, Y - 7.5):
            s = s.union(cyl((x, y, WALL - .5), (0, 0, 1), 4.2, HB - WALL + .5).intersect(rbx(0, X, 0, Y, 0, HB, 9))).cut(cyl((x, y, HB - 11), (0, 0, 1), 2.1, 12))
    for sx in (-1, 1):                                                                  # mounting ears
        x0, x1 = (-13, 6) if sx < 0 else (X - 6, X + 13)
        e = bx(x0, x1, Y / 2 - 12, Y / 2 + 12, 0, 4).edges('|Z').edges('<X' if sx < 0 else '>X').fillet(6)
        e = e.cut(rbx(WALL, X - WALL, WALL, Y - WALL, -1, 30, 6.5)).cut(cyl((-7 if sx < 0 else X + 7, Y / 2, -1), (0, 0, 1), 2.7, 8))
        s = s.union(e)
    x, y = b2c(0, 50.6)
    s = s.cut(bx(-1, WALL + 1, y - 5.6, y + 5.6, BZ + 1.6 - .8, BZ + 1.6 + 4.6).edges('|X').fillet(1.5))   # USB-C
    s = s.cut(bx(-1, WALL - 1.2, y - 8, y + 8, BZ - 1.5, BZ + 8.8).edges('|X').fillet(2))
    return s


def lid():
    X, Y = IN[0] + 2 * WALL, IN[1] + 2 * WALL
    s = shell(HB, HB + HL, False)
    z1 = HB + HL
    for x in (7.5, X - 7.5):
        for y in (7.5, Y - 7.5):
            s = s.union(cyl((x, y, HB), (0, 0, 1), 4.2, HL - 1).intersect(rbx(0, X, 0, Y, HB, z1 - .5, 9)))
            s = s.cut(cyl((x, y, HB - 1), (0, 0, 1), 1.7, HL + 3)).cut(cyl((x, y, z1 - 3.2), (0, 0, 1), 3.1, 5))
    # tongue into the base
    t = rbx(WALL + .2, X - WALL - .2, WALL + .2, Y - WALL - .2, HB - 2, HB + .5, 6.3).union(rbx(WALL - .5, X - WALL + .5, WALL - .5, Y - WALL + .5, HB, HB + 2, 7)).cut(rbx(WALL + 1.6, X - WALL - 1.6, WALL + 1.6, Y - WALL - 1.6, HB - 3, HB + 3, 5))
    for x in (7.5, X - 7.5):
        for y in (7.5, Y - 7.5):
            t = t.cut(cyl((x, y, HB - 3), (0, 0, 1), 4.6, 6))
    s = s.union(t)
    s = s.cut(cyl((STOP[0], STOP[1], z1 - 5), (0, 0, 1), 8.2, 8)).cut(cyl((MARK[0], MARK[1], z1 - 5), (0, 0, 1), 6.2, 8)).cut(cyl((KEY[0], KEY[1], z1 - 5), (0, 0, 1), 6.2, 8))
    for i in range(4):
        s = s.cut(cyl((LEDS[0] + i * 9.0, LEDS[1], z1 - 5), (0, 0, 1), 1.55, 8))
    s = s.cut(rbx(LEDS[0] - 6, LEDS[0] + 33, LEDS[1] - 11, LEDS[1] + 5, z1 - .4, z1 + 1, 2))
    # rear wall connectors, split line stays below them
    for x, k in REAR:
        s = s.cut(cyl((x, Y + 1, HB + 10), (0, -1, 0), {'M12': 8.1, 'CAN': 6.1, 'IGN': 6.1}[k], 6))
    return s


_X = IN[0] + 2 * WALL
STOP = (86.0, 48.0)
KEY = (36.0, 66.0)
MARK = (36.0, 30.0)
LEDS = (24.0, 90.0)


def parts():
    z1 = HB + HL
    Y = IN[1] + 2 * WALL
    out = [Part('cabin_base', 'cabin', base().val(), 'grey', 'pa12', 'printed', 'RK1-M-501'), Part('cabin_lid', 'cabin', lid().val(), 'grey', 'pa12', 'printed', 'RK1-M-502')]
    a = lambda n, s, c, m=0.0: out.append(Part(n, 'cabin', s.val() if len(s.vals()) == 1 else comp(s.vals()), c, mass=m))
    # stop switch: 40 mm mushroom head on a 16 mm body
    head = cyl((*STOP, z1 + 11), (0, 0, 1), 20, 13).faces('>Z').edges().fillet(4.5).faces('<Z').edges().chamfer(2)
    a('stop_switch_head', head, 'red', .030)
    a('stop_switch_body', fuse([cyl((*STOP, z1), (0, 0, 1), 12, 4), cyl((*STOP, z1 + 3), (0, 0, 1), 8, 9), cyl((*STOP, z1 - 21), (0, 0, 1), 7.8, 22)]), 'black', .030)
    a('stop_plate', cyl((*STOP, z1), (0, 0, 1), 27, .5).cut(cyl((*STOP, z1 - 1), (0, 0, 1), 12.1, 3)), 'yellow', .002)
    for n, (x, y), c in (('power_button', KEY, 'steel'), ('marker_button', MARK, 'steel')):
        a(n, fuse([cyl((x, y, z1), (0, 0, 1), 8, 2.5).faces('>Z').edges().chamfer(.8), cyl((x, y, z1 + 1), (0, 0, 1), 5, 3), cyl((x, y, z1 - 18), (0, 0, 1), 5.9, 19)]), c, .012)
    ring = cyl((*KEY, z1 + 2.45), (0, 0, 1), 6.6, .35).cut(cyl((*KEY, z1), (0, 0, 1), 5.3, 6))
    a('power_button_ring', ring, 'green')
    for i, c in enumerate(('green', 'green', 'orange', 'red')):
        a(f'status_light_{i + 1}', cyl((LEDS[0] + i * 9.0, LEDS[1], z1 - 3), (0, 0, 1), 1.5, 3.4), c)
    x = REAR[0][0]; z = HB + 10
    a('cabin_m12', fuse([cyl((x, Y - 18, z), (0, 1, 0), 7.9, 18), cyl((x, Y, z), (0, 1, 0), 10.5, 3), cyl((x, Y + 3, z), (0, 1, 0), 6, 8), hexa((x, Y - WALL, z), (0, -1, 0), 19, 3)]), 'steel', .022)
    for x, k in REAR[1:]:
        a(f'cabin_gland_{k.lower()}', fuse([cyl((x, Y - 9, z), (0, 1, 0), 5.95, 9), hexa((x, Y, z), (0, 1, 0), 15, 5), cyl((x, Y + 5, z), (0, 1, 0), 7, 8), cyl((x, Y + 12, z), (0, 1, 0), 2.6, 18)]), 'black', .010)
    a('cabin_screws', comp_wp([cap_screw((x, y, z1 - 3.2), (0, 0, 1), 3) for x in (7.5, _X - 7.5) for y in (7.5, Y - 7.5)]), 'steel', .004)
    g = generic('RK-CAB', 0, 0)
    x0, y0 = b2c(0, 0)
    if g is None:
        from boards import Acc, pcb
        g = Acc(); g.s('pcb', pcb(W, D, [(4, 4), (96, 4), (4, 66), (96, 66)]))
    for col, l in g.c.items():
        out.append(Part('rk_cab' + ('' if col == 'pcb' else f'_parts_{col}'), 'cabin', comp(l).translate(cq.Vector(x0, y0, BZ + 1.6)), col, mass=.035 if col == 'pcb' else .01))
    return out


def comp_wp(l):
    return cq.Workplane(obj=comp(l))
