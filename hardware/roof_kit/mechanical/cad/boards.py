"""The six boards. A STEP export of the finished board is used when there is one, else a block model with the main parts."""
import json
import math

import cadquery as cq

import params as P
from util import add, bx, comp, cyl, fuse, put, rbx, wp

JS = P.HERE / 'boards.json'          # written by extract_boards.py from the KiCad files
BD = json.loads(JS.read_text()) if JS.exists() else {}


class Acc:
    """Collects solids by colour for one board, in board coordinates: x right, y down, z up from the top copper."""

    def __init__(self):
        self.c = {}

    def b(self, col, x0, x1, y0, y1, h, z0=0.0, bottom=False, r=0):
        z0, z1 = (z0, z0 + h) if not bottom else (-P.PCB_T - z0 - h, -P.PCB_T - z0)
        s = bx(x0, x1, -y1, -y0, z0, z1)
        if r:
            s = s.edges('|Z').fillet(r)
        self.c.setdefault(col, []).append(s)

    def s(self, col, s):
        self.c.setdefault(col, []).append(s)


def pcb(w, h, holes=(), r=2.0, d=3.2):
    s = bx(0, w, -h, 0, -P.PCB_T, 0).edges('|Z').fillet(r)
    if holes:
        s = s.cut(cq.Workplane('XY').workplane(offset=-3).pushPoints([(x, -y) for x, y in holes]).circle(d / 2).extrude(6))
    return s


def chips(a, lst, col='black', bottom=False):
    for x, y, w, h, t in lst:
        a.b(col, x - w / 2, x + w / 2, y - h / 2, y + h / 2, t, bottom=bottom)


def nanofit(a, x0, x1, y0, y1, h=11.0):
    a.b('black', x0, x1, y0, y1, h)


def rk_car():
    """Outline and main parts after the Antmicro Jetson AGX Thor baseboard 1.1.3, own drawing coordinates."""
    ox, oy = P.LAYOUT['RK-CAR']['x'][0], P.LAYOUT['RK-CAR']['y'][0]
    a = Acc()
    q = lambda x, y: (x - ox, y - oy)
    a.s('pcb', pcb(180.1, 100.1, [q(*h) for h in P.HOLES['RK-CAR']] + [q(x, y) for x in (76.93, 155.93) for y in (57.71, 149.71)], r=2, d=3.4))
    X, Y = q(*P.MODULE_C)
    a.b('black', X - 48, X + 48, Y - 5 - 26, Y - 5 - 14, 4.0)                                     # module connector
    x, y = q(228.03, 59.49); a.b('grey', x - 8.5, x + 8.5, y - 5.0, y + 8.0, 13.0)
    x0, y0 = q(194.6, 136.4); a.b('steel', x0, x0 + 45.0, y0, y0 + 14.6, 9.9, r=.8)
    x0, y0 = q(239.0, 137.2); a.b('steel', x0, x0 + 24.0, y0, y0 + 13.2, 12.6, r=.8)                 # 10GBASE-T module body and RJ45
    x0, y0 = q(263.0, 138.0); a.b('black', x0, x0 + 11.5, y0 + 1, y0 + 10.6, 10.6, z0=1.0, r=1)      # angled RJ45 plug
    for yy in (76, 89, 102, 115, 128):
        x, y = q(234.8, yy); a.b('steel', x - 3.7, x + 5.8, y - 4.5, y + 4.5, 3.3, r=1.2)
    x0, y0 = q(77.68 - 23, 103.71 - 6); a.b('black', x0, x0 + 46, y0, y0 + 12, 4.5, bottom=True)
    x0, y0 = q(126, 72); a.b('black', x0, x0 + 80, y0, y0 + 22, 3.2, bottom=True, z0=1.5)            # NVMe drive
    chips(a, [(*q(178, 66), 7, 7, 1), (*q(186, 80), 5, 5, 1), (*q(186, 100), 9, 9, 1.2), (*q(178, 118), 6, 6, 1), (*q(200, 70), 6, 6, 1), (*q(206, 92), 5, 5, 1), (*q(182, 136), 4, 6, 1.5)])
    chips(a, [(*q(196, 84), 11, 10, 4.8), (*q(212, 70), 11, 10, 4.8), (*q(208, 108), 7, 7, 3), (*q(208, 120), 7, 7, 3)], 'grey')
    chips(a, [(*q(66, 80), 5, 24, 1.8), (*q(206, 57), 24, 5, 1.8)], 'black', bottom=True)
    for x, y in (q(76.93, 57.71), q(76.93, 149.71), q(155.93, 57.71), q(155.93, 149.71)):
        a.s('steel', cyl((x, -y, 0), (0, 0, 1), 3.0, 4.0))
    return a, (ox, oy), P.CAR_TOP


def module():
    x, y = P.c2k(*P.MODULE_C)
    s = rbx(x - 50, x + 50, y - 43.5, y + 43.5, P.MOD_Z0, P.TTP_Z - 4.5, 3)
    t = rbx(x - 49.5, x + 49.5, y - 43, y + 43, P.TTP_Z - 4.5, P.TTP_Z, 4)
    for sx in (-46, 46):
        for sy in (-39.5, 39.5):
            t = t.cut(cyl((x + sx, y + sy, P.TTP_Z - 6), (0, 0, 1), 1.8, 10))
    return s, t


def rk_cam4(which):
    L = P.LAYOUT[f'RK-CAM4-{which}']
    a = Acc()
    a.s('pcb', pcb(75.1, 60.1, P.HOLES['CAM4'], r=2, d=3.2))
    for x in (13.84, 25.33, 36.83, 48.33):
        a.b('steel', x - 4.6, x + 4.6, -2, 9, 8.6, z0=-.8)
        a.s('black', cyl((x, 13.4, 3.4), (0, -1, 0), 4.4, 12))
        a.s('black', bx(x - 5.7, x + 5.7, 14.0, 27.0, -2.3, 9.1).edges('|Y').fillet(1.5).cut(cyl((x, 13, 3.4), (0, 1, 0), 4.6, 6)))      # mated plug
    chips(a, [(30, 32, 9, 9, 1), (52, 34, 5, 5, 1), (15, 34, 3, 3, 1), (45, 44, 3, 3, 1)])
    chips(a, [(16, 46, 5, 5, 2), (58, 24, 4, 4, 2)], 'grey')
    nanofit(a, 57, 64, .5, 9.5)
    a.b('black', 68.6, 74.6, 20, 48, 2.0)
    return a, (L['x'][0], L['y'][0]), P.CAM_TOP


def generic(name, dx, dy):
    """Block model from the KiCad placement: every large part becomes a box with a height by type."""
    a, d = Acc(), BD.get(name)
    if not d or not d['size'][0]:
        return None
    a.s('pcb', pcb(d['size'][0], d['size'][1], [(h[0], h[1]) for h in d['holes']], d=d['holes'][0][2] if d['holes'] else 3.2))
    for p in d['parts']:
        n = p['fp'] + ' ' + p['val']
        x0, x1, y0, y1 = p['x0'] + .3, p['x1'] - .3, p['y0'] + .3, p['y1'] - .3
        h, col = 1.4, 'black'
        for key, hh, c in HEIGHTS:
            if key in n:
                h, col = hh, c
                break
        if x1 - x0 > .4 and y1 - y0 > .4 and 'olderJumper' not in n and 'TestPoint' not in n:
            a.b(col, x0, x1, y0, y1, h, bottom=p['side'] == 'B')
    return a


HEIGHTS = [('Mini-Fit', 13, 'grey'), ('Micro-Fit', 11, 'black'), ('Nano-Fit', 11, 'black'), ('SMA_', 6, 'gold'), ('MSTBA', 8.5, 'green'), ('PhoenixContact', 7.5, 'green'),
           ('ASP-184330', 5.5, 'black'), ('FMC', 5.5, 'black'), ('ix', 10, 'steel'), ('IX', 10, 'steel'), ('JST', 4.3, 'grey'), ('USB', 3.3, 'steel'), ('Buzzer', 4, 'black'), ('SW_', 6, 'grey'),
           ('PinHeader', 5, 'black'), ('CP_', 10, 'steel'), ('L_', 5, 'grey'), ('Inductor', 6, 'grey'), ('SOIC', 2.6, 'black'), ('Fuse', 2, 'steel'), ('TO-', 4, 'black'), ('LQFP', 1.5, 'black')]


def rk_net_block():
    a = Acc()
    n = P.LAYOUT['RK-NET']
    a.s('pcb', pcb(64, 150, [(x - n['x'][0], y - n['y'][0]) for x, y in P.HOLES['RK-NET']], d=3.2))
    a.b('black', 8.7, 54.7, 25.7, 37.7, 5.5)
    for i in range(4):
        a.b('steel', 4 + i * 14.5, 16 + i * 14.5, 132, 150, 10)
    nanofit(a, 6, 20, 100, 108); nanofit(a, 26, 40, 100, 108)
    chips(a, [(16, 60, 9, 9, 1), (32, 60, 9, 9, 1), (48, 60, 9, 9, 1), (24, 80, 13, 13, 1.6), (46, 84, 7, 7, 1), (50, 104, 5, 5, 1), (56, 116, 9, 7, 1.6)])
    return a


def rk_pwr_block():
    a = Acc()
    p = P.LAYOUT['RK-PWR']
    a.s('pcb', pcb(160, 90, [(x - p['x'][0], y - p['y'][0]) for x, y in P.HOLES['RK-PWR']], d=3.2))
    a.b('grey', 2, 18, 30, 52, 13); a.b('grey', 142, 158, 30, 44, 13)
    chips(a, [(60, 40, 22, 22, 12), (90, 40, 22, 22, 12)], 'grey')
    chips(a, [(40, 20, 10, 10, 1.6), (70, 66, 7, 7, 1), (100, 66, 5, 5, 1), (120, 24, 10, 10, 4), (120, 40, 10, 10, 4)])
    for i in range(5):
        a.s('steel', cyl((36 + i * 12, -78, 0), (0, 0, 1), 5, 11))
    return a


def step_board(name, w, h):
    """Import a KiCad STEP: split into board and parts. Returns None if there is no file."""
    f = P.KIGEN / name.lower() / f'{name.lower()}.step'
    if not f.exists():
        return None
    s = cq.importers.importStep(str(f))
    sol = s.solids().vals()
    big = max(sol, key=lambda q: (lambda b: b.xlen * b.ylen)(q.BoundingBox()))
    b = big.BoundingBox()
    mv = cq.Vector(-b.xmin, -b.ymax, -b.zmax)
    a = Acc()
    a.s('pcb', wp(big.translate(mv)))
    for q in sol:
        if q is big or q.Volume() < STEP_MIN:
            continue
        q = q.translate(mv)
        bb = q.BoundingBox()
        col = 'steel' if bb.zlen > 7.5 and bb.zlen * bb.xlen * bb.ylen > 900 and q.Volume() / (bb.xlen * bb.ylen * bb.zlen) < .5 else ('grey' if bb.zlen > 3.5 else 'black')
        a.s(col, wp(q))
    return a


STEP_MIN = 2.0                      # solids below this volume in mm3 are left out to keep the assembly file small
MASS = {'RK-CAR': .165, 'RK-CAM4-A': .045, 'RK-CAM4-B': .045, 'RK-NET': .110, 'RK-PWR': .230, 'RK-NAV': .040, 'RK-CAB': .070}     # estimates


def place(a, x0, y0, ztop, R=None):
    """Board coordinates to kit frame for boards drawn in carrier coordinates."""
    out = {}
    for col, l in a.c.items():
        c = comp(l)
        c = c.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90)          # x right -> +y ; then the page top is forward
        # carrier: x_kit = X0 - yc, y_kit = Y0 - xc. Board point (x, -y) turned by 90 degrees gives (y, x); mirror through the origin
        out[col] = c.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180).translate(cq.Vector(P.CARRIER_X0 - y0, P.CARRIER_Y0 - x0, ztop))
    return out


def reg(name, d, group='boards'):
    tot = MASS[name]
    for col, c in d.items():
        k = 'pcb' if col == 'pcb' else col
        n = name.lower().replace('-', '_') + ('' if col == 'pcb' else f'_parts_{col}')
        add(n, group, c, k, mass=tot * (.45 if col == 'pcb' else .55 / max(1, len(d) - 1)), note='board')


def build():
    a, (ox, oy), z = rk_car()
    a = step_board('RK-CAR', 180.1, 100.1) or a
    reg('RK-CAR', place(a, ox, oy, z))
    s, t = module()
    add('jetson_module', 'boards', s, 'black', mass=.200, note='Jetson T4000 or T5000 module')
    add('jetson_transfer_plate', 'boards', t, 'alu', mass=.150)
    for w in 'AB':
        b, (ox, oy), z = rk_cam4(w)
        reg(f'RK-CAM4-{w}', place(b, ox, oy, z))
    n = P.LAYOUT['RK-NET']
    a = step_board('RK-NET', 64, 150) or generic('RK-NET', 0, 0) or rk_net_block()
    reg('RK-NET', place(a, n['x'][0], n['y'][0], P.NET_TOP))
    p = P.LAYOUT['RK-PWR']
    a = step_board('RK-PWR', 160, 90) or generic('RK-PWR', 0, 0) or rk_pwr_block()
    reg('RK-PWR', place(a, p['x'][0], p['y'][0], P.PWR_TOP))
    a = step_board('RK-NAV', 60, 60) or generic('RK-NAV', 0, 0)
    if a is None:
        a = Acc(); a.s('pcb', pcb(60, 60, P.NAV_HOLES))
    reg('RK-NAV', nav_place(a))
    sma = [cyl((P.nav2k(xb, 0)[0] + 9.5, P.nav2k(xb, 0)[1], P.NAV_TOP - .8), (1, 0, 0), 4.2, 8.5).union(cyl((P.nav2k(xb, 0)[0] + 13.7, P.nav2k(xb, 0)[1], P.NAV_TOP - 1), (0, 0, -1), 3.2, 10)) for xb in (32, 46)]
    add('nav_sma_plugs', 'boards', comp(sma), 'gold', mass=.010, note='right angle SMA plugs')


def nav_place(a):
    x, y = P.nav2k(0, 0)
    return {col: comp(l).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180).translate(cq.Vector(x, y, P.NAV_TOP)) for col, l in a.c.items()}
