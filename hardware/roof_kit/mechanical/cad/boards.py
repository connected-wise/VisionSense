"""The boards in the pod. A STEP export of the finished board is used when there is one, else a block model with the main parts."""
import json

import cadquery as cq

import params as P
from util import add, bx, comp, cyl, rbx, wp

BD = json.loads((P.HERE / 'boards.json').read_text(encoding='utf-8'))      # written by extract_boards.py from the KiCad files


class Acc:
    """Collects solids by colour for one board, in board coordinates: x right, y down, z up from the top copper."""

    def __init__(self, t=P.PCB_T):
        self.c, self.t = {}, t

    def b(self, col, x0, x1, y0, y1, h, z0=0.0, bottom=False, r=0):
        z0, z1 = (z0, z0 + h) if not bottom else (-self.t - z0 - h, -self.t - z0)
        s = bx(x0, x1, -y1, -y0, z0, z1)
        if r:
            s = s.edges('|Z').fillet(r)
        self.c.setdefault(col, []).append(s)

    def s(self, col, s):
        self.c.setdefault(col, []).append(s)


def pcb(w, h, holes=(), r=2.0, d=3.2, t=P.PCB_T):
    s = bx(0, w, -h, 0, -t, 0).edges('|Z').fillet(r)
    if holes:
        s = s.cut(cq.Workplane('XY').workplane(offset=-3).pushPoints([(x, -y) for x, y in holes]).circle(d / 2).extrude(6))
    return s


def chips(a, lst, col='black', bottom=False):
    for x, y, w, h, t in lst:
        a.b(col, x - w / 2, x + w / 2, y - h / 2, y + h / 2, t, bottom=bottom)


def rk_car():
    """Outline and main parts after the Antmicro Jetson AGX Thor baseboard 1.1.3, own drawing coordinates."""
    ox, oy = P.LAYOUT['RK-CAR']['x'][0], P.LAYOUT['RK-CAR']['y'][0]
    a = Acc(P.CAR_T)
    q = lambda x, y: (x - ox, y - oy)
    a.s('pcb', pcb(*P.SPEC['boards']['RK-CAR']['size'], [q(*h) for h in P.HOLES['RK-CAR']] + [q(x, y) for x in (76.93, 155.93) for y in (57.71, 149.71)] + [q(75.8, 135.21)], r=2, d=3.4, t=P.CAR_T))
    X, Y = q(*P.MODULE_C)
    a.b('black', X - 48, X + 48, Y - 5 - 26, Y - 5 - 14, 4.0)                                     # module connector
    x, y = q(228.03, 59.49); a.b('grey', x - 8.5, x + 8.5, y - 5.0, y + 8.0, 13.0)
    x0, y0 = q(194.6, 136.4); a.b('steel', x0, x0 + 45.0, y0, y0 + 14.6, 9.9, r=.8)
    x0, y0 = q(239.0, 137.2); a.b('steel', x0, x0 + 24.0, y0, y0 + 13.2, 12.6, r=.8)                 # 10GBASE-T module body and RJ45
    x0, y0 = q(263.0, 138.0); a.b('black', x0, x0 + 11.5, y0 + 1, y0 + 10.6, 10.6, z0=1.0, r=1)      # angled RJ45 plug
    for yy in (76, 89, 102, 115, 128):
        x, y = q(234.8, yy); a.b('steel', x - 3.7, x + 5.8, y - 4.5, y + 4.5, 3.3, r=1.2)
    x0, y0 = q(68.2, 74.7); a.b('black', x0, x0 + 18.9, y0, y0 + 57.6, 4.5, bottom=True)               # FMC connector to RK-NET
    x0, y0 = q(113.7, 93.5); a.b('black', x0, x0 + 8.7, y0, y0 + 22, 4.2, bottom=True)
    x0, y0 = q(122.5, 93.5); a.b('black', x0, x0 + 78.5, y0, y0 + 22, 3.2, bottom=True, z0=1.5)      # NVMe drive, 2280
    for x, y in ((168.15, 125.5), (180.65, 133.4), (180.5, 121.7)):
        x, y = q(x, y); a.s('steel', cyl((x, -y, -P.CAR_T), (0, 0, -1), 5.0, 16.8))                  # C405, C407, C406
    for x0, x1, y0, y1 in ((61.5, 66.3, 88.7, 118.7), (190.9, 220.9, 55.0, 59.8)):                  # J11, J10 for the flat cables
        x0, y0 = q(x0, y0); x1, y1 = q(x1, y1); a.b('black', x0, x1, y0, y1, 2.0, bottom=True)
    chips(a, [(*q(178, 66), 7, 7, 1), (*q(189, 87), 5, 5, 1), (*q(190, 104), 9, 9, 1.2), (*q(178, 118), 6, 6, 1), (*q(200, 70), 6, 6, 1), (*q(206, 92), 5, 5, 1), (*q(182, 136), 4, 6, 1.5), (*q(164.2, 144.9), 6, 13, 3.6)])
    chips(a, [(*q(180, 77.5), 7.7, 7.7, 7.0), (*q(180, 97.5), 7.7, 7.7, 7.0), (*q(208, 108), 7, 7, 3), (*q(208, 120), 7, 7, 3)], 'grey')
    for x, y in (q(76.93, 57.71), q(76.93, 149.71), q(155.93, 57.71), q(155.93, 149.71)):
        a.s('steel', cyl((x, -y, 0), (0, 0, 1), 3.0, 4.0))
    return a


def module():
    x, y = P.c2k(*P.MODULE_C)
    s = rbx(x - 50, x + 50, y - 43.5, y + 43.5, P.MOD_Z0, P.TTP_Z - 4.5, 3)
    t = rbx(x - 49.5, x + 49.5, y - 43, y + 43, P.TTP_Z - 4.5, P.TTP_Z, 4)
    for sx in (-46, 46):
        for sy in (-39.5, 39.5):
            t = t.cut(cyl((x + sx, y + sy, P.TTP_Z - 6), (0, 0, 1), 1.8, 10))
    return s, t


def turned(which):
    return P.LAYOUT[f'RK-CAM4-{which}']['turned_deg'] == 90


def rk_cam4(which):
    """Board with the mated camera plugs. A turned board is turned by 90 degrees clockwise, seen from the top."""
    a = Acc()
    a.s('pcb', pcb(P.CAM_W, P.CAM_H, P.HOLES['CAM4'], r=2, d=P.CAM_HOLE_D))
    for x in (13.84, 25.33, 36.83, 48.33):
        a.b('steel', x - 4.6, x + 4.6, -2, 9, 8.6, z0=-.8)
        a.s('black', cyl((x, 13.4, 3.4), (0, -1, 0), 4.4, 12))
        a.s('black', bx(x - 5.7, x + 5.7, 14.0, 27.0, -2.3, 9.1).edges('|Y').fillet(1.5).cut(cyl((x, 13, 3.4), (0, 1, 0), 4.6, 6)))      # mated plug
    chips(a, [(30, 32, 9, 9, 1), (52, 34, 5, 5, 1), (15, 34, 3, 3, 1), (45, 44, 3, 3, 1)])
    chips(a, [(16, 46, 5, 5, 2), (58, 24, 4, 4, 2)], 'grey')
    a.b('black', 57, 64, .5, 9.5, 11.0)                                                               # 12 V input, Nano-Fit
    a.b('black', 68.6, 74.6, 20, 48, 2.0)                                                             # flat cable connector
    if turned(which):
        z0, z1 = cq.Vector(0, 0, 0), cq.Vector(0, 0, 1)
        a.c = {k: [comp(v).rotate(z0, z1, -90).translate(cq.Vector(P.CAM_H, 0, 0))] for k, v in a.c.items()}
    return a


def cam_holes(which):
    """Mounting holes of a camera board in the kit frame."""
    ox, oy = P.LAYOUT[f'RK-CAM4-{which}']['x'][0], P.LAYOUT[f'RK-CAM4-{which}']['y'][0]
    return [P.c2k(*((ox + P.CAM_H - y, oy + x) if turned(which) else (ox + x, oy + y))) for x, y in P.HOLES['CAM4']]


# Heights by footprint, first match counts. MP_Terminal: M5 stud with two ring lugs, assumed. SMA: 9.6 mm jack
HEIGHTS = [('XAL10', 10, 'grey'), ('XAL15', 10, 'grey'), ('MP_Terminal', 14, 'steel'), ('SMA_', 9.6, 'gold'), ('CP_Elec_10x12.6', 12.8, 'steel'), ('CP_Elec', 10.7, 'steel'),
           ('ASP-184329', 5.5, 'black'), ('TO-2', 4.6, 'black'), ('HX5120', 2.1, 'black'), ('XFL4020', 2.1, 'grey'), ('SRP', 2.0, 'grey'), ('mosaic', 2.4, 'steel'),
           ('Mini-Fit', 13, 'grey'), ('Micro-Fit', 11, 'black'), ('Nano-Fit', 11, 'black'), ('ix_', 10, 'steel'), ('JST', 4.3, 'grey'), ('PinHeader', 5, 'black'),
           ('L_', 5, 'grey'), ('LQFP', 1.5, 'black')]


def generic(name):
    """Block model from the KiCad placement: every large part becomes a box with a height by type."""
    a, d = Acc(), BD[name]
    a.s('pcb', pcb(*d['size'], [(h[0], h[1]) for h in d['holes']], d=d['holes'][0][2]))
    for p in d['parts']:
        h, col = next(((h, c) for key, h, c in HEIGHTS if key in p['fp']), (1.4, 'black'))
        a.b(col, p['x0'] + .3, p['x1'] - .3, p['y0'] + .3, p['y1'] - .3, h, bottom=p['side'] == 'B')
    return a


STEP_MIN = 2.0                      # solids below this volume in mm3 are left out to keep the assembly file small


def step_board(name):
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


def place(a, x, y, z):
    """Turn a board so that its x axis points to kit -y and its page top points forward, corner at x, y, top copper at z."""
    return {col: comp(l).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180).translate(cq.Vector(x, y, z)) for col, l in a.c.items()}


def reg(name, d):
    m = P.SPEC['boards'][name[:7] if name.startswith('RK-CAM4') else name]['mass_kg']      # estimate
    for col, c in d.items():
        n = name.lower().replace('-', '_') + ('' if col == 'pcb' else f'_parts_{col}')
        add(n, 'boards', c, col, mass=m * (.45 if col == 'pcb' else .55 / max(1, len(d) - 1)), note='board')


def build():
    model = {'RK-CAR': rk_car, 'RK-CAM4-A': lambda: rk_cam4('A'), 'RK-CAM4-B': lambda: rk_cam4('B')}
    for n in ('RK-CAR', 'RK-CAM4-A', 'RK-CAM4-B', 'RK-NET', 'RK-PWR'):
        l = P.LAYOUT[n]
        a = (None if 'CAM4' in n else step_board(n)) or model.get(n, lambda: generic(n))()
        reg(n, place(a, *P.c2k(l['x'][0], l['y'][0]), l['top_z']))
        if n == 'RK-CAR':
            s, t = module()
            add('jetson_module', 'boards', s, 'black', mass=P.SPEC['compute']['module_mass_kg'] - .150, note='Jetson T4000 or T5000 module')
            add('jetson_transfer_plate', 'boards', t, 'alu', mass=.150)
    reg('RK-NAV', place(step_board('RK-NAV') or generic('RK-NAV'), *P.nav2k(0, 0), P.NAV_TOP))
    zs = P.NAV_TOP - P.PCB_T - 9.7
    sma = []
    for xb in (33.1, 44.9):                                  # on the two jacks on the underside
        x, y = P.nav2k(xb, 5.7)
        sma.append(cyl((x, y, zs), (0, 0, -1), 4.6, 6).union(bx(x - 3.5, x + 3.5, y - 3.5, y + 3.5, zs - 13, zs - 6)).union(cyl((x - 3.5, y, zs - 9.5), (-1, 0, 0), 2.6, 9)))
    add('nav_sma_plugs', 'boards', comp(sma), 'gold', mass=.010, note='angled SMA plugs, 13 mm high, assumed')
