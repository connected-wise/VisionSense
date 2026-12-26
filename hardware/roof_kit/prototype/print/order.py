"""Order in which C1 is put together: one table for the page README.md and for the check.

check_print.py takes the pieces in this order. Each one moves along its way to its place, and everything that is there already must not be in the way.
The order follows ../../mechanical/README.md. Steps that need seals, pads or cables are left out."""
import math

import numpy as np

import c1
from solids import *

UP, LOW = [(0, 0, 60)], [(0, 0, -60)]
OUT_L, OUT_R = [(0, 60, 0)], [(0, -60, 0)]
FRONT, REAR = [(60, 0, 0)], [(-60, 0, 0)]
SWAY = [(0, 0, 15), (27, 0, 15), (27, 0, 80)]            # RK-PWR below the land of the lid: 15 up, 27 to the front, up
NET = [(0, 0, 20), (5, 0, 20), (5, 0, 80)]
SHELF_A, SHELF_B = [(0, 0, 20), (0, -4, 20), (0, -4, 80)], [(0, 0, 20), (-4, 0, 20), (-4, 0, 80)]


def cam(i):
    """A camera: 1.5 mm behind its place down into the well, then forward."""
    n = c1.pose(f'C{i}')[:, 0]
    b = -1.5 * n / math.hypot(*n[:2]) * (1, 1, 0)
    return [tuple(b), tuple(b + (0, 0, 90))]


def window(i):
    return [tuple(30 * c1.pose(f'C{i}')[:, 0])]


def radar(i):
    return [tuple(60 * c1.pose(f'R{i}')[:, 0])]


BARS = [(x, 45.0, 45.0, 300.0) for x in (-70.0, 80.0)]          # wooden bars below the housing on the bench, as in ../frame/c2_frame.py: x of the middle, width, height, length across the car


def on_bars(items, parts=('101', '310'), floor=42.0):
    """Overlap of the bars with the housing, mm3, and the lowest point of the housing above the bench, mm."""
    m = join([x for it in items.values() if it.name.split('_RK1-')[1].split('-')[0] in parts for x in it.at])
    b = [box(x - w / 2, -l / 2, floor - h, x + w / 2, l / 2, floor - .05) for x, w, h, l in BARS]
    return round((join(b) ^ m).volume(), 1), m.bounding_box()[2] - floor + BARS[0][2]


def c2_ways():
    """C2: boards and shelves go in from above when walls, posts and ring are in place already. Name, parts of the pod model, way outwards, parts that are there."""
    b = [r'rk_pwr.*', r'rk_net.*', r'rk_car.*', r'jetson.*']
    return [
        ('RK-PWR', r'rk_pwr(_parts_.*)?', [(0, 0, 5), (3, 0, 5), (3, 0, 15), (27, 0, 15), (27, 0, 90)], []),
        ('RK-NET', r'rk_net(_parts_.*)?', [(0, 0, 20), (5, -1, 20), (5, -1, 90)], b[:1]),
        ('RK-CAR', r'rk_car(_parts_.*)?', [(0, 0, 90)], b[:2]),
        ('module', r'jetson.*', [(0, 0, 90)], b[:3]),
        ('camera shelf A', r'cam_shelf_a|rk_cam4_a(_parts_.*)?', [(0, 0, 18), (0, -2, 18), (0, -2, 80)], b),
        ('camera shelf B', r'cam_shelf_b|rk_cam4_b(_parts_.*)?', [(0, 0, 12), (-4, 4, 12), (-4, 4, 80)], b),
        ('inside fan', r'fan_inside', [(0, 0, 90)], b),
    ] + [(f'camera C{i}', rf'camera_c{i}(_lens|_plug|_holder)?', cam(i), b) for i in range(6)]


def clear(m, there, way, step=2.0, limit=3.0):
    """Moves m along the way through the named bodies in there. Overlaps above the limit: name -> (mm3, shift)."""
    worst, a = {}, np.zeros(3)
    for q in way:
        q = np.asarray(q, float)
        n = max(1, math.ceil(np.linalg.norm(q - a) / step))
        for k in range(1, n + 1):
            d = a + (q - a) * k / n
            for name, o in there.items():
                v = (m.translate(tuple(d)) ^ o).volume()
                if v > max(limit, worst.get(name, (0,))[0]):
                    worst[name] = round(v), tuple(np.round(d, 1).tolist())
        a = q
    return worst


def steps():
    """Rows: heading, text, moves. A move: pieces, way. The way is written from the end place outwards, the pieces take it backwards.
    Pieces: number, letter, and after @ a filter: L R (left, right), F B (front, rear), C0 to C5 and R0 to R4 (the copy at this sensor). A move with the way None puts pieces there without a check."""
    both = lambda q, l=OUT_L, r=OUT_R: [([q + '@L'], l), ([q + '@R'], r)]
    ends = lambda q: [([q + '@F'], FRONT), ([q + '@B'], REAR)]
    turn = lambda q: [([q + 'L'], OUT_L), ([q + 'R'], OUT_R)]
    return [
        ('Housing', 'Push 101-A and B together across the car, then C and D. Push the front half onto the rear half. Turn it over and press the ten bow tie keys 101-X into the floor',
         [(['101-A', '101-B', '101-C', '101-D'], None), (['101-X'], LOW)]),
        ('Lugs', 'Screw 101-E, F, G, H and J on from below, 101-K with its screws from the fan bay. Tape 101-L below the front radar. **From here on the housing stands on two wooden bars**, see below',
         [([f'101-{k}'], LOW) for k in 'EFGHJKL']),
        ('Outside of the housing', 'Tape the six windows 119 into their seats. Real glands, vent and car connector, or the dummy: glue 310-B to 310-A, then push it in from outside',
         [([f'119@C{i}'], window(i)) for i in range(6)] + [(['310-A', '310-B'], OUT_R)]),
        ('RK-PWR', 'Set the plug pairs 317 of the fans into their opening. Lower 403 with its rear edge 27 mm in front of its place, push it to the rear below the land of the lid, then down. The hexagon spacer M3 x 20 holds the corner below the land',
         [(['317'], UP), (['403'], SWAY)]),
        ('RK-NET', 'Lower 402, move it 5 mm to the rear above the floor, then down. A stud or a set screw M2.5 x 10 stands in the corner that RK-CAR covers. Put the sleeve 133 on the board',
         [(['402'], NET), (['133'], UP)]),
        ('RK-CAR', 'Glue 401-A on 401-B before. Set the five spacers 330, lower the board, screws M2 x 20. One M2.5 x 20 goes through RK-CAR, the sleeve 133 and RK-NET into the floor. Then the module 401-C',
         [(['330'], UP), (['401-A', '401-B'], UP), (['401-C'], UP)]),
        ('Shelves and inside fan', 'Camera shelf A (131) and B (132), inside fan 309, then the two camera boards 404 on the shelves. **Lay the real flat cables, coax cables and wires now** and look at every bend',
         [(['131'], SHELF_A), (['132'], SHELF_B), (['309'], UP), (['404@L'], SHELF_A), (['404@R'], SHELF_B)]),
        ('Cameras', 'Push a camera 305 with its plug 306 into its holder: 116 front and rear left, 117 front and rear right, 118 at the sides. A dowel pin 3 x 8 sets the angle. Lower it into the well 1.5 mm behind the window, then push it forward',
         [([f'305@C{i}', f'306@C{i}', f'{h}@C{i}'], cam(i)) for i, h in enumerate((116, 117, 118, 118, 116, 117))]),
        ('Lid', 'Lay the four quarters 102 on a flat table, keys 102-X from above. Lower the lid. Its screws M4 x 12 tie the quarters together. Then the fins 102-F with tape',
         [(['102-A', '102-B', '102-C', '102-D', '102-X'], UP), (['102-F'], UP)]),
        ('Fans', 'Shroud 128, fans 308 and grille 129 from behind',
         [(['128'], REAR), (['308'], REAR), (['129'], REAR)]),
        ('Cover sheet', 'Eight spacers 112 with set screws M4 x 16. Glue the strip 103-C below the joint of 103-A and 103-B. Lower the sheet, **before the lidar posts and the lidar plate**. Five plugs 134',
         [(['112'], UP), (['103-A', '103-B', '103-C'], UP), (['134'], UP)]),
        ('Radars', 'Radar 302 or 303 with its plug 304 on its carrier 126 or 127, then from outside into the pocket. The real cable first',
         [([f'{a}@R{i}', f'{b}@R{i}', f'{c}@R{i}'], radar(i)) for i, (a, b, c) in enumerate([('302', '304-A', '126')] + [('303', '304-B', '127')] * 4)]),
        ('Caps of the camera wells', 'Screw the posts 121-B and 122-B on their caps with countersunk M4 x 10 from below. Then 121 front, 122 rear, 123 at the sides',
         [([f'{q}@{s}'], UP) for q in ('121', '122', '123') for s in 'LR']),
        ('On the cover sheet', 'Dome posts 109. Glue the ends of 111-A, B and C together, then the intake grille on the housing. Sleeves 113, antenna plates 106, antennas 307',
         [(['109'], UP), (['111-A', '111-B', '111-C'], UP), (['113'], UP), (['106'], UP), (['307'], UP)]),
        ('Lidar', 'Lidar posts 104 with a drop of glue into the lid. On the table: glue 405-A on 405-B, board into the cup 107, cover 108, both below the lidar plate 105, lidar 301 on top. Then the plate on its posts',
         [(['104'], UP), (['105', '107', '108', '301', '405-A', '405-B'], [(0, 0, 90)])]),
        ('Dome', 'Quarters 110 together like the housing, then down over the lidar. Four M4 x 25 at the corners, four M4 x 12 at the cameras. The caps 114 have 1 to 4 notches in the lower rim, the list says where each kind goes',
         [(['110-A', '110-B', '110-C', '110-D'], [(0, 0, 130)]), (['114'], UP)]),
        ('Rails', 'Join the tubes 201 with the plugs 201-X, countersunk M3 x 12 from both sides. Sleeves 221 from the side, end caps 220, pads 219 with tape. The clamp feet 202 go over the tubes from above, their T-bolts M8 go into the slot of the bar',
         [(['201L', '201R', '201-X'], None), *both('221'), *ends('220'), (['219'], UP), (['202'], UP)]),
        ('Hooks and levers', 'Hooks 203, stops 205 and end plates 215 on the inner sides, then the rear tie 214 with the catch 217. Pin 208-A, lever base 207, stop pin 212. Glue the cam 209 into the lever 210, push both on the pin, washer 208-B, catch 211. Cable clamps 222',
         [(['203L', '205L', '215L'], OUT_R), (['203R', '205R', '215R'], OUT_L), (['214'], LOW), (['217'], LOW), *both('208-A'), *turn('207'), *both('212'), (['209-L', '209@L', '210L'], OUT_L), (['209-R', '209@R', '210R'], OUT_R), *both('208-B'), *turn('211'), (['222'], OUT_R)]),
        ('Pod on the rails', 'Levers open. Set the front lugs into the hooks first, let the rear down, close both levers. The plug 311 goes onto the connector last. The way of the pod into the hooks is checked by `../../mechanical/pod/check.py`',
         [(['101', '310-A'], None), (['311'], OUT_R)]),
    ]


def pick(items, sel):
    """(name, mesh) of the pieces that sel stands for."""
    sel, _, f = sel.partition('@')
    out = []
    for it in items.values():
        n = it.name.split('_RK1-')[1]
        if not (n == sel or n.startswith(sel + '-') or ('-' in sel and n.startswith(sel) and n[len(sel):].isdigit())):
            continue
        for k, m in enumerate(it.at):
            c = np.array(m.bounding_box()).reshape(2, 3).mean(0)
            if f in ('L', 'R') and (c[1] > 0) != (f == 'L') or f in ('F', 'B') and (c[0] > 0) != (f == 'F'):
                continue
            if f and f[0] in 'CR' and len(f) == 2:
                near = min((q for q in (f'{f[0]}{i}' for i in range(6 if f[0] == 'C' else 5))), key=lambda q: np.linalg.norm(c1.pose(q)[:, 3] - c))
                if near != f:
                    continue
            out.append((f'{n}{"" if len(it.at) == 1 else "#" + str(k + 1)}', m))
    return out


def walk(items, rows=None, step=3.0, limit=3.0):
    """Goes through the order. Returns the overlaps on the way: (step, pieces, piece in the way, mm3, shift), the pieces without a place in the order, and the number of moves."""
    there, seen, bad, moves = {}, set(), [], 0
    for no, (title, _, todo) in enumerate(rows or steps(), 1):
        if title == 'Rails':                             # they are built beside the pod
            seen, there = set(there), {}
        for sels, way in todo:
            new = [x for q in sels for x in pick(items, q)]
            if way is not None:
                if not new:
                    bad.append((no, ' '.join(sels), 'no such piece', 0, ()))
                    continue
                m, worst = join([x for _, x in new]), {}
                b = np.array(m.bounding_box())
                pts, a = [], np.zeros(3)
                for q in way:
                    q = np.asarray(q, float)
                    n = max(1, math.ceil(np.linalg.norm(q - a) / step))
                    pts += [a + (q - a) * k / n for k in range(1, n + 1)]
                    a = q
                for d in pts:
                    lo, hi = b[:3] + d, b[3:] + d
                    for n, (o, c) in there.items():
                        if (lo < c[3:]).all() and (c[:3] < hi).all():
                            v = (m.translate(tuple(d)) ^ o).volume()
                            if v > max(limit, worst.get(n, (0,))[0]):
                                worst[n] = round(v), tuple(np.round(d, 1).tolist())
                bad += [(no, ' '.join(sels), n, *w) for n, w in worst.items()]
                moves += 1
            there |= {n: (x, np.array(x.bounding_box())) for n, x in new}
    names = {n for it in items.values() for n, _ in pick({0: it}, it.name.split('_RK1-')[1])}
    return bad, sorted(names - seen - set(there)), moves
