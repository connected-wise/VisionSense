"""Workshop drawings of our own parts of revision F, A3, from the solids of ../unit.py.

    python flat.py      dxf/: flat patterns for the laser
    python make.py      RK1-F-drawings.pdf, ../step/ with one STEP file for every part
    python make.py --check    only the check for text that touches other text

paper.py and views.py come from ../../mechanical/drawings.
"""
import hashlib
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[1] / 'mechanical' / 'drawings')]
sys.dont_write_bytecode = True
import flat
import unit as U
import views as V
from paper import BLUE, HAIR, VISIBLE, Sheet, book, num
import checks
from views import View, holes, shape_of

STATE = hashlib.sha1((HERE.parent / 'unit.py').read_bytes() + (HERE.parent / 'outside.py').read_bytes()).hexdigest()[:8]
META = dict(project='VisionSense RK1 roof unit', rev='F', date='2026-12-29', state=STATE)
PAGES = 10
AL = 'Al 5754 H22, black powder coat 60 to 80 µm. Threads, countersinks and the undersides at the screws stay bare.'
done = []


def sheet(n, title, scale, parts):
    s = Sheet(f'RK1-F-{n:02d}', title, n, PAGES, scale, parts, f'RK1-F-{n:02d}')
    s.frame(META)
    done.append(s)
    return s


def part(s, shape, d, k, at, title='', sub='', label=8.0, hidden=False, origin=None, **kw):
    """Outside view of one part with its middle at the paper point at."""
    shape = shape_of(shape)
    b = V.bounds(shape)
    v = View(s, d, k, at, origin or ((b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2))
    v.solids(shape, hidden, **kw)
    if title:
        s.view_label(at[0], v.box[3] + label + (4.2 if sub else 0), title, sub)
    return v, b


def cut(s, shape, d, k, at, plane, title='', sub='', label=8.0, origin=None, **kw):
    shape = shape_of(shape)
    b = V.bounds(shape)
    v = View(s, d, k, at, origin or ((b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2))
    v.section([('part', shape)], plane, style=lambda n: dict(angle=45), spacing=2.0, w_behind=.22, **kw)
    if title:
        s.view_label(at[0], v.box[3] + label + (4.2 if sub else 0), title, sub)
    return v, b


class Flat:
    """Flat pattern on the sheet, with the numbers of its holes. Zero is the lower left corner."""

    def __init__(self, s, key, k, at, title, turn=False):
        g, bends, t, _ = FLATS[key]
        x0, y0, x1, y1 = g.bounds
        self.s, self.k, self.at, self.o, self.w, self.h = s, k, at, (x0, y0), x1 - x0, y1 - y0
        for r in [g.exterior, *g.interiors]:
            s.line([self.p(x, y) for x, y in r.coords], VISIBLE, tag='model')
        for x, a in bends:
            s.line([self.p(x, y0 - 3 / k), self.p(x, y1 + 3 / k)], HAIR, dash=(6, 1, 1, 1), tag='centre')
        s.view_label(at[0] + self.w * k / 2, at[1] + self.h * k + 15, title, f'Sheet {num(t)} mm, {num(self.w, 1)} x {num(self.h, 1)} mm, file dxf/{key}')
        self.rings = [(flat.circle(r), r) for r in g.interiors]
        xs = {round(x - x0, 2) for x, _ in bends} | {round(self.w, 2)}
        ys = {round(self.h, 2)}
        for c, r in self.rings:
            q = c[0] if c else [(r.bounds[0] + r.bounds[2]) / 2, (r.bounds[1] + r.bounds[3]) / 2]
            xs.add(round(float(q[0]) - x0, 2)), ys.add(round(float(q[1]) - y0, 2))
        self.marks(sorted(xs), 0), self.marks(sorted(ys), 1)

    def p(self, x, y):
        return self.at[0] + (x - self.o[0]) * self.k, self.at[1] + (y - self.o[1]) * self.k

    def marks(self, q, axis):
        q = [0.0] + [v for v in q if v > .06]
        q = [v for i, v in enumerate(q) if not i or v - q[i - 1] > .06]
        pos = [v * self.k for v in q]
        for _ in range(200):
            for j in range(len(pos) - 1):
                if (e := 3.4 - (pos[j + 1] - pos[j])) > 1e-6:
                    pos[j] -= e / 2
                    pos[j + 1] += e / 2
        for v, t in zip(q, pos):
            f = (lambda m, n: (self.at[0] + m, self.at[1] + n)) if axis == 0 else (lambda m, n: (self.at[0] + n, self.at[1] + m))
            self.s.line([f(v * self.k, -1), f(v * self.k, -3.5), f(t, -7)], HAIR, tag='ext')
            x, y = f(t, -7.8)
            if axis == 0:
                self.s.text(x + 1, y, num(v, 1), 2.6, 'r', rot=90)
            else:
                self.s.text(x, y - 1, num(v, 1), 2.6, 'r')


def coords(pts, d=2):
    return ',  '.join(f'{num(x, d)} / {num(y, d)}' for x, y in pts)


# ------------------------------------------------------------------ sheets
def general():
    s = sheet(1, 'General view', '1:5', 'F-01 to F-31')
    ps = checks.model(True)
    skin = [p.shape for p in ps if p.group in ('skin', 'rails', 'mounts') or p.name.startswith(('lidar_', 'car_connector', 'network'))]
    shapes = [shape_of(q) for q in skin]
    dome = next(shape_of(p.shape) for p in ps if p.name == 'dome')
    k = .2
    t = View(s, 'above', k, (118, 199))
    t.solids(shapes, w=.2, mesh=True, loft=dome)
    s.view_label(118, t.box[3] + 19, 'From above', 'Front of the car at right')
    a, b, f = U.A, U.B, U.FLAT
    t.wide(-a, a, 6, to=b)
    t.high(-b, b, 5, to=a)
    t.high(-f['y'], f['y'], -6, to=-430)
    l = View(s, 'right', k, (118, 78))
    l.solids(shapes, w=.2, mesh=True, loft=dome)
    s.view_label(118, l.box[3] + 8, 'From the right')
    l.wide(-f['l'] / 2, f['l'] / 2, -7)
    l.wide(-380, 380, -13, suf=', distance of the crossbars, free from 530 to 810')
    l.high(0, 271, 6)
    rows = [(k, v.replace('_', ' ').capitalize(), U.QTY.get(v, 1), m, h) for k, (v, m, h, _) in U.OWN.items()]
    s.table(226, 284, [('No.', 13), ('Part', 38), ('Qty', 10, 'c'), ('Material', 66), ('Made by', 49)], rows, 2.7, bold_first=True)
    s.notes(226, 134, 176, [
        'One STEP file for every part in ../step, flat patterns for the laser in dxf/. Where a drawing gives no value, the STEP file counts, ±0.2 mm.',
        'The version without lidar has F-23 in place of F-09 and F-15.',
        'Holes marked "after the maker\'s drawing" are not in the files. Drill them when the bought part is on the table.',
        'Not built and not tested yet. The numbers come from the model, see ../README.md for the calculated heat and strength.'])


def base():
    s = sheet(2, 'Base plate', '1:2.5', 'F-03')
    b, z = U.base(), U.ZB[1]
    k = .4
    v, q = part(s, b, 'above', k, (120, 176), origin=(0, 0, 0))
    s.view_label(120, 285 - 3, 'From above', 'Front of the car at right, zero in the middle of the plate')
    v.wide(q.xmin, q.xmax, -11)
    v.wide(-U.A + U.SKIN + .5, U.A - U.SKIN - .5, -5, to=-U.B + 40)
    v.high(q.ymin, q.ymax, 7)
    x0, x1, y = U.BOX[0] - U.LEAVE, U.BOX[1] + U.LEAVE, U.BOX[2] + U.LEAVE
    s.text(*v.p((x0 + x1) / 2, 8, z), f'Opening {num(x1 - x0)} x {num(2 * y)}, corners R{num(12 + U.LEAVE)}', 3, 'c')
    s.text(*v.p((x0 + x1) / 2, -6, z), f'x {num(x0)} to {num(x1)}, y ±{num(y)}', 3, 'c')
    rows = []
    kind = {('below', 4): 'Ø4.5, countersunk Ø9 from below', ('below', 5): 'Ø5.5, countersunk Ø11.2 from below', ('below', 6): 'Ø6.6, countersunk Ø13.4 from below', ('above', 4): 'M4 through'}
    what = dict(post_screws='Posts of the heat sink', skin_screws='Housing', radar_screws='Radar brackets', antenna_screws='Antenna posts', drive_screws='Holders of the data drive', bracket_screws='Camera brackets', fan_plate_screws='Fan plate',
                air_guide_screws='Air guide', power_box_screws='Power box', nav_box_screws='Nav box', connector_screws='Connector plate')
    for a, (n, m, _, pts, side) in zip('ABCDEFGHJKL', U.plate_screws()):
        for x, yy in pts:
            c = v.p(x, yy, z)
            s.text(c[0] + 1.6, c[1] + 1.0, a, 2.5, color=BLUE, bold=True, free=True)
        rows.append((a, what[n], len(pts), kind[side, m], coords(pts, 1)))
    e = s.table(230, 284, [('', 6, 'c'), ('For', 30), ('Qty', 8, 'c'), ('Hole', 33), ('x / y in mm from the middle', 101)], rows, 2.5, bold_first=True)
    s.notes(230, e - 5, 176, [
        AL,
        'Flatness 0.5 mm. The cameras and radars are measured from the upper side, so nothing may stand up around the holes F and C.',
        'The four tongues lie on the rails. The two rear ones have a slot of 9.2 mm for the M8 stud, open to the rear.',
        'Seven drain slots of 6 mm stay free of paint runs.',
        'Four more holes M4 for the converter after the maker\'s drawing, inside x -81 to 21, y 95 to 175.',
        f'Mass {U.vol(b) * U.AL:.2f} kg.'])


def covers():
    s = sheet(3, 'Cover sheet and fan plate', '1:2.5', 'F-05, F-06')
    Flat(s, 'F-05', .4, (42, 160), 'F-05 cover sheet, flat pattern')
    v, b = part(s, U.cover(), 'rear', .4, (110, 116), 'F-05 bent, from the rear', label=9)
    v.wide(b.ymin, b.ymax, 5)
    v.high(b.zmin, b.zmax, 6)
    s.text(110, 101, 'Bends 90°, inner radius 1. The 4 holes Ø13.8 let the lidar posts through, 6 holes Ø3.4 for M3 into the outer fins.', 2.85, 'c')
    Flat(s, 'F-06', .6, (240, 160), 'F-06 fan plate, flat pattern')
    v, b = part(s, U.shroud(), 'front', .5, (358, 228), 'F-06 bent, from the front, 1:2', label=8)
    v.wide(b.ymin, b.ymax, -6)
    v.high(b.zmin, b.zmax, 7)
    v, b = part(s, U.shroud(), 'right', .6, (330, 140), 'From the side', label=8)
    v.wide(b.xmin, b.xmax, -5)
    s.notes(24, 90, 178, [
        AL,
        'F-05: aluminium 1 mm, the upper side takes the sun, so paint it white (RAL 9010).',
        'F-06: 2 mm. Eight holes Ø4.5 for the fan screws, holes of the fans Ø77, one hole Ø8.4 with a grommet for the two fan cables.',
        'Bend lines in the DXF files on the layer "bend". Other tools than r = t: make the flat pattern from the STEP file.'])


def brackets():
    s = sheet(4, 'Camera bracket and radar bracket', '1:1', 'F-11, F-12')
    a = U.camera_local()
    v, b = part(s, a, 'right', 1, (72, 235), 'F-11 camera bracket, from the right')
    v.wide(b.xmin, b.xmax, -7)
    v.high(b.zmin, b.zmax, -9)
    s.text(100, 262, f'Table leans {num(-U.TILT["camera"])}° down to the front ±0.3°', 3, 'l')
    v, b = part(s, a, 'above', 1, (165, 232), 'From above')
    v.high(b.ymin, b.ymax, 7)
    Flat(s, 'F-11', 1, (46, 142), 'F-11 flat pattern, 7 pieces')
    r = U.radar_local()
    v, b = part(s, r, 'right', 1, (255, 225), 'F-12 radar bracket, from the right')
    v.wide(b.xmin, b.xmax, -7)
    v.high(b.zmin, b.zmax, -9)
    s.text(272, 215, f'Plate leans {num(-U.TILT["radar"])}°', 3)
    s.text(272, 210.6, 'back below, ±0.3°', 3)
    v, b = part(s, r, 'front', 1, (355, 225), 'From the front')
    v.wide(b.ymin, b.ymax, -7)
    Flat(s, 'F-12', 1, (240, 86), 'F-12 flat pattern, 4 pieces')
    s.notes(24, 122, 150, [
        AL,
        'F-11: two holes Ø4.5 in the foot, two holes Ø3.4 in the table for the camera holder F-20. All seven cameras use the same bracket, the bend of 87° sets the tilt.',
        'F-12: two holes Ø5.4 in the foot for press nuts M4, put in from the upper side. Opening 16 x 16 for the plug.',
        'F-12: four holes for the radar after the maker\'s drawing. The middle of the radar lies 74.5 mm above the crossbars, 42.5 mm above the upper side of the base plate.',
        'Bends 90°, 87° and 2°, inner radius 2.5.'])


def connector():
    s = sheet(5, 'Connector plate and antenna post', '1:1', 'F-19, F-16')
    c = U.connector_plate()
    v, b = part(s, c, 'rear', 1, (85, 230), 'F-19 connector plate, from the rear')
    v.wide(b.ymin, b.ymax, -7)
    v.high(b.zmin, b.zmax, 7)
    v, b = part(s, c, 'left', 1, (165, 230), 'From the side')
    v.wide(b.xmin, b.xmax, -7)
    Flat(s, 'F-19', 1, (52, 96), 'F-19 flat pattern')
    p = U.antenna_post()
    v, b = part(s, p, 'right', 1, (262, 225), 'F-16 antenna post, 2 pieces', label=13, hidden=True)
    v.wide(b.xmin, b.xmax, -7)
    v.high(b.zmin, b.zmax, 8)
    v.high(b.zmax - 3, b.zmax, -6)
    v, b = part(s, p, 'above', 1, (340, 240), 'From above', hidden=True)
    v.wide(b.xmin, b.xmax, -7)
    v.high(b.ymin, b.ymax, 6)
    v.dia((0, 0, b.zmax), 4.2, (320, 262))
    v.wide(0, 14, -13)
    s.notes(210, 168, 180, [
        'F-19: ' + AL,
        'F-19: hole Ø28.4 and four holes Ø3.4 (36 x 36) for the car connector, hole Ø16 for the M12 socket. Compare with the drawings of the connector makers before cutting.',
        'F-16: EN AW-6082 T6, turned and milled from hexagon 10 and a plate 34 x 18 x 3, or one piece. Thread M5, 9 deep, in the lower face.',
        'F-16 carries only the antenna of 12 g.'])


def heat():
    s = sheet(6, 'Heat sink', '1:2', 'F-04')
    h = U.heatsink()
    v, b = part(s, h, 'below', .5, (105, 195), 'From below, the side of the computer', 'Front of the car at right', origin=(20, 0, 120))
    v.wide(b.xmin, b.xmax, -12)
    v.high(b.ymin, b.ymax, 10)
    x0, x1, w, z, hh = U.SINK
    pts = [('A', U.DECK), ('B', U.SINK_FIX)]
    for a, q in pts:
        for x, y in q:
            c = v.p(x, y, z)
            s.text(c[0] + 2.2, c[1] + 1.2, a, 2.8, color=BLUE, bold=True, free=True)
    v2, _ = part(s, h, 'above', .5, (256, 195), 'From above, the fins', 'Fins cut away around the lidar posts', origin=(20, 0, 120))
    for x, y in U.POSTS:
        c = v2.p(x, y, z)
        s.text(c[0] + 4.5, c[1] + 1.2, 'C', 2.8, color=BLUE, bold=True, free=True, mask=True)
    e = s.table(24, 100, [('', 6, 'c'), ('For', 34), ('Qty', 8, 'c'), ('Hole', 42), ('x / y in mm, zero is the lidar axis', 84)], [
        ('A', 'Posts F-14, from below', 4, 'M6, 8.5 deep, core drill 9.2 at most', coords(U.DECK)),
        ('B', 'Computer box, from below', 8, 'M4, 7 deep, core drill 8.2 at most', coords(U.SINK_FIX)),
        ('C', 'Posts F-15, from above', 4, 'M6, 8.5 deep in the base, pocket Ø16 through the fins', coords(U.POSTS)),
        ('D', 'Cover F-05, from the sides', 6, 'M3 through the outer fin', f'x {", ".join(num(q) for q in U.COVER_FIX[0])}, {num(U.COVER_FIX[1] - z)} above the lower face')], 2.6, bold_first=True)
    s.notes(330, 250, 74, [
        'Bought profile Fischer SK 56, 300 x 40 mm, length 250 mm.',
        'The base of the profile is 10 mm thick. A drill that goes through opens the way for water into the air side only, not into the computer box.',
        'The lower face stays bare and flat to 0.1 mm over the area of the box (x -115 to 160, y ±87.5).',
        'Two front corners cut off, 28 x 27 mm, room for the camera cables.',
        'Check the number and the place of the fins on the real profile: a pocket C may cut two or three fins.',
        'Black anodised is good, plain is enough.'])


def lidar():
    s = sheet(7, 'Lidar plate and posts', '1:1', 'F-09, F-14, F-15')
    p = U.lidar_plate()
    v, b = part(s, p, 'above', 1, (98, 202), 'F-09 lidar plate, from above', 'Front of the car at right', origin=(0, 0, 0), label=11)
    v.wide(-20, 20, 4)
    v.high(-45.28, 45.28, 7, to=66)
    v.wide(b.xmin, b.xmax, -5)
    v, b = cut(s, p, 'right', 1, (98, 88), (0, 0, 0), 'Section in the middle', origin=(0, 0, 181.5), label=6)
    v.high(b.zmin, b.zmax, 7)
    v.high(b.zmax - U.PLATE, b.zmax, -6)
    q = U.lidar_post()
    v, b = part(s, q, 'right', 1, (222, 215), 'F-15 lidar post', '4 pieces', hidden=True, label=12)
    v.high(b.zmin + 8, b.zmax, 7)
    v.high(b.zmin, b.zmin + 8, 7)
    v.wide(b.xmin, b.xmax, 5)
    q = U.deck_post()
    v, b = part(s, q, 'right', 1, (290, 215), 'F-14 deck post', '4 pieces', hidden=True, label=12)
    v.high(b.zmin, b.zmax, 7, '±0.05')
    v.wide(b.xmin, b.xmax, 5)
    s.notes(210, 148, 190, [
        'F-09: EN AW-6082 T6, powder coat white (RAL 9010), upper face bare. Four holes Ø5.5, countersunk Ø11.2 from above, for the posts.',
        'F-09: holes for the lidar after the maker\'s drawing, Ouster OS1 from below with four M3 and two pins of 2 mm, or RoboSense Fairy. Upper face flat to 0.05 mm.',
        'F-15: EN AW-6082 T6. Below M6 male thread, 8 long. Above M5, 12 deep. Tighten with 3 Nm, thread lock.',
        'F-14: EN AW-6082 T6, tube 16 x 4.7, hole Ø6.6 through. All four in one clamping, difference 0.05 mm at most, faces square.',
        'F-14 plain is allowed. F-15 anodised or painted, not on the threads and faces.'])


def mounts():
    s = sheet(8, 'Hook, clamp and rail', '1:1', 'F-17, F-18, F-22')
    h = U.hook()
    v, b = part(s, h, 'above', 1, (62, 240), 'F-17 hook, from above', '2 pieces', hidden=True)
    v.wide(b.xmin, b.xmax, -6)
    v.high(b.ymin, b.ymax, 6)
    v.high(-12, 12, -6)
    v, b = cut(s, h, 'right', 1, (120, 240), (0, 0, 0), 'Section', label=11)
    v.high(b.zmin, b.zmax, 6)
    v.wide(b.xmin, 229.6, -6)
    v.high(b.zmin, U.ZB[1] + .1, -6)
    v.wide(U.HOOK, b.xmax, 5)
    c = U.clamp()
    v, b = part(s, c, 'above', 1, (62, 172), 'F-18 clamp, from above', '2 pieces', hidden=True)
    v.wide(b.xmin, b.xmax, -6)
    v.high(b.ymin, b.ymax, 6)
    v, b = cut(s, c, 'right', 1, (120, 172), (0, 0, 0), 'Section', label=11)
    v.high(b.zmin, b.zmax, 6)
    v.wide(-229.6, b.xmax, -6)
    v.wide(b.xmin, U.STUD, 5)
    r = U.rail()
    v, b = part(s, r, 'above', .4, (212, 100), 'F-22 rail, 2 pieces, 1:2.5', 'Front of the car at right', label=9)
    v.wide(b.xmin, b.xmax, -19)
    v.wide(b.xmin, U.STUD, -7)
    v.wide(U.HOOK, b.xmax, -7)
    v.wide(U.STUD, U.HOOK, -13)
    v.high(-12, 12, 5, to=430)
    s.notes(170, 270, 225, [
        'F-17: EN AW-6082 T6. Room below for the tongue of the base plate, 7.1 high and 36.8 wide. Two holes Ø5.5 for M5 x 25. Black anodised.',
        'F-18: EN AW-6082 T6. The arm presses on the tongue, the heel stands 0.3 mm above the rail so that the knob really clamps. Hole Ø9 for the M8 stud.',
        'F-22: tube EN AW-6060 T66, 50 x 25 x 3 mm, 860 long. Upper wall: two holes Ø7 for steel rivet nuts M5 at the front, one hole Ø11 for a steel rivet nut M8 at the rear. Both rails are the same.',
        'F-22: the stud M8 x 35 goes in with strong thread lock. It must not come out when the knob is opened.',
        'F-22: end caps and rubber pads are bought parts. The bare tube is painted black after drilling.',
        'M5 screws of the hooks: 5 Nm, thread lock. Knobs: tight by hand, then a quarter turn, check before every drive.'])


def housing():
    s = sheet(9, 'Housing', '1:3', 'F-01')
    k = 1 / 3
    h = U.skin()
    v, b = part(s, h, 'above', k, (100, 186), 'From above', 'Front of the car at right', origin=(0, 0, 0))
    v.wide(b.xmin, b.xmax, -6)
    v.high(b.ymin, b.ymax, 6)
    v, b = part(s, h, 'front', k, (272, 238), 'From the front', origin=(0, 0, 80))
    v.high(b.zmin, b.zmax, 6)
    v.wide(-146, 146, -6, suf=', the two front cameras')
    v, _ = part(s, h, 'rear', k, (272, 172), 'From the rear', origin=(0, 0, 80))
    v, _ = part(s, h, 'right', k, (272, 112), 'From the right', origin=(0, 0, 80))
    v.wide(-86, 86, -6, suf=', the two side cameras')
    s.notes(24, 88, 180, [
        'ASA, wall 4 mm. Prototype: printed in four parts and glued, see ../print. Series: vacuum formed or moulded, then this sheet needs draft angles.',
        'Brass inserts: M4 in the ten tabs below, M3 in the four corners behind the service hatch. The eight holes above are for the posts F-26 and F-27.',
        'The windows, the radar covers and the rear grille are glued in with black polyurethane adhesive. The radar covers are ASA without carbon and without metal paint.',
        'Paint white, radar covers and service hatch grey. No metal pigments, they weaken the radar.',
        'All openings: STEP file.'])


def prints():
    s = sheet(10, 'Small printed parts', '1:1', 'F-13, F-20, F-21, F-25')
    a = U.camera_holder()
    v, b = part(s, a, 'front', 1, (55, 245), 'F-20 camera holder', 'From the front, 7 pieces')
    v.wide(b.ymin, b.ymax, -6)
    v.high(b.zmin, b.zmax, 6)
    v, b = cut(s, a, 'right', 1, (112, 245), (0, 0, 0), 'Section')
    v.wide(b.xmin, b.xmax, -6)
    v, b = part(s, a, 'rear', 1, (165, 245), 'From the rear')
    v.wide(-9.5, 9.5, -6)
    a = U.camera_hood()
    v, b = part(s, a, 'front', 1, (232, 245), 'F-21 camera hood', 'From the front, 7 pieces')
    v, b = cut(s, a, 'right', 1, (280, 245), (0, 0, 0), 'Section')
    v.wide(b.xmin, b.xmax, -6)
    v.high(b.zmin, b.zmax, 6)
    a = U.drive_holder()
    v, b = part(s, a, 'right', 1, (345, 245), 'F-13 drive holder', '2 pieces', hidden=True)
    v.wide(b.xmin, b.xmax, -6)
    v.high(b.zmin, b.zmax, 6)
    a = U.service_hatch()
    v, b = part(s, a, 'front', .5, (90, 155), 'F-25 service hatch, 1:2', label=8)
    v.wide(b.ymin, b.ymax, -6)
    v.high(b.zmin, b.zmax, 6)
    s.notes(190, 190, 205, [
        'All in ASA, black. F-25 white, then painted like the radar covers. Layers 0.2 mm, five walls, no support inside the holders.',
        'F-20: the camera SG3S-ISX031C (25 x 25 mm) goes in from the front. Two M2.5 screws from behind, the slots leave room of ±1.2 mm because the maker\'s drawing was not at hand. Two brass inserts M3 below.',
        'F-21: put in after the camera, two drops of adhesive. It must not touch the lens.',
        'F-13: brass insert M4 below. The drive slides in between the two arms.',
        'F-25: four holes Ø3.4 for M3 x 8 with a seal of cellular rubber 1 mm around the edge.',
        'F-26, F-27: posts of the dome, 16.8 and 19 mm high. From below through the rim of the housing, the foot glued on. Brass insert M4 above.',
        'F-28, F-29: windows, PMMA 1.5 mm, 33.8 x 33.8 and 51.4 x 33.8 mm, corners R4.7. Files dxf/F-28 and F-29.',
        'F-07, F-08, F-10, F-23, F-24, F-30 and F-31 need no drawing, they are printed from the files in ../print.'])


if __name__ == '__main__':
    FLATS = flat.sheets()
    only = [a for a in sys.argv[1:] if a.isdigit()]
    todo = [general, base, covers, brackets, connector, heat, lidar, mounts, housing, prints]
    bad = 0
    for i, f in enumerate(todo, 1):
        if only and str(i) not in only:
            continue
        f()
        w = done[-1].check()
        bad += len(w)
        print(f'{i} {done[-1].title}: {len(w)} findings', *('\n    ' + q for q in w[:25]), flush=True)
    if '--check' not in sys.argv:
        out = V.CACHE / 'part.pdf' if only else HERE / 'RK1-F-drawings.pdf'
        book(done, out, 'VisionSense RK1 roof unit, revision F, drawings of our own parts')
        print(out)
    if not only and '--check' not in sys.argv:
        U.step(HERE.parent / 'step')
    sys.exit(bool(bad))
