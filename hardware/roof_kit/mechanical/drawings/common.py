"""Model, part data and blocks that several sheets use: part table, table of tight tolerances, hole marks, small symbols."""
import hashlib
import io
import math
import os
import pickle
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
MECH = Path(os.environ.get('RK1_MECH') or HERE.parent)     # folder with pod/ and cad/, another one to draw a copy of the model
sys.path[:0] = [str(MECH / 'pod'), str(MECH / 'cad')]
import cadquery as cq
from shapely.geometry import LineString, Polygon, box

import params as P
import views as V
from paper import BLACK, BLUE, FRAME, GREY, HAIR, ORANGE, RED, THICK, THIN, T_DIM, T_NOTE, T_TAB, VISIBLE, H, Sheet, num, width, wrap
from views import View, bounds, cut_away, group, holes, metal_behind, section_faces, shape_of

META = dict(project='VisionSense RK1 roof pod', rev=P.SPEC['product']['rev'], date=str(P.SPEC['product']['date']))
DRY, AIR = '#dfeedd', '#2f7fc1'


class Part:
    def __init__(self, name, group, color, mat, mass, pid, brep):
        self.name, self.group, self.color, self.mat, self.mass, self.pid = name, group, color, mat, mass, pid
        self.shape = cq.Shape.importBrep(io.BytesIO(brep))

    def kg(self):
        return self.mass if self.mass is not None else self.shape.Volume() * 1e-9 * P.MAT[self.mat]


def model_key():
    """Short name for the state of the model: a hash of pod.py, of the modules it loads and of their data files."""
    todo, src = ['pod', 'params', 'catalog'], {}
    while todo:
        m = todo.pop()
        f = next((q for q in (MECH / 'pod' / f'{m}.py', MECH / 'cad' / f'{m}.py') if q.exists()), None)
        if f and m not in src:
            src[m] = f.read_bytes()
            todo += re.findall(r'^\s*(?:import|from) (\w+)', src[m].decode(), re.M) + re.findall(r'^\s*import \w+(?: as \w+)?, (\w+)', src[m].decode(), re.M)
    data = [(MECH / 'cad' / 'boards.json').read_bytes(), (P.ROOT / 'spec' / 'spec.yaml').read_bytes()]
    return hashlib.sha1(b''.join([src[m] for m in sorted(src)] + data)).hexdigest()


META['state'] = model_key()[:8]


def model():
    """All parts of pod.build(). A copy is kept in the cache folder as long as the sources do not change."""

    def run():
        import pod
        out = []
        for p in pod.build():
            b = io.BytesIO()
            p.shape.exportBrep(b)
            out.append((p.name, p.group, p.color, p.mat, p.mass, p.pid, b.getvalue()))
        return out
    return {r[0]: Part(*r) for r in V.cached(f'model-{model_key()}', run)}


class Data:
    """The model with its part list."""

    def __init__(self):
        import catalog
        import pod
        self.parts = model()
        self.kit = {p.name: p for p in pod.kit_parts()}            # gauge and carrying grips, not on the car
        self.made = {r[0]: r for r in catalog.MADE}
        self.bought = {r[0]: r for r in catalog.BOUGHT}
        self.rows = {r[0].removeprefix('RK1-'): [v.replace(' um', ' µm') if isinstance(v, str) else v for v in r] for r in catalog.rows([*self.parts.values(), *self.kit.values()])}
        self.step = {re.match(r'RK1-(\w+)-', p.name)[1]: p.name for p in sorted((MECH / 'pod' / 'step').glob('RK1-*.step'))}

    def __getitem__(self, n):
        return self.parts[n].shape

    def pick(self, pattern, no=None):
        return [p for n, p in self.parts.items() if re.fullmatch(pattern, n) and not (no and re.fullmatch(no, n))]

    def name(self, num_):
        return self.rows[num_][1]

    def qty(self, num_):
        return self.rows[num_][2]


# ---------------------------------------------------------------- blocks
def sheet(number, title, page, pages, scale, parts=''):
    if width(scale, 3.2) > 31:
        raise ValueError(f'main scale too long: {scale}')
    s = Sheet(f'RK1-DR-{number:02d}', title, page, pages, scale, parts, f'RK1-DR-{number:02d}-{page}')
    s.frame(META)
    return s


def part_table(s, d, x, y, w, nums, size=T_TAB, step=True):
    """Material, process, finish and mass from parts.csv, in blocks."""
    rows = []
    for n in nums:
        r = d.rows[n]
        rows += [(f'RK1-{n}', f'{r[1]}, {r[2]} {"piece" if r[2] == 1 else "pieces"}'), ('Material', r[3]), ('Process', r[4]), ('Finish', r[5]), ('Mass', f'{float(r[6]):.3f} kg' if float(r[6]) >= .1 else f'{float(r[6]) * 1000:.1f} g')]
        if step and n in d.step:
            rows.append(('3D file', d.step[n]))
    k = 17.0
    y0 = y
    for a, b in rows:
        head = a.startswith('RK1-')
        lines = wrap(b, w - k - 1.8, size, head)
        h = len(lines) * size * 1.22 + size * .3
        if head:
            s.rect(x, y - h, x + w, y, 0, '#e9ecef', tag='area')
        s.line([(x, y), (x + w, y)], .3 if head else HAIR, tag='table')
        s.text(x + .9, y - size * 1.02, a, size, bold=head, color=BLACK if head else GREY)
        for i, q in enumerate(lines):
            s.text(x + k, y - size * 1.02 - i * size * 1.22, q, size, bold=head)
        y -= h
    s.rect(x, y, x + w, y0, .3, tag='table')
    return y


def parts_short(s, d, x, y, w, nums, size=T_TAB, marks=None):
    """One line for each part: number, name, quantity, material, process, finish, mass."""
    k = [13, .2, 8, .25, .23, .25, 17.5]
    rest = w - sum(v for v in k if v >= 1)
    k = [v if v >= 1 else v * rest / sum(q for q in k if q < 1) for v in k]
    rows = []
    for n in nums:
        r = d.rows[n]
        rows.append((n, r[1], r[2], r[3], r[4], r[5], f'{float(r[6]):.3f} kg' if float(r[6]) >= .1 else f'{float(r[6]) * 1000:.1f} g'))
    return s.table(x, y, [('RK1-', k[0]), ('Name', k[1]), ('Qty', k[2], 'c'), ('Material', k[3]), ('Process', k[4]), ('Finish', k[5]), ('Mass each', k[6], 'r')], rows, size, bold_first=True)


# ---------------------------------------------------------------- symbols of ISO 1101
def _sym(s, kind, x, y, h, color=BLACK):
    """Symbol in a square of side h with its lower left corner at x, y."""
    m = lambda a, b: (x + a * h, y + b * h)
    L = lambda *p, **k: s.line([m(*q) for q in p], .22, color, tag='gdt', **k)
    if kind == 'flat':
        L((.12, .28), (.68, .28), (.88, .72), (.32, .72), close=True)
    elif kind == 'par':
        L((.2, .2), (.5, .8)), L((.5, .2), (.8, .8))
    elif kind == 'perp':
        L((.15, .2), (.85, .2)), L((.5, .2), (.5, .82))
    elif kind == 'pos':
        s.circle(*m(.5, .5), .25 * h, .22, color, tag='gdt')
        L((.08, .5), (.92, .5)), L((.5, .08), (.5, .92))
    elif kind == 'prof':
        L(*[(.5 + .36 * math.cos(math.pi * i / 12), .25 + .42 * math.sin(math.pi * i / 12)) for i in range(13)], close=True)
    elif kind == 'line':
        L(*[(.5 + .36 * math.cos(math.pi * i / 12), .25 + .42 * math.sin(math.pi * i / 12)) for i in range(13)])
    elif kind == 'coax':
        s.circle(*m(.5, .5), .16 * h, .22, color, tag='gdt')
        s.circle(*m(.5, .5), .36 * h, .22, color, tag='gdt')
    elif kind == 'run':
        L((.2, .15), (.75, .85)), L((.75, .85), (.52, .72)), L((.75, .85), (.74, .57))


def gdt(s, x, y, kind, val, datum='', size=2.7, h=4.4):
    """Tolerance frame, lower left corner at x, y. Returns its width."""
    s.rect(x, y, x + h, y + h, .2, '#ffffff', tag='gdt')
    _sym(s, kind, x, y, h)
    x1 = x + h
    for v in (val, *datum.split()):
        w = width(v, size) + 1.8
        s.rect(x1, y, x1 + w, y + h, .2, '#ffffff', tag='gdt')
        s.text(x1 + w / 2, y + (h - size * .7) / 2, v, size, 'c')
        x1 += w
    return x1 - x


def datum(s, tip, at, letter):
    """Datum letter in a frame with a triangle on the surface."""
    (tx, ty), (x, y) = tip, at
    d = math.hypot(x - tx, y - ty)
    ux, uy = (x - tx) / d, (y - ty) / d
    s.line([tip, (tx + ux * 2.2 - uy * 1.3, ty + uy * 2.2 + ux * 1.3), (tx + ux * 2.2 + uy * 1.3, ty + uy * 2.2 - ux * 1.3)], .2, BLACK, None, True, BLACK, tag='gdt')
    s.line([(tx + ux * 2.2, ty + uy * 2.2), at], THIN, tag='gdt')
    s.rect(x - 2.4, y - 2.4, x + 2.4, y + 2.4, .25, '#ffffff', top=True, tag='gdt')
    s.text(x, y - 1.1, letter, 3.1, 'c', True, free=True)


def tight(s, x, y, w, rows, title='Tight tolerances and why', size=T_TAB, mark='T'):
    """rows: (where, value, reason). value: text, or (symbol, value, datum) with further entries after it. Marks run from T1."""
    if title:
        s.text(x, y - 3.2, title, 3.4, bold=True)
        y -= 5.2
    a, b = 9.0, max(30.0, w * .25)
    c = (w - a - b) * .40
    cols = [('Mark', a, 'c'), ('Where', c), ('Value', b), ('Why', w - a - b - c)]

    def cell(sh, i, j, cx, cy, cw, ch):
        if i < 0:
            return False
        if j == 0:
            sh.flag(f'{mark}{i + 1}', cx + cw / 2, cy + ch / 2, size=2.4)
            return True
        v = rows[i][1]
        if j == 2 and isinstance(v, tuple):
            if v[1]:
                gdt(sh, cx + .8, cy + ch - 4.9, *v[:3], size=size - .1, h=4.0)
            for k, q in enumerate(v[3:]):
                sh.text(cx + .9, cy + ch - 4.9 - 3.4 * (k + 1) + .5, q, size)
            return True
        return False
    data = []
    for i, (p, v, r) in enumerate(rows):
        n = 1.4 + (len(v) - 3 if isinstance(v, tuple) else 0)
        data.append((f'{mark}{i + 1}', p, v if isinstance(v, str) else _pad(math.ceil(n)), r))
    return s.table(x, y, cols, data, size, draw=cell, row_h=5.6)


def _pad(n):
    """Text for a cell that takes n lines. The cell is drawn by hand."""
    return '\n' * (n - 1) + ' '


def threads(s, x, y, w, rows, title='Threads and holes', size=T_TAB, cols=None):
    if title:
        s.text(x, y - 3.2, title, 3.4, bold=True)
        y -= 5.2
    return s.table(x, y, cols, rows, size)


CORE = None


def thread_of(r):
    """Name of the thread for the radius of a core hole, as hardware.py defines it."""
    global CORE
    if CORE is None:
        import hardware
        CORE = {round(v / 2, 3): k for k, v in hardware.CORE.items() if k[0] == 'M'}
    return CORE.get(round(r, 3))


def place_labels(s, items, size=2.5, color=BLACK, taken=None, reach=9.0, avoid=None):
    """Writes a short label beside each point. items: (x, y, label, radius on paper). Looks for a free place, clear of other labels and holes and, if possible, of the lines in avoid."""
    done = list(taken or [])
    pts = [(x, y, q) for x, y, _, q in items]
    for x, y, t, q in sorted(items, key=lambda i: (i[0], i[1])):
        w, h = width(t, size) + .8, size * 1.35
        best = None
        for ring in (0, 1.2, 2.4, 3.8, 5.4, reach):
            for k in range(16):
                a = math.pi * (k / 8 + .25)
                dx, dy = math.cos(a), math.sin(a)
                cx, cy = x + dx * (q + ring + .2 + w / 2), y + dy * (q + ring + .2 + h / 2)
                b = box(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)
                bad = sum(b.intersects(o) for o in done) * 10 + sum(math.hypot(max(abs(cx - u) - w / 2, 0), max(abs(cy - v) - h / 2, 0)) < z + .2 for u, v, z in pts) + (.5 if avoid is not None and avoid.intersects(b) else 0)
                if best is None or bad < best[0]:
                    best = (bad, cx, cy, b, ring, dx, dy)
                if bad == 0:
                    break
            if best[0] == 0:
                break
        _, cx, cy, b, ring, dx, dy = best
        done.append(b.buffer(.15))
        if ring > 2:
            s.line([(x + dx * q, y + dy * q), (cx - dx * w * .4, cy - dy * h * .4)], HAIR, color, tag='lead')
        s.text(cx, cy - size * .35, t, size, 'c', color=color, mask=True)
    return done
