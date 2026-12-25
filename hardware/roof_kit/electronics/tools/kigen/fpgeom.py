"""Footprint geometry (pads and courtyard) read straight from .kicad_mod files."""
import math

from .sexp import kid, kids, loads

_cache = {}


class Pad:
    __slots__ = ('num', 'type', 'shape', 'x', 'y', 'rot', 'w', 'h', 'layers', 'drill')

    def __init__(self, num, type_, shape, x, y, rot, w, h, layers, drill):
        self.num, self.type, self.shape = num, type_, shape
        self.x, self.y, self.rot, self.w, self.h = x, y, rot, w, h
        self.layers, self.drill = layers, drill

    @property
    def through(self):
        return self.type in ('thru_hole', 'np_thru_hole')


class FP:
    def __init__(self, path):
        with open(path, encoding='utf-8') as f:
            t = loads(f.read())
        self.path, self.name = path, str(t[1])
        self.smd = 'smd' in [str(a) for k in kids(t, 'attr') for a in k[1:]]
        self.pads = []
        for p in kids(t, 'pad'):
            at = [float(v) for v in kid(p, 'at')[1:]]
            size = [float(v) for v in kid(p, 'size')[1:]]
            dr = kid(p, 'drill')
            drill = max([float(v) for v in dr[1:] if not isinstance(v, list) and v != 'oval'] or [0]) if dr else 0
            self.pads.append(Pad(str(p[1]), str(p[2]), str(p[3]), at[0], at[1], at[2] if len(at) > 2 else 0,
                                 size[0], size[1], [str(v) for v in kid(p, 'layers')[1:]], drill))
        xs, ys = [], []
        for item in t:
            if not isinstance(item, list):
                continue
            lay = kid(item, 'layer')
            if not lay or 'CrtYd' not in str(lay[1]):
                continue
            if item[0] in ('fp_line', 'fp_rect', 'fp_arc'):
                for k in ('start', 'end', 'mid'):
                    q = kid(item, k)
                    if q:
                        xs.append(float(q[1])); ys.append(float(q[2]))
            elif item[0] == 'fp_circle':
                c, e = kid(item, 'center'), kid(item, 'end')
                r = math.hypot(float(e[1]) - float(c[1]), float(e[2]) - float(c[2]))
                xs += [float(c[1]) - r, float(c[1]) + r]; ys += [float(c[2]) - r, float(c[2]) + r]
            elif item[0] == 'fp_poly':
                for q in kids(kid(item, 'pts'), 'xy'):
                    xs.append(float(q[1])); ys.append(float(q[2]))
        px, py = [], []
        for p in self.pads:
            a = math.radians(p.rot)
            hw = (abs(p.w * math.cos(a)) + abs(p.h * math.sin(a))) / 2
            hh = (abs(p.w * math.sin(a)) + abs(p.h * math.cos(a))) / 2
            px += [p.x - hw, p.x + hw]; py += [p.y - hh, p.y + hh]
        self.has_courtyard = bool(xs)
        if not px:
            px, py = xs or [0], ys or [0]
        self.pad_box = (min(px), min(py), max(px), max(py))
        if xs:
            self.box = (min(min(xs), min(px)), min(min(ys), min(py)), max(max(xs), max(px)), max(max(ys), max(py)))
        else:
            b = self.pad_box
            self.box = (b[0] - .25, b[1] - .25, b[2] + .25, b[3] + .25)
        self.through = any(p.through for p in self.pads)


def load(path):
    if path not in _cache:
        _cache[path] = FP(path)
    return _cache[path]


def xform(x, y, at, rot, side):
    """Footprint-local point -> board point. KiCad: y down, rotation counter-clockwise,
    back side mirrored in x before rotation."""
    if side == 'bottom':
        x = -x
    a = math.radians(rot)
    c, s = math.cos(a), math.sin(a)
    return at[0] + x * c + y * s, at[1] - x * s + y * c


def box_at(box, at, rot, side):
    pts = [xform(x, y, at, rot, side) for x in (box[0], box[2]) for y in (box[1], box[3])]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return min(xs), min(ys), max(xs), max(ys)
