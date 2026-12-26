"""A piece for the printer, its place in the pod, joints, holes and texts."""
import math

import numpy as np

import printer as pr
from solids import *
from solids import _font                                 # noqa: F401
from pictures import _raster

DOWN, UP = (0, 0, -1), (0, 0, 1)


def turn_to(down):
    """Matrix that turns the direction down to the build plate."""
    d = np.asarray(down, float)
    d /= np.linalg.norm(d)
    a = -d                                               # goes to +z
    if a[2] > 1 - 1e-9:
        return np.eye(3)
    if a[2] < -1 + 1e-9:
        return np.diag([1.0, -1.0, -1.0])
    v = np.cross(a, (0, 0, 1))
    c = a[2]
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    R = np.eye(3) + K + K @ K / (1 + c)
    return np.where(abs(R - np.round(R)) < 1e-12, np.round(R), R)


class Piece:
    """m: closed mesh in the frame of the pod. down: direction that lies on the plate. more: further places of the same piece, as 3 x 4 matrices that start from the first place.
    src: names of the CAD parts that it stands for. skip: volumes in which it differs from the CAD part on purpose. sink: so much is cut off at the plate, so that a slightly bent face gets a flat foot."""

    def __init__(s, stage, pid, letter, title, m, job, down=DOWN, spin=None, more=(), src=(), note='', text=True, faces=None, support=False, group='', plate=None, brim=None, skip=(), sink=0.0):
        s.stage, s.pid, s.letter, s.title, s.job, s.note, s.support, s.group, s.plate, s.brim, s.sink = stage, pid, letter, title, job, note, support, group, plate, brim, sink
        s.others = [(m2, R, k, dict(stage=stage, pid=pid, letter=letter, title=title, job=job, down=tuple(R @ np.asarray(down, float)), spin=spin, src=src, note=note, text=text, faces=faces, support=support, group=group, plate=plate, brim=brim, skip=skip, sink=sink)) for m2, R, k in getattr(more, 'others', ())]
        s.src, s.more, s.skip = list(src), [np.asarray(x, float) for x in more], list(skip)
        if spin is None:                                 # turn the piece square to the plate when that makes it smaller
            q = shadow(m.transform(np.column_stack([turn_to(down), np.zeros(3)])))
            r = np.array(q.minimum_rotated_rectangle.exterior.coords)
            b = q.bounds
            e = r[1] - r[0]
            spin = -math.degrees(math.atan2(e[1], e[0])) if q.minimum_rotated_rectangle.area < .9 * (b[2] - b[0]) * (b[3] - b[1]) else 0.0
        a = math.radians(spin)
        s.R = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]) @ turn_to(down)
        q = m.transform(np.column_stack([s.R, np.zeros(3)])).simplify(.004)
        if sink:
            q = max(q.split_by_plane((0, 0, 1), q.bounding_box()[2] + sink)[0].decompose(), key=lambda c: c.volume())
        x0, y0, z0, x1, y1, z1 = q.bounding_box()
        s.t = -np.array([(x0 + x1) / 2, (y0 + y1) / 2, z0])
        s.m = q.translate(tuple(s.t))
        s.size = np.array([x1 - x0, y1 - y0, z1 - z0])
        s.plain, s.text, s.faces = s.m, text, faces or 'bt'
        s.retext()

    def retext(s):
        s.m, s.mark, s.label = s.plain, '', None
        if s.text:
            s.m, s.mark = engrave(s.plain, s.short if s.text is True else s.text, s.faces)
            if s.mark:
                s.label = [round(float(x), 2) for x in (s.plain - s.m).bounding_box()]      # box round the text, for the check

    @property
    def short(s):
        return f"{s.pid.replace('RK1-', '')}{'-' if s.letter else ''}{s.letter}"

    @property
    def name(s):
        """Name of the file."""
        return f"{s.stage}_{s.pid}{'-' + s.letter if s.letter else ''}"

    @property
    def count(s):
        return 1 + len(s.more)

    @property
    def matrix(s):
        """From the frame of the plate back to the first place in the pod."""
        return np.column_stack([s.R.T, -s.R.T @ s.t])

    def cut_off(s):
        """Volumes in the pod that the flat foot takes away, at all places of the piece."""
        x, y = s.size[:2] / 2 + 1
        b = box(-x, -y, -s.sink - .1, x, y, .05).transform(s.matrix)
        return [b] + [b.transform(M) for M in s.more]

    def placed(s):
        """The mesh at all its places in the pod."""
        m = s.m.transform(s.matrix)
        return [m] + [m.transform(x) for x in s.more]


def move_by(d):
    return np.column_stack([np.eye(3), d])


def spin_z(deg, about=(0, 0)):
    a = math.radians(deg)
    R = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    p = np.array([*about, 0.0])
    return np.column_stack([R, p - R @ p])


def same(a, b, tol=.02):
    """3 x 4 matrix that brings mesh a onto mesh b with a turn about z and a shift, or None."""
    if abs(a.volume() - b.volume()) > tol * a.volume():
        return None
    ba, bb = np.array(a.bounding_box()), np.array(b.bounding_box())
    ca, cb = (ba[:3] + ba[3:]) / 2, (bb[:3] + bb[3:]) / 2
    best = None
    for k in (0, 180, 90, 270):
        M = spin_z(k)
        M[:, 3] = cb - M[:, :3] @ ca
        c = a.transform(M)
        if np.allclose(c.bounding_box(), bb, atol=.15):
            d = a.volume() + b.volume() - 2 * (c ^ b).volume()                 # the best of the four, not the first that is good enough
            if d < tol * a.volume() and (best is None or d < best[0] - 1e-3 * a.volume()):
                M[np.abs(M) < 1e-12] = 0
                best = d, M
    return best and best[1]


class Kinds(list):
    """Places of the copies of the first mesh. others: meshes that are not equal to it, each with its turn against the first one and with the places of its own copies."""
    others = ()


def nearest_turn(a, b):
    """The one of the four turns about z that brings a closest to b."""
    ca, cb = (np.array(x.bounding_box()).reshape(2, 3).mean(0) for x in (a, b))
    lap = lambda k: (a.translate(tuple(-ca)).rotate((0, 0, k)).translate(tuple(cb)) ^ b).volume()
    return spin_z(max((0, 180, 90, 270), key=lap))[:, :3]


def equal(ms):
    """Places of further copies for a list of meshes that should be the same. When the CAD model makes them different, expand() turns them into several kinds."""
    kinds = []
    for m in ms:
        for first, places in kinds:
            M = same(first, m)
            if M is not None:
                places.append(M)
                break
        else:
            kinds.append((m, []))
    out = Kinds(kinds[0][1])
    out.others = [(m, nearest_turn(ms[0], m), q) for m, q in kinds[1:]]
    return out


def side(m):
    """Words for the place of a mesh in the pod."""
    x, y, _ = np.array(m.bounding_box()).reshape(2, 3).mean(0)
    return ' '.join(w for w in ('front' if x > 30 else 'rear' if x < -30 else '', 'left' if y > 5 else 'right' if y < -5 else '') if w) or 'middle'


def expand(ps):
    """Makes a piece of its own for each kind of a part that is not the same at all places. The kinds get numbers behind the letter: 101-E1, 101-E2."""
    out = []
    for p in ps:
        if not p.others:
            out.append(p)
            continue
        kinds = [p] + [Piece(m=m, more=k, **a) for m, _, k, a in p.others]
        for i, q in enumerate(kinds, 1):
            where = sorted({side(x) for x in q.placed()})
            q.note = '; '.join(t for t in (q.note, f'kind {i} of {len(kinds)}, place: {", ".join(where)}') if t)
            q.letter = f'{q.letter}{i}'
            q.others = []
            q.retext()
        print(f'  {p.pid}: {len(kinds)} kinds of "{p.title}"')
        out += kinds
    return out


# ------------------------------------------------------------------ texts
def _views(m):
    """For the faces b (on the plate), t (top) and the four sides: height map towards the eye on a grid of 0.5 mm, with the frame of the map."""
    v, f = arrays(m)
    for k, n, x in (('b', (0, 0, -1), (-1, 0, 0)), ('t', (0, 0, 1), (1, 0, 0)), ('f', (0, -1, 0), (1, 0, 0)), ('k', (0, 1, 0), (-1, 0, 0)), ('l', (-1, 0, 0), (0, -1, 0)), ('r', (1, 0, 0), (0, 1, 0))):
        n, x = np.array(n, float), np.array(x, float)
        y = np.cross(n, x)
        p = np.stack([v @ x, v @ y, v @ n], 1)
        lo = p[:, :2].min(0) - 1
        W, H = np.ceil((p[:, :2].max(0) + 1 - lo) / .5).astype(int) + 1
        p[:, :2] = (p[:, :2] - lo) / .5
        z, _ = _raster(p, f, np.zeros(len(f), np.int64), int(W), int(H))
        yield k, n, x, y, lo, z


def engrave(m, s, faces='bt', depth=.4, sizes=(9, 7, 5.5, 4.5, 3.8, 3.2), behind=.9):
    """Sinks a text into a flat face that has room for it. faces: letters of the faces in the order of choice. Returns the mesh and the place, or '' when no face has room."""
    V = {k: r for k, *r in _views(m)}
    for size in sizes:
        t, w, h = text(s, size, depth + 1)
        for k in faces:
            n, x, y, lo, z = V[k]
            for turned in (0, 1):
                a, b = (w, h) if not turned else (h, w)
                iw, ih = int((a + 2.4) / .5), int((b + 2.4) / .5)
                if iw >= z.shape[1] or ih >= z.shape[0]:
                    continue
                q = np.where(z < -1e20, -1e6, z)
                d = (abs(np.diff(q, axis=0, append=q[-1:])) > .012) | (abs(np.diff(q, axis=1, append=q[:, -1:])) > .012) | (q < -1e5)      # not flat here
                c = np.pad(np.cumsum(np.cumsum(d, 0), 1), ((1, 0), (1, 0)))
                bad = c[ih:, iw:] - c[:-ih, iw:] - c[ih:, :-iw] + c[:-ih, :-iw]
                ok = np.argwhere(bad == 0)
                if not len(ok):
                    continue
                mid = np.array(z.shape) / 2 - np.array([ih, iw]) / 2
                ok = ok[np.argsort(abs(ok - mid).sum(1))]
                for j, i in ok[::max(1, len(ok) // 60)]:
                    e = q[j + ih // 2, i + iw // 2]
                    o = x * (lo[0] + (i + iw / 2) * .5) + y * (lo[1] + (j + ih / 2) * .5) + n * e
                    xx = y if turned else x
                    room = place(box(-w / 2 - .4, -h / 2 - .4, -depth - (behind if m.bounding_box()[5] > 1.3 else .5), w / 2 + .4, h / 2 + .4, 0), o, xx, n)
                    if (room - m).volume() > .02 * room.volume():
                        continue
                    return m - place(t, o - n * depth, xx, n), f'{k} {size:g}'
    return m, ''


# ------------------------------------------------------------------ joints
KEY = pr.JOINT['key']


def _bow(grow=0.0):
    """Outline of a bow tie key along x, middle at 0."""
    L, n, h = KEY['length'] / 2, KEY['neck'] / 2, KEY['head'] / 2
    p = [(-L, -h), (0, -n), (L, -h), (L, h), (0, n), (-L, h)]
    c = CrossSection([np.array(p)])
    return c.offset(grow, JoinType.Miter, 4.0) if grow else c


def key_piece():
    return Manifold.extrude(_bow(), KEY['thick'])


def key_pocket(p, along, z, up=1):
    """Pocket for a key across a seam. along: angle of the key in the plan. z: face from which the pocket goes in, up: direction into the part."""
    m = Manifold.extrude(_bow(pr.FIT['key']), KEY['depth'] + 1).rotate((0, 0, along))
    return m.translate((*p, z - 1 if up > 0 else z - KEY['depth']))


def key_places(m, axis, c, lo, hi, z, up=1, floor=3.6, pitch=None, keep=()):
    """Places of keys along a seam where the part is solid round the pocket. axis: 'x' for a cut at x = c. floor: thickness that must be there. keep: points and radii to stay away from."""
    pitch = pitch or KEY['pitch']
    a = 0 if axis == 'x' else 90
    good = []
    e = _bow(2.0)
    for v in np.arange(lo + KEY['head'] / 2 + 3, hi - KEY['head'] / 2 - 2.9, 2.0):
        p = (c, v) if axis == 'x' else (v, c)
        t = Manifold.extrude(e, floor).rotate((0, 0, a)).translate((*p, z if up > 0 else z - floor))
        if (t - m).volume() < .01 * t.volume() and all(math.hypot(p[0] - q[0], p[1] - q[1]) > r + 14 for q, r in keep):
            good.append(v)
    out = []
    n = max(1, round((hi - lo) / pitch))
    for i in range(n):
        w = lo + (i + .5) * (hi - lo) / n
        q = [v for v in good if abs(v - w) < pitch * .48 and all(abs(v - o) > KEY['head'] + 8 for o in out)]
        if q:
            out.append(float(min(q, key=lambda v: abs(v - w))))
    return [(c, v) if axis == 'x' else (v, c) for v in out], a


def halves(m, axis, c, laps=(), end=.3, gap=None):
    """Cut at axis = c. laps: boxes (lo, hi) in the frame of the pod: there the outer part of the wall of the lower side goes on over the cut (side = -1) or that of the upper side (side = 1).
    Returns the lower and the upper piece."""
    gap = pr.FIT['key'] if gap is None else gap
    n = {'x': (1, 0, 0), 'y': (0, 1, 0), 'z': (0, 0, 1)}[axis]
    hi_, lo_ = m.split_by_plane(n, c)
    for lo, hi, side in laps:
        t = box(*lo, *hi) ^ m
        g = [end if k == 'xyz'.index(axis) else gap for k in range(3)]
        w = box(*(np.array(lo) - g), *(np.array(hi) + g))
        if side < 0:
            lo_, hi_ = lo_ + (t ^ hi_), hi_ - w
        else:
            lo_, hi_ = lo_ - w, hi_ + (t ^ lo_)
    return lo_, hi_


# ------------------------------------------------------------------ holes
def redrill(m, p, axis, old, new, depth, sign=1):
    """Fill a hole and drill it again. p: point on the face, the hole goes from there along sign x axis."""
    if old and old > new:
        m = m + cyl(p, old / 2 + .05, sign * depth, axis)
    return m - cyl(np.array(p) - sign * .5 * np.array({'x': (1, 0, 0), 'y': (0, 1, 0), 'z': (0, 0, 1)}[axis]), new / 2, sign * (depth + .5), axis)


HEAD = {'M3': 6.0, 'M4': 8.0, 'M5': 10.0, 'M6': 12.0}    # countersunk heads, ISO 10642 (M)


def screw_hole(p, sign, size, length, head='csk', sink=0.0):
    """Tool for a screw along z: free hole with a seat for the head at p. sign: direction of the screw."""
    r, h = pr.HOLE[size] / 2, HEAD[size] / 2 + .2
    t = cyl(p, r, sign * length) + cyl((p[0], p[1], p[2] - sign * 40), h, sign * (40 + sink))
    if head == 'csk':
        t += cyl((p[0], p[1], p[2] + sign * (sink - .01)), h, sign * (h - r), 'z', r)
    return t


def solid_at(m, p, r, z0, z1):
    """Share of a cylinder that lies in the part."""
    c = cyl((*p, z0), r, z1 - z0)
    return (c ^ m).volume() / c.volume()
