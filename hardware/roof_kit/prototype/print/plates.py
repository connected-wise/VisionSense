"""Pieces on the build plate: nesting, 3MF and STL files."""
import io
import math
import struct
import zipfile

import numpy as np
import shapely
from PIL import Image, ImageDraw
from scipy.signal import fftconvolve
from shapely import affinity

import printer as pr
from solids import *

GRID = 1.0              # mm, raster for the nesting
SPACE = 3.0             # mm between two brims
FREE = 5.0              # mm between two pieces without brim


class Plate:
    def __init__(s, stage, name, job, side):
        s.stage, s.name, s.job, s.side, s.items, s.no = stage, name, job, side, [], 0      # items: (piece, angle, x, y)

    @property
    def file(s):
        return f"{s.stage}-{s.no:02d}-{s.name.replace(' ', '-').replace(',', '')}.3mf"

    def matrices(s):
        for p, a, x, y in s.items:
            c, n = math.cos(math.radians(a)), math.sin(math.radians(a))
            yield p, np.array([[c, -n, 0, x], [n, c, 0, y], [0, 0, 1, 0.0]])

    def meshes(s):
        return [(p, p.m.transform(M)) for p, M in s.matrices()]


def brim(p):
    return pr.JOBS[p.job]['brim'] if p.brim is None else p.brim


def area(side):
    a = pr.PRINTER[side]
    m = pr.MARGIN
    return a['x'][0] + m, a['y'][0] + m, a['x'][1] - m, a['y'][1] - m


def _raster(poly, x0, y0, w, h, up=4):
    im = Image.new('1', (w * up, h * up))
    d = ImageDraw.Draw(im)
    for g in getattr(poly, 'geoms', [poly]):
        d.polygon([((x - x0) / GRID * up, (y - y0) / GRID * up) for x, y in g.exterior.coords], fill=1)
    return np.asarray(im).reshape(h, up, w, up).any((1, 3))


def tower_place(plate, w=60.0, gap=5.0):
    """Middle of a free square for the prime tower, in the area that both nozzles reach, or None. As near to the middle of the plate as it goes."""
    used = shapely.union_all([shadow(m).buffer(brim(p) + gap) for p, m in plate.meshes()])
    x0, y0, x1, y1 = area('both')
    h = w / 2 + 3.0                                      # brim of the tower
    best = None
    for x in np.arange(x0 + h, x1 - h + .1, 5.0):
        for y in np.arange(y0 + h, y1 - h + .1, 5.0):
            d = math.hypot(x - 175, y - 160)
            if (best is None or d < best[0]) and not used.intersects(shapely.box(x - h, y - h, x + h, y + h)):
                best = d, float(x), float(y)
    return best and [round(best[1]), round(best[2])]


def nest(pieces, stage, name, job, tower=0.0):
    """As few plates as possible. Tries the area that both nozzles reach, then the larger one of a single nozzle, and three orders of the pieces."""
    best = None
    for side in ('both', 'right', 'left'):
        if not all(pr.fits(p.size, side, brim=brim(p), gap=pr.JOBS[p.job]['gap'] if brim(p) else 0, tower=bool(tower)) for p in pieces):
            continue
        for order in (lambda t: -t[1].area, lambda t: -max(t[0].size[:2]), lambda t: (-round(t[0].size[2] / 40), -t[1].area)):
            r = _nest(pieces, stage, name, job, side, order, tower)
            if best is None or len(r) < len(best):
                best = r
            if len(best) == 1:
                return best
    if best is None:
        raise ValueError(f'{name}: a piece is too large for the printer: ' + ', '.join(f'{p.short} {p.size.round(0)}' for p in pieces))
    return best


def _nest(pieces, stage, name, job, side, order, tower=0.0, angles=(0, 90, 180, 270)):
    """Puts pieces (each as often as its count) on plates, each at the place that keeps the used area small. tower: strip at the right edge that stays free."""
    todo = []
    for p in pieces:
        b = brim(p)
        s = shadow(p.m).buffer(b + (SPACE if b else FREE) / 2, 8)
        s = shapely.union_all([shapely.Polygon(g.exterior) for g in getattr(s, 'geoms', [s])])
        todo += [(p, s)] * p.count
    todo.sort(key=order)
    x0, y0, x1, y1 = np.array(area(side)) + (.2, .2, -.2, -.2)
    x1 -= tower
    e = SPACE / 2                                        # the gap may hang over the edge
    W, H = int((x1 - x0 + 2 * e) / GRID), int((y1 - y0 + 2 * e) / GRID)
    plates, grids, shapes = [], [], {}
    for p, s in todo:
        best = None
        for k, (pl, occ) in enumerate(zip(plates, grids)):
            f = fftconvolve
            for a in angles:
                if (id(p), a) not in shapes:
                    q = affinity.rotate(s, a, origin=(0, 0))
                    bx = q.bounds
                    w, h = math.ceil((bx[2] - bx[0]) / GRID) + 1, math.ceil((bx[3] - bx[1]) / GRID) + 1
                    shapes[id(p), a] = _raster(q, bx[0], bx[1], w, h), bx
                r, bx = shapes[id(p), a]
                h, w = r.shape
                if h > H or w > W:
                    continue
                hit = f(occ.astype(np.float32), r[::-1, ::-1].astype(np.float32), 'valid') > .5
                ok = np.argwhere(~hit)
                if not len(ok):
                    continue
                used = np.argwhere(occ)
                uy, ux = (used.max(0) + 1) if len(used) else (0, 0)
                cost = np.maximum(uy, ok[:, 0] + h) * np.maximum(ux, ok[:, 1] + w) + .2 * (ok[:, 0] + ok[:, 1])
                i = int(np.argmin(cost))
                if best is None or cost[i] < best[0]:
                    best = cost[i], k, a, ok[i]
            if best:
                break
        if best is None:
            plates.append(Plate(stage, name, job, side))
            grids.append(np.zeros((H, W), bool))
            for a in angles:
                q = affinity.rotate(s, a, origin=(0, 0))
                bx = q.bounds
                w, h = math.ceil((bx[2] - bx[0]) / GRID) + 1, math.ceil((bx[3] - bx[1]) / GRID) + 1
                shapes[id(p), a] = _raster(q, bx[0], bx[1], w, h), bx
                if h <= H and w <= W and best is None:
                    best = 0, len(plates) - 1, a, (0, 0)
            if best is None:
                raise ValueError(f'{name}: {p.short} does not fit')
        _, k, a, (j, i) = best
        r, bx = shapes[id(p), a]
        grids[k][j:j + r.shape[0], i:i + r.shape[1]] |= r
        plates[k].items.append((p, a, x0 - e + i * GRID - bx[0], y0 - e + j * GRID - bx[1]))
    for pl in plates:                                    # to the middle of the reachable area
        b = shapely.union_all([affinity.translate(affinity.rotate(shadow(p.m).buffer(brim(p)), a, origin=(0, 0)), x, y) for p, a, x, y in pl.items]).bounds
        dx, dy = (x0 + x1 - b[0] - b[2]) / 2, (y0 + min(y1, pr.PRINTER['clump_zone'][1] if b[3] - b[1] < pr.PRINTER['clump_zone'][1] - y0 else y1) - b[1] - b[3]) / 2
        pl.items = [(p, a, x + dx, y + dy) for p, a, x, y in pl.items]
    if len(plates) > 1:
        for i, pl in enumerate(plates):
            pl.name = f'{name} {i + 1}'
    return plates


# ------------------------------------------------------------------ files
TYPES = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
         '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
RELS = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" '
        'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
STAMP = (2026, 1, 1, 0, 0, 0)                            # fixed time, so that the same model gives the same file


def _put(z, name, data):
    i = zipfile.ZipInfo(name, STAMP)
    i.compress_type = zipfile.ZIP_DEFLATED
    z.writestr(i, data, zipfile.ZIP_DEFLATED, 9)


def write_3mf(path, title, objects):
    """objects: (name, mesh, [3 x 4 matrices]). Millimetres. One object for each piece, one build item for each place."""
    o = ['<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">\n',
         f'<metadata name="Title">{title}</metadata>\n<resources>\n']
    b = []
    for i, (n, m, Ms) in enumerate(objects, 1):
        v, f = arrays(m)
        n = n.replace('&', 'and').replace('"', '').replace('<', '')
        o.append(f'<object id="{i}" type="model" name="{n}"><mesh><vertices>')
        o.append(''.join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in v.tolist()))
        o.append('</vertices><triangles>')
        o.append(''.join(f'<triangle v1="{x}" v2="{y}" v3="{z}"/>' for x, y, z in f.tolist()))
        o.append('</triangles></mesh></object>\n')
        for M in Ms:
            t = ' '.join(f'{x:.6g}' for x in np.asarray(M).T.ravel())
            b.append(f'<item objectid="{i}" transform="{t}"/>')
    o.append('</resources>\n<build>' + ''.join(b) + '</build>\n</model>\n')
    with zipfile.ZipFile(path, 'w') as z:
        _put(z, '[Content_Types].xml', TYPES)
        _put(z, '_rels/.rels', RELS)
        _put(z, '3D/3dmodel.model', ''.join(o))


def read_3mf(path):
    """[(name, mesh, [matrices])] of a file from write_3mf. Reads the text itself, so that the check does not depend on the objects that wrote it."""
    import xml.etree.ElementTree as E
    with zipfile.ZipFile(path) as z:
        r = E.fromstring(z.read('3D/3dmodel.model'))
    q = '{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}'
    ob = {}
    for o in r.iter(q + 'object'):
        v = np.array([[float(e.get(k)) for k in 'xyz'] for e in o.iter(q + 'vertex')])
        f = np.array([[int(e.get(k)) for k in ('v1', 'v2', 'v3')] for e in o.iter(q + 'triangle')])
        ob[o.get('id')] = o.get('name'), v, f, []
    for e in r.iter(q + 'item'):
        t = np.array([float(x) for x in e.get('transform').split()]).reshape(4, 3).T
        ob[e.get('objectid')][3].append(t)
    return list(ob.values())


def stl(m, title=''):
    v, f = arrays(m)
    p = v[f].astype('<f4')
    n = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
    n /= np.linalg.norm(n, axis=1)[:, None] + 1e-30
    r = np.zeros(len(f), dtype=[('n', '<f4', 3), ('p', '<f4', (3, 3)), ('a', '<u2')])
    r['n'], r['p'] = n, p
    return title.encode()[:80].ljust(80) + struct.pack('<I', len(f)) + r.tobytes()


def read_stl(data):
    r = np.frombuffer(data, dtype=[('n', '<f4', 3), ('p', '<f4', (3, 3)), ('a', '<u2')], offset=84)
    return r['p'].reshape(-1, 3).astype(float), np.arange(len(r) * 3).reshape(-1, 3)


def write_zip(path, files):
    with zipfile.ZipFile(path, 'w') as z:
        for n, d in files:
            _put(z, n, d)
