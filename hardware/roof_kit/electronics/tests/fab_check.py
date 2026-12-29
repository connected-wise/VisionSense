"""Fabrication data of the finished boards against the board files. No KiCad needed for the main part.

    python fab_check.py                   all boards
    python fab_check.py rk-net rk-nav     some boards
    python fab_check.py --replot DIR      also compare the zips with a fresh plot in DIR/<board>/, made with
                                          kicad-cli pcb export gerbers and kicad-cli pcb export drill, see signal-and-fab.md
    python fab_check.py --json FILE       write every number to a JSON file

Checks: gerber and drill files in fab/*-gerbers.zip against the .kicad_pcb file, smallest features against the capability of
common makers, solder mask bridges, paste on vias, fiducials, parts at the edge, BOM and placement lists.
Needs numpy, shapely and signal_integrity.py (parser). Exit code 1 if a zip does not match its
board, a list has a wrong or double entry, or a feature is outside what common makers list.
"""
import argparse
import collections
import csv
import io
import json
import math
import os
import re
import sys
import zipfile

import numpy as np
from shapely.geometry import LineString, MultiPoint, Point, Polygon, box
from shapely.ops import polygonize, unary_union
from shapely.strtree import STRtree

import signal_integrity as si

HERE = os.path.dirname(os.path.abspath(__file__))
ELEC = os.path.dirname(HERE)
BOARDS = si.BOARDS

# Limits of common makers for multilayer boards, from search excerpts of December 2026 (sources in signal-and-fab.md), mm.
# usual: what a prototype order gets without questions. special: listed by some makers, asked for or paid extra.
# aspect: board thickness / drill. inner: hole wall to other copper on an inner layer. holes: hole wall to hole wall.
CLASSES = {
    'usual': dict(track=0.10, gap=0.10, drill=0.20, ring=0.125, aspect=8.0, inner=0.20, holes=0.25, web=0.10),
    'special': dict(track=0.09, gap=0.09, drill=0.15, ring=0.05, aspect=12.0, inner=0.15, holes=0.20, web=0.07),
}
HEAVY = {'usual': 0.20, 'special': 0.15}                # smallest track and gap with 70 um copper


# ---------------------------------------------------------------- gerber and drill reader
class Gerber:
    """Flashes, draws and regions of one layer. Enough of the format for the files KiCad writes."""

    def __init__(self, text):
        self.attr = dict(re.findall(r'%TF\.(\w+),([^*]*)\*%', text))
        self.ap, self.flash, self.draw, self.region = {}, [], [], []
        m = re.search(r'%FSLAX(\d)(\d)Y\d\d\*%', text)
        k = 10 ** -int(m.group(2))
        x = y = 0.0
        cur, reg, pts, mode, dark = None, False, [], 1, True
        for ln in re.split(r'\*%?\s*%?', re.sub(r'%AM.*?\*%', '', text, flags=re.S)):
            ln = ln.strip().lstrip('%')
            if ln.startswith('ADD'):
                q = re.match(r'ADD(\d+)([A-Za-z_][\w]*),?(.*)', ln)
                self.ap[int(q.group(1))] = (q.group(2), [float(v) for v in q.group(3).split('X') if v])
            elif ln.startswith('LP'):
                dark = ln[2] == 'D'
            elif ln == 'G36':
                reg, pts = True, []
            elif ln == 'G37':
                if len(pts) > 2:
                    self.region.append((pts, dark))
                reg, pts = False, []
            elif re.fullmatch(r'D\d{2,}', ln):
                cur = int(ln[1:])
            elif ln in ('G01', 'G02', 'G03'):
                mode = int(ln[2])
            else:
                q = re.fullmatch(r'(?:G0?([123]))?(?:X(-?\d+))?(?:Y(-?\d+))?(?:I(-?\d+))?(?:J(-?\d+))?D0([123])', ln)
                if not q:
                    continue
                if q.group(1):
                    mode = int(q.group(1))
                nx, ny = (int(q.group(2)) * k if q.group(2) else x), (int(q.group(3)) * k if q.group(3) else y)
                op = q.group(6)
                if op == '3':
                    self.flash.append((nx, ny, cur, dark))
                elif op == '1':
                    if reg:
                        pts.append((nx, ny))
                    else:
                        self.draw.append((x, y, nx, ny, cur, dark))
                elif reg:
                    if len(pts) > 2:
                        self.region.append((pts, dark))
                    pts = [(nx, ny)]
                x, y = nx, ny


def read_drill(text):
    tools, out, cur = {}, [], None
    for ln in text.splitlines():
        m = re.match(r'T(\d+)C([\d.]+)', ln)
        if m:
            tools[int(m.group(1))] = float(m.group(2))
        elif re.fullmatch(r'T\d+', ln):
            cur = int(ln[1:])
        elif ln.startswith('X') or ln.startswith('G00X') or 'G85' in ln:
            q = re.findall(r'X(-?[\d.]+)Y(-?[\d.]+)', ln)
            if 'G85' in ln:
                out.append((float(q[0][0]), float(q[0][1]), tools[cur], (float(q[1][0]), float(q[1][1]))))
            elif q and not ln.startswith('G00'):
                out.append((float(q[0][0]), float(q[0][1]), tools[cur], None))
            elif q:
                start = q[0]
        elif ln.startswith('G01X'):
            q = re.findall(r'X(-?[\d.]+)Y(-?[\d.]+)', ln)
            out.append((float(start[0]), float(start[1]), tools[cur], (float(q[0][0]), float(q[0][1]))))
    return tools, out


def outline(b):
    """Board outline and inner cut-outs as polygons from the Edge.Cuts shapes."""
    lines = []
    for p in b.edge:
        for a, c in zip(p, p[1:]):
            if math.dist(a, c) > 1e-6:
                lines.append(LineString([(round(a[0], 3), round(a[1], 3)), (round(c[0], 3), round(c[1], 3))]))
    polys = sorted(polygonize(unary_union(lines)), key=lambda g: -g.area)
    if not polys:
        return None, []
    outer = Polygon(polys[0].exterior)
    return outer, [q for q in polys[1:]]


def key(x, y, st=0.01):
    return round(x / st), round(y / st)


def match(a, b, tol=0.012):
    """Points of a that have no partner in b, both lists of (x, y, size)."""
    d = collections.defaultdict(list)
    for q in b:
        d[key(q[0], q[1], 0.05)].append(q)
    miss = []
    for q in a:
        i, j = key(q[0], q[1], 0.05)
        ok = False
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                for r in d.get((i + di, j + dj), ()):
                    if abs(r[0] - q[0]) < tol and abs(r[1] - q[1]) < tol and abs(r[2] - q[2]) < tol:
                        ok = True
        if not ok:
            miss.append(q)
    return miss


def check_gerbers(b, rep):
    name = b.name
    z = zipfile.ZipFile(os.path.join(ELEC, name, 'fab', name + '-gerbers.zip'))
    files = {n.split('/')[-1]: z.read(n).decode('latin-1') for n in z.namelist()}
    lay = {}
    for n, t in files.items():
        m = re.search(r'%TF\.FileFunction,([^*]*)\*%', t[:3000])
        if m and n.lower().split('.')[-1] not in ('gbrjob', 'drl') and 'drl_map' not in n:
            lay[m.group(1)] = (n, Gerber(t))
    cu = sorted((k for k in lay if k.startswith('Copper')), key=lambda k: int(re.search(r'L(\d+)', k).group(1)))
    rep['copper layers'] = f'{len(cu)} in the zip, {len(b.copper)} in the board file'
    ok = len(cu) == len(b.copper)
    need = ['Soldermask,Top', 'Soldermask,Bot', 'Paste,Top', 'Paste,Bot', 'Legend,Top', 'Legend,Bot', 'Profile,NP']
    rep['missing layers'] = [k for k in need if k not in lay]
    # copper: flashes of pads and vias, drawn track length
    res = {}
    for l, k in zip(b.copper, cu):
        g = lay[k][1]
        want = [(v.x, -v.y, v.d) for v in b.vias if not v.free]       # KiCad may leave out unused rings on inner layers
        have = [(x, y, g.ap[c][1][0]) for x, y, c, d in g.flash if g.ap[c][0] == 'C']
        mv = len(match(want, have))
        pads = [(p.x, -p.y, 0) for p in b.pads if l in p.layers and p.shape != 'custom' and p.kind != 'np_thru_hole']
        havep = [(x, y, 0) for x, y, c, d in g.flash]
        # custom pads and rotated shapes are drawn as regions, look for the centre inside one
        mp = match(pads, havep, 0.02)
        tr = sum(math.dist(a, c) for t in b.tracks if t.layer == l and not t.arc for a, c in zip(t.pts, t.pts[1:]))
        wd = collections.Counter()
        for x0, y0, x1, y1, c, d in g.draw:
            wd[round(g.ap[c][1][0], 3)] += math.dist((x0, y0), (x1, y1))
        ends = collections.defaultdict(list)
        for x0, y0, x1, y1, c, d in g.draw:
            for s, e in (((x0, y0), (x1, y1)), ((x1, y1), (x0, y0))):
                ends[key(*s, 0.05)].append((*s, *e))

        def drawn(p, q):
            i, j = key(*p, 0.05)
            return any(math.dist(p, r[:2]) < 0.002 and math.dist(q, r[2:]) < 0.002 for u in (-1, 0, 1) for v in (-1, 0, 1) for r in ends.get((i + u, j + v), ()))
        segs = [t for t in b.tracks if t.layer == l and not t.arc]
        ms = [t for t in segs if math.dist(*t.pts) > 0.005 and not drawn((t.pts[0][0], -t.pts[0][1]), (t.pts[1][0], -t.pts[1][1]))]
        za = sum(q.area for (n, zl), gg in b.zones.items() if zl == l for q in gg)
        ra = sum(Polygon(p).buffer(0).area for p, d in g.region if d and len(p) > 2)
        res[l] = dict(vias_missing=mv, pads_missing=len(mp), tracks=len(segs), tracks_missing=len(ms), zone_mm2=round(za), region_mm2=round(ra), pad_examples=[tuple(round(v, 2) for v in q[:2]) for q in mp[:3]])
        ok &= mv == 0 and len(ms) == 0
    rep['copper against the board file'] = res
    # outline
    outer, holes = outline(b)
    g = lay['Profile,NP'][1]
    xs = [v for d in g.draw for v in (d[0], d[2])]
    ys = [-v for d in g.draw for v in (d[1], d[3])]
    bb = outer.bounds
    rep['outline'] = dict(board=[round(v, 3) for v in bb], gerber=[round(v, 3) for v in (min(xs), min(ys), max(xs), max(ys))], size=[round(bb[2] - bb[0], 2), round(bb[3] - bb[1], 2)], cutouts=len(holes))
    ok &= max(abs(a - c) for a, c in zip(bb, (min(xs), min(ys), max(xs), max(ys)))) < 0.01
    # drills
    pth, npth = (read_drill(next(t for n, t in files.items() if n.endswith(e))) for e in ('-PTH.drl', 'NPTH.drl'))
    pt = [q for q in pth[1]]
    want = [(v.x, -v.y, v.drill) for v in b.vias] + [(p.x, -p.y, p.drill) for p in b.pads if p.drill and p.kind == 'thru_hole' and not p.slot]
    wantn = [(p.x, -p.y, p.drill) for p in b.pads if p.drill and p.kind == 'np_thru_hole' and not p.slot]
    slots = [p for p in b.pads if p.slot]
    a1, a2 = match(want, [q[:3] for q in pt]), match([q[:3] for q in pt if q[3] is None], want)
    n1, n2 = match(wantn, [q[:3] for q in npth[1]]), match([q[:3] for q in npth[1] if q[3] is None], wantn)
    rep['drill'] = dict(pth_file=len(pt), pth_board=len(want), npth_file=len(npth[1]), npth_board=len(wantn), slots_board=len(slots), slots_file=sum(q[3] is not None for q in pt + npth[1]),
                        not_in_file=len(a1) + len(n1), not_in_board=len(a2) + len(n2), sizes={str(t): sum(1 for q in pt if q[2] == t) for t in sorted(pth[0].values())},
                        sizes_npth={str(t): sum(1 for q in npth[1] if q[2] == t) for t in sorted(npth[0].values())})
    ok &= not (a1 or a2 or n1 or n2)
    job = json.loads(next(t for n, t in files.items() if n.endswith('.gbrjob')))
    rep['job file'] = {k: job['GeneralSpecs'].get(k) for k in ('LayerNumber', 'BoardThickness', 'Finish', 'ImpedanceControlled', 'Size')}
    rep['created'] = job['Header']['CreationDate']
    rep['gerbers match the board file'] = bool(ok)
    return files, lay


def replot(files, folder):
    """Compare the files of the zip with freshly plotted ones, without dates and comments. Returns the files that differ."""
    clean = lambda s: sorted(l for l in s.splitlines() if not re.search(r'CreationDate|^G04|^;|ProjectId', l))
    new = {n: open(os.path.join(folder, n), encoding='latin-1').read() for n in os.listdir(folder)}
    out = {}
    for n, s in files.items():
        if n.endswith(('.gbrjob', '.txt')) or 'drl_map' in n:      # job file, order notes, drill map
            continue
        if n not in new:
            out[n] = 'not in the fresh plot'
        elif clean(s) != clean(new[n]):
            c = collections.Counter(clean(s))
            c.subtract(collections.Counter(clean(new[n])))
            out[n] = f'{sum(abs(v) for v in c.values())} lines differ'
    return out or 'the same'


# ---------------------------------------------------------------- features
def smallest(b, rep):
    """Smallest track, gap, ring, drill, and copper around holes. Distances by search tree, all pairs of different nets."""
    r = {}
    outer, holes = outline(b)
    edge = unary_union([outer.exterior] + [h.exterior for h in holes])
    tw = {}
    for t in b.tracks:
        k = 'outer' if t.layer in ('F.Cu', 'B.Cu') else 'inner'
        if k not in tw or t.width < tw[k][0]:
            tw[k] = (t.width, t.layer, t.net, [round(v, 2) for v in t.pts[0]])
    r['track'] = tw
    gap, count = {}, collections.Counter()
    for l in b.copper:
        tree, geo, info = b.trees[l]
        best = (9, None)
        k = 'outer' if l in ('F.Cu', 'B.Cu') else 'inner'
        lim = 0.2
        i, j = tree.query(geo, predicate='dwithin', distance=lim)
        q = i < j
        i, j = i[q], j[q]
        nets = np.array([x[1] for x in info], object)
        q = nets[i] != nets[j]
        i, j = i[q], j[q]
        # unconnected pads have no net or a private one: both count as different, except the same pad drawn twice
        d = si.shapely.distance(geo[i], geo[j]) if len(i) else np.array([])
        for dd, u, v in zip(d, i, j):
            if info[u][0] == 'pad' and info[v][0] == 'pad' and info[u][2].split('.')[0] == info[v][2].split('.')[0] and dd < 1e-6:
                continue
            count[(l, round(float(dd), 3))] += 1
            if dd < best[0]:
                c = geo[u].centroid if geo[u].area < geo[v].area else geo[v].centroid
                best = (float(dd), f'{info[u][0]} {info[u][1]} {info[u][2]} / {info[v][0]} {info[v][1]} {info[v][2]}', [round(c.x, 2), round(c.y, 2)])
        # filled areas
        zb = (9, None)
        for n, poly in b.plane[l].items():
            i = tree.query(poly, predicate='dwithin', distance=lim)
            i = i[np.array([info[x][1] != n for x in i], bool)] if len(i) else i
            if len(i):
                d = si.shapely.distance(geo[i], poly)
                m = int(np.argmin(d))
                if d[m] < zb[0]:
                    c = geo[i[m]].centroid
                    zb = (float(d[m]), f'area {n} / {info[i[m]][0]} {info[i[m]][1]} {info[i[m]][2]}', [round(c.x, 2), round(c.y, 2)])
        ns = list(b.plane[l].items())
        for u in range(len(ns)):
            for v in range(u + 1, len(ns)):
                d = ns[u][1].distance(ns[v][1])
                if d < zb[0]:
                    zb = (float(d), f'area {ns[u][0]} / area {ns[v][0]}', None)
        gap[l] = dict(copper=[round(best[0], 3), *best[1:]], area=[round(zb[0], 3), *zb[1:]])
    r['gap'] = gap
    r['ring via'] = min(((v.d - v.drill) / 2, v.d, v.drill) for v in b.vias)
    rp = [((min(p.w, p.h) - max([p.drill] + (p.slot or []) if not p.slot else [min(p.slot)])) / 2, f'{p.ref}.{p.num}', p.drill) for p in b.pads if p.kind == 'thru_hole' and p.drill]
    r['ring pad'] = min(rp) if rp else None
    dr = collections.Counter([v.drill for v in b.vias] + [p.drill for p in b.pads if p.drill and p.kind == 'thru_hole'])
    r['drill'] = min(dr)
    r['drills at the minimum'] = dr[min(dr)]
    r['aspect'] = round(b.thickness / min(dr), 1)
    r['aspect at 0.20 mm'] = round(b.thickness / 0.2, 1)
    # hole to foreign copper and hole to hole, at the drill in the file and at 0.2 mm
    H = [(v.x, v.y, v.drill, v.net, 'via') for v in b.vias] + [(p.x, p.y, p.drill, p.net, f'{p.ref}.{p.num}') for p in b.pads if p.drill]
    hp = [Point(h[0], h[1]).buffer(h[2] / 2, 8) for h in H]
    ht = STRtree(hp)
    i, j = ht.query(hp, predicate='dwithin', distance=0.5)
    q = i < j
    best, near = (9, None), 0
    for u, v in zip(i[q], j[q]):
        d = math.hypot(H[u][0] - H[v][0], H[u][1] - H[v][1])
        if d < 1e-3:
            continue
        g = d - max(H[u][2], 0.2) / 2 - max(H[v][2], 0.2) / 2
        near += g < 0.25
        if g < best[0]:
            best = (round(g, 3), f'{H[u][4]} {H[u][3]} / {H[v][4]} {H[v][3]}', [round(H[u][0], 2), round(H[u][1], 2)])
    r['hole to hole, drills at least 0.2'] = [*best, f'{near} pairs below 0.25']
    hc = {}
    for l in b.copper[1:-1]:
        tree, geo, info = b.trees[l]
        best, below = (9, None), 0
        c = np.array([Point(h[0], h[1]) for h in H], object)
        i, j = tree.query(c, predicate='dwithin', distance=0.9)
        q = np.array([info[v][1] != H[u][3] for u, v in zip(i, j)], bool)
        i, j = i[q], j[q]
        d = si.shapely.distance(c[i], geo[j]) - np.array([max(H[u][2], 0.2) / 2 for u in i])
        cand = [(float(x), f'{H[u][4]} {H[u][3]} / {info[v][0]} {info[v][1]}', [round(H[u][0], 2), round(H[u][1], 2)]) for x, u, v in zip(d, i, j) if x < 0.3]
        for n, poly in b.plane[l].items():
            sel = [u for u in range(len(H)) if H[u][3] != n]
            d = si.shapely.distance(c[sel], poly) - np.array([max(H[u][2], 0.2) / 2 for u in sel])
            cand += [(float(x), f'{H[u][4]} {H[u][3]} / area {n}', [round(H[u][0], 2), round(H[u][1], 2)]) for x, u in zip(d, sel) if x < 0.3]
        if cand:
            m = min(cand, key=lambda t: t[0])
            hc[l] = [round(m[0], 3), m[1], m[2], f'{sum(x[0] < 0.2 for x in cand)} below 0.2']
    r['hole to other copper inside, drills at least 0.2'] = hc
    # copper to the edge
    ce = []
    for l in b.copper:
        tree, geo, info = b.trees[l]
        i = tree.query(edge, predicate='dwithin', distance=0.5)
        for u in i:
            ce.append((round(float(geo[u].distance(edge)), 3), l, f'{info[u][0]} {info[u][1]} {info[u][2]}'))
        for n, poly in b.plane[l].items():
            d = poly.distance(edge)
            if d < 0.5:
                ce.append((round(float(d), 3), l, f'area {n}'))
    r['copper to edge'] = sorted(ce)[:4]
    rep['features'] = r


def mask_paste(b, rep, lay):
    """Solder mask bridges between openings, vias in pads, paste cover of large pads. Openings come from the gerber files."""
    out = {}
    vt = STRtree([Point(v.x, v.y) for v in b.vias])
    for side, cu in (('top', 'F'), ('bottom', 'B')):
        pads = [p for p in b.pads if cu + '.Mask' in p.layers and (p.num or p.kind != 'smd')]
        geo = [p.geom for p in pads]                    # the boards use a mask clearance of 0, checked below
        if not geo:
            continue
        t = STRtree(geo)
        i, j = t.query(geo, predicate='dwithin', distance=0.2)
        q = i < j
        webs = []
        for u, v in zip(i[q], j[q]):
            d = geo[u].distance(geo[v])
            if pads[u].net == pads[v].net and d < 1e-6:
                continue
            if pads[u].ref == pads[v].ref and pads[u].num == pads[v].num:
                continue
            webs.append((round(float(d), 3), f'{pads[u].ref}.{pads[u].num}', f'{pads[v].ref}.{pads[v].num}', pads[u].net == pads[v].net))
        webs.sort()
        parts = collections.Counter(w[1].split('.')[0] for w in webs if w[0] < 0.1 and not w[3])
        g = lay['Soldermask,' + ('Top' if side == 'top' else 'Bot')][1]
        n_open = len(g.flash) + len(g.region)
        p0 = collections.Counter()
        for x, y, c, d in g.flash:
            p0[(g.ap[c][0], tuple(round(v, 3) for v in g.ap[c][1][:2]))] += 1
        out[side] = dict(openings=len(pads), in_gerber=n_open, smallest_web=webs[:2], webs_below_0_10=sum(w[0] < 0.1 and not w[3] for w in webs), webs_below_0_08=sum(w[0] < 0.08 and not w[3] for w in webs), parts=dict(parts.most_common(12)))
        vip, big = collections.Counter(), []
        copper = [p for p in b.pads if cu + '.Cu' in p.layers and p.kind == 'smd']
        for p in copper:
            k = [v for v in (b.vias[m] for m in vt.query(p.geom, predicate='dwithin', distance=0.25)) if p.geom.distance(Point(v.x, v.y)) < v.drill / 2 + 1e-6]     # the drilled hole cuts or touches the pad
            k += [q for q in b.pads if q.ref == p.ref and q.kind == 'thru_hole' and q.drill and q.drill <= 0.35 and p.geom.contains(Point(q.x, q.y))]
            if k:
                area = p.geom.area
                vip['thermal pads (over 2.5 mm2)' if area > 2.5 else 'small pads'] += len(k)
                if area <= 2.5:
                    big.append((f'{p.ref}.{p.num}', p.net, len(k), round(area, 2)))
        out[side]['holes in pads'] = dict(vip)
        out[side]['small pads with a hole'] = [x[0] + ' ' + x[1] for x in big if not x[0].startswith('TP')][:60]
        out[side]['number of them, test points left out'] = sum(not x[0].startswith('TP') for x in big)
        # paste on large pads: paste apertures are pads without copper
        paste = [p.geom for p in b.pads if cu + '.Paste' in p.layers]
        gp = lay['Paste,' + ('Top' if side == 'top' else 'Bot')][1]
        paste += [Polygon([(x, -y) for x, y in q]).buffer(0) for q, d in gp.region if len(q) > 2]         # openings drawn as graphics
        openings = STRtree([p.geom for p in b.pads if cu + '.Mask' in p.layers])
        pt = STRtree(paste) if paste else None
        cover = []
        for p in copper:
            if p.geom.area > 3 and pt is not None:
                hit = [paste[m] for m in pt.query(p.geom, predicate='intersects')]
                a = unary_union(hit).intersection(p.geom).area if hit else 0
                free = unary_union(openings.geometries[openings.query(p.geom, predicate='intersects')]).intersection(p.geom).area
                nv = len([1 for m in vt.query(p.geom, predicate='intersects')]) + sum(1 for q in b.pads if q.ref == p.ref and q.kind == 'thru_hole' and q.drill and q.drill <= 0.35 and p.geom.contains(Point(q.x, q.y)))
                if nv and free:
                    cover.append((f'{p.ref}.{p.num}', round(free, 1), round(100 * a / free), nv))
        out[side]['thermal pads: free area mm2, paste cover %, holes'] = cover
    rep['mask and paste'] = out
    rep['mask settings'] = {k: (v[1:] if v else None) for k, v in b.setup.items()}


def parts(b, rep):
    """Fiducials, tooling holes, test points, parts over or near the edge."""
    outer, holes = outline(b)
    ref = lambda rx: sorted((k for k in b.fps if re.match(rx, k)), key=lambda s: (re.sub(r'\d', '', s), int(re.sub(r'\D', '', s) or 0)))
    fid = [(k, b.fps[k].side, round(b.fps[k].x, 1), round(b.fps[k].y, 1)) for k in b.fps if re.match(r'FID|FM', k) or 'iducial' in b.fps[k].name]
    rep['fiducials'] = {s: [f'{k} ({x}, {y})' for k, q, x, y in fid if q == s] for s in ('top', 'bottom')}
    rep['parts per side'] = {s: sum(1 for f in b.fps.values() if f.side == s and 'smd' in f.attrs) for s in ('top', 'bottom')}
    rep['parts per side'].update({s + ', not smd': sum(1 for f in b.fps.values() if f.side == s and 'smd' not in f.attrs) for s in ('top', 'bottom')})
    np_ = collections.Counter(p.drill for p in b.pads if p.kind == 'np_thru_hole')
    rep['unplated holes'] = {str(k): v for k, v in sorted(np_.items())}
    rep['test points'] = len(ref(r'TP\d'))
    over, near = [], collections.defaultdict(list)
    for k, f in b.fps.items():
        g = [p.geom for p in b.pads if p.ref == k]
        if not g:
            continue
        u = unary_union(g)
        if not outer.covers(u):
            over.append(k)
        d = u.distance(outer.exterior)
        if d < 3 and 'smd' in f.attrs:
            near[f.side].append((round(d, 1), k))
    rep['pads over the edge'] = over
    rep['smd parts nearer than 3 mm to the edge'] = {s: len(v) for s, v in near.items()}
    bb = outer.bounds
    sides = {}
    for s in ('top', 'bottom'):
        q = [p.geom.bounds for p in b.pads if b.fps[p.ref].side == s and 'smd' in b.fps[p.ref].attrs]
        if q:
            sides[s] = [round(min(x[0] for x in q) - bb[0], 1), round(min(x[1] for x in q) - bb[1], 1), round(bb[2] - max(x[2] for x in q), 1), round(bb[3] - max(x[3] for x in q), 1)]
    rep['free edge left, top, right, bottom'] = sides


# ---------------------------------------------------------------- order codes
SIZES = {'0201': ('0603',), '0402': ('1005',), '0603': ('1608',), '0805': ('2012',), '1206': ('3216',), '1210': ('3225',), '2010': ('5025',), '2512': ('6332',)}
MPN_SIZE = [(r'GRM0?3|GCM03', '0201'), (r'G[RC][MTJ]15|GRT15|GJM15|GQM15', '0402'), (r'G[RC][MTJ]18|GRT18|GQM18', '0603'), (r'G[RC][MTJ]21|GRT21|GQM21', '0805'), (r'G[RC][MTJ]31|GRT31|KRM31', '1206'), (r'G[RC][MTJ]32|GRT32', '1210'),
            (r'C(?:GA2|1005)', '0402'), (r'C(?:GA3|1608)', '0603'), (r'C(?:GA4|2012)', '0805'), (r'C(?:GA5|3216)', '1206'), (r'C(?:GA6|3225)', '1210'),
            (r'CL03', '0201'), (r'CL05', '0402'), (r'CL10', '0603'), (r'CL21', '0805'), (r'CL31', '1206'), (r'CL32', '1210'),
            (r'(?:RC|AC|CC|RT|PA|RL|PT|AA)(0201|0402|0603|0805|1206|1210|2010|2512)', None), (r'CRCW(0201|0402|0603|0805|1206|1210|2010|2512)', None), (r'(?:RMCF|RNCP|CSR|CSS|CSNL|HCJ)(0402|0603|0805|1206|2010|2512)', None),
            (r'ERJ-?U?1G', '0201'), (r'ERJ-?[UPB]?A?2', '0402'), (r'ERJ-?[UPB]?A?3', '0603'), (r'ERJ-?[UPB]?A?6', '0805'), (r'ERJ-?[UPB]?A?8', '1206'), (r'(?:WSL[PT]?|WSLF|WSK)(0603|0805|1206|2010|2512)', None),
            (r'[EJLTU]MK105', '0402'), (r'[EJLTU]MK107', '0603'), (r'[EJLTU]MK212', '0805'), (r'[EJLTU]MK316', '1206'), (r'[EJLTU]MK325', '1210'), (r'C(0402|0603|0805|1206|1210)[CXS]', None), (r'(0402|0603|0805|1206|1210)[YZ1235]?[ACDGXY]', None),
            (r'BLM15', '0402'), (r'BLM18', '0603'), (r'BLM21', '0805'), (r'BLM31', '1206'), (r'(?:LQ[WGPM])15', '0402'), (r'LQ[WGPM]18', '0603'), (r'LQ[WGPM]21', '0805'), (r'885012(\d\d)', 'WE')]


def eng(s):
    """'4.7u' or '10k' to a number."""
    m = re.match(r'([\d.]+)\s*(?:([pnuµmkKMGR])([\d]*))?', s)
    if not m:
        return None
    f = {'p': 1e-12, 'n': 1e-9, 'u': 1e-6, 'µ': 1e-6, 'm': 1e-3, 'k': 1e3, 'K': 1e3, 'M': 1e6, 'G': 1e9, 'R': 1, None: 1, '': 1}[m.group(2)]
    v = m.group(1) + ('.' + m.group(3) if m.group(3) and '.' not in m.group(1) else '')
    return float(v) * f


def mpn_cap(mpn):
    """Capacitance from the usual three digit code of the order code, or None."""
    m = re.match(r'(?:G[RC][MTJ]|GRT|GJM|GQM)\w{4,5}?[A-Z0-9]{2}?(?=\d{3}|\dR\d)', mpn)
    if re.match(r'G[RC][MTJ]|GRT|GJM|GQM|KRM', mpn):
        s = mpn[3:]
        q = re.match(r'\d{2}.[A-Z0-9]{2}[A-Z0-9]{2}(\d\d\d|\dR\d|R\d\d)', s)
    elif re.match(r'C\d{4}|CGA', mpn):
        q = re.search(r'[A-Z]\d[A-Z](\d{3})[A-Z]', mpn[5:])
    elif mpn.startswith('CL'):
        q = re.match(r'CL\d\d[A-Z](\d{3})', mpn)
    elif re.match(r'CC\d{4}', mpn):
        q = re.search(r'BB(\d{3})$', mpn)
    elif re.match(r'C\d{4}[CXS]', mpn):
        q = re.match(r'C\d{4}[CXS](\d{3})', mpn)
    else:
        q = None
    if not q:
        return None
    c = q.group(1)
    return float(c.replace('R', '.')) * 1e-12 if 'R' in c else int(c[:2]) * 10 ** int(c[2]) * 1e-12


VOLT = {'0J': 6.3, '1A': 10, '1C': 16, '1E': 25, 'YA': 35, '1V': 35, '1H': 50, '1J': 63, '1K': 80, '2A': 100, '2E': 250, '2W': 450, '0G': 4, '3A': 1000, '3D': 2000, 'AA': 1000}


def mpn_res(mpn):
    m = re.match(r'(?:RC|AC|RT|AA|PT)\d{4}\w{2}-?\w{0,3}?-?(?:07|7W|13|10)?(\d+[RKM]\d*|\d+[RKM])L?$', mpn) or re.match(r'CRCW\d{4}(\d+[RKM]\d*)[FJ]', mpn) or re.match(r'RMCF\d{4}\w{2}(\d+[RKM]\d*)', mpn)
    if m:
        return eng(m.group(1).replace('K', 'k'))
    m = re.match(r'ERJ-?\w{1,3}?[FE][KN]?F?(\d{3,4})[XVUD]', mpn)
    if m:
        c = m.group(1)
        return int(c[:-1]) * 10 ** int(c[-1])
    return None


def bom(b, rep):
    d = os.path.join(ELEC, b.name, 'fab')
    rows = list(csv.DictReader(open(os.path.join(d, b.name + '-bom.csv'), encoding='utf-8-sig')))
    pos = list(csv.DictReader(open(os.path.join(d, b.name + '-placement.csv'), encoding='utf-8-sig')))
    fcol = next(k for k in rows[0] if k in ('Fitted', 'Fitted RK1'))
    ref2row, dup = {}, []
    bad, size_bad, val_bad, nompn, generic = [], [], [], [], 0
    for r in rows:
        refs = r['References'].replace(',', ' ').split()
        if len(refs) != int(r['Qty']):
            bad.append(f"line {r['Item']}: quantity {r['Qty']}, {len(refs)} references")
        for k in refs:
            if k in ref2row:
                dup.append(k)
            ref2row[k] = r
    fit = {k for k, r in ref2row.items() if r[fcol].strip().lower().startswith('y')}
    psd = [p['Ref'] for p in pos]
    brd = {k for k in b.fps}
    rep['bom'] = dict(lines=len(rows), references=len(ref2row), fitted=len(fit), unfitted=len(ref2row) - len(fit), duplicates=dup, quantity_errors=bad,
                      not_on_board=sorted(set(ref2row) - brd), on_board_not_in_bom=sorted(k for k in brd - set(ref2row) if not re.match(r'(TP|FID|H)\d', k)), attrs_not_in_bom=collections.Counter(re.sub(r'\d.*', '', k) for k in brd - set(ref2row)))
    pm = {p['Ref']: p for p in pos}
    wrong = []
    for k, p in pm.items():
        if k not in b.fps:
            wrong.append(f'{k} not on the board')
            continue
        f = b.fps[k]
        if p['Side'] != f.side:
            wrong.append(f'{k} side')
        dr = (float(p['Rot']) - f.ang) % 360
        if min(dr, 360 - dr) > 0.01:
            wrong.append(f"{k} rotation {p['Rot']} against {f.ang}")
        g = [q for q in b.pads if q.ref == k]
        if math.hypot(float(p['PosX']) - f.x, -float(p['PosY']) - f.y) > 0.01:
            wrong.append(f"{k} position off by {math.hypot(float(p['PosX']) - f.x, -float(p['PosY']) - f.y):.2f} mm")
    dn = {k for k, f in b.fps.items() if 'dnp' in f.attrs}
    rep['placement'] = dict(lines=len(pos), duplicates=[k for k, v in collections.Counter(psd).items() if v > 1], wrong=wrong[:20], fitted_not_placed=sorted(fit - set(psd)),
                            placed_not_fitted=sorted(set(psd) - fit, key=lambda s: (re.sub(r'\d', '', s), s)), dnp_flag_on_board=len(dn), dnp_but_fitted=sorted(dn & fit), unfitted_without_flag=sorted((set(ref2row) - fit) - dn))
    for r in rows:
        m, fp, v = r['MPN'].strip(), r['Footprint'].split(':')[-1], r['Value']
        refs = r['References'].replace(',', ' ').split()
        kind = re.sub(r'\d.*', '', refs[0])
        act = r[fcol].lower().startswith('y')
        fpb = {b.fps[k].name.split(':')[-1] for k in refs if k in b.fps}
        if fpb and fpb != {fp}:
            size_bad.append(f"{refs[0]}: footprint {fp} in the BOM, {sorted(fpb)} on the board")
        vb = {b.fps[k].value for k in refs if k in b.fps}
        if vb and vb != {v}:
            val_bad.append(f"{refs[0]}: value {v} in the BOM, {sorted(vb)[:3]} on the board")
        if not m:
            if act:
                (nompn.append(f'{refs[0]} {v}') if kind not in ('R', 'C') else None)
                generic += len(refs) if kind in ('R', 'C') else 0
            continue
        fs = re.search(r'(?<!\d)(0201|0402|0603|0805|1206|1210|2010|2512)(?!\d)', fp)
        ms = None
        for rx, s in MPN_SIZE:
            q = re.match(rx, m)
            if q:
                ms = s or q.group(1)
                break
        if ms == 'WE':
            ms = None
        if ms and fs and ms != fs.group(1):
            size_bad.append(f'{refs[0]} {v}: order code {m} is {ms}, footprint {fp}')
        if kind == 'C':
            c = mpn_cap(m)
            vv = eng(re.sub(r'^C_', '', v))
            if c and vv and abs(c / vv - 1) > 0.02:
                val_bad.append(f'{refs[0]} {v}: order code {m} is {c * 1e9:g} nF')
            q = re.search(r'([\d.]+)\s*V', v)
            code = next((VOLT[x] for x in re.findall(r'(?<=[A-Z0-9]{5})(0J|1A|1C|1E|YA|1V|1H|1J|1K|2A|2E|2W|3A|3D)(?=\d{3}[A-Z])', m)), None)
            if q and code and code < float(q.group(1)) - 0.1:
                val_bad.append(f'{refs[0]} {v}: order code {m} is rated {code} V')
        if kind == 'R':
            c = mpn_res(m)
            vv = eng(re.sub(r'^R_', '', v))
            if c is not None and vv is not None and (abs(c - vv) > 0.02 * max(vv, 0.1)):
                val_bad.append(f'{refs[0]} {v}: order code {m} is {c:g} ohm')
    rep['bom'].update(package_mismatch=size_bad, value_mismatch=val_bad, fitted_without_order_code=nompn, generic_r_c_without_order_code=generic)


def classify(b, rep, tool=None):
    """Every feature against the two classes. tool: use this drill for all smaller ones."""
    f = rep['features']
    heavy = max(b.cu.values()) > 0.06
    tr = min(v[0] for v in f['track'].values())
    gp = min(min(v['copper'][0], v['area'][0]) if tool is None or v is None else v['copper'][0] for v in f['gap'].values())
    if any(v.free for v in b.vias):                     # areas run close to vias without a ring, the hole distance counts there
        gp = min(v['copper'][0] for k, v in f['gap'].items() if k in ('F.Cu', 'B.Cu'))
    dr = max(f['drill'], tool or 0)
    ring = min((v.d - max(v.drill, tool or 0)) / 2 for v in b.vias)
    web = min([q['smallest_web'][0][0] for q in rep['mask and paste'].values() if q['smallest_web']] or [9])
    inner = min([v[0] for v in f['hole to other copper inside, drills at least 0.2'].values()] or [9])
    val = dict(track=tr, gap=gp, drill=dr, ring=ring, aspect=b.thickness / dr, inner=inner, holes=f['hole to hole, drills at least 0.2'][0], web=web)
    out = {}
    for k, v in val.items():
        lim = {c: HEAVY[c] if heavy and k in ('track', 'gap') else CLASSES[c][k] for c in CLASSES}
        ok = lambda c: v <= lim[c] + 1e-6 if k == 'aspect' else v >= lim[c] - 0.0011
        out[k] = [round(float(v), 3), 'usual' if ok('usual') else 'special' if ok('special') else 'OUTSIDE']
    return out


def show(rep, ind=0):
    for k, v in rep.items():
        if isinstance(v, dict) and v and ind < 2 and any(isinstance(x, (dict, list)) for x in v.values()):
            print(' ' * ind + f'{k}:')
            show(v, ind + 2)
        else:
            s = str(dict(v) if isinstance(v, collections.Counter) else v)
            print(' ' * ind + f'{k}: {s[:900]}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('boards', nargs='*')
    ap.add_argument('--json')
    ap.add_argument('--replot')
    a = ap.parse_args()
    res, fail = {}, 0
    for n in a.boards or BOARDS:
        b = si.prepare(si.load(n))
        rep = res[n] = dict(layers=len(b.copper), thickness_mm=b.thickness, finish=b.finish)
        files, lay = check_gerbers(b, rep)
        if a.replot:
            rep['fresh plot'] = replot(files, os.path.join(a.replot, n))
        smallest(b, rep)
        mask_paste(b, rep, lay)
        parts(b, rep)
        bom(b, rep)
        rep['maker class, drills as in the file'] = classify(b, rep)
        if rep['features']['drill'] < CLASSES['special']['drill']:
            rep['maker class, smallest drill 0.20 mm'] = classify(b, rep, 0.20)
        print(f'\n===== {n}')
        show(rep)
        fail += not rep['gerbers match the board file'] or bool(rep['missing layers']) or bool(rep['bom']['duplicates']) or bool(rep['bom']['package_mismatch']) \
            or any(v[1] == 'OUTSIDE' for v in rep['maker class, drills as in the file'].values())
    if a.json:
        json.dump(res, open(a.json, 'w'), indent=1, default=str)
    return int(fail > 0)


if __name__ == '__main__':
    sys.exit(main())
