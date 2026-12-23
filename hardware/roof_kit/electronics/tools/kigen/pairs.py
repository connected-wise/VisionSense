"""Coupled differential-pair router. Runs before the autorouter; its tracks are locked."""
import heapq
import math

import numpy as np

from .fpgeom import xform

RES = 0.05


def _pad_poly(pd, p, grow):
    a = math.radians(pd.rot)
    hw, hh = pd.w / 2 + grow, pd.h / 2 + grow
    out = []
    for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        x, y = sx * hw, sy * hh
        out.append(xform(pd.x + x * math.cos(a) + y * math.sin(a), pd.y - x * math.sin(a) + y * math.cos(a), p.at, p.rot, p.side))
    return out


def _fill(mask, poly, ox, oy):
    xs, ys = [(x - ox) / RES for x, _ in poly], [(y - oy) / RES for _, y in poly]
    x0, x1 = max(0, int(min(xs))), min(mask.shape[1] - 1, int(max(xs)) + 1)
    y0, y1 = max(0, int(min(ys))), min(mask.shape[0] - 1, int(max(ys)) + 1)
    if x1 < x0 or y1 < y0:
        return
    Y, X = np.mgrid[y0:y1 + 1, x0:x1 + 1]
    ins = np.ones(X.shape, bool)
    area = sum(xs[i] * ys[(i + 1) % 4] - xs[(i + 1) % 4] * ys[i] for i in range(4))
    for i in range(4):
        ax, ay, bx, by = xs[i], ys[i], xs[(i + 1) % 4], ys[(i + 1) % 4]
        cr = (bx - ax) * (Y - ay) - (by - ay) * (X - ax)
        ins &= (cr >= 0) if area > 0 else (cr <= 0)
    mask[y0:y1 + 1, x0:x1 + 1] |= ins


def _seg(mask, a, b, r, ox, oy):
    x0, x1 = (min(a[0], b[0]) - r - ox) / RES, (max(a[0], b[0]) + r - ox) / RES
    y0, y1 = (min(a[1], b[1]) - r - oy) / RES, (max(a[1], b[1]) + r - oy) / RES
    x0, x1, y0, y1 = max(0, int(x0)), min(mask.shape[1] - 1, int(x1) + 1), max(0, int(y0)), min(mask.shape[0] - 1, int(y1) + 1)
    if x1 < x0 or y1 < y0:
        return
    Y, X = np.mgrid[y0:y1 + 1, x0:x1 + 1]
    px, py = X * RES + ox, Y * RES + oy
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = dx * dx + dy * dy
    t = np.clip(((px - a[0]) * dx + (py - a[1]) * dy) / L, 0, 1) if L else 0
    mask[y0:y1 + 1, x0:x1 + 1] |= np.hypot(px - a[0] - t * dx, py - a[1] - t * dy) <= r


def _pad_of(b, ref, num):
    p = b.by_ref[ref]
    for pd in p.fp.pads:
        if pd.num == str(num):
            return p, pd, xform(pd.x, pd.y, p.at, p.rot, p.side)
    raise ValueError(f'{ref} has no pad {num}')


def _escape(b, ref, pn, nn, d):
    """Midpoint between the two pads and the outward unit direction."""
    p, pp, a = _pad_of(b, ref, pn)
    _, np_, c = _pad_of(b, ref, nn)
    m = ((a[0] + c[0]) / 2, (a[1] + c[1]) / 2)
    vx, vy = c[0] - a[0], c[1] - a[1]
    L = math.hypot(vx, vy)
    ux, uy = -vy / L, vx / L
    if d and d[0] is not None:
        cxy = (m[0] - d[0], m[1] - d[1])
    else:
        xs = [xform(q.x, q.y, p.at, p.rot, p.side) for q in p.fp.pads if q.num]
        cxy = (sum(x for x, _ in xs) / len(xs), sum(y for _, y in xs) / len(xs))
    if (m[0] - cxy[0]) * ux + (m[1] - cxy[1]) * uy < 0:
        ux, uy = -ux, -uy
    ext = max(pp.w, pp.h) / 2
    return m, (ux, uy), ext, a, c, L


def _offset(path, off):
    """Offset an open polyline to its left (positive) with mitred corners."""
    out = []
    for i, p in enumerate(path):
        if i == 0:
            d = path[1][0] - p[0], path[1][1] - p[1]
            L = math.hypot(*d); out.append((p[0] - d[1] / L * off, p[1] + d[0] / L * off))
        elif i == len(path) - 1:
            d = p[0] - path[-2][0], p[1] - path[-2][1]
            L = math.hypot(*d); out.append((p[0] - d[1] / L * off, p[1] + d[0] / L * off))
        else:
            d1 = p[0] - path[i - 1][0], p[1] - path[i - 1][1]
            d2 = path[i + 1][0] - p[0], path[i + 1][1] - p[1]
            l1, l2 = math.hypot(*d1), math.hypot(*d2)
            n1, n2 = (-d1[1] / l1, d1[0] / l1), (-d2[1] / l2, d2[0] / l2)
            bx, by = n1[0] + n2[0], n1[1] + n2[1]
            k = off * 2 / (bx * bx + by * by)
            out.append((p[0] + bx * k, p[1] + by * k))
    return out


def route(b, log=print, early=False):
    """Route b.diffs in order. Appends to b.tracks and returns a report.
    early=True handles the pairs whose two parts have fixed positions, before automatic placement."""
    w, h = b.size
    ox, oy = -1.0, -1.0
    nx, ny = int((w + 2) / RES), int((h + 2) / RES)
    rep, done = [], []
    for d in b.diffs:
        ready = all(b.by_ref[d[k][0]].at is not None for k in ('start', 'end'))
        if d.get('done') or (early and not ready):
            continue
        d['done'] = True
        wd, gap, clr = d['width'], d['gap'], b.rules['clearance']
        hs = (wd + gap) / 2
        grow = hs + wd / 2 + clr
        side = 'top' if d['layer'] == 'F.Cu' else 'bottom'
        mask = np.zeros((ny, nx), bool)
        e = int((1.0 + b.rules['edge'] + grow) / RES)
        mask[:e, :] = mask[-e:, :] = True
        mask[:, :e] = mask[:, -e:] = True
        own = {(d['start'][0], str(d['start'][1])), (d['start'][0], str(d['start'][2])), (d['end'][0], str(d['end'][1])), (d['end'][0], str(d['end'][2]))}
        for p in b.parts:
            if p.at is None:
                continue
            for pd in p.fp.pads:
                if (p.ref, pd.num) in own:
                    continue
                if not pd.through and p.side != side:
                    continue
                if not pd.through and 'F.Cu' not in pd.layers and '*.Cu' not in pd.layers and 'B.Cu' not in pd.layers:
                    continue
                _fill(mask, _pad_poly(pd, p, grow), ox, oy)
        for t in b.tracks:
            if t['layer'] == d['layer']:
                for a, c in zip(t['pts'], t['pts'][1:]):
                    _seg(mask, a, c, t['width'] / 2 + grow, ox, oy)
        for v in b.vias:
            _seg(mask, (v['x'], v['y']), (v['x'], v['y']), v['d'] / 2 + grow, ox, oy)
        for k in b.keepouts:
            if k['tracks'] and d['layer'] in k['layers']:
                xs, ys = [q[0] for q in k['poly']], [q[1] for q in k['poly']]
                mask[max(0, int((min(ys) - grow - oy) / RES)):int((max(ys) + grow - oy) / RES), max(0, int((min(xs) - grow - ox) / RES)):int((max(xs) + grow - ox) / RES)] = True
        m0, u0, e0, p0, n0, L0 = _escape(b, d['start'][0], d['start'][1], d['start'][2], d['start'][3] if len(d['start']) > 3 else None)
        m1, u1, e1, p1, n1, L1 = _escape(b, d['end'][0], d['end'][1], d['end'][2], d['end'][3] if len(d['end']) > 3 else None)

        def lead(m, u, e, L):
            for k in range(0, 80):
                r = e + abs(L / 2 - hs) + 0.15 + k * RES
                x, y = m[0] + u[0] * r, m[1] + u[1] * r
                i, j = int(round((x - ox) / RES)), int(round((y - oy) / RES))
                if 0 <= i < nx and 0 <= j < ny and not mask[j, i]:
                    return (i, j), r
            return None, None
        s, r0 = lead(m0, u0, e0, L0)
        t, r1 = lead(m1, u1, e1, L1)
        if not s or not t:
            rep.append(dict(name=d['name'], ok=False, why='no room to escape at ' + (d['start'][0] if not s else d['end'][0])))
            continue
        D8 = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]

        def dirof(u):
            return max(range(8), key=lambda k: (D8[k][0] * u[0] + D8[k][1] * u[1]) / math.hypot(*D8[k]))
        sd, td = dirof(u0), (dirof(u1) + 4) % 8
        gs = np.full((ny, nx, 8), np.inf, np.float32)
        came = {}
        gs[s[1], s[0], sd] = 0
        heap = [(0, s[0], s[1], sd)]
        found = None

        def hdist(i, j):
            dx, dy = abs(i - t[0]), abs(j - t[1])
            return max(dx, dy) + 0.4142 * min(dx, dy)
        while heap:
            f, i, j, k = heapq.heappop(heap)
            g = gs[j, i, k]
            if f > g + hdist(i, j) + 1e-3:
                continue
            if (i, j) == t and k == td:
                found = (i, j, k)
                break
            for dk in (0, 1, -1):
                k2 = (k + dk) % 8
                di, dj = D8[k2]
                stepn = 1 if dk == 0 else 4      # keep at least 0.2 mm between bends
                i2, j2, bad = i, j, False
                for _ in range(stepn):
                    i2 += di; j2 += dj
                    if not (0 <= i2 < nx and 0 <= j2 < ny) or mask[j2, i2]:
                        bad = True
                        break
                if bad:
                    continue
                g2 = g + stepn * math.hypot(di, dj) + (6 if dk else 0)
                if g2 < gs[j2, i2, k2] - 1e-4:
                    gs[j2, i2, k2] = g2
                    came[(i2, j2, k2)] = (i, j, k)
                    heapq.heappush(heap, (g2 + hdist(i2, j2), i2, j2, k2))
        if not found:
            rep.append(dict(name=d['name'], ok=False, why='no path'))
            continue
        cells = [found]
        while cells[-1] in came:
            cells.append(came[cells[-1]])
        cells = cells[::-1]
        pts = [(c[0] * RES + ox, c[1] * RES + oy) for c in cells]
        poly = [pts[0]]
        for a, q, c in zip(pts, pts[1:], pts[2:]):
            if abs((q[0] - a[0]) * (c[1] - q[1]) - (q[1] - a[1]) * (c[0] - q[0])) > 1e-9:
                poly.append(q)
        poly.append(pts[-1])
        # snap ends onto the exact pad axes
        poly[0] = (m0[0] + u0[0] * r0, m0[1] + u0[1] * r0)
        poly[-1] = (m1[0] + u1[0] * r1, m1[1] + u1[1] * r1)
        if len(poly) > 2:
            def fixend(e_, nxt, u):
                # move the neighbouring bend so the first leg stays on the pad axis
                k = (nxt[0] - e_[0]) * u[0] + (nxt[1] - e_[1]) * u[1]
                return (e_[0] + u[0] * k, e_[1] + u[1] * k)
            if len(poly) > 3:
                poly[1] = fixend(poly[0], poly[1], u0)
                poly[-2] = fixend(poly[-1], poly[-2], u1)
        left = -u0[1] * (p0[0] - m0[0]) + u0[0] * (p0[1] - m0[1]) > 0
        eleft = u1[1] * (p1[0] - m1[0]) - u1[0] * (p1[1] - m1[1]) > 0
        if left != eleft:
            rep.append(dict(name=d['name'], ok=False, why='P and N are crossed between the two ends; swap one end or move a part'))
            continue
        sg = 1 if left else -1
        P = [p0] + _offset(poly, sg * hs) + [p1]
        N = [n0] + _offset(poly, -sg * hs) + [n1]

        def tidy(P, m, u, e, a, first):
            """Leave the pad straight along the escape direction before bending into the pair."""
            q = (a[0] + u[0] * (e + 0.05), a[1] + u[1] * (e + 0.05))
            return [a, q] + P[1:] if first else P[:-1] + [q, a]
        P = tidy(P, m0, u0, e0, p0, True); N = tidy(N, m0, u0, e0, n0, True)
        P = tidy(P, m1, u1, e1, p1, False); N = tidy(N, m1, u1, e1, n1, False)

        def ln(q):
            return sum(math.hypot(b_[0] - a_[0], b_[1] - a_[1]) for a_, b_ in zip(q, q[1:]))
        for net, q in ((d['p'], P), (d['n'], N)):
            b.track(net, q, wd, d['layer'])
            b.tracks[-1]['locked'] = True
        rep.append(dict(name=d['name'], ok=True, length=round(ln(P), 2), skew=round(abs(ln(P) - ln(N)), 3), bends=len(poly) - 2))
    return rep
