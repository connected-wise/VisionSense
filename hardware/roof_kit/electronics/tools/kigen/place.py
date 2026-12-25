"""Automatic placement of everything the author did not fix, and silkscreen reference positions."""
import math

import numpy as np
from matplotlib.path import Path

from .fpgeom import box_at, xform

CELL = 0.125


class Raster:
    def __init__(self, w, h, pad=5.0):
        self.pad = pad
        self.nx, self.ny = int(math.ceil((w + 2 * pad) / CELL)), int(math.ceil((h + 2 * pad) / CELL))
        self.a = {'top': np.zeros((self.ny, self.nx), bool), 'bottom': np.zeros((self.ny, self.nx), bool)}

    def ix(self, v):
        return (v + self.pad) / CELL

    def mark(self, box, side):
        x0, y0, x1, y1 = [self.ix(v) for v in box]
        s = (slice(max(0, int(math.floor(y0 + 1e-6))), max(0, int(math.ceil(y1 - 1e-6)))),
             slice(max(0, int(math.floor(x0 + 1e-6))), max(0, int(math.ceil(x1 - 1e-6)))))
        for k in (('top', 'bottom') if side == 'both' else (side,)):
            self.a[k][s] = True


def integral(m):
    s = np.zeros((m.shape[0] + 1, m.shape[1] + 1), np.int32)
    s[1:, 1:] = m.cumsum(0).cumsum(1)
    return s


def outline_poly(b):
    if b.outline:
        return b.outline
    w, h = b.size
    return [(0, 0), (w, 0), (w, h), (0, h)]


def pad_pos(p, num=None, net=None):
    """Board positions of a placed part's pads, by number or net."""
    out = []
    for pd in p.fp.pads:
        if num is not None and pd.num != num:
            continue
        if net is not None and p.pad_net(pd.num) != net:
            continue
        out.append(xform(pd.x, pd.y, p.at, p.rot, p.side))
    return out


def place(b, log=print):
    w, h = b.size
    ras = Raster(w, h)
    poly = outline_poly(b)
    yy, xx = np.mgrid[0:ras.ny, 0:ras.nx]
    pts = np.column_stack([(xx.ravel() + .5) * CELL - ras.pad, (yy.ravel() + .5) * CELL - ras.pad])
    inside = Path(poly).contains_points(pts, radius=0).reshape(ras.ny, ras.nx)
    # shrink by the edge margin
    k = int(round(b.margin / CELL))
    ins = inside.copy()
    for d in range(1, k + 1):
        ins[d:, :] &= inside[:-d, :]; ins[:-d, :] &= inside[d:, :]
        ins[:, d:] &= inside[:, :-d]; ins[:, :-d] &= inside[:, d:]
    for s in ('top', 'bottom'):
        ras.a[s] |= ~ins
    for x0, y0, x1, y1, side in b.place_keepouts:
        ras.mark((x0, y0, x1, y1), side)
    space = getattr(b, 'spacing', 0.1)
    clash = []

    def occupy(p, check=False):
        bx = box_at(p.fp.box, p.at, p.rot, p.side)
        c = p.clear + space / 2
        bx = (bx[0] - c, bx[1] - c, bx[2] + c, bx[3] + c)
        if check:
            t = box_at(p.fp.box, p.at, p.rot, p.side)
            x0, y0, x1, y1 = [ras.ix(v) for v in t]
            sl = (slice(max(0, int(y0 + 1)), max(0, int(y1 - 1))), slice(max(0, int(x0 + 1)), max(0, int(x1 - 1))))
            if (fixed_only[p.side][sl]).any():
                clash.append(p.ref)
            fixed_only[p.side][sl] = True
            if p.fp.through:
                fixed_only['bottom' if p.side == 'top' else 'top'][sl] = True
        ras.mark(bx, p.side)
        if p.fp.through:
            pb = box_at(p.fp.pad_box, p.at, p.rot, p.side)
            other = 'bottom' if p.side == 'top' else 'top'
            if len(p.fp.pads) > 60:
                for pd in p.fp.pads:
                    x, y = xform(pd.x, pd.y, p.at, p.rot, p.side)
                    r = max(pd.w, pd.h) / 2 + .2
                    ras.mark((x - r, y - r, x + r, y + r), other)
            else:
                ras.mark((pb[0] - .2, pb[1] - .2, pb[2] + .2, pb[3] + .2), other)

    fixed_only = {'top': np.zeros((ras.ny, ras.nx), bool), 'bottom': np.zeros((ras.ny, ras.nx), bool)}
    for p in b.parts:
        if p.at is not None:
            occupy(p, True)
    if clash:
        log('  WARNING fixed parts overlap earlier fixed parts: ' + ' '.join(clash))
    for v in b.vias:
        r = v['d'] / 2 + .1
        ras.mark((v['x'] - r, v['y'] - r, v['x'] + r, v['y'] + r), 'both')

    for t in b.tracks:
        side = {'F.Cu': 'top', 'B.Cu': 'bottom'}.get(t['layer'])
        if side:
            r = t['width'] / 2 + .1
            for (ax, ay), (cx_, cy_) in zip(t['pts'], t['pts'][1:]):
                k_ = max(1, int(math.hypot(cx_ - ax, cy_ - ay) / .3))
                for i in range(k_ + 1):
                    x, y = ax + (cx_ - ax) * i / k_, ay + (cy_ - ay) * i / k_
                    ras.mark((x - r, y - r, x + r, y + r), side)

    placed = {}     # net -> list of (x, y)

    def register(p):
        for pd in p.fp.pads:
            net = p.pad_net(pd.num)
            if net:
                placed.setdefault(net, []).append(xform(pd.x, pd.y, p.at, p.rot, p.side))
    for p in b.parts:
        if p.at is not None:
            register(p)

    todo = [p for p in b.parts if p.at is None]

    def area(p):
        bx = p.fp.box
        return (bx[2] - bx[0]) * (bx[3] - bx[1])

    def anchor(p):
        nr = p.near
        if nr is None:
            return None
        if isinstance(nr, str):
            nr = (nr,)
        if isinstance(nr[0], str):
            q = b.by_ref.get(nr[0])
            if q is None:
                raise ValueError(f'{p.ref}: near={nr}: no part {nr[0]}')
            if q.at is None:
                return 'wait'
            if len(nr) > 1:
                hits = [t for k in q._match(nr[1]) for t in pad_pos(q, num=k)] or pad_pos(q, num=str(nr[1]))
                if not hits:
                    raise ValueError(f'{p.ref}: near={nr}: no such pin')
                return hits
            bx = box_at(q.fp.box, q.at, q.rot, q.side)
            return [((bx[0] + bx[2]) / 2, (bx[1] + bx[3]) / 2)]
        return [tuple(nr)]

    fails = []
    big = sorted([p for p in todo if area(p) > 12], key=lambda p: -area(p))
    order = big + [p for p in todo if area(p) <= 12]
    guard = 0
    while order and guard < 5000:
        guard += 1
        p = order.pop(0)
        an = anchor(p)
        if an == 'wait':
            order.append(p)
            continue
        sig = [(pd, p.pad_net(pd.num)) for pd in p.fp.pads if p.pad_net(pd.num)]
        ref_pts = list(an) if an else [t for _, net in sig if net not in b.rails for t in placed.get(net, [])]
        if not ref_pts:
            ref_pts = [t for _, net in sig for t in placed.get(net, [])[:20]] or [(w / 2, h / 2)]
        cx, cy = np.mean([t[0] for t in ref_pts]), np.mean([t[1] for t in ref_pts])
        best = None
        occ = ras.a[p.side] | (ras.a['bottom' if p.side == 'top' else 'top'] if p.fp.through else False)
        S = integral(occ)
        near_net = None
        if an and isinstance(p.near, (tuple, list)) and isinstance(p.near[0], str) and len(p.near) > 1:
            q = b.by_ref[p.near[0]]
            nn = {q.pad_net(k) for k in (q._match(p.near[1]) or [str(p.near[1])])}
            near_net = next(iter(nn)) if nn else None
        for R, step in ((8, .25), (25, .5), (90, 1.0)):
            gx = np.arange(math.floor((cx - R) / step) * step, cx + R, step)
            gy = np.arange(math.floor((cy - R) / step) * step, cy + R, step)
            gx, gy = gx[(gx > 0) & (gx < w)], gy[(gy > 0) & (gy < h)]
            if not len(gx) or not len(gy):
                continue
            GX, GY = np.meshgrid(gx, gy)
            for rot in (0, 90, 180, 270):
                bx = box_at(p.fp.box, (0, 0), rot, p.side)
                c = p.clear + space / 2
                x0 = np.floor((GX + bx[0] - c + ras.pad) / CELL + 1e-6).astype(int)
                x1 = np.ceil((GX + bx[2] + c + ras.pad) / CELL - 1e-6).astype(int)
                y0 = np.floor((GY + bx[1] - c + ras.pad) / CELL + 1e-6).astype(int)
                y1 = np.ceil((GY + bx[3] + c + ras.pad) / CELL - 1e-6).astype(int)
                ok = (x0 >= 0) & (y0 >= 0) & (x1 < ras.nx) & (y1 < ras.ny)
                x0, x1, y0, y1 = [np.clip(v, 0, lim) for v, lim in ((x0, ras.nx), (x1, ras.nx), (y0, ras.ny), (y1, ras.ny))]
                ok &= (S[y1, x1] - S[y0, x1] - S[y1, x0] + S[y0, x0]) == 0
                if not ok.any():
                    continue
                cost = 0.25 * np.hypot(GX - cx, GY - cy) if an else 0.05 * np.hypot(GX - cx, GY - cy)
                for pd, net in sig:
                    dx, dy = xform(pd.x, pd.y, (0, 0), rot, p.side)
                    if near_net and net == near_net:
                        d = np.min([np.hypot(GX + dx - t[0], GY + dy - t[1]) for t in an], axis=0)
                        cost = cost + 3 * d
                    elif net not in b.rails and net in placed:
                        t = np.array(placed[net][:60])
                        d = np.min(np.hypot(GX[..., None] + dx - t[:, 0], GY[..., None] + dy - t[:, 1]), axis=-1)
                        cost = cost + d
                cost = np.where(ok, cost, np.inf)
                j = np.unravel_index(np.argmin(cost), cost.shape)
                if np.isfinite(cost[j]) and (best is None or cost[j] < best[0] - 1e-9):
                    best = (cost[j], GX[j], GY[j], rot)
            if best:
                break
        if not best:
            fails.append(p.ref)
            continue
        p.at, p.rot = (round(float(best[1]), 3), round(float(best[2]), 3)), best[3]
        dist = math.hypot(p.at[0] - cx, p.at[1] - cy)
        p.place_dist = dist
        if an and dist > 12:
            log(f'  note: {p.ref} ({p.value}) landed {dist:.1f} mm from its anchor {p.near}')
        occupy(p)
        register(p)
    if fails:
        raise ValueError(f'no room for: {fails}')
    label(b, ras)
    a = {s: ras.a[s][ins].mean() for s in ('top', 'bottom')}
    log(f'  placed {len(todo)} parts automatically; area used top {a["top"]:.0%}, bottom {a["bottom"]:.0%}')


def label(b, ras):
    """Find free silkscreen spots for reference designators of parts worth labelling."""
    masks = {s: ras.a[s].copy() for s in ('top', 'bottom')}
    for t in b.texts:
        if 'SilkS' in t['layer']:
            tw, th = len(t['s']) * t['size'] * 0.95, t['size'] * 1.4
            if t['rot'] in (90, 270):
                tw, th = th, tw
            r = Raster.__new__(Raster)
            r.pad, r.a, r.nx, r.ny = ras.pad, masks, ras.nx, ras.ny
            r.mark((t['x'] - tw / 2, t['y'] - th / 2, t['x'] + tw / 2, t['y'] + th / 2), 'top' if t['layer'][0] == 'F' else 'bottom')
    size = 0.8
    for p in sorted(b.parts, key=lambda p: -(p.fp.box[2] - p.fp.box[0]) * (p.fp.box[3] - p.fp.box[1])):
        p.ref_at = None
        want = p.silk if p.silk is not None else p.ref.rstrip('0123456789') not in ('R', 'C', 'FB', 'FID', 'H', 'TP')
        if not want or p.at is None:
            continue
        m = masks[p.side]
        tw, th = len(p.ref) * size * 0.95 + .2, size * 1.35
        bx = box_at(p.fp.box, p.at, p.rot, p.side)
        cxm, cym = (bx[0] + bx[2]) / 2, (bx[1] + bx[3]) / 2
        cands = []
        for off in (0, .5, 1, 1.5, 2.5, 3.5):
            for sx in (0, -.25, .25, -.4, .4):
                W, H = bx[2] - bx[0], bx[3] - bx[1]
                cands += [(cxm + sx * W, bx[1] - th / 2 - .1 - off, 0), (cxm + sx * W, bx[3] + th / 2 + .1 + off, 0),
                          (bx[0] - th / 2 - .1 - off, cym + sx * H, 90), (bx[2] + th / 2 + .1 + off, cym + sx * H, 90),
                          (bx[0] - tw / 2 - .1 - off, cym + sx * H, 0), (bx[2] + tw / 2 + .1 + off, cym + sx * H, 0)]
        for x, y, r in cands:
            a, c = (tw, th) if r == 0 else (th, tw)
            x0, y0, x1, y1 = [int(round((v + ras.pad) / CELL)) for v in (x - a / 2, y - c / 2, x + a / 2, y + c / 2)]
            if x0 < 0 or y0 < 0 or x1 >= ras.nx or y1 >= ras.ny:
                continue
            if not m[y0:y1 + 1, x0:x1 + 1].any():
                m[y0:y1 + 1, x0:x1 + 1] = True
                p.ref_at = (round(x, 3), round(y, 3), r)
                break
