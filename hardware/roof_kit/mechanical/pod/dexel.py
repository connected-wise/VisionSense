"""Fast overlap test for many parts. Every part becomes a set of vertical lines on a fixed grid with the places where they run inside the part.
Two parts overlap where their lines share a length. Grid 0.5 mm, so a contact narrower than that can be missed. Hits are confirmed with exact solids in check.py."""
import math

import numpy as np
from numba import njit

H = .5                                  # grid
OX, OY = -520.0 + .1137, -460.0 + .2713 # origin, off every face of the model


@njit(cache=True)
def _cross(v, f, nx, ny, x0, y0, h, count, out_z, out_s, start):
    """Crossings of the lines with the triangles. First pass counts, second pass stores."""
    for t in range(f.shape[0]):
        ax, ay, az = v[f[t, 0]]
        bx, by, bz = v[f[t, 1]]
        cx, cy, cz = v[f[t, 2]]
        det = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
        if abs(det) < 1e-12:
            continue
        i0 = max(0, int(math.ceil((min(ax, bx, cx) - x0) / h)))
        i1 = min(nx - 1, int(math.floor((max(ax, bx, cx) - x0) / h)))
        j0 = max(0, int(math.ceil((min(ay, by, cy) - y0) / h)))
        j1 = min(ny - 1, int(math.floor((max(ay, by, cy) - y0) / h)))
        s = 1 if det > 0 else -1
        for i in range(i0, i1 + 1):
            px = x0 + i * h
            for j in range(j0, j1 + 1):
                py = y0 + j * h
                u = ((px - ax) * (cy - ay) - (cx - ax) * (py - ay)) / det
                w = ((bx - ax) * (py - ay) - (px - ax) * (by - ay)) / det
                if u < 0 or w < 0 or u + w > 1:
                    continue
                k = i * ny + j
                if out_z.shape[0]:
                    q = start[k] + count[k]
                    out_z[q] = az + u * (bz - az) + w * (cz - az)
                    out_s[q] = s
                count[k] += 1


@njit(cache=True)
def _pairs(z, s, start, n, a, b, st2):
    """Sort the crossings of every line and keep the pieces inside. A solid starts where the surface faces down."""
    m = 0
    for k in range(n):
        st2[k] = m
        i0, i1 = start[k], start[k + 1]
        for i in range(i0 + 1, i1):                      # insertion sort, the lists are short
            zz, ss, j = z[i], s[i], i - 1
            while j >= i0 and (z[j] > zz or (z[j] == zz and s[j] > ss)):
                z[j + 1], s[j + 1] = z[j], s[j]
                j -= 1
            z[j + 1], s[j + 1] = zz, ss
        d = 0
        for i in range(i0, i1):
            d += s[i]
        twice = d != 0                                   # a line that meets the edge between two triangles counts a face twice
        d = 0
        for i in range(i0, i1):
            if twice and i > i0 and s[i] == s[i - 1] and z[i] - z[i - 1] < 1e-5:
                continue
            if s[i] < 0:
                if d == 0:
                    a[m] = z[i]
                d += 1
            else:
                d -= 1
                if d == 0:
                    b[m] = z[i]
                    m += 1
                d = max(d, 0)
        if d > 0:                                        # a face is missing, the line runs exactly along a wall: solid up to the last face
            for i in range(i1 - 1, i0 - 1, -1):
                if s[i] > 0 and z[i] > a[m]:
                    b[m] = z[i]
                    m += 1
                    break
    st2[n] = m
    return m


@njit(cache=True)
def _common(sa, a0, a1, na, ia, ja, sb, b0, b1, nb, ib, jb, ni, nj, di, dj, dz, tol, box):
    """Shared length of two sets of lines. The second one is moved by di, dj lines and dz."""
    tot = 0.0
    for i in range(ni):
        for j in range(nj):
            ka = (i + ia) * na + j + ja
            kb = (i + ib) * nb + j + jb
            p, q = sa[ka], sb[kb]
            while p < sa[ka + 1] and q < sb[kb + 1]:
                lo, hi = max(a0[p], b0[q] + dz), min(a1[p], b1[q] + dz)
                if hi - lo > tol:
                    tot += hi - lo
                    box[0], box[1] = min(box[0], i), max(box[1], i)
                    box[2], box[3] = min(box[2], j), max(box[3], j)
                    box[4], box[5] = min(box[4], lo), max(box[5], hi)
                if a1[p] < b1[q] + dz:
                    p += 1
                else:
                    q += 1
    return tot


@njit(cache=True)
def _inside(st, a, b, ni, nj, i0, j0, x0, y0, h, p, out):
    for n in range(p.shape[0]):
        if out[n]:
            continue
        i, j = int(round((p[n, 0] - x0) / h)) - i0, int(round((p[n, 1] - y0) / h)) - j0
        if i < 0 or j < 0 or i >= ni or j >= nj:
            continue
        k = i * nj + j
        for q in range(st[k], st[k + 1]):
            if a[q] < p[n, 2] < b[q]:
                out[n] = True
                break


@njit(cache=True)
def _fill(st, a, b, ni, nj, di, dj, z0, h, vox):
    """Mark the cells of a coarse box that lie in the part. Cell centres on the lines."""
    nx, ny, nz = vox.shape
    for i in range(ni):
        for j in range(nj):
            x, y = i + di, j + dj
            if x < 0 or y < 0 or x >= nx or y >= ny:
                continue
            k = i * nj + j
            for q in range(st[k], st[k + 1]):
                for m in range(max(0, int(math.ceil((a[q] - z0) / h))), min(nz, int(math.floor((b[q] - z0) / h)) + 1)):
                    vox[x, y, m] = 1


@njit(cache=True)
def flood(vox, seeds, mark):
    """Fill the free cells that hang together with the seeds. vox: 0 free, 1 solid."""
    nx, ny, nz = vox.shape
    stack = np.empty((1 << 20, 3), np.int16)
    m = 0
    for s in range(seeds.shape[0]):
        i, j, k = seeds[s]
        if vox[i, j, k] == 0:
            vox[i, j, k] = mark
            stack[m] = seeds[s]
            m += 1
    n = 0
    while m:
        m -= 1
        i, j, k = stack[m, 0], stack[m, 1], stack[m, 2]
        n += 1
        for d in range(6):
            x, y, z = i + (d == 0) - (d == 1), j + (d == 2) - (d == 3), k + (d == 4) - (d == 5)
            if 0 <= x < nx and 0 <= y < ny and 0 <= z < nz and vox[x, y, z] == 0:
                vox[x, y, z] = mark
                if m == stack.shape[0]:
                    more = np.empty((2 * m, 3), np.int16)
                    more[:m] = stack
                    stack = more
                stack[m, 0], stack[m, 1], stack[m, 2] = x, y, z
                m += 1
    return n


@njit(cache=True)
def spill(vox):
    """Lowest height over which the water in a free cell must rise to run out of the box, for every free cell (index of the layer, -1 where nothing gets in or out).
    Water moves to all six neighbours. The outer faces of the box are open."""
    nx, ny, nz = vox.shape
    lev = np.full((nx, ny, nz), -1, np.int16)
    head = np.full(nz, -1, np.int64)
    nxt = np.empty(nx * ny * nz, np.int32)
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                if (i == 0 or j == 0 or k == 0 or i == nx - 1 or j == ny - 1) and vox[i, j, k] == 0:
                    c = (i * ny + j) * nz + k
                    lev[i, j, k] = k
                    nxt[c] = head[k]
                    head[k] = c
    for h in range(nz):
        while head[h] >= 0:
            c = head[h]
            head[h] = nxt[c]
            i, j, k = c // (ny * nz), c // nz % ny, c % nz
            for d in range(6):
                x, y, z = i + (d == 0) - (d == 1), j + (d == 2) - (d == 3), k + (d == 4) - (d == 5)
                if 0 <= x < nx and 0 <= y < ny and 0 <= z < nz and vox[x, y, z] == 0 and lev[x, y, z] < 0:
                    e = max(h, z)
                    lev[x, y, z] = e
                    q = (x * ny + y) * nz + z
                    nxt[q] = head[e]
                    head[e] = q
    return lev


@njit(cache=True)
def spill_tilted(vox, hx, hz, nx_, ny_, dh=.25):
    """The same for a tilted pod. nx_, ny_: x and y part of the direction up. Returns the depth of the water above every free cell in mm, 0 where it runs away."""
    nx, ny, nz = vox.shape
    up = math.sqrt(1 - nx_ * nx_ - ny_ * ny_)
    lo = min(0.0, nx_ * hx * nx) + min(0.0, ny_ * hx * ny)
    nb = int((abs(nx_) * hx * nx + abs(ny_) * hx * ny + up * hz * nz) / dh) + 3
    lev = np.full((nx, ny, nz), -1, np.int32)
    head, nxt = np.full(nb, -1, np.int64), np.empty(nx * ny * nz, np.int32)
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                if (i == 0 or j == 0 or k == 0 or i == nx - 1 or j == ny - 1) and vox[i, j, k] == 0:
                    h = int((i * hx * nx_ + j * hx * ny_ + k * hz * up - lo) / dh)
                    c = (i * ny + j) * nz + k
                    lev[i, j, k], nxt[c], head[h] = h, head[h], c
    for h in range(nb):
        while head[h] >= 0:
            c = head[h]
            head[h] = nxt[c]
            i, j, k = c // (ny * nz), c // nz % ny, c % nz
            for d in range(6):
                x, y, z = i + (d == 0) - (d == 1), j + (d == 2) - (d == 3), k + (d == 4) - (d == 5)
                if 0 <= x < nx and 0 <= y < ny and 0 <= z < nz and vox[x, y, z] == 0 and lev[x, y, z] < 0:
                    e = max(h, int((x * hx * nx_ + y * hx * ny_ + z * hz * up - lo) / dh))
                    q = (x * ny + y) * nz + z
                    lev[x, y, z], nxt[q], head[e] = e, head[e], q
    out = np.zeros((nx, ny, nz), np.float32)
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                if lev[i, j, k] >= 0:
                    t = lev[i, j, k] * dh - (i * hx * nx_ + j * hx * ny_ + k * hz * up - lo)
                    out[i, j, k] = t if t > .5 else 0.0
    return out


class Dexel:
    def __init__(self, v, f):
        v, f = np.asarray(v, float), np.asarray(f, np.int64)
        self.lo, self.hi = v.min(0), v.max(0)
        self.i0, self.j0 = math.floor((self.lo[0] - OX) / H) - 1, math.floor((self.lo[1] - OY) / H) - 1
        self.ni, self.nj = math.ceil((self.hi[0] - OX) / H) + 2 - self.i0, math.ceil((self.hi[1] - OY) / H) + 2 - self.j0
        n = self.ni * self.nj
        x0, y0 = OX + self.i0 * H, OY + self.j0 * H
        c = np.zeros(n, np.int64)
        e = np.zeros(0)
        _cross(v, f, self.ni, self.nj, x0, y0, H, c, e, np.zeros(0, np.int8), c)
        start = np.r_[0, np.cumsum(c)]
        z, s = np.empty(start[-1]), np.empty(start[-1], np.int8)
        c[:] = 0
        _cross(v, f, self.ni, self.nj, x0, y0, H, c, z if len(z) else np.zeros(1), s if len(s) else np.zeros(1, np.int8), start)
        a, b, self.st = np.empty(len(z) + 1), np.empty(len(z) + 1), np.empty(n + 1, np.int64)
        m = _pairs(z, s, start, n, a, b, self.st)
        self.a, self.b = a[:m].copy(), b[:m].copy()

    def volume(self):
        return float((self.b - self.a).sum() * H * H)

    def inside(self, p, out=None):
        """For points (n, 3): do they lie in the part. The line next to the point decides, so the place is known to 0.35 mm."""
        out = np.zeros(len(p), bool) if out is None else out
        _inside(self.st, self.a, self.b, self.ni, self.nj, self.i0, self.j0, OX, OY, H, np.asarray(p, float), out)
        return out

    def fill(self, vox, i0, j0, z0):
        """Mark the part in a box of cells that starts at line i0, j0 and height z0."""
        _fill(self.st, self.a, self.b, self.ni, self.nj, self.i0 - i0, self.j0 - j0, z0, H, vox)

    def hit(self, o, move=(0, 0, 0), tol=.04):
        """Shared volume with another part that is moved by (x, y, z), x and y in steps of the grid. Returns volume and box."""
        di, dj = round(move[0] / H), round(move[1] / H)
        i0, i1 = max(self.i0, o.i0 + di), min(self.i0 + self.ni, o.i0 + di + o.ni)
        j0, j1 = max(self.j0, o.j0 + dj), min(self.j0 + self.nj, o.j0 + dj + o.nj)
        if i0 >= i1 or j0 >= j1 or self.lo[2] > o.hi[2] + move[2] or o.lo[2] + move[2] > self.hi[2]:
            return 0.0, None
        box = np.array([1e9, -1e9, 1e9, -1e9, 1e9, -1e9])
        t = _common(self.st, self.a, self.b, self.nj, i0 - self.i0, j0 - self.j0, o.st, o.a, o.b, o.nj, i0 - di - o.i0, j0 - dj - o.j0, i1 - i0, j1 - j0, di, dj, move[2], tol, box)
        if not t:
            return 0.0, None
        x, y = OX + i0 * H, OY + j0 * H
        return t * H * H, tuple(round(float(q), 1) for q in (x + box[0] * H, x + box[1] * H, y + box[2] * H, y + box[3] * H, box[4], box[5]))
