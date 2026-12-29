"""Pictures of meshes without a graphics card: parallel view, one light, dark lines at edges. Used for the plates and for a look at single pieces."""
import numpy as np
from numba import njit
from PIL import Image, ImageDraw, ImageFont


@njit(cache=False)
def _raster(p, tri, obj, W, H):
    zb = np.full((H, W), -1e30)
    ib = np.full((H, W), -1, np.int64)
    for k in range(len(tri)):
        a, b, c = p[tri[k, 0]], p[tri[k, 1]], p[tri[k, 2]]
        d = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
        if abs(d) < 1e-12:
            continue
        x0, x1 = max(0, int(np.floor(min(a[0], b[0], c[0])))), min(W - 1, int(np.ceil(max(a[0], b[0], c[0]))))
        y0, y1 = max(0, int(np.floor(min(a[1], b[1], c[1])))), min(H - 1, int(np.ceil(max(a[1], b[1], c[1]))))
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                u = ((x - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (y - a[1])) / d
                v = ((b[0] - a[0]) * (y - a[1]) - (x - a[0]) * (b[1] - a[1])) / d
                if u >= -1e-9 and v >= -1e-9 and u + v <= 1 + 1e-9:
                    z = a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2])
                    if z > zb[y, x]:
                        zb[y, x] = z
                        ib[y, x] = k
    return zb, ib


def view(items, az=-60, el=30, size=1200, ratio=None, zoom=1.0, centre=None, span=None, text=None, over=2, lines=True):
    """items: (vertices, triangles, colour as three numbers 0 to 1). az: direction of the eye in the plan, el: height above the plan, degrees. span: width of the picture in mm."""
    a, e = np.radians(az), np.radians(el)
    d = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    r = np.array([-np.sin(a), np.cos(a), 0.0])
    u = np.cross(d, r)
    R = np.stack([r, u, d])
    V, F, C, O, n = [], [], [], [], 0
    for i, it in enumerate(items):
        v, f = np.asarray(it[0], float), np.asarray(it[1], np.int64)
        V.append(v @ R.T)
        F.append(f + n)
        C.append(np.tile(np.asarray(it[2] if len(it) > 2 else (.72, .74, .77), float), (len(f), 1)))
        O.append(np.full(len(f), i))
        n += len(v)
    V, F, C, O = np.vstack(V), np.vstack(F), np.vstack(C), np.concatenate(O)
    lo, hi = V.min(0), V.max(0)
    c = R @ np.asarray(centre, float) if centre is not None else (lo + hi) / 2
    w = span or (hi[0] - lo[0]) * 1.04 / zoom
    ratio = ratio or min(1.6, max(.3, (hi[1] - lo[1]) / max(1e-6, hi[0] - lo[0])))
    W, H = int(size * over), int(size * over * ratio)
    s = W / w
    if not span and (hi[1] - lo[1]) * 1.04 / zoom * s > H:
        s = H / ((hi[1] - lo[1]) * 1.04 / zoom)
    p = np.stack([(V[:, 0] - c[0]) * s + W / 2, H / 2 - (V[:, 1] - c[1]) * s, V[:, 2]], 1)
    zb, ib = _raster(p, F, O, W, H)
    q = V[F]
    N = np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0])
    N /= np.linalg.norm(N, axis=1)[:, None] + 1e-30
    L = np.array([-.35, .55, .76])
    sh = .38 + .62 * np.clip(np.where(N[:, 2:3] < 0, -N, N) @ (L / np.linalg.norm(L)), 0, 1)
    im = np.ones((H, W, 3))
    m = ib >= 0
    im[m] = C[ib[m]] * sh[ib[m]][:, None]
    if lines:
        nn = np.zeros((H, W, 3))
        nn[m] = N[ib[m]]
        ob = np.full((H, W), -1)
        ob[m] = O[ib[m]]
        z = np.where(m, zb, zb[m].min() - 50 if m.any() else 0)
        ed = np.zeros((H, W), bool)
        for ax in (0, 1):
            dn = (np.roll(nn, 1, ax) * nn).sum(2)
            t = (dn < .8) | (abs(np.roll(z, 1, ax) - z) > 1.2 + 6 / s) | (np.roll(ob, 1, ax) != ob)
            ed |= t & (m | np.roll(m, 1, ax))
        im[ed] *= .25
    im = (np.clip(im, 0, 1) * 255).astype(np.uint8)
    im = Image.fromarray(im).resize((W // over, H // over), Image.LANCZOS)
    if text:
        ImageDraw.Draw(im).text((10, 8), text, fill=(20, 20, 25), font=font(max(14, size // 55)))
    return im


def font(px):
    try:
        from matplotlib import font_manager
        return ImageFont.truetype(font_manager.findfont('DejaVu Sans'), px)
    except Exception:
        return ImageFont.load_default()


def save(im, path, limit=240e3):
    """JPG below the limit in bytes."""
    for q in range(88, 20, -6):
        im.save(path, quality=q, optimize=True)
        import os
        if os.path.getsize(path) < limit:
            return path
    return path
