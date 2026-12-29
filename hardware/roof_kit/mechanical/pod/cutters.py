"""Which part of the dry space of the housing can a cutter reach through the opening for the lid and through the camera wells. Cells of 1 mm.

End mills 12 mm (100 mm long) and 6 mm (45 mm long), tilted by up to 45 degrees in 12 directions (3+2 axes), and the T-slot cutters of dims.py, upright.
The holder of a mill is taken as 40 mm thick. Edges of a cell count as reached when the cutter comes within a quarter of a millimetre.
"""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt as edt
from scipy.ndimage import label

from dims import MILL, SLOTS

MILLS = ((MILL, 100), (3.0, 45))
TILT = (0, 15, 30, 45)


def _free(s, r):
    """Middle of a disc with radius r that touches no metal, layer by layer."""
    return np.stack([edt(~s[:, :, k]) >= r - .25 for k in range(s.shape[2])], 2)


def _wide(a, r):
    return np.stack([edt(~a[:, :, k]) <= r + .25 if a[:, :, k].any() else a[:, :, k] for k in range(a.shape[2])], 2)


def _tilted(f, fh, tilt, az, length):
    """Places of the tip of a mill whose axis leans by tilt towards az. f: free for the mill, fh: free for its holder."""
    nx, ny, nz = f.shape
    dx, dy = math.tan(tilt) * math.cos(az), math.tan(tilt) * math.sin(az)
    n, pad = int(length * math.cos(tilt)), int(math.ceil(nz * math.tan(tilt))) + 1

    def at(k):
        sx, sy = round(k * dx), round(k * dy)
        return slice(pad - sx, pad - sx + nx), slice(pad - sy, pad - sy + ny)

    def shear(a):                                        # the axis of the mill becomes a column
        b = np.ones((nx + 2 * pad, ny + 2 * pad, nz), bool)
        for k in range(nz):
            b[(*at(k), k)] = a[:, :, k]
        return b
    a = shear(f)
    h = np.logical_and.accumulate(shear(fh)[:, :, ::-1], 2)[:, :, ::-1]
    run, out = np.zeros(a.shape[:2], np.int32), np.zeros_like(f)
    for k in range(nz - 1, -1, -1):
        run = np.where(a[:, :, k], run + 1, 0)
        ok = run >= min(n, nz - k)
        if k + n < nz:
            ok &= h[:, :, k + n]
        out[:, :, k] = ok[at(k)]
    return out


def _slot(s, r, neck, hd, free):
    """Cells that a T-slot cutter clears. The disc comes down through the opening and stays below it."""
    fr, fn, nz = free(r), free(neck), s.shape[2]
    d = fr.copy()
    for i in range(1, hd):
        d[:, :, :-i] &= fr[:, :, i:]
    up = np.logical_and.accumulate(fn[:, :, ::-1], 2)[:, :, ::-1]
    pos = np.zeros_like(s)
    pos[:, :, :nz - hd] = d[:, :, :nz - hd] & up[:, :, hd:]
    lab, _ = label(pos)
    good = np.unique(lab[np.logical_and.accumulate(fr[:, :, ::-1], 2)[:, :, ::-1] & pos])
    c = _wide(np.isin(lab, good[good > 0]), r)
    cut = np.zeros_like(s)
    for i in range(hd):
        cut[:, :, i:] |= c[:, :, :nz - i]
    return cut


def reached(s):
    """s: cells of metal of the finished housing, cells of 1 mm, the last axis points up. Returns the cells that the cutters clear."""
    keep = {}

    def free(r):
        if r not in keep:
            keep[r] = _free(s, r)
        return keep[r]
    cut = np.zeros_like(s)
    for r, length in MILLS:
        pos = np.zeros_like(s)
        for t in TILT:
            for i in range(12 if t else 1):
                pos |= _tilted(free(r), free(20.0), math.radians(t), 2 * math.pi * i / 12, length)
        cut |= _wide(pos, r)
    for r, neck, hd in SLOTS:
        cut |= _slot(s, r, neck, int(hd), free)
    return cut & ~s
