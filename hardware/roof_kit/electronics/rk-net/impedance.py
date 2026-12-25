"""Differential impedance of the outer layer pairs on the RK-NET 6L stackup.

2D finite difference solution of Laplace's equation for an edge coupled microstrip with solder mask. The odd mode is solved on
half the cross section with an electric wall on the symmetry line. Zdiff = 2 / (c * sqrt(C * C0)), C per half in F/m.
Run: python impedance.py            (numpy and scipy, about 20 s). Exit code 1 if a used geometry is more than 10 % off.
Method limit: rectangular copper, no etch taper, no roughness. Expect a few percent difference from the fab's own solver.
"""
import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sla

E0, C0 = 8.8541878e-12, 2.99792458e8
H, ER, T = 0.0994, 4.1, 0.035          # prepreg F.Cu to In1.Cu, its er, outer copper (kigen stackup '6L')
MASK, ERM = 0.015, 3.5                 # assumed solder mask thickness over copper and er


def cap(w, s, er, erm, d=0.005, xm=1.3, ym=0.9, side_gnd=None):
    nx, ny = int(round(xm / d)), int(round(ym / d))
    eps = np.ones((ny, nx))            # cell based, y=0 at the plane
    h, t = int(round(H / d)), int(round(T / d))
    m = int(round(MASK / d))
    x0, x1 = int(round(s / 2 / d)), int(round((s / 2 + w) / d))
    eps[:h, :] = er
    eps[h:h + m, :] = erm
    eps[h:h + t + m, max(0, x0 - m):x1 + m] = erm
    N = (nx + 1) * (ny + 1)
    idx = np.arange(N).reshape(ny + 1, nx + 1)
    fixed = np.zeros((ny + 1, nx + 1), bool)
    val = np.zeros((ny + 1, nx + 1))
    fixed[0, :] = fixed[-1, :] = True
    fixed[:, 0] = fixed[:, -1] = True  # x=0: electric wall (odd mode)
    fixed[h:h + t + 1, x0:x1 + 1] = True
    val[h:h + t + 1, x0:x1 + 1] = 1
    if side_gnd is not None:
        g = int(round((s / 2 + w + side_gnd) / d))
        fixed[h:h + t + 1, g:] = True
    p = np.pad(eps, 1, mode='edge')
    gx = 0.5 * (p[:-1, 1:-1] + p[1:, 1:-1])          # conductance of horizontal links, rows ny+1
    gy = 0.5 * (p[1:-1, :-1] + p[1:-1, 1:])          # vertical links, cols nx+1
    r, c, v = [], [], []
    for a, b, g in ((idx[:, :-1], idx[:, 1:], gx), (idx[:-1, :], idx[1:, :], gy)):
        a, b, g = a.ravel(), b.ravel(), g.ravel()
        r += [a, b, a, b]; c += [b, a, a, b]; v += [-g, -g, g, g]
    A = sp.csr_matrix((np.concatenate(v), (np.concatenate(r), np.concatenate(c))), shape=(N, N))
    f = fixed.ravel(); V = val.ravel().copy()
    free = ~f
    V[free] = sla.spsolve(A[free][:, free].tocsc(), -A[free][:, f] @ V[f])
    return E0 * float(V @ (A @ V))      # energy: C = V' A V for 1 V


def zdiff(w, s, **k):
    c = cap(w, s, ER, ERM, **k)
    c0 = cap(w, s, 1.0, 1.0, **k)
    return 2 / (C0 * np.sqrt(c * c0)), c / c0


# Geometry used in rk_net.py (MDI, PCI, NECK): name, target, width, gap, where, limit in percent
USED = [('MDI', 100, 0.12, 0.17, 'all 100 ohm pairs', 10), ('PCIe', 85, 0.17, 0.15, 'PCIe pairs after the connector', 10),
        ('PCIe neck', 85, 0.10, 0.13, 'about 4 mm between the J1 pads', None)]


if __name__ == '__main__':
    print(f'outer layer, h={H} mm er={ER}, copper {T} mm, mask {MASK} mm er={ERM}')
    print('geometry on the board')
    bad = 0
    for name, tgt, w, s, where, lim in USED:
        for sg in (None, 0.2):
            z, ee = zdiff(w, s, side_gnd=sg)
            err = 100 * (z / tgt - 1)
            bad += lim is not None and abs(err) > lim
            print(f'{name:9s} w={w:.3f} gap={s:.3f}  ground pour {"far " if sg is None else "0.2 mm"}  Zdiff={z:6.1f} ohm  er_eff={ee:.2f}  error to {tgt}: {err:+.1f} %  ({where})')
    print('neighbouring geometries')
    for name, tgt, cases in (('MDI', 100, [(0.10, 0.15), (0.115, 0.15), (0.115, 0.18), (0.12, 0.20), (0.13, 0.25)]),
                             ('PCIe', 85, [(0.15, 0.15), (0.155, 0.15), (0.16, 0.16), (0.17, 0.20)])):
        for w, s in cases:
            z, ee = zdiff(w, s)
            print(f'{name:9s} w={w:.3f} gap={s:.3f}  Zdiff={z:6.1f} ohm  er_eff={ee:.2f}  error to {tgt}: {100 * (z / tgt - 1):+.1f} %')
    raise SystemExit(1 if bad else 0)
