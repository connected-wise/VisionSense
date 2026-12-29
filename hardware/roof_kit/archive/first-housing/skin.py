"""Fairing: two thermoformed halves with a joggled lap joint, inlet and outlet grilles, seals and screws."""
import math

import cadquery as cq
import numpy as np

import params as P
import skin_surface as K
from util import add, at, bx, comp, cyl, fuse, mx, my, poly, poly_xz, put, rbx, wp

T = P.SKIN_T
GAP = 2.0                         # shut line around sensors and at the joint
GR_Y = (173.0, 428.0)             # front grille, both sides
GR_Z = (30.0, 95.0)
VB = None


def vband():
    """Profile parameter of the line between the dark sensor band and the white cap."""
    global VB
    if VB is None:
        VB = K.v_of_z(P.SK['band_nose'], 0.0)
    return VB


def sensor_cutters():
    from mounts import POD, POD_CFG, _sq, quarter_opening
    out = {}
    for sid, (_, dy) in POD_CFG.items():
        c = _sq(-26, 26, POD + 2 * GAP, 5) if dy == 0 else quarter_opening(1 if dy > 0 else -1)
        out[sid] = wp(at(c, sid))
    r0 = P.SENS['R0']['pos']
    out['R0'] = bx(r0[0] - 30, r0[0] + 40, -71.5 - 2.5, 71.5 + 2.5, -10, r0[2] + 48.5 + 2.6).edges('|X').fillet(6)
    for sid in ('R1', 'R2', 'R3', 'R4'):
        s = P.SENS[sid]
        w, h = 97, 79
        c = bx(-60, 60, -w / 2 - 2.5, w / 2 + 2.5, -h / 2 - 2.5, h / 2 + 2.5).edges('|X').fillet(9)
        out[sid] = wp(put(c, s['pos'], P.rot((0, 0, s['rpy'][2]))))
    return out


def grille_prism(grow, front=True, sy=1):
    c = bx(480, 560, GR_Y[0] - grow, GR_Y[1] + grow, GR_Z[0] - grow, GR_Z[1] + grow).edges('|X').fillet(8 + grow)
    c = c.val()
    if sy < 0:
        c = c.mirror('XZ')
    if not front:
        c = c.mirror('YZ')
    return wp(c)


def deck_prism(grow):
    from thermal import REAR_LOUVRE as L
    return bx(L[0] - grow, L[1] + grow, -L[2] - grow, L[2] + grow, 90, 200).edges('|Z').fillet(12 + grow)


def cable_notch():
    """Slot for the cable fin in the collar of the rear half."""
    return bx(-110, -45, -8.6, 8.6, 176, 260).edges('|Z and <X').fillet(6)


def screw_points():
    """M5 skin screws: position on the outer surface and outward normal."""
    out = []
    for sx in (1, -1):
        for sy in (1, -1):
            out.append(('nose' if sx > 0 else 'tail', _on_side(sx * 540, sy * 160, 68, 'x')))
            out.append(('corner', _on_side(414 if sx > 0 else -303, sy * 560, 68, 'y')))
    for sy in (1, -1):
        out.append(('side', _on_side(158, sy * 560, 68, 'y')))
        for z in (32, 88):
            out.append(('lap', _on_side(10, sy * 560, z, 'y')))
        out.append(('deck', _on_deck(10, sy * 420)))
        out.append(('deck', _on_deck(10, sy * 210)))
    return out


def _on_side(x, y, z, ax):
    vv = np.linspace(0, .5, 1500)
    if ax == 'y':
        s = K.PERIM / 4 * np.sign(y) - np.sign(y) * x
        s = _solve(lambda q: K.surface([q], [_v_at(q, z, vv)])[0, 0, 0] - x, s - 60, s + 60)
    else:
        s = y if x > 0 else K.PERIM / 2 - y
        s = _solve(lambda q: K.surface([q], [_v_at(q, z, vv)])[0, 0, 1] - y, s - 60, s + 60)
    v = _v_at(s, z, vv)
    return K.surface([s], [v])[0, 0], _nrm(s, v)


def _v_at(s, z, vv):
    return float(np.interp(z, K.surface([s], vv)[0][:, 2], vv))


def _solve(f, a, b):
    fa = f(a)
    for _ in range(40):
        m = (a + b) / 2; fm = f(m)
        if fa * fm <= 0:
            b = m
        else:
            a, fa = m, fm
    return (a + b) / 2


def _nrm(s, v):
    n = K.normals(np.array([s]), np.array([v]))[0, 0]
    p = K.surface([s], [v])[0, 0]
    return n if n @ np.array([p[0], p[1], 300 - 0 * p[2]]) > 0 else -n


def _on_deck(x, y):
    ph = math.atan2(y, x)
    xo, yo = K._ray_outline(ph)
    s = K._arc_of(xo, yo)
    vv = np.linspace(.2, 1, 3000)
    p = K.surface([s], vv)[0]
    i = np.argmin(abs(np.hypot(p[:, 0], p[:, 1]) - math.hypot(x, y)))
    return p[i], _nrm(s, vv[i])


def screw(p, n):
    """Flanged button head M5 with washer, black, sits on the skin."""
    q = tuple(p)
    d = tuple(n)
    return cyl(q, d, 6.0, 1.0).union(cyl(tuple(p + n * .9), d, 4.6, 2.2)).cut(cyl(tuple(p + n * 1.9), d, 1.5, 3))


def half(front, v0=0.0, v1=1.0, d0=0.0, d1=T):
    """One skin half without the lap flange, all openings cut."""
    n = 58 if (v0, v1) == (0.0, 1.0) else (18 if v1 < .6 else 46)
    s = wp(K.slab(K.s_range(front, extra=26), K.v_grid(v0, v1, n), d0, d1))
    s = s.intersect(bx(GAP / 2, 700, -700, 700, -5, 400) if front else bx(-700, -GAP / 2, -700, 700, -5, 400))
    return _openings(s, front)


def _openings(s, front):
    cut = []
    cs = sensor_cutters()
    want = ('C0', 'C1', 'C2', 'C3', 'R0', 'R1', 'R2') if front else ('C4', 'C5', 'C6', 'R3', 'R4')
    cut += [cs[k] for k in want]
    cut += [grille_prism(0, front, sy) for sy in (1, -1)]
    if not front:
        cut += [deck_prism(0), cable_notch()]
    for kind, (p, n) in screw_points():
        if (p[0] > 0) == front:
            cut.append(cyl(tuple(p - 12 * n), tuple(n), 2.9, 20))
    for c in cut:
        s = s.cut(c)
    return s


def lap(front=False):
    """Joggled flange of the rear half that runs 22 mm under the front half."""
    sr = K.s_range(False, extra=40)
    vg = K.v_grid(0.0, K_LAP_V(), 46)
    a = wp(K.slab(sr, vg, 3.25, 5.75)).intersect(bx(-14, 22, -700, 700, -5, 400))
    b = wp(K.slab(sr, vg, 1.5, 5.75)).intersect(bx(-14, -GAP / 2, -700, 700, -5, 400))
    f = a.union(b)
    for kind, (p, n) in screw_points():
        if abs(p[0] - 10) < 2:
            f = f.cut(cyl(tuple(p - 12 * n), tuple(n), 3.4, 20))
    return f


def K_LAP_V():
    """The lap ends on the deck before the bridge arms."""
    return K.v_of_z(150.5, K.PERIM / 4)


def grille(front, sy):
    """Inlet grille: a 9 mm thick piece of the same surface with sloped slots."""
    a, b = GR_Y[0] - 6, GR_Y[1] + 6
    s0 = np.linspace(a, b + 6, 30)
    if sy < 0:
        s0 = -s0[::-1]
    if not front:
        s0 = K.PERIM / 2 - s0[::-1]
    vv = np.linspace(K.v_of_z(GR_Z[0] - 6), K.v_of_z(GR_Z[1] + 6), 10)
    g = wp(K.slab(s0, vv, .4, 9.0)).intersect(grille_prism(-1.3, front, sy))
    sl = None
    n = 5
    pitch = (GR_Z[1] - GR_Z[0] - 8) / n
    ys = np.linspace(GR_Y[0] + 6, GR_Y[1] - 6, 5)
    for i in range(n):
        z = GR_Z[0] + 4 + pitch * (i + .5)
        h = pitch / 2 - 2.0
        for y0, y1 in zip(ys[:-1], ys[1:]):
            c = poly_xz([(560, z - h - 4), (560, z + h - 4), (490, z + h + 14), (490, z - h + 14)], y0 + 2.2, y1 - 2.2)
            c = c.val()
            if sy < 0:
                c = c.mirror('XZ')
            if not front:
                c = c.mirror('YZ')
            sl = wp(c) if sl is None else sl.add(wp(c))
    return g.cut(wp(cq.Compound.makeCompound(sl.vals())))


def deck_louvre():
    from thermal import REAR_LOUVRE as L
    s0 = np.linspace(K.PERIM / 2 - 230, K.PERIM / 2 + 230, 41)
    vv = np.linspace(.22, .75, 26)
    g = wp(K.slab(s0, vv, .4, 9.0)).intersect(deck_prism(-1.3))
    n = 9
    x0, x1 = L[0] + 7, L[1] - 7
    p = (x1 - x0) / n
    cs = []
    for i in range(n):
        x = x0 + p * (i + .5)
        h = p / 2 - 2.3
        for y0, y1 in ((-L[2] + 7, -32), (-28, 28), (32, L[2] - 7)):
            cs.append(poly_xz([(x - h - 14, 180), (x + h - 14, 180), (x + h + 14, 110), (x - h + 14, 110)], y0, y1).val())
    return g.cut(wp(cq.Compound.makeCompound(cs)))


def collar_seal():
    """EPDM ring between the collar and the mast."""
    zc = P.SK['collar_z']
    ri = P.SK['collar_r'] - T
    s = cyl((0, 0, zc - 7), (0, 0, 1), ri - .1, 6.4).cut(cyl((0, 0, zc - 8), (0, 0, 1), 51.2, 10))
    return s.cut(cable_notch().translate((0, 0, -10)))


def bumpers():
    """EPDM blocks on the bridge arms that carry the deck against hand and snow load."""
    out = []
    z0 = P.BRIDGE_Z0 + P.BRIDGE_T
    for sx in (1, -1):
        for sy in (1, -1):
            zz = float(K.height(sx * 52.0, sy * 181, T)) - .3
            out.append(rbx(sx * 52 - 14, sx * 52 + 14, sy * 181 - 5.5, sy * 181 + 5.5, z0, zz, 3))
    return comp(out)


def wordmark():
    """Film lettering on the front deck."""
    t = cq.Workplane('XY').workplane(offset=100).text('VisionSense', 34, 80, font='Inter', kind='bold', combine=False)
    t = comp(t.vals()).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90).moved(cq.Location(cq.Vector(372, 0, 0)))
    f = wp(K.slab(np.linspace(-190, 190, 25), np.linspace(.2, .7, 20), -.12, .5))
    return f.intersect(wp(t))


def build():
    vb = vband()
    lf = lap()
    for front, nm in ((True, 'front'), (False, 'rear')):
        cap, band = half(front, vb, 1.0), half(front, 0.0, vb)
        full = half(front)
        if not front:
            full = full.union(lf)
        add(f'skin_{nm}', 'skin', cap, 'white', 'asa', 'thermoformed', 'RK1-M-401' if front else 'RK1-M-402', local=full.val(), note='white cap of the half')
        add(f'skin_{nm}_band', 'skin', band, 'black', 'asa', 'thermoformed', 'RK1-M-401' if front else 'RK1-M-402', note='satin black paint zone of the same moulding')
        for sy, ny in ((1, 'left'), (-1, 'right')):
            add(f'grille_{nm}_{ny}', 'skin', grille(front, sy), 'black', 'pa12', 'printed', 'RK1-M-411' + ('L' if (sy > 0) == front else 'R'))
    add('skin_rear_lap', 'skin', lf, 'grey', 'asa', 'thermoformed', 'RK1-M-402', note='lap flange of the rear half')
    add('deck_louvre', 'skin', deck_louvre(), 'black', 'pa12', 'printed', 'RK1-M-412')
    add('collar_seal', 'skin', collar_seal(), 'rubber', 'epdm', 'cut', 'RK1-M-413')
    add('skin_bumpers', 'skin', bumpers(), 'rubber', 'epdm', 'cut', 'RK1-M-414')
    add('wordmark', 'skin', wordmark(), 'grey', mass=.004, note='printed film')
    add('skin_screws', 'skin', comp([screw(p, n) for _, (p, n) in screw_points()]), 'black', 'stainless', mass=.060, fastener=True)
