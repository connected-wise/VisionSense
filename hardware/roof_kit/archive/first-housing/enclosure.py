"""Sealed compute box: body, lid with fins, O-ring, brackets, pads, bulkhead connectors."""
import math

import cadquery as cq
import numpy as np

import params as P
from util import add, bx, cap_screw, comp, cyl, fuse, hexa, my, poly, poly_xz, rbx, wp

X0, X1, Y = P.BOX_X0, P.BOX_X1, P.BOX_Y
FW, FT = P.FLANGE_W, P.FLANGE_T
FZ1 = P.LID_Z0                    # top of the body flange = underside of the lid
FZ0 = FZ1 - FT
R_OUT = 10.0                      # outer corner radius of the walls
SCREW_OFF = 5.9                   # lid screw line outside the wall face

# ------------------------------------------------------------------ panel layout
REAR_Z, SIDE_Z = 72.0, 36.0
M12_Y = [(-45, 'CABIN', 'X'), (-18, 'LIDAR-A', 'X'), (9, 'LIDAR-B', 'X'), (36, 'LIDAR-C', 'X'), (63, 'AUX', 'X'), (90, 'CTRL', 'A')]
DTP_Y = -88.0
FAKRA_X = [30.0, 60.0, 90.0, 120.0]
GLANDS_L = [(-52, 34), (-74, 34), (-96, 34), (-118, 34), (-140, 34), (-110, 60), (-132, 60), (-154, 60), (-52, 60)]
GLAND_USE = ['R0', 'R1', 'R2', 'R3', 'R4', 'LIDAR-A power', 'LIDAR-B power', 'LIDAR-C power', 'NAV']
FAN_GLANDS = [(-104, 70), (104, 70)]
VENT = (-130.0, 58.0)


def lid_screw_points():
    """Screw positions, 5.9 mm outside the wall, pitch below 58 mm, corners left out."""
    ax, ay = (X1 - X0) / 2 + SCREW_OFF, Y + SCREW_OFF
    cx = (X0 + X1) / 2
    pts = []
    for sy in (1, -1):
        for x in np.linspace(-ax + 11, ax - 11, 7):
            pts.append((cx + x, sy * ay))
    for sx in (1, -1):
        for y in np.linspace(-ay + 11, ay - 11, 7):
            pts.append((cx + sx * ax, y))
    return pts


def _outline(off, z0, z1, r):
    return rbx(X0 - off, X1 + off, -Y - off, Y + off, z0, z1, r)


def _ear(sx, sy):
    x, y = sx * P.POST_X, P.POST_Y
    e = bx(x - 17, x + 17, Y - 1, y + 13, FZ0, FZ1).edges('|Z and >Y').fillet(10)
    for dx in (-15, 11):
        e = e.union(wp(cq.Workplane('YZ').workplane(offset=x + dx).polyline([(Y - 1, FZ0 + 1), (y + 6, FZ0 + 1), (y + 6, FZ0 - 4), (Y - 1, FZ0 - 26)]).close().extrude(4).val()))
    return e if sy > 0 else wp(my(e))


def bosses():
    """Board supports on the floor. Returned with the tapped hole size."""
    out = []
    z0 = P.FLOOR_Z - .5
    for name, z, r in (('RK-CAR', P.CAR_BOT, 4.5), ('RK-CAM4-B', P.CAM_BOT, 4.5), ('RK-NET', P.NET_BOT, 4.0), ('RK-PWR', P.PWR_BOT, 4.0)):
        for h in P.HOLES[name]:
            x, y = P.c2k(*h)
            out.append((x, y, z0, z, r))
    for x, y in SHELF_BOSS:
        out.append((x, y, z0, P.CAM_BOT - 6.0, 4.5))
    return out


# RK-CAM4-A sits over the edge of RK-NET, so it stands on a small shelf plate instead of four floor bosses.
_a = P.LAYOUT['RK-CAM4-A']
SHELF_BOSS = [P.c2k(xc, yc) for xc, yc in ((-18, 104), (36, 81), (36, 127))]


def body():
    s = _outline(0, P.BOX_Z0, FZ1, R_OUT)
    s = s.union(_outline(FW, FZ0, FZ1, R_OUT + 6))
    # blend under the flange for the cutter and for stiffness
    for sx in (1, -1):
        for sy in (1, -1):
            s = s.union(_ear(sx, sy))
    s = s.cut(rbx(X0 + P.WALL, X1 - P.WALL, -Y + P.WALL, Y - P.WALL, P.FLOOR_Z, FZ1 + 1, R_OUT - P.WALL))
    # wall pads for the bracket screws (blind) and connector faces
    pads = []
    for x, d in ((X1 - P.WALL, -1), (X0 + P.WALL, 1)):
        for sy in (1, -1):
            pads.append(bx(x, x + d * 6, sy * 130 - 20, sy * 130 + 20, 56, 80).edges('|X').fillet(4))
    # floor island under the RK-PWR power stage
    px0, py0 = P.c2k(P.LAYOUT['RK-PWR']['x'][0] + 12, P.LAYOUT['RK-PWR']['y'][0] + 14)
    px1, py1 = P.c2k(P.LAYOUT['RK-PWR']['x'][1] - 12, P.LAYOUT['RK-PWR']['y'][1] - 14)
    pads.append(rbx(px1, px0, py1, py0, P.FLOOR_Z - .5, P.PWR_BOT - 2.0, 4))
    s = fuse([s] + pads)
    for x, y, z0, z1, r in bosses():
        s = s.union(cyl((x, y, z0), (0, 0, 1), r, z1 - z0))
    for x, y, z0, z1, r in bosses():
        s = s.cut(cyl((x, y, z1 - 9), (0, 0, 1), 1.25, 10))                     # M3 tapped, 8 deep
    # O-ring groove: centre line on the wall centre plus 2 mm
    g = P.GROOVE_W / 2
    off = -P.WALL + 2.0 + g
    ring = _outline(off + g, FZ1 - P.GROOVE_D, FZ1 + 1, R_OUT + off + g).cut(_outline(off - g, FZ1 - P.GROOVE_D - 1, FZ1 + 2, R_OUT + off - g))
    s = s.cut(ring)
    for x, y in lid_screw_points():
        s = s.cut(cyl((x, y, FZ1 - 7), (0, 0, 1), 1.65, 8))                     # M4 tapped, helicoil
    for sx in (1, -1):
        for sy in (1, -1):
            s = s.cut(cyl((sx * P.POST_X, sy * P.POST_Y, FZ0 - 1), (0, 0, 1), 4.25, FT + 2))
    # bracket screws, blind M6 from outside
    for x, d in ((X1, 1), (X0, -1)):
        for sy in (1, -1):
            for dy in (-11, 11):
                s = s.cut(cyl((x + d, sy * 130 + dy, 68), (-d, 0, 0), 2.5, 9.5))
    # rear bulkhead
    for y, _, _ in M12_Y:
        s = s.cut(cyl((X0 - 1, y, REAR_Z), (1, 0, 0), 8.1, 8))
    s = s.cut(bx(X0 - 1, X0 + 6, DTP_Y - 15.5, DTP_Y + 15.5, REAR_Z - 9.5, REAR_Z + 9.5).edges('|X').fillet(3))
    for dy in (-20, 20):
        s = s.cut(cyl((X0 - 1, DTP_Y + dy, REAR_Z), (1, 0, 0), 2.1, 8))
    # sides
    for x in FAKRA_X:
        for sy in (1, -1):
            s = s.cut(cyl((x, sy * (Y + 1), SIDE_Z), (0, -sy, 0), 7.6, 8))
    for x, z in GLANDS_L:
        s = s.cut(cyl((x, Y + 1, z), (0, -1, 0), 6.05, 8))
    for y, z in FAN_GLANDS:
        s = s.cut(cyl((X1 + 1, y, z), (-1, 0, 0), 6.05, 8))
    s = s.cut(cyl((VENT[0], -Y - 1, VENT[1]), (0, 1, 0), 6.05, 8))
    return s


def pedestal_box():
    x, y = P.c2k(*P.MODULE_C)
    return x - 100 / 2 + 1, x + 100 / 2 - 1, y - 87 / 2 + 1, y + 87 / 2 - 1


def lid():
    """Machined lid: plate, fins on the wet side, pedestal for the module on the dry side."""
    s = _outline(FW, FZ1, P.BOX_Z1, R_OUT + 6)
    # the plate is 6 mm under the fins and at the edge, 4 mm in the free areas
    for sy in (1, -1):
        s = s.cut(bx(X0 + 18, X1 - 18, sy * 112, sy * 147, FZ1 - 1, FZ1 + 2).edges('|Z').fillet(8))
    s = s.cut(rbx(P.FIN_X1 + 8, X1 - 14, -100, 100, FZ1 - 1, FZ1 + 2, 8))
    a, b, c, d = pedestal_box()
    ped = rbx(a, b, c, d, FZ1 - P.PEDESTAL_H, FZ1 + .5, 4)
    s = s.union(ped)
    n = int((P.FIN_W - P.FIN_T) / P.FIN_P) + 1
    span = (n - 1) * P.FIN_P
    pts = [(0, -span / 2 + i * P.FIN_P) for i in range(n)]
    fins = (cq.Workplane('XY').workplane(offset=P.BOX_Z1 - .3).center((P.FIN_X0 + P.FIN_X1) / 2, 0).pushPoints(pts).rect(P.FIN_L, P.FIN_T).extrude(P.FIN_H + .3))
    # leading corners cut back so spray and leaves do not catch
    s = s.union(fins)
    for x, y in lid_screw_points():
        s = s.cut(cyl((x, y, FZ1 - 1), (0, 0, 1), 2.25, 10))
    return s


def lid_step_notes():
    n = int((P.FIN_W - P.FIN_T) / P.FIN_P) + 1
    return dict(fins=n, area_mm2=2 * n * P.FIN_L * P.FIN_H + (P.FIN_W - n * P.FIN_T) * P.FIN_L)


def oring():
    g = P.GROOVE_W / 2
    off = -P.WALL + 2.0 + g
    h = P.GROOVE_D
    w = 3.45      # cord squeezed to 2.25 mm keeps its area of 7.07 mm2
    return (_outline(off + w / 2, FZ1 - h, FZ1, R_OUT + off + w / 2).cut(_outline(off - w / 2, FZ1 - h - 1, FZ1 + 1, R_OUT + off - w / 2)))


def box_bracket():
    """Angle bracket from the box wall to the cross member, front left. 6 mm."""
    x, y = X1, 130.0
    s = fuse([bx(x, x + 6, y - 22, y + 22, P.LONG_Z1, 81), bx(x, P.CM_FRONT_X + 16, y - 22, y + 22, P.LONG_Z1, P.LONG_Z1 + 6)])
    s = s.union(poly_xz([(x + 5, P.LONG_Z1 + 5), (x + 20, P.LONG_Z1 + 5), (x + 5, P.LONG_Z1 + 22)], y - 3, y + 3))
    for dy in (-11, 11):
        s = s.cut(cyl((x - 1, y + dy, 68), (1, 0, 0), 3.3, 8))
        s = s.cut(cyl((x + 6, y + dy, 68), (1, 0, 0), 5.5, 30))
    dx = P.CM_FRONT_X - x
    s = s.cut(bx(x + dx - 3, x + dx + 3, y - 4.25, y + 4.25, 50, 60)).cut(cyl((x + dx - 3, y, 50), (0, 0, 1), 4.25, 10)).cut(cyl((x + dx + 3, y, 50), (0, 0, 1), 4.25, 10))
    return s.edges('|X and >Z').fillet(6)


def cam_shelf():
    """2 mm plate that carries RK-CAM4-A on four press-in standoffs."""
    a = P.LAYOUT['RK-CAM4-A']
    z1 = P.CAM_BOT - 4.0
    (x0, y0), (x1, y1) = P.c2k(a['x'][0], a['y'][1]), P.c2k(a['x'][1], a['y'][0])
    s = bx(x0, x1, y0, y1, z1 - 2, z1).edges('|Z').fillet(3)
    s = s.cut(rbx(x0 + 14, x1 - 14, min(y0, y1) + 20, max(y0, y1) - 16, z1 - 3, z1 + 1, 4))
    for h in P.HOLES['RK-CAM4-A']:
        x, y = P.c2k(*h)
        s = s.union(cyl((x, y, z1 - .5), (0, 0, 1), 2.7, 4.5)).cut(cyl((x, y, z1 - 3), (0, 0, 1), 1.25, 12))
    for x, y in SHELF_BOSS:
        s = s.cut(cyl((x, y, z1 - 3), (0, 0, 1), 1.7, 5))
    return s


# ------------------------------------------------------------------ bought connectors, simplified
def m12(y, mated, xcoded=True):
    x = X0
    body = fuse([cyl((x + 18, y, REAR_Z), (-1, 0, 0), 7.9, 18), cyl((x, y, REAR_Z), (-1, 0, 0), 10.5, 3), cyl((x - 3, y, REAR_Z), (-1, 0, 0), 6.0, 8),
                 hexa((x + 4, y, REAR_Z), (1, 0, 0), 19, 3)])
    if mated:
        plug = fuse([cyl((x - 4, y, REAR_Z), (-1, 0, 0), 9.3, 14), cyl((x - 18, y, REAR_Z), (-1, 0, 0), 8.0, 26), cyl((x - 44, y, REAR_Z), (-1, 0, 0), 3.4, 26)])
    else:
        plug = cyl((x - 4, y, REAR_Z), (-1, 0, 0), 9.0, 11)
    plug = plug.cut(cyl((x - 2, y, REAR_Z), (-1, 0, 0), 6.1, 9.2))
    return body, plug


def dtp():
    x, y, z = X0, DTP_Y, REAR_Z
    b = fuse([bx(x - 3, x, y - 26, y + 26, z - 13, z + 13).edges('|X').fillet(4), bx(x, x + 24, y - 15, y + 15, z - 9, z + 9).edges('|X').fillet(2.5),
              bx(x - 20, x - 3, y - 14, y + 14, z - 8.5, z + 8.5).edges('|X').fillet(3)])
    p = bx(x - 46, x - 6, y - 17, y + 17, z - 11.5, z + 11.5).edges('|X').fillet(4)
    p = p.cut(bx(x - 20.2, x, y - 14.2, y + 14.2, z - 8.7, z + 8.7))
    cab = [cyl((x - 45, y + dy, z + dz), (-1, 0, 0), 2.9, 26) for dy in (-6, 6) for dz in (-4, 4)]
    return b, fuse([p] + cab)


def fakra(x, sy, mated=True):
    y = sy * Y
    d = (0, sy, 0)
    b = fuse([cyl((x, y - sy * 16, SIDE_Z), d, 7.4, 16), cyl((x, y, SIDE_Z), d, 10.0, 3.0), bx(x - 5.5, x + 5.5, y + sy * 2.5, y + sy * 13, SIDE_Z - 5.5, SIDE_Z + 5.5)])
    p = bx(x - 7.2, x + 7.2, y + sy * 4, y + sy * 27, SIDE_Z - 7.2, SIDE_Z + 7.2).edges('|Y').fillet(2)
    p = p.cut(bx(x - 5.7, x + 5.7, y, y + sy * 13.2, SIDE_Z - 5.7, SIDE_Z + 5.7))
    p = p.union(cyl((x, y + sy * 26, SIDE_Z), d, 1.9, 22))
    return b, p


def gland(p, d, cable=3.2):
    q = lambda t: tuple(p[i] + d[i] * t for i in range(3))
    s = fuse([cyl(q(-9), d, 5.95, 9), hexa(q(0), d, 15, 5), cyl(q(5), d, 7.0, 9)])
    if cable:
        s = s.union(cyl(q(13), d, cable, 22))
    return s


def vent():
    p = (VENT[0], -Y, VENT[1])
    return fuse([cyl((p[0], p[1] + 9, p[2]), (0, -1, 0), 5.95, 9), cyl(p, (0, -1, 0), 9.0, 6).edges('<Y').fillet(1.5)])


def build():
    add('box_body', 'box', body(), 'white', '6061', 'machined', 'RK1-M-201', note='bare aluminium inside')
    add('box_lid', 'box', lid(), 'alu', '6061', 'machined', 'RK1-M-202')
    add('box_oring', 'box', oring(), 'orange', 'silicone', 'cut', 'RK1-M-203')
    b = box_bracket()
    for nx in ('front', 'rear'):
        for sy, ny in ((1, 'left'), (-1, 'right')):
            s = b.val()
            if nx == 'rear':
                s = s.mirror('YZ').translate(cq.Vector(X0 + X1, 0, 0))
            if sy < 0:
                s = s.mirror('XZ')
            add(f'box_bracket_{nx}_{ny}', 'box', s, 'alu_dark', '6061', 'cut', 'RK1-M-204')
    add('lid_screws', 'box', comp([cap_screw((x, y, P.BOX_Z1), (0, 0, 1), 4) for x, y in lid_screw_points()]), 'steel', 'stainless', fastener=True)
    add('cam_board_shelf', 'box', cam_shelf(), 'alu', '5052', 'sheet', 'RK1-M-205')
    a, bb, c, d = pedestal_box()
    add('gel_module', 'box', bx(a + 2, bb - 2, c + 2, d - 2, P.TTP_Z, P.TTP_Z + P.TTP_GAP), 'gel', mass=.012, note='dispensed gel 7.5 W/mK')
    px0, py0 = P.c2k(P.LAYOUT['RK-PWR']['x'][0] + 14, P.LAYOUT['RK-PWR']['y'][0] + 16)
    px1, py1 = P.c2k(P.LAYOUT['RK-PWR']['x'][1] - 14, P.LAYOUT['RK-PWR']['y'][1] - 16)
    add('pad_power_board', 'box', bx(px1, px0, py1, py0, P.PWR_BOT - 2.0, P.PWR_BOT), 'gel', mass=.030, note='gap pad 2 mm, 5 W/mK or better')
    for y, nm, code in M12_Y:
        mated = nm in ('CABIN', 'LIDAR-A', 'CTRL')
        r, p = m12(y, mated)
        add(f'm12_{nm.lower().replace("-", "_")}', 'box', r, 'steel', mass=.022, note=f'M12 {code}-coded')
        add(f'm12_{nm.lower().replace("-", "_")}_{"plug" if mated else "cap"}', 'box', p, 'black', mass=.025 if mated else .006)
    r, p = dtp()
    add('dtp04_4p', 'box', r, 'grey', mass=.045)
    add('dtp06_4s_plug', 'box', p, 'black', mass=.050)
    for sy, ny, brd in ((1, 'left', 'a'), (-1, 'right', 'b')):
        rs, ps = zip(*[fakra(x, sy) for x in FAKRA_X])
        add(f'fakra_{brd}', 'box', comp(rs), 'steel', mass=.040)
        n = 4 if brd == 'a' else 3
        add(f'fakra_{brd}_plugs', 'box', comp(ps[:n]), 'black', mass=.010 * n)
    add('glands_radar', 'box', comp([gland((x, Y, z), (0, 1, 0)) for x, z in GLANDS_L[:5]]), 'black', mass=.040)
    add('glands_lidar_power', 'box', comp([gland((x, Y, z), (0, 1, 0), 2.6 if i == 0 else 0) for i, (x, z) in enumerate(GLANDS_L[5:8])]), 'black', mass=.024)
    add('gland_nav', 'box', gland((GLANDS_L[8][0], Y, GLANDS_L[8][1]), (0, 1, 0), 3.4), 'black', mass=.008)
    add('glands_fans', 'box', comp([gland((X1, y, z), (1, 0, 0), 2.4) for y, z in FAN_GLANDS]), 'black', mass=.016)
    add('pressure_vent', 'box', vent(), 'black', mass=.006)
