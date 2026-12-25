"""RK1 compact pod: every sensor and the computer in one housing. Concept model, millimetres.

Kit frame: x forward, y left, z up, origin on the crossbar top plane, below the lidar axis.
Cooling follows design E of cooling.md, the holding parts follow strength.md.
Air path: slot under the front dome edge, over the radar pockets, down in front of the fins, back between the fins under the
cover sheet, through the opening in the fan bay wall, down in front of the fans, out through the rear grille.
"""
import math
import sys
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'cad'))
import params as P

# ------------------------------------------------------------------ outline
A, B, CH = 210.0, 200.0, 80.0          # half length, half width, corner cut
RAIL = dict(y=120.0, w=40.0, h=40.0, t=3.0, l=980.0)
PADS = 2.0                             # rubber pads between rail and body
Z0, ZR = 42.0, 145.0                   # underside of the body, top of the sensor ring
WALL = 4.0
ZS, ZL = 96.0, 106.0                   # seal plane, top of the lid plate
FINS = dict(x0=-120, x1=122, y0=-92, y1=132, z1=142.0, t=1.6, p=5.0)
COVER = (143.0, 144.0)                 # cover sheet over fins and fan bay
SLOT = 12.0                            # air intake under the dome edge, in front and at both front corners
SLOT_X = 128.0                         # the intake lies in front of this x
ZD = ZR + .8 + SLOT                    # lower edge of the dome above the intake
LIDAR_Z = 259.0                        # optical centre
NECK_Z = LIDAR_Z - 37.0
PLATE = 6.0                            # lidar plate
POST_D = 13.0                          # lidar posts, in pairs in line with the air, beside RK-NAV
POSTS = [(sx * 20.0, sy * 37.5) for sx in (1, -1) for sy in (1, -1)]
XR, XF = -160.0, 163.0                 # inside faces of the sealed space, rear and front
FACE = (A + B - CH) / math.sqrt(2)     # distance of the corner faces from the axis
FAN_X, FAN_Z = (-205.0, -180.0), 99.0  # fans 16 mm behind the bay wall, 1 mm in front of the grille

# ------------------------------------------------------------------ sensors
CX, CY = (A + A - CH) / 2, (B + B - CH) / 2        # middle of a corner face
ZRAD, ZCAM = 93.0, 120.0


def S(sid, pos, rpy):
    P.SENS[sid] = dict(P.SENS[sid], pos=list(pos), rpy=list(rpy))


S('L0', (0, 0, LIDAR_Z), (0, 0, 0))
S('R0', (A - 1, 0, ZRAD + .5), (0, 0, 0))
for sid, sx, sy, yaw in (('R1', 1, 1, 45), ('R2', 1, -1, -45), ('R3', -1, 1, 135), ('R4', -1, -1, -135)):
    S(sid, (sx * (CX - .7), sy * (CY - .7), ZRAD), (0, 0, yaw))
S('C0', (A - 5, 96, ZCAM), (0, -4, 0)); S('C1', (A - 5, -96, ZCAM), (0, 0, 0))
S('C2', (98, B - 5, ZCAM), (0, -12, 90)); S('C3', (98, -B + 5, ZCAM), (0, -12, -90))
S('C4', (-A + 5, 100, ZCAM), (0, -4, 180)); S('C5', (-A + 5, -100, ZCAM), (0, 0, 180))      # rear wide, rear long range
P.SENS.pop('C6', None)
ANT = 118.0
ANT_Z = COVER[1] + 13.4                 # underside of the antennas: air passes below them
_ant = [dict(u, pos=[x, 0, ANT_Z + 12.35], size=[92.9, 108.5, 24.7]) for u, x in zip(P.SPEC['sensors']['gnss_antennas'], (ANT, -ANT))]
P.antennas = lambda: _ant
P.SENS['A0'], P.SENS['A1'] = _ant

# ------------------------------------------------------------------ boards
P.CARRIER_X0, P.CARRIER_Y0 = 97.0, 157.0
CAR_T = 1.71                            # RK-CAR board thickness, the other boards have 1.6 mm
P.TTP_Z = ZS - 9.4
P.MOD_Z0 = P.TTP_Z - P.MOD_H
P.CAR_TOP = P.MOD_Z0 - P.MOD_STANDOFF
P.CAR_BOT = P.CAR_TOP - CAR_T
P.CAM_TOP, P.NET_TOP = P.CAR_TOP, P.CAR_BOT - 10
P.PWR_TOP = Z0 + WALL + 6 + P.PCB_T
P.NAV_TOP = NECK_Z - 24
_pw = P.LAYOUT['RK-PWR']; _pw['x'] = [v - 6 for v in _pw['x']]; _pw['y'] = [v - 5 for v in _pw['y']]
P.LAYOUT['RK-CAM4-A'].update(x=[-24, 51.1], y=[69.7, 129.8])
P.LAYOUT['RK-CAM4-B'].update(x=[179.9, 240.0], y=[-29, 46.1])      # turned 90 degrees clockwise, jacks to the right side of the car
SHELF_T, STANDOFF = 2.0, 4.0            # shelf and standoffs under the camera boards

import boards
import sensors_cad
from util import REG, add, at, bx, comp, cyl, fuse, poly, put, rbx, wp
from mounts import pipe

BIG = {   # large parts of the finished boards, read from the KiCad files: footprint, side, x0, y0, x1, y1 in board coordinates. Parts that the pod does not fit are left out
    'RK-PWR': ([160, 90], [(4, 86, 3.2), (49.6, 85.9, 3.2), (27, 7.4, 3), (141, 5.48, 3), (154.12, 15.36, 3), (102.4, 4.4, 3.2), (4, 4, 3.2), (156, 4, 3.2), (49.6, 4.4, 3.2), (102.4, 85.9, 3.2), (156, 86, 3.2)], [
        ('Molex_Nano-Fit_105314', 'T', 37, 75, 44, 90), ('MP_Terminal_M5', 'T', 147, 39, 158, 49), ('XAL1510', 'T', 68, 70, 84, 87),
        ('Molex_Nano-Fit_105314', 'T', 1, 51, 16, 65), ('TSSOP-24', 'T', 11, 39, 18, 47), ('CP_Elec_10x10.5', 'T', 97, 68, 108, 81),
        ('CP_Elec_10x10.5', 'T', 86, 27, 97, 41), ('Molex_Nano-Fit_105313', 'T', 16, 0, 23, 13), ('Molex_Mini-Fit_Jr_5569', 'T', 24, 0, 39, 23),
        ('L_XAL5050', 'T', 132, 77, 138, 83), ('TSSOP-24', 'T', 2, 39, 10, 47), ('Molex_Nano-Fit_105313', 'T', 8, 0, 15, 13),
        ('Molex_Nano-Fit_105313', 'T', 8, 77, 15, 90), ('JST_SH_SM04', 'T', 127, 0, 134, 7), ('TO-263', 'T', 129, 38, 146, 50),
        ('CP_Elec_10x12.6', 'T', 55, 71, 66, 85), ('TO-263', 'T', 21, 23, 38, 35), ('Molex_Nano-Fit_105314', 'T', 30, 75, 37, 90),
        ('TO-263', 'T', 129, 50, 146, 62), ('Molex_Micro-Fit_3', 'T', 137, 0, 145, 14), ('CP_Elec_10x12.6', 'T', 44, 68, 55, 81),
        ('MP_Terminal_M5', 'T', 147, 56, 158, 67), ('TO-263', 'T', 110, 44, 127, 56), ('XAL1010', 'T', 90, 44, 101, 56),
        ('CP_Elec_10x10.5', 'T', 97, 24, 108, 37), ('Molex_Micro-Fit_3', 'T', 146, 9, 159, 26), ('XAL1510', 'T', 68, 26, 84, 43),
        ('D_SMC', 'T', 138, 66, 147, 72), ('CP_Elec_10x12.6', 'T', 44, 24, 55, 37), ('TO-252', 'T', 113, 68, 124, 75), ('CP_Elec_10x12.6', 'T', 55, 27, 66, 41),
        ('D_SMC', 'T', 127, 66, 137, 72), ('XAL1010', 'T', 1, 24, 12, 37), ('CP_Elec_10x10.5', 'T', 86, 71, 97, 85), ('PinHeader_2', 'T', 111, 10, 120, 18),
        ('HTSSOP-28', 'T', 71, 7, 81, 14), ('LQFP-48', 'T', 120, 15, 130, 25), ('HTSSOP-28', 'T', 71, 51, 81, 58)]),
    'RK-NET': ([64, 150], [(3.3, 3.3, 2.7), (29.8, 63.21, 2.7), (60.9, 146.8, 2.7), (60.7, 3.3, 2.7), (3.1, 146.8, 2.7)], [
        ('Choke_ACT1210', 'T', 8, 62, 11, 67), ('Molex_Nano-Fit_105310', 'T', 1, 83, 11, 97), ('L_Coilcraft-XFL4020', 'T', 49, 10, 54, 15),
        ('Choke_ACT1210', 'T', 14, 62, 18, 67), ('Trans_PulseElectronics-HX5120', 'T', 1, 102, 18, 113), ('Choke_ACT1210', 'T', 1, 62, 4, 67),
        ('JST_SH_BM04', 'T', 58, 91, 64, 99), ('JST_SH_BM04', 'T', 58, 83, 64, 91), ('JST_SH_BM04', 'T', 38, 94, 46, 99),
        ('Choke_ACT1210', 'T', 11, 62, 14, 67), ('TQFP-128', 'T', 34, 75, 52, 93), ('Choke_ACT1210', 'T', 4, 62, 7, 67), ('ASP-184329', 'T', 22, 3, 41, 61),
        ('L_Coilcraft-XFL4020', 'T', 36, 63, 41, 68), ('QFN-64', 'T', 44, 43, 54, 53), ('Trans_PulseElectronics-HX5120', 'T', 46, 60, 64, 72),
        ('ix_Industrial_Harting-09452812561', 'T', 6, 139, 19, 153), ('Molex_Nano-Fit_105310', 'T', 11, 83, 21, 97),
        ('L_Coilcraft-XFL4020', 'T', 10, 52, 15, 57)]),
    'RK-NAV': ([60, 60], [(55, 55, 3.2), (5, 5, 3.2), (5, 55, 3.2), (55, 5, 3.2)], [
        ('L_Bourns-SRP3212', 'T', 13, 50, 17, 53), ('LQFP-48', 'T', 23, 38, 33, 48), ('PinHeader_2', 'T', 49, 28, 58, 35),
        ('L_Bourns-SRP4020', 'T', 10, 35, 17, 40), ('Septentrio_mosaic-G5', 'T', 22, 11, 45, 28), ('SMA_Amphenol_132134', 'B', 41, 1, 49, 10),
        ('SMA_Amphenol_132134', 'B', 29, 1, 37, 10), ('Molex_Nano-Fit_105310', 'B', 34, 46, 48, 56)]),
}
for _n, (_size, _holes, _parts) in BIG.items():
    boards.BD[_n] = dict(size=_size, holes=_holes, parts=[dict(fp=f, val='', side=s, x0=a, y0=b, x1=c, y1=d) for f, s, a, b, c, d in _parts])
# heights by type. MP_Terminal: M5 stud with two ring lugs, assumed. SMA: 9.6 mm jack
boards.HEIGHTS[:0] = [('XAL10', 10, 'grey'), ('XAL15', 10, 'grey'), ('MP_Terminal', 14, 'steel'), ('SMA_', 9.6, 'gold'), ('CP_Elec_10x12.6', 12.8, 'steel'), ('CP_Elec', 10.7, 'steel'),
                      ('ASP-184329', 5.5, 'black'), ('TO-2', 4.6, 'black'), ('HX5120', 2.1, 'black'), ('XFL4020', 2.1, 'grey'), ('SRP', 2.0, 'grey'), ('mosaic', 2.4, 'steel')]
_car, _cam = boards.rk_car, boards.rk_cam4


def rk_car():
    t, P.PCB_T = P.PCB_T, CAR_T
    out = _car()
    P.PCB_T = t
    return out


def rk_cam4(which):
    """Holes 3.7 mm for M3. Board B is turned by 90 degrees clockwise, seen from the top."""
    a, o, z = _cam(which)
    a.c['pcb'] = [boards.pcb(75.1, 60.1, P.HOLES['CAM4'], r=2, d=3.7)]
    if which == 'B':
        z0, z1 = cq.Vector(0, 0, 0), cq.Vector(0, 0, 1)
        a.c = {k: [comp(v).rotate(z0, z1, -90).translate(cq.Vector(60.1, 0, 0))] for k, v in a.c.items()}
    return a, o, z


boards.rk_car, boards.rk_cam4 = rk_car, rk_cam4


def cam_holes(which):
    """Mounting holes of a camera board in the kit frame."""
    ox, oy = P.LAYOUT[f'RK-CAM4-{which}']['x'][0], P.LAYOUT[f'RK-CAM4-{which}']['y'][0]
    return [P.c2k(*((ox + x, oy + y) if which == 'A' else (ox + 60.1 - y, oy + x))) for x, y in P.HOLES['CAM4']]


CAMP, CAMR, PULL = (-183.0, 29.0), 16.0, math.radians(35)      # cam lever: pivot (x, z), radius at the contact point, force direction from vertical
PAD = 1.0                               # gap around a radar in its pocket


def octagon(off, z0, z1, r=16.0):
    a, b, c = A - off, B - off, CH - off * (2 - math.sqrt(2))
    p = [(a, b - c), (a - c, b), (-a + c, b), (-a, b - c), (-a, -b + c), (-a + c, -b), (a - c, -b), (a, -b + c)]
    s = cq.Workplane('XY').workplane(offset=z0).polyline(p).close().extrude(z1 - z0)
    return s.edges('|Z').fillet(max(3.0, r - off)) if r else s


def pocket(sid, grow=0.0):
    s = P.SENS[sid]
    deep = 18.0 if sid == 'R0' else 14.0
    w, h, d = max(s['size'][:2]), min(s['size'][:2]), s['size'][2]
    g = PAD + grow
    return wp(at(bx(-d - deep - grow, 30, -w / 2 - g, w / 2 + g, -h / 2 - g, h / 2 + g).edges('|X').fillet(7 + g), sid))


def cam_hole(sid, half=16.0, grow=0.0, x0=-50.0, x1=40.0):
    s = P.SENS[sid]
    h = half + grow
    q = bx(x0, x1, -h, h, -h, h).edges('|X').fillet(5)
    if s['rpy'][1] < -8 and x0 < -40:                   # a camera that looks down needs headroom behind the window
        q = q.union(bx(x0, -13, -h, h, -h, h + 5))
    return wp(put(q, s['pos'], P.rot((0, 0, s['rpy'][2]))))


def fan_bay(g=0.0):
    return bx(-A - 5, XR - 4 + g, -83 - g, 83 + g, FAN_Z - 42 - g, ZR + 5)


RAD = ('R0', 'R1', 'R2', 'R3', 'R4')
CAM = tuple(f'C{i}' for i in range(6))
CONN = (-A, -100.0, 72.0)


# ------------------------------------------------------------------ holding parts, left side (y > 0). The right side is the mirror image
def mirror(s, sy):
    return s if sy > 0 else wp(comp(s.vals()).mirror('XZ'))


def body_lugs():
    """Lugs under the body: front tongue, rear stop, toe for the cam lever. All beside the rail, nothing goes into the body."""
    y0, y1 = 69.0, 95.0                                 # 26 mm wide
    front = bx(168, 180, y0, y1, 12, Z0 + 1).union(wp(cq.Workplane('XZ').workplane(offset=-y0).polyline([(179, 12), (200, 12), (200, 22.6), (180, 28), (179, 28)]).close().extrude(-(y1 - y0)).val()))
    rear = bx(-186, -174, y0, y1, 22.5, Z0 + 1)
    z = lambda x: CAMP[1] - CAMR * math.cos(PULL) + (x - CAMP[0] - CAMR * math.sin(PULL)) * math.tan(PULL)      # toe face, square to the lever force
    toe = wp(cq.Workplane('XZ').workplane(offset=-146.0).polyline([(-175, 3), (-152, 3), (-152, Z0 + 1), (-162, Z0 + 1), (-162, z(-162)), (-175, z(-175))]).close().extrude(-14.0).val())
    return front.union(rear).union(toe)


def hook():
    """On the inner side wall of the rail: lip with 15 degree taper over the tongue, flat stop in front, side faces."""
    s = bx(166, 210, 95.2, 100, 3, 39)                                                   # base on the side wall
    s = s.union(wp(cq.Workplane('XZ').workplane(offset=-63.0).polyline([(180, 28), (200, 22.6), (200, 3), (210, 3), (210, 39), (180, 39)]).close().extrude(-37.0).val()))
    return s.union(bx(180, 210, 63, 68.8, 3, 39)).edges('>X and |Y').fillet(3)


def rear_stop():
    """0.5 mm behind the rear lug, takes a hit from behind."""
    s = bx(-206, -184, 95.2, 100, 3, 39).union(bx(-206, -186.5, 66, 100, 14, 39))
    return s.edges('<X and |Y').fillet(3)


def lever():
    """Cam lever on the outer side wall. The cam presses on the toe under the body, down and forward, 35 degrees from vertical.
    The handle opens upward and passes behind the corner of the body."""
    x, z = CAMP
    base = rbx(x - 18, x + 13, 140, 144, 3, 38, 3, 'Y').union(cyl((x, 143, z), (0, 1, 0), 4.5, 28))
    n = (math.sin(PULL), -math.cos(PULL))                                                # from the pivot to the contact point
    r = 5.0
    c = (x + n[0] * (CAMR - r), z + n[1] * (CAMR - r))
    q = math.degrees(math.atan2(n[1], n[0]))
    cam = cyl((x, 146, z), (0, 1, 0), 6, 14).union(cyl((c[0], 146, c[1]), (0, 1, 0), r, 14))
    cam = cam.union(bx(0, CAMR - r, 146, 160, -r, r).rotate((0, 0, 0), (0, 1, 0), -q).translate((x, 0, z)))
    arm = cyl((x, 160, z), (0, 1, 0), 9, 10).union(rbx(x - 82, x, 162, 170, z - 6, z + 6, 3, 'Y')).union(rbx(x - 82, x - 44, 160, 179, z - 6, z + 6, 4, 'Z'))
    return base, cam.union(arm).cut(cyl((x, 140, z), (0, 1, 0), 4.6, 40))


def rear_catch():
    """Second retention: tie between the rails, spring hook on it that snaps over the striker under the body, release tab behind the pod."""
    tie = bx(-178, -148, -100, 100, 6, 21)
    h = bx(-184, -178.2, -11, 11, 8, 37).union(bx(-184, -172, -11, 11, 31.3, 37))
    tab = rbx(-236, -184.2, -11, 11, 8, 12, 4)
    return tie, h, tab


def striker():
    return bx(-170, -162, -12, 12, 26, Z0 + 1).union(bx(-177.5, -169, -12, 12, 26, 31))


def rails():
    r, out = RAIL, []
    for sy in (1, -1):
        y = sy * r['y']
        s = bx(-r['l'] / 2, r['l'] / 2, y - r['w'] / 2, y + r['w'] / 2, 0, r['h']).edges('|X').fillet(3)
        out.append(s.cut(bx(-r['l'], r['l'], y - r['w'] / 2 + r['t'], y + r['w'] / 2 - r['t'], r['t'], r['h'] - r['t'])))
    return out


def foot(x, y, s):
    """Clamp angle at a side wall of the rail for one M8 T-bolt."""
    q = bx(x - 30, x + 30, y, y + s * 24, 0, 5).union(bx(x - 30, x + 30, y, y + s * 4, 0, 32))
    return q.cut(cyl((x, y + s * 14, -1), (0, 0, 1), 4.5, 8))


# ------------------------------------------------------------------ body
def dome_columns():
    """Eight posts on the roofs of the sensor pockets. The dome screws down on them."""
    d = 6.5
    p = [(sx * (CX - d), sy * (CY - d), ZRAD + 40) for sx in (1, -1) for sy in (1, -1)]
    p += [(P.SENS[q]['pos'][0] - math.copysign(6, P.SENS[q]['pos'][0]), P.SENS[q]['pos'][1], ZCAM + 17) for q in ('C0', 'C1', 'C4', 'C5')]
    return p


def body():
    out = octagon(0, Z0, ZR)
    out = out.faces('<Z').edges().chamfer(4)
    walls = fuse([pocket(s, WALL) for s in RAD] + [cam_hole(s, grow=3) for s in CAM] + [fan_bay(WALL)]).intersect(out)
    cav = octagon(WALL, Z0 + WALL, ZR + 1).intersect(bx(XR, XF, -B, B, 0, ZR + 2))
    up = octagon(WALL, ZL, ZR + 1)                      # air space above the lid runs out to the skin
    seat = octagon(WALL, ZS, ZL + 1).intersect(bx(XR - 3.6, XF + 20.6, -B, B, 0, 300))      # ledge for the lid, in front and behind
    s = out.cut(cav).cut(up).cut(seat).union(walls)
    for q in RAD:
        s = s.cut(pocket(q))
    for q in CAM:
        s = s.cut(cam_hole(q))
    s = s.cut(fan_bay())
    s = s.cut(bx(XR - 5, XR + 1, -83, 83, ZL, ZR + 1))                                   # air from the fins to the fans, 166 x 37 mm below the cover sheet
    for x in (-60, 60):                                                                  # rain drains at the lid edge
        s = s.cut(bx(x - 6, x + 6, -B - 5, B + 5, ZL, ZL + 4))
    for y in (-70, 70):                                                                  # and in the fan bay floor
        s = s.cut(cyl((-172, y, Z0 - 1), (0, 0, 1), 3, 30))
    f = Z0 + WALL
    s = s.union(bx(-145, -65, -65, -5, f - 1, f + 4)).union(bx(-122, -98, -101, -65, f - 1, f + 4))       # raised floor for the gap pads of RK-PWR
    s = s.cut(cyl((-A - 5, CONN[1], CONN[2]), (1, 0, 0), 15.5, 60))
    lugs = body_lugs()
    s = s.union(lugs).union(mirror(lugs, -1)).union(striker())
    inner = dome_solid(3.0)
    for x, y, z in dome_columns():
        s = s.union(cyl((x, y, z), (0, 0, 1), 4.5, ZR + 1.5 - z).union(cyl((x, y, ZR + 1), (0, 0, 1), 4.5, 50).intersect(inner)))
    return s


def rear_grille():
    s = bx(-A + .6, -A + 4, -81, 81, 59, 142.5).edges('|X').fillet(7)
    for i in range(12):
        z = 64 + i * 6.1
        for y0, y1 in ((-75, -2), (2, 75)):
            s = s.cut(bx(-A - 2, -A + 7, y0, y1, z, z + 4.0))
    return s


def lid():
    s = octagon(WALL + .6, ZS, ZL).intersect(bx(XR - 3, XF + 20, -B, B, 0, 300))
    s = s.cut(fuse([pocket(q, WALL + .6) for q in RAD] + [cam_hole(q, grow=3.6) for q in CAM] + [fan_bay(WALL + .6)]))
    mx, my = P.c2k(*P.MODULE_C)
    s = s.union(bx(mx - 49, mx + 49, my - 42, my + 42, P.TTP_Z + .6, ZS))
    f, y = FINS, FINS['y0']
    keep = fuse([pocket(q, WALL + 2) for q in RAD] + [cam_hole(q, grow=5) for q in CAM] + [cyl((x, y, ZL), (0, 0, 1), POST_D / 2 + 1, 60) for x, y in POSTS])
    fins = []
    while y <= f['y1']:
        fins.append(bx(f['x0'], f['x1'], y - f['t'] / 2, y + f['t'] / 2, ZL - .2, f['z1'])); y += f['p']
    fins = comp(fins).cut(keep.val())
    return s, wp(fins)


def cover():
    """Sheet over fins and fan bay, with side sheets from the fins to the fan bay."""
    z0, z1 = COVER
    f, xw = FINS, -155.0                                # xw: front face of the rear camera pockets
    n = int((f['y1'] - f['y0']) // f['p'])
    ya, yb = f['y0'] - f['t'] / 2 - 1, f['y0'] + n * f['p'] + f['t'] / 2 + 1
    s = poly([(f['x1'], ya), (f['x1'], yb), (f['x0'], yb), (xw, 118.8), (XR + .3, 118.8), (XR + .3, 82.8), (-A + 2, 82.8), (-A + 2, -82.8), (XR + .3, -82.8), (XR + .3, ya)], z0, z1)
    for x, y in POSTS:
        s = s.cut(cyl((x, y, z0 - 1), (0, 0, 1), POST_D / 2 + .5, 4))
    s = s.union(bx(xw - .9, xw + .1, 82.8, 118.8, ZCAM + 19.2, z0)).union(bx(xw - .9, xw + .1, ya, -82.8, ZCAM + 19.2, z0))       # lips on the camera pockets
    side = {'left': poly([(f['x0'] + 2, yb), (f['x0'], yb), (xw + .2, 118.8), (xw + .2, 117.8), (f['x0'], yb - 1), (f['x0'] + 2, yb - 1)], ZL, z0),
            'right': bx(xw + .2, f['x0'] + 2, ya, ya + 1, ZL, z0)}
    k = fuse([pocket(q, WALL + .3) for q in ('R1', 'R2', 'R3', 'R4')])
    return s.cut(k), {n: v.cut(k) for n, v in side.items()}


def outline(off):
    """Rounded octagon as a shapely polygon, the same one that octagon() extrudes."""
    from shapely.geometry import Polygon
    r = max(3.0, 16.0 - off)
    o = off + r
    a, b, c = A - o, B - o, CH - o * (2 - math.sqrt(2))
    return Polygon([(a, b - c), (a - c, b), (-a + c, b), (-a, b - c), (-a, -b + c), (-a + c, -b), (a - c, -b), (a, -b + c)]).buffer(r, 32)


def ray(th, off):
    """Distance from the axis to the outline along the angle th."""
    from shapely.geometry import LineString
    return LineString([(0, 0), (400 * math.cos(th), 400 * math.sin(th))]).intersection(outline(round(off, 3))).length


PROFILE = [  # z, offset from the outline, share of the circle, circle radius
    (ZD, 0, 0, 0), (ZD + 2.5, .25, 0, 0), (ZD + 5, 1, 0, 0), (ZD + 9.5, 3.6, 0, 0), (ZD + 15, 9, 0, 0), (ZD + 20.5, 18, 0, 0), (ZD + 25, 28, 0, 0), (ZD + 28, 39, .1, 150),
    (ZD + 29.6, 70, .6, 118), (ZD + 31.6, 90, 1, 84), (ZD + 34.6, 0, 1, 67), (ZD + 37.6, 0, 1, 58)]
BEAM = math.tan(math.radians(22.0))     # lowest lidar beam
CLEAR = 3.0                             # mm between the dome and the lowest beam
COLLAR = (49.5, 53.0, 66.0)             # radii of the lidar collar: inside, outside, cooling rings


def dome_solid(d=0.0):
    """Outside of the dome for d = 0, inside for d = wall thickness. The lowest lidar beam trims the shoulders at the corners."""
    ws, N = [], 144
    for z, off, k, rc in PROFILE:
        pts = []
        cone = (LIDAR_Z - CLEAR - z) / BEAM
        for i in range(N):
            th = 2 * math.pi * i / N
            r = rc if k == 1 else (1 - k) * ray(th, off) + k * rc
            r = min(r, cone) - max(0.0, 4 - abs(r - cone)) ** 2 / 16       # smooth minimum
            r -= d
            pts.append(cq.Vector(r * math.cos(th), r * math.sin(th), z - (d if k > 0 or off > 8 else 0)))
        ws.append(cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)]))
    skirt = cq.Solid.extrudeLinear(ws[0], [], cq.Vector(0, 0, -SLOT))
    return wp(cq.Solid.makeLoft(ws, False)).union(wp(skirt))


def dome():
    s = dome_solid().cut(dome_solid(3.0)).cut(cyl((0, 0, ZR + 30), (0, 0, 1), COLLAR[1] + .4, 60))
    return s.cut(bx(SLOT_X, A + 5, -B - 5, B + 5, ZR - 1, ZD))


def intake_mesh():
    """Bars of 1.6 mm every 8 mm stand for the mesh in the intake, 80 % open."""
    o = outline(1.6).exterior
    p = [o.interpolate(i * 8.0) for i in range(int(o.length // 8))]
    return comp([cyl((q.x, q.y, ZR + .8), (0, 0, 1), .8, SLOT) for q in p if q.x > SLOT_X + 1.5])


def lidar_plate():
    """Lidar plate, collar and cooling rings in one part. About 400 cm2 lie in the open air."""
    ri, ro, rr = COLLAR
    s = cyl((0, 0, NECK_Z - PLATE), (0, 0, 1), rr, PLATE).edges().fillet(1.0)
    s = s.union(cyl((0, 0, NECK_Z - 31), (0, 0, 1), ro, 26).cut(cyl((0, 0, NECK_Z - 32), (0, 0, 1), ri, 32 - PLATE)))
    for z in (NECK_Z - 23.5, NECK_Z - 15.0):
        s = s.union(cyl((0, 0, z), (0, 0, 1), rr, 2.5).cut(cyl((0, 0, z - 1), (0, 0, 1), ro - .5, 5)))
    return s


def antenna_plate(x):
    """Ground plate 1 mm below the antenna, on four legs above the cover sheet."""
    s = rbx(x - 46, x + 46, -54, 54, ANT_Z - 2, ANT_Z - 1, 20)
    a, b = (-38, 0) if x > 0 else (0, 38)
    return s.union(fuse([cyl((x + u, v, COVER[1]), (0, 0, 1), 3, ANT_Z - 2 - COVER[1]) for u in (a, b) for v in (-44, 44)]))


def cam_shelf(which):
    """2 mm shelf on legs from the floor, 4 mm standoffs. Open below the solder pins of the camera jacks."""
    h = cam_holes(which)
    x0, x1, y0, y1 = rects()[f'RK-CAM4-{which}']
    top = P.CAM_TOP - P.PCB_T - STANDOFF
    s = bx(x0, x1, y0, y1, top - SHELF_T, top)
    lx, ly = (x1 - 14, (y0 + y1) / 2) if which == 'A' else ((x0 + x1) / 2, y0 + 14)
    if which == 'A':                                    # jacks at the front edge
        s = s.cut(bx(lx, x1 + 1, 118.5, 169.5, 0, 200))
        legs = [(-26, 121), (-26, 174), (20, 121), (20, 174)]                            # RK-NET lies below y = 111
    else:                                               # jacks at the right edge
        s = s.cut(bx(62, 113, y0 - 1, ly, 0, 200))
        legs = [(x, y) for x in (57, 120) for y in (-29, -77)]
    for x, y in h:
        s = s.union(cyl((x, y, top), (0, 0, 1), 3, STANDOFF))
    for x, y in legs:
        s = s.union(cyl((x, y, Z0 + WALL), (0, 0, 1), 4, top - SHELF_T - Z0 - WALL))
    return s


def nav_cover():
    """Metal cover 10 mm high over the top side of RK-NAV, four standoffs up to the lidar plate."""
    cx, cy = [(a + b) / 2 for a, b in zip(P.nav2k(0, 0), P.nav2k(60, 60))]
    z = P.NAV_TOP
    s = bx(cx - 29.8, cx + 29.8, cy - 29.8, cy + 29.8, z, z + 10).edges('|Z').fillet(3).cut(bx(cx - 28.3, cx + 28.3, cy - 28.3, cy + 28.3, z - 1, z + 8.5))
    return s.union(fuse([cyl((cx + a, cy + b, z), (0, 0, 1), 3, NECK_Z - PLATE - z) for a in (25, -25) for b in (25, -25)]))


def build(ctx=True):
    add('pod_body', 'box', body(), 'silver', '6061', 'machined')
    l, f = lid()
    add('pod_lid', 'box', l, 'alu', '6063', 'machined')
    add('pod_fins', 'box', f, 'alu', '6063', 'machined')
    c, side = cover()
    add('pod_lid_cover', 'box', c, 'alu', '5052', 'sheet')
    for n, q in side.items():
        add(f'pod_lid_side_{n}', 'box', q, 'alu', '5052', 'sheet')
    for i, (x, y) in enumerate(POSTS):
        add(f'lidar_post_{i}', 'box', cyl((x, y, ZL), (0, 0, 1), POST_D / 2, NECK_Z - PLATE - ZL), 'alu', '6061', 'turned')
    add('lidar_plate', 'box', lidar_plate(), 'white', '6061', 'turned')
    add('pod_dome', 'skin', dome(), 'white', 'asa', 'thermoformed')
    add('pod_seam', 'skin', octagon(1.2, ZR, ZR + .8).cut(octagon(WALL, ZR - 1, ZR + 2)), 'black', mass=.01)
    add('pod_seam_mesh', 'skin', intake_mesh(), 'black', 'pa12', 'printed')
    add('rear_grille', 'skin', rear_grille(), 'grey', 'pa12', 'printed')
    xa, xb = FAN_X
    for sy, n in ((1, 'left'), (-1, 'right')):
        y = sy * 41
        fr = rbx(xa, xb, y - 40, y + 40, FAN_Z - 40, FAN_Z + 40, 4, 'X').cut(cyl((xa - 2, y, FAN_Z), (1, 0, 0), 38, 30))
        fr = fr.union(cyl((xa + 2, y, FAN_Z), (1, 0, 0), 15, 20))
        for k in range(4):
            fr = fr.union(bx(xb - 4, xb - 1, y - 1.5, y + 1.5, FAN_Z, FAN_Z + 39).rotate((0, y, FAN_Z), (1, y, FAN_Z), 45 + 90 * k))
        add(f'fan_{n}', 'box', fr, 'black', mass=.145)
        xm = (xa + xb) / 2
        bl = [wp(bx(xm - 6, xm + 6, -1, 1, 14, 36).val().rotate(cq.Vector(xm, 0, 25), cq.Vector(xm, 0, 26), 40)).rotate((0, 0, 0), (1, 0, 0), 360 / 7 * k).translate((0, y, FAN_Z)) for k in range(7)]
        add(f'fan_{n}_rotor', 'box', comp(bl), 'black', mass=0)
    sh = bx(xb, xb + 2, -82.8, 82.8, FAN_Z - 41.8, COVER[0])                             # seals the fan frames to the bay
    for sy in (1, -1):
        sh = sh.cut(cyl((xb - 1, sy * 41, FAN_Z), (1, 0, 0), 38, 5))
    add('fan_shroud', 'box', sh, 'black', 'pa12', 'printed')
    for q in CAM:                                       # window and bezel
        bez = cam_hole(q, 15.8, x0=-9, x1=30).cut(cam_hole(q, 12.5, x0=-14, x1=31)).intersect(octagon(.3, Z0, ZR))
        gl = cam_hole(q, 12.4, x0=1.4 if P.SENS[q]['rpy'][1] < -8 else .2, x1=30).intersect(octagon(1.0, Z0, ZR))
        add(f'bezel_{q.lower()}', 'skin', bez, 'black', 'pa12', 'printed')
        add(f'window_{q.lower()}', 'mounts', gl, 'window', 'glass')
    for sy, n in ((1, 'left'), (-1, 'right')):
        t = cq.Workplane('XZ').text('VisionSense', 25, .5, font='Inter', kind='bold', combine=False)
        t = comp(t.vals())
        t = t.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180).moved(cq.Location(cq.Vector(0, B + .02, 82))) if sy > 0 else t.moved(cq.Location(cq.Vector(0, -B - .02, 82)))
        add(f'wordmark_{n}', 'skin', t, 'grey', mass=.001)
    # one connector, one cable
    x, y, z = CONN
    add('connector', 'box', cyl((x + 2, y, z), (-1, 0, 0), 15.2, 5).union(cyl((x + 2, y, z), (1, 0, 0), 13, 26)), 'steel', mass=.09)
    pl = cyl((x - 3, y, z), (-1, 0, 0), 16.5, 24).edges('%CIRCLE').fillet(2).union(cyl((x - 26, y, z), (-1, 0, 0), 10.5, 18).edges('<X').fillet(3))
    add('cable_plug', 'cabling', pl, 'grey', mass=.12)
    cab = pipe([(x - 40, y, z), (x - 70, y + 4, z - 5), (x - 105, y + 26, z - 36), (x - 145, y + 38, 12), (x - 205, y + 40, 8), (x - 260, y + 32, -20), (x - 330, y + 20, -46)], 6.2)
    add('cable', 'cabling', cab, 'black', mass=.5)
    for i, r in enumerate(rails()):
        add(f'rail_{i}', 'rails', r, 'silver', '6061', 'cut')
    base, arm = lever()
    tie, catch, tab = rear_catch()
    for i, sy in enumerate((1, -1)):
        add(f'hook_{i}', 'rails', mirror(hook(), sy), 'grey', '6061', 'machined')
        add(f'rear_stop_{i}', 'rails', mirror(rear_stop(), sy), 'grey', '6061', 'machined')
        add(f'clamp_{i}', 'rails', mirror(base, sy), 'grey', 'steel', 'machined')
        add(f'lever_{i}', 'rails', mirror(arm, sy), 'orange', '6061', 'machined')
        add(f'pads_{i}', 'rails', comp([bx(x - 16, x + 16, sy * RAIL['y'] - 14, sy * RAIL['y'] + 14, RAIL['h'], Z0) for x in (175, -175)]), 'rubber', 'epdm', 'cut')
    for i, (sx, sy, s) in enumerate((sx, sy, s) for sx in (1, -1) for sy in (1, -1) for s in (1, -1)):
        add(f'foot_{i}', 'rails', foot(sx * P.SPREAD / 2, sy * RAIL['y'] + s * RAIL['w'] / 2, s), 'grey', '6061', 'cut')
    add('rear_tie', 'rails', tie, 'grey', '6061', 'cut')
    add('rear_catch', 'rails', catch, 'steel', 'steel', 'machined')
    add('rear_catch_tab', 'rails', tab, 'orange', 'steel', 'machined')
    boards.build()
    for w in 'AB':
        add(f'cam_shelf_{w.lower()}', 'box', cam_shelf(w), 'alu', '5052', 'sheet')
    add('rk_nav_cover', 'box', nav_cover(), 'steel', '5052', 'sheet')
    plug = next(p for p in REG if p.name == 'nav_sma_plugs')                             # straight plugs on the two jacks on the underside
    plug.note = 'straight SMA plugs, 20 mm assumed'
    plug.shape = comp([cyl((*P.nav2k(xb, 5.7), P.NAV_TOP - P.PCB_T - 9.7), (0, 0, -1), 4.6, 20) for xb in (33.1, 44.9)])
    sensors_cad.build()
    for u in _ant:
        add(f'gnss_plate_{u["id"].lower()}', 'box', antenna_plate(u['pos'][0]), 'alu', '5052', 'sheet')
    if ctx:
        for i, x in enumerate((P.SPREAD / 2, -P.SPREAD / 2)):
            prof = cq.Workplane('XZ').workplane(offset=-635).center(x, -15).ellipse(40, 15).extrude(1270)
            prof = prof.union(bx(x - 28, x + 28, -635, 635, -16, 0))
            add(f'crossbar_{i}', 'crossbars', prof, 'black')
    return REG


def rects():
    """Board outlines in the kit frame, for the fit check."""
    out = {}
    for n, l in P.LAYOUT.items():
        x1, y1 = P.c2k(l['x'][0], l['y'][0]); x0, y0 = P.c2k(l['x'][1], l['y'][1])
        out[n] = (x0, x1, y0, y1)
    return out


if __name__ == '__main__':
    import export as X
    X.COLORS['silver'] = ((.62, .65, .68), .15, .42)
    X.COLORS['window'] = ((.02, .025, .03), .0, .04)
    ps = build()
    out = sys.argv[1]
    X.write_glb(ps, out, .12, .25)
    g = {}
    for p in ps:
        g[p.group] = g.get(p.group, 0) + p.kg()
    print({k: round(v, 2) for k, v in g.items()}, 'pod', round(sum(v for k, v in g.items() if k not in ('crossbars', 'rails', 'cabling')), 2))
    for p in sorted(ps, key=lambda q: -q.kg())[:12]:
        print(p.name, round(p.kg(), 2))
    bb = [p.shape.BoundingBox() for p in ps if p.group not in ('crossbars', 'rails', 'cabling')]
    print('pod', *(f'{n} {min(getattr(b, n + "min") for b in bb):.1f} to {max(getattr(b, n + "max") for b in bb):.1f}' for n in 'xyz'))
