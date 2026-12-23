"""RK1 compact pod: every sensor and the computer in one housing. Concept model, millimetres.

Kit frame: x forward, y left, z up, origin on the crossbar top plane, below the lidar axis.
"""
import math
import os
import sys
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'cad'))
import params as P

# ------------------------------------------------------------------ outline
A, B, CH = 210.0, 200.0, 80.0          # half length, half width, corner cut
Z0, ZR = 18.0, 121.0                   # underside of the body, top of the sensor ring
WALL = 4.0
ZS, ZL = 72.0, 79.0                    # seal plane, top of the lid plate
FINS = dict(x0=-120, x1=122, y0=-92, y1=132, z1=115.0, t=1.6, p=6.0)
LIDAR_Z = 226.0                        # optical centre
NECK_Z = LIDAR_Z - 37.0
RAIL = dict(y=120.0, w=30.0, h=16.0, l=860.0)
XR, XF = -160.0, 163.0                 # inside faces of the sealed space, rear and front
FACE = (A + B - CH) / math.sqrt(2)     # distance of the corner faces from the axis

# ------------------------------------------------------------------ sensors
s45 = math.sqrt(.5)
CX, CY = (A + A - CH) / 2, (B + B - CH) / 2        # middle of a corner face
ZRAD = 69.0


def S(sid, pos, rpy):
    P.SENS[sid] = dict(P.SENS[sid], pos=list(pos), rpy=list(rpy))


S('L0', (0, 0, LIDAR_Z), (0, 0, 0))
S('R0', (A - 1, 0, ZRAD + .5), (0, 0, 0))
for sid, sx, sy, yaw in (('R1', 1, 1, 45), ('R2', 1, -1, -45), ('R3', -1, 1, 135), ('R4', -1, -1, -135)):
    S(sid, (sx * (CX - .7), sy * (CY - .7), ZRAD), (0, 0, yaw))
S('C0', (A - 5, 96, 96), (0, -4, 0)); S('C1', (A - 5, -96, 96), (0, 0, 0))
S('C2', (98, B - 5, 96), (0, -12, 90)); S('C3', (98, -B + 5, 96), (0, -12, -90))
S('C4', (-A + 5, 100, 96), (0, -4, 180)); S('C5', (-A + 5, -100, 96), (0, 0, 180))      # rear wide, rear long range
P.SENS.pop('C6', None)
ANT = 118.0
_ant = [dict(u, pos=[x, 0, 133.8], size=[92.9, 108.5, 24.7]) for u, x in zip(P.SPEC['sensors']['gnss_antennas'], (ANT, -ANT))]
P.antennas = lambda: _ant
P.SENS['A0'], P.SENS['A1'] = _ant

# ------------------------------------------------------------------ boards
P.CARRIER_X0, P.CARRIER_Y0 = 97.0, 157.0
P.TTP_Z = 62.6
P.MOD_Z0 = P.TTP_Z - P.MOD_H
P.CAR_TOP = P.MOD_Z0 - P.MOD_STANDOFF
P.CAR_BOT = P.CAR_TOP - P.PCB_T
P.CAM_TOP, P.NET_TOP = P.CAR_TOP, P.CAR_BOT - 10
P.PWR_TOP = Z0 + WALL + 6 + P.PCB_T
P.NAV_TOP = NECK_Z - 24
_pw = P.LAYOUT['RK-PWR']; _pw['x'] = [v - 6 for v in _pw['x']]; _pw['y'] = [v - 5 for v in _pw['y']]

import boards
import sensors_cad
from util import REG, add, at, bx, comp, cyl, fuse, put, rbx, wp
from mounts import pipe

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
        q = q.union(bx(x0, -13, -h, h, -h, h + 11))
    return wp(put(q, s['pos'], P.rot((0, 0, s['rpy'][2]))))


def fan_bay(g=0.0):
    return bx(-A - 5, XR - 4 + g, -83 - g, 83 + g, 33 - g, ZR + 5)


RAD = ('R0', 'R1', 'R2', 'R3', 'R4')
CAM = tuple(f'C{i}' for i in range(6))
CONN = (-A, -100.0, 48.0)


def body():
    out = octagon(0, Z0, ZR)
    out = out.faces('<Z').edges().chamfer(4)
    walls = fuse([pocket(s, WALL) for s in RAD] + [cam_hole(s, grow=3) for s in CAM] + [fan_bay(WALL)]).intersect(out)
    cav = octagon(WALL, Z0 + WALL, ZR + 1).intersect(bx(XR, XF, -B, B, 0, ZR + 2))
    up = octagon(WALL, ZL, ZR + 1)                      # air space above the lid runs out to the skin
    s = out.cut(cav).cut(up).union(walls)
    for q in RAD:
        s = s.cut(pocket(q))
    for q in CAM:
        s = s.cut(cam_hole(q))
    s = s.cut(fan_bay())
    for sy in (1, -1):                                  # air intake
        s = s.cut(bx(-74, 70, sy * (B - 12), sy * (B + 5), 83, 113).edges('|Y').fillet(6))
    s = s.cut(cyl((-A - 5, CONN[1], CONN[2]), (1, 0, 0), 15.5, 60))
    return s


def louvre(sy):
    fr = bx(-73, 69, sy * (B - 5), sy * (B - .6), 84, 112).edges('|Y').fillet(5)
    s = fr
    for i in range(4):
        z = 88 + i * 6.2
        s = s.cut(bx(-68, -2.0, sy * (B - 9), sy * (B + 3), z, z + 4.0)).cut(bx(2.0, 64, sy * (B - 9), sy * (B + 3), z, z + 4.0))
    return s


def rear_grille():
    s = bx(-A + .6, -A + 4, -81, 81, 35, 117).edges('|X').fillet(7)
    for i in range(12):
        z = 40 + i * 6.1
        for y0, y1 in ((-75, -2), (2, 75)):
            s = s.cut(bx(-A - 2, -A + 7, y0, y1, z, z + 4.0))
    return s


def lid():
    s = octagon(WALL + .6, ZS, ZL).intersect(bx(XR - 3, XF + 20, -B, B, 0, 200))
    s = s.cut(fuse([pocket(q, WALL + .6) for q in RAD] + [cam_hole(q, grow=3.6) for q in CAM] + [fan_bay(WALL + .6)]))
    mx, my = P.c2k(*P.MODULE_C)
    s = s.union(bx(mx - 49, mx + 49, my - 42, my + 42, P.TTP_Z + .6, ZS))
    f, y = FINS, FINS['y0']
    keep = fuse([pocket(q, WALL + 2) for q in RAD] + [cam_hole(q, grow=5) for q in CAM])
    fins = []
    while y <= f['y1']:
        fins.append(bx(f['x0'], f['x1'], y - f['t'] / 2, y + f['t'] / 2, ZL - .2, f['z1'])); y += f['p']
    fins = comp(fins).cut(keep.val())
    return s, wp(fins)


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
    (ZR + .8, 0, 0, 0), (ZR + 7, .4, 0, 0), (ZR + 14, 4.0, 0, 0), (ZR + 20, 11, 0, 0), (ZR + 26, 22, 0, 0), (ZR + 28.6, 38, .15, 150),
    (ZR + 30.2, 70, .6, 118), (ZR + 32.6, 90, 1, 84), (ZR + 38, 0, 1, 66.5), (ZR + 50, 0, 1, 56.5), (NECK_Z - 5, 0, 1, 53.0), (NECK_Z, 0, 1, 52.0)]


def dome_solid(d=0.0):
    ws = []
    N = 144
    for z, off, k, rc in PROFILE:
        pts = []
        rad = [ray(2 * math.pi * i / N, off + d) if k < 1 else 0 for i in range(N)]
        for i in range(N):
            th = 2 * math.pi * i / N
            r = (1 - k) * rad[i] + k * (rc - d) if k < 1 else rc - d
            pts.append(cq.Vector(r * math.cos(th), r * math.sin(th), z - (d if z < NECK_Z and k > 0 or off > 8 else 0)))
        ws.append(cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)]))
    return wp(cq.Solid.makeLoft(ws, False))


def rails():
    r = RAIL
    out = []
    for sy in (1, -1):
        s = bx(-r['l'] / 2, r['l'] / 2, sy * r['y'] - r['w'] / 2, sy * r['y'] + r['w'] / 2, 0, r['h']).edges('|X').fillet(2.5)
        s = s.cut(bx(-r['l'], r['l'], sy * r['y'] - 5, sy * r['y'] + 5, r['h'] - 7, r['h'] + 1))
        out.append(s)
    return out


def clamps():
    """Fixed hooks in front, cam levers behind."""
    hook, lev = [], []
    for sy in (1, -1):
        y = sy * RAIL['y']
        yb = sy * (B - CH + 0) if False else y
        xf = A - max(0.0, abs(y) - (B - CH)) + 0
        hook.append(rbx(xf - 34, xf + 12, yb - 13, yb + 13, RAIL['h'], RAIL['h'] + 13, 4))
        xr = -xf
        blk = rbx(xr - 26, xr + 26, y - 13, y + 13, RAIL['h'], RAIL['h'] + 11, 4)
        lev.append((blk, bx(xr - 62, xr - 14, y - 9, y + 9, RAIL['h'] + 11.5, RAIL['h'] + 17).edges('|Z').fillet(6)))
    return hook, lev


def build(ctx=True):
    b = body()
    add('pod_body', 'box', b, 'silver', '6061', 'machined')
    l, f = lid()
    add('pod_lid', 'box', l, 'alu', '6063', 'machined')
    add('pod_fins', 'box', f, 'alu', '6063', 'machined')
    d = dome_solid()
    inner = dome_solid(3.0).intersect(bx(-300, 300, -300, 300, 0, NECK_Z - 6))
    d = d.cut(inner)
    add('pod_dome', 'skin', d, 'white', 'asa', 'thermoformed')
    add('pod_seam', 'skin', octagon(1.2, ZR, ZR + .8), 'black', mass=.01)
    for sy, n in ((1, 'left'), (-1, 'right')):
        add(f'louvre_{n}', 'skin', louvre(sy), 'grey', 'pa12', 'printed')
    add('rear_grille', 'skin', rear_grille(), 'grey', 'pa12', 'printed')
    for sy, n in ((1, 'left'), (-1, 'right')):
        y = sy * 41
        fr = rbx(-190, -165, y - 40, y + 40, 35, 115, 4, 'X').cut(cyl((-192, y, 75), (1, 0, 0), 38, 30))
        fr = fr.union(cyl((-188, y, 75), (1, 0, 0), 15, 20))
        for k in range(4):
            fr = fr.union(bx(-169, -166, y - 1.5, y + 1.5, 75, 114).rotate((0, y, 75), (1, y, 75), 45 + 90 * k))
        add(f'fan_{n}', 'box', fr, 'black', mass=.145)
        bl = [wp(bx(-184, -172, -1, 1, 14, 36).val().rotate(cq.Vector(-178, 0, 25), cq.Vector(-178, 0, 26), 40)).rotate((0, 0, 0), (1, 0, 0), 360 / 7 * k).translate((0, y, 75)) for k in range(7)]
        add(f'fan_{n}_rotor', 'box', comp(bl), 'black', mass=0)
    for q in CAM:                                       # window and bezel
        s = P.SENS[q]
        R = P.rot((0, 0, s['rpy'][2]))
        out = octagon(0, Z0, ZR)
        bez = cam_hole(q, 15.8, x0=-12, x1=30).cut(cam_hole(q, 12.5, x0=-14, x1=31)).intersect(octagon(.3, Z0, ZR))
        gl = cam_hole(q, 12.4, x0=-3, x1=30).intersect(octagon(1.0, Z0, ZR))
        gl = gl.cut(cam_hole(q, 13, x0=-20, x1=0).intersect(bx(-1, 1, -1, 1, 0, 1)))
        add(f'bezel_{q.lower()}', 'skin', bez, 'black', 'pa12', 'printed')
        add(f'window_{q.lower()}', 'mounts', gl, 'window', 'glass')
    for sy, n in ((1, 'left'), (-1, 'right')):
        t = cq.Workplane('XZ').text('VisionSense', 25, .5, font='Inter', kind='bold', combine=False)
        t = comp(t.vals())
        t = t.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180).moved(cq.Location(cq.Vector(0, B + .02, 50))) if sy > 0 else t.moved(cq.Location(cq.Vector(0, -B - .02, 50)))
        add(f'wordmark_{n}', 'skin', t, 'grey', mass=.001)
    # one connector, one cable
    x, y, z = CONN
    add('connector', 'box', cyl((x + 2, y, z), (-1, 0, 0), 15.2, 5).union(cyl((x + 2, y, z), (1, 0, 0), 13, 26)), 'steel', mass=.09)
    pl = cyl((x - 3, y, z), (-1, 0, 0), 16.5, 24).edges('%CIRCLE').fillet(2).union(cyl((x - 26, y, z), (-1, 0, 0), 10.5, 18).edges('<X').fillet(3))
    add('cable_plug', 'cabling', pl, 'grey', mass=.12)
    cab = pipe([(x - 40, y, z), (x - 75, y, z - 4), (x - 120, y - 6, z - 34), (x - 190, y - 20, -28), (x - 330, y - 60, -46)], 6.2)
    add('cable', 'cabling', cab, 'black', mass=.5)
    for i, r in enumerate(rails()):
        add(f'rail_{i}', 'rails', r, 'silver', '6063', 'cut')
    hook, lev = clamps()
    for i, h in enumerate(hook):
        add(f'hook_{i}', 'rails', h, 'grey', '6061', 'machined')
    for i, (q, v) in enumerate(lev):
        add(f'clamp_{i}', 'rails', q, 'grey', '6061', 'machined'); add(f'lever_{i}', 'rails', v, 'orange', '6061', 'machined')
    boards.build()
    sensors_cad.build()
    if ctx:
        for i, x in enumerate((380, -380)):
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
    for p in sorted(ps, key=lambda q: -q.kg())[:9]:
        print(p.name, round(p.kg(), 2))
    for n, r in rects().items():
        c = max(abs(x) + abs(y) for x in r[:2] for y in r[2:])
        print(n, [round(v, 1) for v in r], 'corner', round(c, 1), 'limit', round(A + B - CH - 35 * math.sqrt(2), 1))
