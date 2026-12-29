"""Outside of revision F: the original pod, 500 instead of 400 mm wide and 25 mm lower, with the same lidar.

    python outside.py OUT.glb       about one minute, then ../renders/scripts/pod_scenes.py front OUT.glb front.png

It takes the shape functions of the original pod in ../mechanical/pod and gives them other numbers. Only what is seen
from outside is modelled, with the sensors in their places. The parts inside follow. Kit frame: x forward, y left, z up,
origin on the crossbar top plane below the lidar axis. Millimetres.
"""
import math
import sys
import types
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / 'mechanical' / 'pod'), str(HERE.parent / 'mechanical' / 'cad')]
sys.dont_write_bytecode = True
import params as P

WIDTH, LIDAR_Z = 500.0, 234.0           # width of the housing, optical centre of the lidar
BODY_Z = (27.0, 122.0)
CAM_Z, RADAR_Z, FAN_Z = 97.0, 74.5, 76.0
TILT = dict(camera=-3.0, radar=-2.0)     # degrees, all sensors look only slightly down
SIDE = dict(x=86.0, yaw=75.0, shift=13.0, half=26.0, out=.4, lens=2.5)      # side cameras: place, direction, shift and half width of their windows,
                                        # glass further out than at the others, lens further in, because it stands at an angle
LOW = 19.0                              # degrees below the horizon that stay free for the lidar over the shoulders of the dome
GLASS = (3.0, 4.5)                      # windows, from the front of the lens. The skin lifts off over the cameras
CONNECTOR = (-210.0, -106.0, 66.0)      # rear face, beside the grille
NETWORK = (-210.0, -147.5, 66.0)        # M12 socket for the network cable into the car
FLAT = dict(y=150.0, h=25.0, w=50.0, l=860.0, t=3.0)


def numbers():
    """Other values for the spec of the original pod, in memory only."""
    s, out = P.SPEC, (WIDTH - 400) / 2
    sign = lambda v: (v > 0) - (v < 0)
    s['envelope'].update(width_y=WIDTH, height_above_crossbar=LIDAR_Z + 37.2)
    s['pod'].update(body_z=list(BODY_Z), lid_z=[81, 91], cover_z=[119, 120])
    s['pod']['dome'].update(intake_slot=10.0)
    s['pod']['lidar_support'].update(plate_top_z=LIDAR_Z - 37)
    s['thermal']['fans']['centre'] = [-192.5, 40.3, FAN_Z]
    s['interfaces']['vehicle']['pos'] = list(CONNECTOR)
    s['sensors']['lidar']['units'][0]['pos'] = [0, 0, LIDAR_Z]
    for u in s['sensors']['radar']['units']:
        x, y, _ = u['pos']
        u['pos'] = [x, y + sign(y) * out, RADAR_Z]
        if u['id'] == 'R0':
            u['size'] = [81, 235, 25.7]         # the front panel is a cover. A fifth radar fits behind it
    cams = s['sensors']['camera']['units']
    cams[:] = [u for u in cams if u['id'] != 'C5']           # one camera at the rear
    for u in cams:
        x, y, _ = u['pos']
        u.update(pos=[x, y + sign(y) * out, CAM_Z], rpy=[0, TILT['camera'], u['rpy'][2]])
    for q, back in (('C2', 'C6'), ('C3', 'C7')):
        u = next(c for c in cams if c['id'] == q)
        n = sign(u['pos'][1])
        u.update(pos=[SIDE['x'], u['pos'][1], CAM_Z], turn=n * SIDE['yaw'])
        cams.append(dict(u, id=back, role=('left' if n > 0 else 'right') + ' rear', pos=[-SIDE['x'], u['pos'][1], CAM_Z], turn=n * (180 - SIDE['yaw'])))
    for u in s['sensors']['gnss_antennas']:
        u['pos'][2] = 142.0
    P.SENS.clear()
    P.SENS.update({u['id']: u for u in P.sensors() + P.antennas()})


numbers()
import dims as D

# top.py asks the old housing only for the places of the dome screws
_body = types.ModuleType('body')
_body.LID_X, _body.SHROUD, _body.SHROUD_X, _body.HOLD_X, _body.RAD_X = [], (-180.0, -178.0), [], [], {}
_body.dome_columns = lambda: [(sx * (D.CX - 11.5), sy * (D.CY - 11.5), D.ZR) for sx in (1, -1) for sy in (1, -1)] + \
    [(sx * 194, sy * P.SENS['C0']['pos'][1], 118.0) for sx in (1, -1) for sy in (1, -1)]
sys.modules['body'] = _body
import export
import sensors_cad
import top as T
from shape import *
from util import REG

T.BEAM = math.tan(math.radians(LOW))
_z = T.ZD
T.PROFILE = [  # z, offset from the outline, share of the circle, circle radius
    (_z, .6, 0, 0), (_z + 2.5, .9, 0, 0), (_z + 5, 1.6, 0, 0), (_z + 9, 4.2, 0, 0), (_z + 13, 9, 0, 0), (_z + 16.5, 16, 0, 0), (_z + 19.5, 26, 0, 0), (_z + 22, 38, 0, 0),
    (_z + 25, 52, .15, 170), (_z + 28, 66, .35, 150), (_z + 31, 80, .6, 125), (_z + 33.6, 90, .85, 100), (_z + 35.4, 0, 1, 82), (_z + 36.5, 0, 1, 67), (_z + 37.1, 0, 1, 58)]


def window(q, x0, x1, grow, r):
    """Block in the shape of a camera window, x0 to x1 from the front of the lens."""
    s = P.SENS[q]
    side = 'turn' in s
    w, h = (SIDE['half'] if side else 17.2) + grow, 17.2 + grow
    y = math.copysign(SIDE['shift'], s['pos'][0]) * (1 if s['pos'][1] < 0 else -1) if side else 0.0
    z, o = (-.5, SIDE['out']) if side else (0.0, 0.0)
    return yaw(bx(x0 + o, x1 + o, y - w, y + w, z - h, z + h).edges('|X').fillet(r), q)


def housing():
    s = octagon(0, Z0, ZR).faces('<Z').edges().chamfer(4)
    for q in CAM:
        s = s.cut(window(q, -9, 12, -2.2, 4)).cut(window(q, GLASS[0] - .1, 12, 0, 5)).cut(window(q, GLASS[1], 12, .5, 5.5))
    for q in RAD:
        s = s.cut(pocket(q))
    s = s.cut(bx(-A - 5, -A + 30, -BAY, BAY, 32, 119)).cut(prism(outline(3.2), ZR - 6, ZR + 1))      # fan bay, room below the dome
    for x in (-34.0, 0.0, 34.0):                         # drains
        s = s.cut(fuse([bx(x - 8, x + 8, sy * (B - 6), sy * (B + 1), 90.5, 95).edges('|Y').fillet(2.2) for sy in (1, -1)]))
    return s.cut(cyl((-A - 1, *CONN[1:]), (1, 0, 0), 20.1, 12)).cut(cyl((-A - 1, *NETWORK[1:]), (1, 0, 0), 8.1, 12))


def lidar_seat():
    """Plate and ribbed collar as in the original."""
    ri, ro, rr = T.COLLAR
    s = cyl((0, 0, T.ZP), (0, 0, 1), rr, PLATE).edges().fillet(1.0).union(ring((0, 0, T.RINGS[0]), (0, 0, 1), ro, ri, T.ZP - T.RINGS[0] + .5))
    for z in T.RINGS:
        s = s.union(ring((0, 0, z), (0, 0, 1), rr, ro - .5, 2.5))
    s = s.cut(rbx(-rr - 5, -ro - .3, -5.5, 5.5, T.RINGS[0] - 1, NECK_Z + 1, 2))      # lidar cable
    return s.cut(comp([csink((*p, NECK_Z), (0, 0, -1), 2.75, PLATE + 1, 5.6) for p in POSTS]))


def grille():
    x0, x1, z0, z1, g = -A + .6, -A + 4, 33.0, 118.5, BAY - .4
    s = bx(x0, x1, -g, g, z0, z1).edges('|X').fillet(7)
    for i in range(12):
        z = z0 + 6 + i * 6.1
        for y0, y1 in ((-75, -2), (2, 75)):
            s = s.cut(poly_xz([(x0 - 1, z), (x1 + 1, z), (x1 + 1, z + 4), (x0 - 1, z + 4)], y0, y1))
    return s


def connector():
    """Flange, gasket, plug and cable at the rear."""
    x, y, z = CONN
    d, p = (-1, 0, 0), lambda t: (x - t, y, z)
    flange = rbx(x - 3, x, y - 22.5, y + 22.5, z - 22.5, z + 22.5, 4, 'X').union(cyl(p(3), d, 18.5, 9))
    plug = cyl(p(8), d, 22, 20).edges().fillet(1.5).union(cyl(p(27), d, 17, 16).edges().fillet(2))
    line = [(x - 40, y, z), (x - 78, y - 1, z - 6), (x - 110, y - 12, z - 42), (x - 140, y - 60, z - 62), (x - 158, y - 170, z - 56), (x - 170, y - 330, z - 57), (x - 170, y - 500, z - 58)]
    path = cq.Workplane('XY').spline([cq.Vector(*v) for v in line], tangents=[cq.Vector(-1, 0, 0), cq.Vector(0, -1, 0)])
    return flange, rbx(x - .8, x, y - 23, y + 23, z - 23, z + 23, 4, 'X'), plug, cq.Workplane('YZ', origin=line[0]).circle(8.5).sweep(path)


def network():
    """M12 socket in the wall, with its nut inside and its cap on."""
    x, y, z = NETWORK
    d = (-1, 0, 0)
    body = cyl((x + 18, y, z), d, 7.6, 24).union(wp(hexa((x, y, z), d, 20, 4).val())).union(wp(hexa((x + 7.5, y, z), d, 19, 3).val()))
    cap = cyl((x - 4, y, z), d, 8.8, 10).edges('<X').fillet(1.5).cut(body)
    return body, cap


def rails():
    h, w, l, t = (FLAT[k] for k in 'hwlt')
    for i, sy in enumerate((1, -1)):
        y = sy * FLAT['y']
        add(f'rail_{i}', 'rails', bx(-l / 2, l / 2, y - w / 2, y + w / 2, 0, h).edges('|X').fillet(3).cut(bx(-l, l, y - w / 2 + t, y + w / 2 - t, t, h - t)), 'silver')
        add(f'rail_caps_{i}', 'rails', comp([bx(min(e, e + 3 * s), max(e, e + 3 * s), y - w / 2, y + w / 2, 0, h).edges('|X').fillet(3) for s, e in ((1, l / 2), (-1, -l / 2))]), 'black')
        add(f'pads_{i}', 'rails', bx(-190, 190, y - w / 2 + 4, y + w / 2 - 4, h, Z0), 'rubber')
        for j, x in enumerate((380.0, -380.0)):          # clamps on the crossbars, spread 760
            a, b, c = w / 2 + .3, w / 2 + 7, w / 2 + 26
            half = [(c, 5), (c, 12), (b, 12), (b, h + 6)]
            prof = [(y - a, h), (y - a, 5)] + [(y - u, v) for u, v in half] + [(y + u, v) for u, v in half[::-1]] + [(y + a, 5), (y + a, h)]
            add(f'foot_{i}{j}', 'rails', poly_yz(prof, x - 22, x + 22).edges('|X and >Z').fillet(5).cut(comp([cyl((x, y + e, 0), (0, 0, 1), 4.5, 20) for e in (-41, 41)])), 'grey')
            for k, e in enumerate((-41, 41)):
                add(f't_bolt_{i}{j}{k}', 'rails', ring((x, y + e, 12), (0, 0, 1), 8, 4.2, 1.6).union(wp(hexa((x, y + e, 13.6), (0, 0, 1), 13, 8).val())).union(cyl((x, y + e, -4), (0, 0, 1), 3.9, 30)), 'steel')
        add(f'hook_{i}', 'rails', rbx(211, 236, y - 22, y + 22, h, 41, 5), 'grey')
        for k, e in enumerate((-12, 12)):
            add(f'hook_screw_{i}{k}', 'rails', cyl((225, y + e, 41), (0, 0, 1), 5, 3.2).cut(hexa((225, y + e, 42.5), (0, 0, 1), 4, 3)), 'steel')
    for i, x in enumerate((380.0, -380.0)):
        turn = np.linspace(0, 2 * math.pi, 73)[:-1]
        bar = poly_xz([(x + 40 * math.cos(v), 14 * (math.sin(v) - 1)) for v in turn], -635, 635)
        add(f'crossbar_{i}', 'crossbars', bar.cut(bx(x - 5, x + 5, -640, 640, -4, 2)), 'black')


def wordmark(sy):
    t = comp(cq.Workplane('XZ').text('VisionSense', 25, .08, font='Inter', kind='bold', combine=False).vals())
    return t.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180).moved(cq.Location(cq.Vector(0, B + .09, 62))) if sy > 0 else t.moved(cq.Location(cq.Vector(0, -B - .01, 62)))


def build():
    add('pod_body', 'box', housing(), 'silver')
    add('pod_core', 'box', octagon(20, 40, ZR - 8), 'black')         # stands for the inside
    add('pod_back', 'box', prism(outline(24.0), ZR - 7, ZD + 8), 'black')
    add('pod_dome', 'skin', T.dome(), 'white')
    for i, q in enumerate(T.dome_caps()):
        add(f'pod_dome_cap_{i}', 'skin', q, 'white')
    add('pod_seam', 'skin', T.seam(), 'black')
    add('pod_seam_mesh', 'skin', T.intake_mesh(), 'black')
    add('lidar_plate', 'box', lidar_seat(), 'white')
    add('rear_grille', 'skin', grille(), 'grey')
    add('wordmark_left', 'skin', wordmark(1), 'grey')
    add('wordmark_right', 'skin', wordmark(-1), 'grey')
    body, lens, plug = sensors_cad.camera_body()
    for q in CAM:
        s, n = P.SENS[q], q.lower()
        R, p = P.rot((0, s['rpy'][1], s.get('turn', s['rpy'][2]))), np.array(s['pos'], float)
        if 'turn' in s:
            p[1] -= math.copysign(SIDE['lens'], p[1])
        add(f'window_{n}', 'mounts', window(q, *GLASS, -.3, 4.7), 'window')
        add(f'camera_{n}', 'sensors', put(comp([body.val(), plug.val()]), p, R), 'alu_dark')
        add(f'camera_{n}_lens', 'sensors', put(lens, p, R), 'glass')
    for n, s, c in zip(('base', 'window', 'cap'), sensors_cad.lidar(), ('alu_dark', 'lidar_window', 'alu_dark')):
        add('lidar_' + n, 'sensors', s, c)
    for q in RAD:
        front, back = sensors_cad.radar(q)
        add(f'radar_{q.lower()}', 'sensors', at(front, q), 'radar')
        add(f'radar_{q.lower()}_housing', 'sensors', at(back, q), 'alu_dark')
    for (n, g, c), s in zip((('connector', 'box', 'steel'), ('connector_gasket', 'box', 'rubber'), ('cable_plug', 'cabling', 'grey'), ('cable', 'cabling', 'black')), connector()):
        add(n, g, s, c)
    for n, s, c in zip(('network_socket', 'network_cap'), network(), ('steel', 'black')):
        add(n, 'box', s, c)
    rails()
    return REG


if __name__ == '__main__':
    parts = build()
    box = lambda n: next(p.shape.BoundingBox() for p in parts if p.name == n)
    b = box('pod_body')
    print(f'housing {b.xmax - b.xmin:.0f} x {b.ymax - b.ymin:.0f} mm, top of the dome {box("pod_dome").zmax:.0f}, top of the lidar {box("lidar_cap").zmax:.0f} mm above the crossbars')
    if len(sys.argv) > 1:
        export.write_glb(parts, sys.argv[1], .1, .2)
