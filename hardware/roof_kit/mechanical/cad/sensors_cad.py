"""Bought sensors, simplified but at the right size and place."""
import params as P
from util import add, at, bx, comp, cyl, fuse, put


def lidar():
    b = P.SENS['L0']['body']
    r = b['diameter'] / 2
    z0 = P.SENS['L0']['pos'][2] - b['centre_above_base']
    z1 = z0 + b['height']
    zc = P.SENS['L0']['pos'][2]
    base = cyl((0, 0, z0), (0, 0, 1), r, 17).faces('<Z').edges().chamfer(1.0)
    base = base.union(cyl((-r + 4, 0, z0 + 6.5), (-1, 0, 0), 5.0, 8.5))
    win = cyl((0, 0, z0 + 17), (0, 0, 1), r - .8, 2 * (zc - z0 - 17))
    zt = z0 + 17 + 2 * (zc - z0 - 17)
    cap = cyl((0, 0, zt), (0, 0, 1), r, z1 - zt).faces('>Z').edges().fillet(4.0)
    cut = [bx(24, 60, -1.1, 1.1, zt + 4.5, z1 + 1).rotate((0, 0, 0), (0, 0, 1), k * 10) for k in range(36)]
    for c in cut:
        cap = cap.cut(c)
    return base, win, cap


def radar(sid):
    """Front and rear half of the housing. DRVEGRD 171: 143 wide, 97 high. DRVEGRD 169: 97 wide, 79 high (assumed, long side horizontal)."""
    a, b, d = P.SENS[sid]['size']
    w, h = max(a, b), min(a, b)
    front = bx(-7.5, 0, -w / 2, w / 2, -h / 2, h / 2).edges('|X').fillet(7).faces('>X').edges().fillet(2.0)
    back = bx(-d, -7.5, -w / 2 + 2.0, w / 2 - 2.0, -h / 2 + 2.0, h / 2 - 2.0).edges('|X').fillet(6)
    return front, back


def camera_body():
    """Body, lens and coax plug of a camera. The origin is the front of the lens."""
    sq = lambda x0, x1, w, r: bx(x0, x1, -w / 2, w / 2, -w / 2, w / 2).edges('|X').fillet(r)
    lens = cyl((-14, 0, 0), (1, 0, 0), 9.0, 7).union(cyl((-7, 0, 0), (1, 0, 0), 7.6, 6.6))
    fk = fuse([sq(-41.5, -32.6, 10.6, 1), cyl((-47, 0, 0), (1, 0, 0), 4.6, 7)])
    return sq(-32.6, -14.0, 25, 1.5), lens, fk


def antenna():
    l, w, h = P.antennas()[0]['size']
    s = bx(-l / 2, l / 2, -w / 2, w / 2, -h / 2, h / 2).edges('|Z').fillet(22).faces('>Z').edges().fillet(7)
    return s


def build():
    base, win, cap = lidar()
    m = P.SENS['L0']['mass_kg']
    add('lidar_base', 'sensors', base, 'alu_dark', mass=m * .5, note='Ouster OS1, simplified')
    add('lidar_window', 'sensors', win, 'lidar_window', mass=m * .3)
    add('lidar_cap', 'sensors', cap, 'alu_dark', mass=m * .2)
    for sid in ('R0', 'R1', 'R2', 'R3', 'R4'):
        s = P.SENS[sid]
        f, b = radar(sid)
        add(f'radar_{sid.lower()}', 'sensors', at(f, sid), 'radar', mass=s['mass_kg'] * .4, note=s['model'])
        add(f'radar_{sid.lower()}_housing', 'sensors', at(b, sid), 'alu_dark', mass=s['mass_kg'] * .6)
        d = s['size'][2]
        c = bx(-d - 13, -d, -11, 11, -7, 7).edges('|X').fillet(2) if sid != 'R0' else bx(-d - 17, -d, 10, 34, -8, 8).edges('|X').fillet(2)
        add(f'radar_{sid.lower()}_plug', 'sensors', at(c, sid), 'black', mass=.012)
    body, lens, fk = camera_body()
    for sid in sorted(k for k in P.SENS if k.startswith('C')):
        s = P.SENS[sid]
        add(f'camera_{sid.lower()}', 'sensors', at(comp([body, fk]), sid), 'alu_dark', mass=P.SPEC['sensors']['camera']['common']['mass_kg'], note=s['role'])
        add(f'camera_{sid.lower()}_lens', 'sensors', at(lens, sid), 'glass', mass=0.0)
    a = antenna()
    for u in P.antennas():
        add(f'gnss_{u["id"].lower()}', 'sensors', put(a, u['pos']), 'grey', mass=u['mass_kg'], note=u['model'] + ', mass with 5 m cable')
