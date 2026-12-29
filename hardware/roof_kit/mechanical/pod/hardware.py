"""Screws: type, size, length, place, torque, material, lock. The model, parts.csv and check.py read them from here."""
import math
from dataclasses import dataclass

CORE = {'M2': 1.6, 'M2.5': 2.05, 'M3': 2.5, 'M4': 3.3, 'M5': 4.2, 'M6': 5.0, 'M8': 6.8, 'P3': 3.0}      # core hole of a thread, P3: hole for a 3 mm pin
D = {'M2': 2.0, 'M2.5': 2.5, 'M3': 3.0, 'M4': 4.0, 'M5': 5.0, 'M6': 6.0, 'M8': 8.0}
HEAD = {  # head: standard, then size -> (diameter, height, key)
    'cap': ('ISO 4762', {'M2': (3.8, 2, 1.5), 'M2.5': (4.5, 2.5, 2), 'M3': (5.5, 3, 2.5), 'M4': (7, 4, 3), 'M5': (8.5, 5, 4), 'M6': (10, 6, 5)}),
    'low': ('DIN 7984', {'M3': (5.5, 2, 2), 'M4': (7, 2.8, 2.5), 'M5': (8.5, 3.5, 3)}),
    'button': ('ISO 7380-1', {'M2': (3.5, 1.3, 1.3), 'M3': (5.7, 1.65, 2), 'M4': (7.6, 2.2, 2.5), 'M5': (9.5, 2.75, 3), 'M6': (10.5, 3.3, 4), 'M8': (14.0, 4.4, 5)}),
    'csk': ('ISO 10642', {'M3': (6.0, 1.7, 2), 'M4': (8.0, 2.3, 2.5), 'M5': (10.0, 2.8, 3), 'M6': (12.0, 3.3, 4)}),
    'set': ('ISO 4026', {'M4': (0, 0, 2), 'M5': (0, 0, 2.5)}),
}
A2, A4 = 'stainless A2-70', 'stainless A4-70'


@dataclass
class Screw:
    name: str                           # part in the model
    use: str                            # what it holds
    head: str
    size: str
    length: float
    at: list                            # (seat of the head or top face of a countersunk head, direction)
    into: str                           # part with the thread, 'nut' for a nut that comes with the screw
    grip: float                         # clamped thickness, washers included
    torque: float                       # Nm, dry or as the lock says
    stage: int                          # step of the assembly, see STAGE in pod.py
    mat: str = A4
    lock: str = 'thread lock, medium'
    washer: float = 0.0                 # thickness of the washer below the head
    group: str = 'box'
    min_engage: float = 0.0
    later: str = ''                     # parts of the same step that go in after this screw, '.*' for all of them
    bench: str = ''                     # parts on the bench when this screw goes in, instead of everything of the steps before

    @property
    def order(self):
        return f"{HEAD[self.head][0]} {self.size} x {self.length:g}"

    @property
    def engage(self):
        return self.length - self.grip


def solid(s):
    """All screws of one entry. The shank has the core diameter, so it only touches where a hole is too short."""
    from shape import comp, cyl, hexa, move, ring, wp
    import cadquery as cq
    out, r = [], CORE[s.size] / 2 - .03
    dk, k, key = HEAD[s.head][1][s.size]
    for p, d in s.at:
        n = tuple(-v for v in d)
        q = move(p, n, s.washer)
        if s.head == 'csk':
            b = cyl(p, d, r, s.length).union(wp(cq.Solid.makeCone(dk / 2 - .3, r, dk / 2 - .3 - r, cq.Vector(*move(p, d, .3)), cq.Vector(*d))))
        elif s.head == 'set':
            b = cyl(p, d, r, s.length)
        else:
            b = cyl(q, d, r, s.length).union(cyl(q, n, dk / 2, k).cut(hexa(move(q, n, k * .45), n, key, k)))
        if s.washer:
            b = b.union(ring(p, n, D[s.size] * (1.5 if s.name == 'pod_dome_screws' else 1.05), D[s.size] / 2 + .1, s.washer))
        if s.into == 'nut':                              # washer and lock nut at the far side
            e = move(p, d, s.grip - s.washer - 1.6)
            b = b.union(ring(e, d, D[s.size], D[s.size] / 2 + .1, 1.6)).union(wp(hexa(move(e, d, 1.6), d, D[s.size] * 1.65, D[s.size]).val()).cut(cyl(e, d, r, 30)))
        out.append(b)
    return comp(out)


def screws(spread=None):
    import body as Q
    import hold as H
    import mounts as M
    import top as W
    from shape import (A, CONN, ANT, CAM, CAP_T, CX, CY, FAN_X, LEDGE, NECK_Z, P, PLATE, POSTS, RAD, SEAM, WALL, WELL_TOP, ZF, ZL, ZR, spot)
    dn, up, fw = (0, 0, -1), (0, 0, 1), (1, 0, 0)
    v = lambda pts, z, d=dn: [((*p[:2], z), d) for p in pts]
    both = lambda f: [q for sy in (1, -1) for q in f(sy)]
    zt = P.SENS['R1']['pos'][2] + min(P.SENS['R1']['size'][:2]) / 2 + P.POD['radar_gap'] + WALL
    d = {q: P.SENS[q]['size'][2] for q in RAD}
    fan = M.fan_screws()
    pw = [((*p, P.PWR_TOP), dn) for p in Q.PWR_X if p != Q.PWR_POST]
    y0, y1 = H.Y0, H.Y1
    S = Screw
    return [
        S('rk_pwr_screws', 'RK-PWR on its bosses', 'cap', 'M3', 8, pw, 'pod_body', P.PCB_T, .8, 2, A2, min_engage=4.5, group='boards'),
        S('rk_net_screws', 'RK-NET on its bosses', 'cap', 'M2.5', 8, v([p for p in Q.NET_X if p != Q.NET_PIN], P.NET_TOP), 'pod_body', P.PCB_T, .45, 4, A2, min_engage=3.7, group='boards'),
        S('rk_car_screws', 'RK-CAR through its 8 mm spacers', 'cap', 'M2', 16, v([p for p in Q.CAR_X if p != Q.CAR_PIN], P.CAR_TOP), 'pod_body', P.CAR_T + 8, .25, 4, A2, min_engage=4, group='boards'),
        S('rk_car_screw_mid', 'RK-CAR on the spacer above RK-NET', 'cap', 'M2.5', 6, v([Q.NET_MID], P.CAR_TOP), 'rk_net_spacer', P.CAR_T, .45, 4, A2, min_engage=3.5, group='boards'),
        S('cam_shelf_screws', 'camera shelves on their bosses', 'low', 'M3', 8, v(Q.SHELF_X['A'] + Q.SHELF_X['B'], Q.SHELF_Z), 'pod_body', 2.0, .8, 6, A2, min_engage=4.5),
        S('fan_inside_screws', 'inside fan', 'cap', 'M4', 35, v([(Q.IFAN['c'][0] + a, Q.IFAN['c'][1] + b) for a in (25, -25) for b in (25, -25)], Q.IFAN['z'][1]), 'pod_body', 25.0, 1.0, 6, A2, min_engage=6),
        S('rk_cam4_screws', 'camera boards', 'cap', 'M3', 6, v(_cam_holes(), P.CAM_TOP), 'cam_shelf', P.PCB_T, .8, 7, A2, min_engage=3.5, group='boards'),
        S('tie_base_screws', 'bases for cable ties', 'low', 'M3', 6, v(Q.BASES, ZF + 6.5), 'pod_body', 1.5, .6, 1, A2, min_engage=3),
        S('camera_holder_screws', 'camera holders in the wells', 'cap', 'M2.5', 8, [((*spot(q, *p), LEDGE + 3.0), dn) for q in CAM for p in Q.HOLD_X], 'pod_body', 3.0, .45, 9, min_engage=3.7),
        S('camera_spring_screws', 'clamp spring of a camera', 'button', 'M2', 3, [M.to_kit(q, (-10.8, y, M.SPRING_Z), (-1, 0, 0)) for q in CAM for y in M.SPRING_Y], '|'.join(f'camera_{q.lower()}_holder' for q in CAM), .4, .2, 9, min_engage=2.4, bench=r'camera_c\d_(holder|spring)'),
        S('pod_lid_screws', 'lid', 'cap', 'M4', 12, v(Q.LID_X, ZL - W.LID_CB), 'pod_body', 10 - W.LID_CB, 2.0, 10, A2, 'none, retighten after 24 h', min_engage=6),
        S('fan_shroud_screws', 'fan shroud, from behind', 'csk', 'M4', 10, [((Q.SHROUD[0], *p), fw) for p in Q.SHROUD_X], 'pod_body', 2.0, 1.0, 11, min_engage=6, later=r'fan_(left|right).*|fan_screws|fan_plug_\d|rear_grille.*'),
        S('fan_screws', 'inner screws of the fans', 'button', 'M4', 35, [((FAN_X[0], y, z), fw) for y, z, g in fan if not g], 'fan_inserts', 27.0, .8, 11, min_engage=5.5, later=r'rear_grille.*'),
        S('rear_grille_screws', 'grille and outer corners of the fans', 'low', 'M4', 35, [((-A + .6 + 2.9, y, z), fw) for y, z, g in fan if g], 'fan_inserts', 28.5, .8, 11, min_engage=5.5, group='skin'),
        S('radar_carrier_screws_r0', 'carrier of the front radar, from above', 'button', 'M4', 10, [((*spot('R0', -d['R0'] - 7, y), ZR), dn) for y in Q.RAD_X['R0']], 'radar_carrier_r0', 4.5, 1.5, 13, min_engage=4),
        S('radar_carrier_screws', 'carriers of the corner radars, from above', 'button', 'M4', 10, [((*spot(q, -d[q] - 7, y), zt), dn) for q in RAD[1:] for y in Q.RAD_X[q]], 'radar_carrier', WALL, 1.5, 13, min_engage=4),
        S('pod_lid_cap_screws', 'caps of the camera wells', 'button', 'M3', 10, [((*p, WELL_TOP + CAP_T), dn) for q in CAM for p in Q.cap_screws(q)], 'pod_body', CAP_T, .9, 14, min_engage=4.5),
        S('pod_lid_studs', 'spacers of the cover sheet in the lid', 'set', 'M4', 16, v(W.PILLARS, ZL + 8), 'pod_lid', 8.0, 1.0, 12, A2, 'thread lock, strong', min_engage=6, later='.*'),
        S('gnss_plate_screws', 'antenna plates', 'csk', 'M3', 8, v(W.PILLARS, W.ANT_Z - W.ANT_PAD), 'gnss_post', W.ANT_T, .8, 15, min_engage=4.5, later=r'gnss_(a|tape|cable).*|lidar_plate.*|rk_nav.*|nav_.*'),
        S('pod_seam_mesh_screws', 'frame of the intake mesh', 'button', 'M3', 6, v([(200, y) for y in W.MESH_Y], ZR + SEAM + 1.0), 'pod_body', SEAM + 1.0, .6, 15, min_engage=4, group='skin'),
        S('rk_nav_screws', 'RK-NAV, its cover and spacers below the lidar plate', 'cap', 'M3', 20, v(W.NAV_X, P.NAV_TOP - P.PCB_T, up), 'lidar_plate', W.NAV_LID - P.NAV_TOP + P.PCB_T + .5, .8, 15, A2, washer=.5, min_engage=4.5, bench=r'lidar_plate|rk_nav(_parts_.*)?|rk_nav_cover|pad_p13'),
        S('rk_nav_housing_screws', 'cup around RK-NAV', 'cap', 'M3', 8, v(W.CUP_X, W.CUP['z1'] - 4, up), 'lidar_plate', 4.3, .8, 15, min_engage=3.6, bench=r'lidar_(plate|base|window|cap)|rk_nav(?!_cable).*|nav_.*|pad_p13'),
        S('lidar_plate_screws', 'lidar plate on its posts, beside the lidar', 'csk', 'M5', 16, v(POSTS, NECK_Z), 'lidar_post', PLATE, 3.5, 16, min_engage=7.5),
        S('pod_dome_screws', 'dome, with washer of 12 mm', 'button', 'M4', 12, v([s[:2] for s in W.dome_seats()], 0), 'pod_dome_post|pod_lid_cap', 4.0, .5, 17, washer=1.0, min_engage=6, group='skin', later=r'pod_dome_cap_.*'),
        S('connector_screws', 'connector for the car', 'cap', 'M3', 10, [((a, CONN[1] - 3.15, b), (0, 1, 0)) for a, b in Q.CONN_X], 'pod_body', 3.15, .8, 1, min_engage=6),          # no washer: the coupling nut of the plug passes 0.2 mm beside the heads
        # rails
        S('hook_screws_rear', 'hook, rear pair', 'csk', 'M6', 55, both(lambda s: [((H.HOOK_X[0], s * 96.2, z), (0, s, 0)) for z in H.ROWS]), 'nut', 45.4, 8.0, 0, group='rails', lock='lock nut'),
        S('hook_screws_front', 'hook, front pair', 'cap', 'M6', 60, both(lambda s: [((H.HOOK_X[1], s * y1, z), (0, -s, 0)) for z in H.ROWS]), 'hook', 41.6, 8.0, 0, washer=1.6, min_engage=12, group='rails'),
        S('clamp_screws', 'lever base and rear stop through the rail', 'csk', 'M6', 60, both(lambda s: [((x, s * (y1 + 6), z), (0, -s, 0)) for x in H.STOP_X for z in H.ROWS]), 'rear_stop', 46.0, 8.0, 0, min_engage=12, group='rails', later=r'lever_.*|cam_\d|stop_pin_\d|cable.*'),
        S('rear_tie_screws', 'rear tie on the rails, in rivet nuts M6', 'button', 'M6', 16, both(lambda s: [((x, s * 95.0, z), (0, s, 0)) for x, z in H.TIE_B]), 'rivet_nut', 5.0, 6.0, 0, group='rails'),
        S('tie_plate_screws', 'end plates of the rear tie', 'csk', 'M6', 20, both(lambda s: [((x, s * 99.0, 13.5), (0, -s, 0)) for x in (-174, -154)]), 'rear_tie', 4.0, 8.0, 0, min_engage=12, group='rails', bench=r'rear_tie|tie_plate_\d|rear_catch.*'),
        S('lever_catch_screws', 'pivot of the lever catch, shoulder of 4 mm', 'button', 'M4', 10, both(lambda s: [((H.CATCH_P[0], s * 173.3, H.CATCH_P[1]), (0, -s, 0))]), 'lever', 3.3, 1.0, 0, min_engage=6, group='rails'),
        S('cable_clamp_screws', 'cable clamps on the right rail, in rivet nuts M5', 'button', 'M5', 12, [((x, -(y1 + 1.5), H.CLAMP_Z[1]), (0, 1, 0)) for x in H.cable_clamp_x(spread)], 'rivet_nut', 1.5, 3.5, 0, group='rails'),
    ]


def kit_screws():
    """Screws of the parts that do not stay on the car."""
    import body as Q
    import hold as H
    from shape import B
    return [Screw('grip_screws', 'carrying grips in the side walls, only while the pod is carried', 'button', 'M8', 20, [((x, sy * (H.GRIP_Y + 5), z), (0, -sy, 0)) for x, z in Q.LIFT_X for sy in (1, -1)], 'pod_body', H.GRIP_Y + 5 - B, 10.0, 99, A2, 'none', min_engage=12, group='kit'),
            Screw('grip_handle_screws', 'bow handle on the grip plate, from behind', 'csk', 'M6', 16, [((x, sy * H.GRIP_Y, 111), (0, sy, 0)) for x in (60, -60) for sy in (1, -1)], 'grip_handle', 5.0, 5.0, 99, A2, min_engage=9, group='kit')]


def _cam_holes():
    from boards import cam_holes
    return cam_holes('A') + cam_holes('B')


def all_screws(spread=None):
    """The list with the heights filled in that come from the dome surface."""
    import top as W
    out = screws(spread)
    for s in out:
        if s.name == 'pod_dome_screws':
            s.at = [((x, y, z), (0, 0, -1)) for x, y, z in W.dome_seats()]
    return out


def steel_mass(s):
    """kg of all screws of one entry from the solid, without the rounding of the thread."""
    return solid(s).Volume() * 7.9e-6 * 1.15
