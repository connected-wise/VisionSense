#!/usr/bin/env python3
"""External connector, pod-to-car cable and inside wiring of RK1: lengths, voltage drop, drawings.

    python3 cable.py            numbers, three SVG drawings, tables in README.md (standard library only)
    python3 cable.py --cad      also loads mechanical/pod/pod.py (CadQuery), measures clearances and writes cad_check.json

Kit frame in mm: x forward, y left, z up, origin on the crossbar top plane. Nothing here was built or tested.
Sources of values: EX = search excerpt of a maker or dealer page, MEM = from memory, EST = estimate, CALC = calculated here.
"""
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent

# ------------------------------------------------------------------ connector, MIL-DTL-38999 series III, shell 25, insert 25-17
CONN = dict(x=-80.0, y=-200.0, z=70.0)      # centre of the hole on the outer face of the right side wall, axis along -y
WALL = 4.0                                  # pod.py
FLANGE = 46.02                              # square, EX
PITCH = 38.10                               # screw square, EX
BORE_GASKET, T_GASKET = 40.64, 0.64         # EX
HOLE = 40.2                                 # as in the pod CAD: below the gasket bore, above the M37 rear thread
FLANGE_T = 2.5                              # MEM
LEN_TOTAL, LEN_FRONT = 32.94, 20.32         # receptacle, EX, column names of the table were lost: check in the drawing
PLUG_D = 48.0                               # coupling nut, max, EX
OUT = 80.0                                  # plug with 90 degree backshell, from the wall outward, EST
KEEP_D, KEEP_L = 46.0, 65.0                 # space behind the inner wall face for contacts and wires, EST
BOSS_D, BOSS_H, SCREW_DEEP = 9.0, 7.5, 8.5  # four bosses inside, blind M3, depth of the core hole. As in the pod CAD
EXIT = (-108.0, -255.0, 42.0)               # end of the backshell, turned 45 degrees down and to the rear, EST

# ------------------------------------------------------------------ conductors, ohm per metre
T_WIRE = 60.0
K = 1 + 0.00393 * (T_WIRE - 20)
R_8AWG = 2.06e-3 * K                        # 8.37 mm2 copper at 20 C, MEM
R_CONTACT = 26e-3 / 46                      # size 8 contact pair: 26 mV at 46 A, EX
FUSE_V = 65e-3                              # bolt-down fuse at rated current, EX
R_JOINTS = 0.5e-3                           # all lugs and crimps in the loop, EST
LOOM = 2.5                                  # m, pod to the split in the car
TRUNK, LIMIT = 4.5, 6.0                     # m, pod plug to battery posts: battery in the trunk, longest cable
FUSE_TAIL = 0.2                             # m, fuse to the plus post, at most


def drop(amps, fuse, m8):
    """Volts lost from the battery posts to the pod contacts. Two 8 AWG wires and two contacts for each pole."""
    r = 2 * m8 * R_8AWG / 2 + 2 * R_CONTACT / 2 + R_JOINTS + FUSE_V / fuse
    return amps * r


CASES = [('Battery in the trunk, 4.5 m', TRUNK), ('Longest cable, 6.0 m', LIMIT)]
LOADS = [('T4000, 9.5 V, all loads (CALC in RK-PWR)', 24.7, 40), ('T5000, 9.5 V, all loads (CALC in RK-PWR)', 29.5, 50), ('Limit of RK-PWR', 33.6, 50), ('40 A, fuse rating T4000', 40.0, 40), ('50 A, fuse rating T5000', 50.0, 50)]

# ------------------------------------------------------------------ loop inductance of the battery wires
L_LIMIT = 4.0                               # uH, plus and minus together, from electronics/rk-pwr/DESIGN.md, section 3.1
OD_8, R_8 = 5.3, 1.85                       # 8 AWG: outside diameter, radius of the strand, MEM
OD_25, R_25 = 9.5, 3.2                      # 25 mm2 vehicle cable, only to show why it is not allowed, MEM


def loop_per_m(plus, minus, r):
    """uH per metre of a loop of parallel round wires, same current in the wires of one pole. Points in mm, r is the radius of the copper.
    2e-7 H/m x (2 ln GMD - ln GMR(plus) - ln GMR(minus)), long straight wires, own radius 0.7788 r. No steel beside the cable."""
    def ln_gm(p, q):
        return sum(math.log(math.dist(a, b) or .7788 * r) for a in p for b in q) / len(p) / len(q)
    return .2 * (2 * ln_gm(plus, minus) - ln_gm(plus, plus) - ln_gm(minus, minus))


def pair(gap, d=OD_8, r=R_8):
    """Two tight pairs of wires, one pair for each pole, middle to middle gap."""
    return loop_per_m([(0, 0), (0, d)], [(gap, 0), (gap, d)], r)


L_POD = 0.14 * pair(18.0)                   # uH, inside wires W1a and W1b: 0.14 m, 18 mm apart
L_POSTS = 0.30 * pair(200.0)                # uH, the wires leave the bundle for the two posts and the fuse: 0.3 m, 200 mm apart, EST

LAYS = [  # how the wires lie: name, uH per metre, may it be built
    ('Four 8 AWG in a square, plus and minus crosswise', loop_per_m([(0, 0), (OD_8, OD_8)], [(OD_8, 0), (0, OD_8)], R_8), 'yes, best'),
    ('Four 8 AWG in a square, plus beside minus', pair(OD_8), 'yes'),
    ('Flat, order + - + -', loop_per_m([(0, 0), (2 * OD_8, 0)], [(OD_8, 0), (3 * OD_8, 0)], R_8), 'yes, for the 0.6 m under the tailgate seal'),
    ('Flat, order + + - -', loop_per_m([(0, 0), (OD_8, 0)], [(2 * OD_8, 0), (3 * OD_8, 0)], R_8), 'no, use the order above'),
    ('Same bundle, but the other cables lie between the poles, 12 mm', pair(12.0), 'no'),
    ('One 25 mm2 wire for each pole, touching', loop_per_m([(0, 0)], [(OD_25, 0)], R_25), 'no'),
    ('Two pole bundles 100 mm apart', pair(100.0), 'no'),
    ('Two pole bundles 300 mm apart, or minus to the body near the pod', pair(300.0), 'no'),
]
L_RULE = 0.36                               # uH per metre, value of RK-PWR for the tight bundle. All results use it, it is above the first three rows


def loop(m8, per_m=L_RULE):
    """uH from the posts to the terminals of RK-PWR."""
    return m8 * per_m + L_POD + L_POSTS


def longest(per_m):
    return (L_LIMIT - L_POD - L_POSTS) / per_m


# ------------------------------------------------------------------ passages as they stand in mechanical/pod (body.py GL, top.py LID_GL and CUP_GL). --cad compares them
_s = math.sqrt(.5)
PASS = {  # point in the wall, direction to the dry side, thread, cables
    'R0': dict(at=(165.3, 45, 72), axis=(-1, 0, 0), size='M12x1.5', why='W9.0'),
    'R1': dict(at=(127.8, 156, 58), axis=(-_s, -_s, 0), size='M12x1.5', why='W9.1'),
    'R2': dict(at=(127.8, -156, 58), axis=(-_s, _s, 0), size='M12x1.5', why='W9.2'),
    'R3': dict(at=(-127.8, 156, 58), axis=(_s, -_s, 0), size='M12x1.5', why='W9.3'),
    'R4': dict(at=(-127.8, -156, 58), axis=(_s, _s, 0), size='M12x1.5', why='W9.4'),
    'fans': dict(at=(-164, 50, 58), axis=(1, 0, 0), size='M16x1.5', why='W10a and W10b'),
    'lid, lidar': dict(at=(-92, 147, 106), axis=(0, 0, -1), size='M16x1.5', why='lidar cable, W7 and W8'),
    'lid, RK-NAV': dict(at=(-60, 157, 106), axis=(0, 0, -1), size='M16x1.5', why='W11'),
    'cup, front': dict(at=(34, 14, 176), axis=(-1, 0, 0), size='M12x1.5', why='W16b'),
    'cup, rear': dict(at=(-28, -16, 176), axis=(1, 0, 0), size='M12x1.5', why='W16a'),
    'cup, left': dict(at=(3, 31, 176), axis=(0, -1, 0), size='M12x1.5', why='W11'),
}


def g(n, d=0.0):
    p = PASS[n]
    return tuple(round(a + d * b, 1) for a, b in zip(p['at'], p['axis']))


REAR = (-80, -186, 70)      # wire end of the external connector
LID = [(-59.8, 0, 226), (-59.8, 0, 152.5), (-59.8, 75, 152.5), (-92, 147, 152.5), (-92, 147, 90)]      # lidar plug to the inside of the lid, as in mechanical/pod/harness.py
TRUNK_R = [(-72, 119, 87)]    # branch point of the radar harness
LID_LOOP = 150              # mm more for the three cables through the lid, service loop above the lid

# id: from, to, wires, outside diameter, plug at the start, plug at the end, points. electronics/tests/system_netlist.py reads this table, keep the form of the lines
W = {
    'W1a': ('Connector L1, L2', 'RK-PWR J1 (battery +)', '2 x 8 AWG', 11, 'pin 10-497448-075, two', 'two ring lugs 8 AWG, M5', [REAR, (-86, -152, 67), (-104, -130, 63), (-104, -115.5, 60)]),
    'W1b': ('Connector L3, L4', 'RK-PWR J101 (battery -)', '2 x 8 AWG', 11, 'pin 10-497448-075, two', 'two ring lugs 8 AWG, M5', [REAR, (-96, -152, 65), (-121.5, -130, 63), (-121.5, -115.5, 60)]),
    'W2': ('Connector L5', 'RJ45 of the SFP+ module in RK-CAR J12', '4 pairs 26 AWG, S/FTP', 6, 'pin 21-032904-051', 'shielded RJ45 plug, Cat 6A', [REAR, (-66, -158, 74), (-46.5, -155, 74), (-46.5, -106, 73.5)]),
    'W3a': ('Connector S1 to S9', 'RK-PWR J11', '8 x 22 AWG, S1 and S2 as twisted pair with screen', 6, 'pins size 22D', '43025-0800 with 43030-0007', [REAR, (-79, -152, 62), (-78, -133, 59.5), (-77.5, -123, 58)]),
    'W3b': ('Connector S10, S11', 'RK-PWR J14', '2 x 22 AWG, twisted', 3, 'pins size 22D', '43025-0200 with 43030-0007', [REAR, (-72, -158, 64), (-46, -132, 60), (-44, -104, 57.5), (-60, -104, 57.5)]),
    'W4': ('Connector S12 to S16', 'RK-CAR J7 (console)', 'USB 2.0 cable, 28/24 AWG, screened', 4.5, 'pins size 22D', 'USB-C plug, moulded', [REAR, (-72, -156, 66), (-20, -140, 68), (20.8, -122, 70), (20.8, -84, 69.5)]),
    'W5': ('RK-PWR J2', 'RK-CAR J2', '4 x 16 AWG, contacts 2 and 5 stay empty', 8, '39-01-2060 with 45750-3111', '39-01-2060 with 45750-3111', [(-60, 5.5, 59), (-46, 13, 57), (-41, 27, 52), (-30, 36, 51), (40, 36, 51), (47, 28, 52), (47, -88, 54), (43, -98, 64), (33.3, -98, 74), (33.3, -84, 74)]),
    'W6a': ('RK-PWR J3', 'RK-CAM4-A J1', '2 x 20 AWG, twisted', 4, '105307-1202 with 105300-2100', '105307-1202 with 105300-2100', [(-60, 25.5, 57.5), (-47, 28, 56), (-38, 40, 51), (40, 41, 51), (46, 50, 52), (46, 92, 56), (40, 112, 64), (32, 121, 71)]),
    'W6b': ('RK-PWR J4', 'RK-CAM4-B J1', '2 x 20 AWG, twisted', 4, '105307-1202 with 105300-2100', '105307-1202 with 105300-2100', [(-60, 17.5, 57.5), (-47, 20, 56), (-38, 31, 51), (40, 31, 51), (47, 22, 51), (47, -86, 53), (56, -93, 62), (66, -94, 72), (66, -84, 71)]),
    'W7': ('RK-PWR J5', 'Lidar L0, power', '2 x 20 AWG in the lidar cable', 4, '105308-1204 with 105300-2100', 'plug of the lidar cable', [(-150, 25.5, 57.5), (-162, 26, 58), (-161, 28, 62), (-157, 30, 62.5), (-152, 32, 64.5), (-149.5, 36, 72), (-138, 54, 78), (-114, 102, 86)] + LID[::-1]),
    'W8': ('RK-NET J2', 'Lidar L0, data', '4 pairs, screened, in the lidar cable', 7, 'ix type A plug 90 degrees, 09451812580XL, soldered', 'plug of the lidar cable', [(-128, 98.5, 60.6), (-138, 102, 66), (-126, 118, 80)] + LID[::-1]),
    'W9p': ('RK-PWR J8', 'Radar branch point', '10 x 22 AWG, five twisted pairs', 8, '105308-1212 with 105300-2100', 'branch', [(-116.5, 36, 58), (-116.5, 44, 65), (-100, 80, 82)] + TRUNK_R),
    'W9c': ('RK-NET J6', 'Radar branch point', '5 pairs 24 AWG 120 ohm, screened', 9, '105308-1210 with 105300-1100', 'branch', [(-65, 105, 78)] + TRUNK_R),
    'W9.0': ('Radar branch point', 'Radar R0', '1 power pair, 1 CAN pair', 6.5, 'branch', '8 way radar plug, MX series', TRUNK_R + [(40, 108, 88), (118, 78, 86), (132, 45, 72), g('R0'), (174.3, 45, 72), (174.3, -5, 72), (174.3, -5, 93.5), (174.3, 10, 93.5)]),
    'W9.1': ('Radar branch point', 'Radar R1', '1 power pair, 1 CAN pair', 6.5, 'branch', '8 way radar plug, TE', TRUNK_R + [(40, 112, 88), (86, 116, 78), g('R1', 34), g('R1'), (132, 160.2, 58), (132, 160.2, 117), (145.5, 146.8, 117), (145.5, 146.8, 100)]),
    'W9.2': ('Radar branch point', 'Radar R2', '1 power pair, 1 CAN pair', 6.5, 'branch', '8 way radar plug, TE', TRUNK_R + [(40, 108, 88), (118, 78, 86), (134, 0, 84), (134, -95, 72), (122, -116, 60), (107, -129, 57.5), g('R2', 28), g('R2'), (132, -160.2, 58), (132, -160.2, 117), (145.5, -146.8, 117), (145.5, -146.8, 100)]),
    'W9.3': ('Radar branch point', 'Radar R3', '1 power pair, 1 CAN pair', 6.5, 'branch', '8 way radar plug, TE', TRUNK_R + [(-92, 122, 72), g('R3', 34), g('R3'), (-132, 160.2, 58), (-132, 160.2, 117), (-145.5, 146.8, 117), (-145.5, 146.8, 100)]),
    'W9.4': ('Radar branch point', 'Radar R4', '1 power pair, 1 CAN pair', 6.5, 'branch', '8 way radar plug, TE', TRUNK_R + [(-100, 80, 86), (-130, 20, 84), (-130, -70, 84), (-104, -118, 82), g('R4', 34), g('R4'), (-132, -160.2, 58), (-132, -160.2, 117), (-145.5, -146.8, 117), (-145.5, -146.8, 100)]),
    'W10a': ('RK-PWR J9', 'Plug of the left fan', '4 x 24 AWG, both fans in one jacket of at most 8 mm in the gland', 4, '105308-1204 with 105300-1100', 'sealed M8 plug, 4 ways, code open', [(-150, 3.5, 57.5), (-162, 3.5, 58), (-162, 6, 62), (-157, 9, 62.5), (-152, 11, 64.5), (-149.5, 16, 71), (-146, 34, 73), (-134, 48, 64), g('fans', 28), g('fans'), (-172, 50, 50), (-186, 48, 51), (-191, 40, 52)]),
    'W10b': ('RK-PWR J10', 'Plug of the right fan', '4 x 24 AWG, both fans in one jacket of at most 8 mm in the gland', 4, '105308-1204 with 105300-1100', 'sealed M8 plug, 4 ways, code open', [(-150, -3.5, 57.5), (-162, -3.5, 58), (-162, 0, 62), (-157, 3, 62.5), (-152.5, 4, 65), (-150.5, 8, 71), (-146, 34, 73), (-134, 48, 64), g('fans', 28), g('fans'), (-172, 50, 50), (-192, 50, 54), (-200, 42, 54), (-200, 0, 54), (-198, -11, 52)]),
    'W11': ('RK-NET J7', 'RK-NAV J1', '5 pairs 24 to 26 AWG, screened, 6.5 mm outside at most', 6.5, '105308-2210 with 105300-1200, gold', '105308-2210 with 105300-1200, gold', [(-65, 95, 78), (-66, 112, 88), (-60, 157, 92), (-60, 157, 152), (3, 76, 170), (3, 58, 176), g('cup, left'), (3, 15, 176), (-18, -11, 178), (-18, -11, 185)]),
    'W12a': ('RK-NET J8', 'RK-CAM4-A J7', '1 pair 28 AWG, screened', 3, 'SHR-04V-S with SSH-003T-P0.2-H', 'SHR-04V-S with SSH-003T-P0.2-H', [(-71, 69, 63), (-78, 80, 72), (-78, 114, 82), (-40, 118, 86), (8, 116, 84), (13.6, 101, 76), (13.6, 101, 69)]),
    'W12b': ('RK-NET J9', 'RK-CAM4-B J7', '1 pair 28 AWG, screened', 3, 'SHR-04V-S with SSH-003T-P0.2-H', 'SHR-04V-S with SSH-003T-P0.2-H', [(-61.6, 50, 63), (-62, 30, 78), (-62, -40, 86), (-58, -128, 86), (44, -126, 86), (47, -92, 84), (47, -69, 70)]),
    'W13': ('RK-PWR J12', 'RK-NET J12', '3 x 28 AWG', 3, 'SHR-04V-S with SSH-003T-P0.2-H', 'SHR-04V-S with SSH-003T-P0.2-H', [(-60, -93.5, 55.5), (-54, -93.5, 57), (-55, -90, 63), (-64, -84, 69), (-67, -10, 69.5), (-67, 15, 69.5), (-69.6, 44, 70), (-69.6, 50, 68), (-69.6, 50, 62)]),
    'W15.0': ('RK-CAM4-A J2', 'Camera C0', 'coax 50 ohm', 3.2, 'FAKRA jack code Z', 'FAKRA jack code Z, angled', [(54.3, 167.2, 70.7), (95, 167.2, 70.7), (95, 108, 70), (151.4, 96, 69), (151.4, 96, 112.7)]),
    'W15.1': ('RK-CAM4-A J3', 'Camera C1', 'coax 50 ohm', 3.2, 'FAKRA jack code Z', 'FAKRA jack code Z, angled', [(54.3, 155.7, 70.7), (91, 155.7, 70.7), (91, 96, 73), (129, 60, 77), (122, -60, 75), (152, -96, 70), (152, -96, 109)]),
    'W15.2': ('RK-CAM4-A J4', 'Camera C2', 'coax 50 ohm', 3.2, 'FAKRA jack code Z', 'FAKRA jack code Z, angled', [(54.3, 144.2, 70.7), (98, 140.9, 70.7), (98, 140.9, 120.3)]),
    'W15.3': ('RK-CAM4-A J5', 'Camera C3', 'coax 50 ohm', 3.2, 'FAKRA jack code Z', 'FAKRA jack code Z, angled', [(54.3, 132.7, 70.7), (84.5, 132.7, 70.7), (84.5, 83, 79), (134, 58, 80.5), (134, -98, 80.5), (98, -140.9, 78), (98, -140.9, 120.3)]),
    'W15.4': ('RK-CAM4-B J2', 'Camera C4', 'coax 50 ohm', 3.2, 'FAKRA jack code Z', 'FAKRA jack code Z, angled', [(112.2, -110, 70.7), (112.2, -158, 70.7), (40, -158, 78), (-86, -118, 82), (-100, 80, 76), (-151.4, 97.5, 72), (-151.4, 97.5, 112.7)]),
    'W15.5': ('RK-CAM4-B J3', 'Camera C5', 'coax 50 ohm', 3.2, 'FAKRA jack code Z', 'FAKRA jack code Z, angled', [(100.7, -110, 70.7), (100.7, -146, 70.7), (30, -146, 74), (-56, -124, 76), (-110, -115, 74), (-152, -97.5, 69), (-152, -97.5, 109)]),
    'W16a': ('RK-NAV J2 (main)', 'Antenna A0, rear', 'antenna cable, 50 ohm', 3, 'SMA plug', 'fixed to the antenna', [(27.3, -14.9, 176), (10, -16, 176), g('cup, rear'), (-55, -16, 176), (-71, -16, 168)]),
    'W16b': ('RK-NAV J3 (heading)', 'Antenna A1, front', 'antenna cable, 50 ohm', 3, 'SMA plug', 'fixed to the antenna', [(27.3, -3.1, 176), (16, 6, 176), (22, 14, 176), g('cup, front'), (61, 14, 176), (71, 14, 168)]),
    'W17': ('RK-CAR J15', 'Inside fan 9GT0612P4G001, 60 x 60 x 25 mm', '4 x 26 AWG, leads of the fan', 4, '51021-0400 with 50079-8000', 'wired to the fan', [(-48, -7, 72), (-48, -9, 82), (-42, -34, 87), (-30, -37, 87), (45, -37, 87), (62, -10, 84), (66, 6, 72)]),
}


# Every contact of every plug: contact at the start, contact at the end, signal, volts, who feeds. "-" means no wire.
# ">" the start feeds the end, "<" the end feeds the start, "=" ground, "x" both ways. check_wires.py compares both ends with the netlists of the boards.
_FAN = lambda v: [('1', 'black', 'ground', 0, '='), ('2', 'red', 'fan supply', v, '>'), ('3', 'yellow', 'tacho', 5, '<'), ('4', 'brown', 'PWM', 5, '>')]
_COAX = [('centre', 'centre', 'video and camera supply', 12, '>'), ('screen', 'screen', 'ground', 0, '=')]
_ANT = [('centre', 'centre', 'GNSS and antenna supply', 3.3, '>'), ('screen', 'screen', 'ground', 0, '=')]
_SYNC = [('1', '1', 'FSYNC', 3.3, '>'), ('2', '2', 'ground', 0, '='), ('3', '3, not connected', 'screen', 0, '='), ('4', '4', '-', '', '')]
PINS = {
    'W1a': [('L1', '1', 'battery +', 12, '>'), ('L2', '1', 'battery +', 12, '>')],
    'W1b': [('L3', '1', 'ground', 0, '='), ('L4', '1', 'ground', 0, '=')],
    'W3a': [('S9', '1', 'VSTBY', 5, '<'), ('S3 and S8', '2', 'ground', 0, '='), ('S1', '3', 'SVC_CAN_H', 5, 'x'), ('S2', '4', 'SVC_CAN_L', 5, 'x'), ('S4', '5', 'ESTOP_OUT', 5, '<'), ('S5', '6', 'ESTOP_RET', 5, '>'), ('S7', '7', 'PWR_EN', 5, '>'), ('S6', '8', 'IGN_SENSE', 12, '>')],
    'W3b': [('S10', '1', 'motion permitted A', 60, 'x'), ('S11', '2', 'motion permitted B', 60, 'x')],
    'W4': [('S12', 'A4 B9', 'USB VBUS', 5, '>'), ('S13', 'A7', 'USB D-', 3.3, 'x'), ('S14', 'A6', 'USB D+', 3.3, 'x'), ('S15', 'A1', 'ground', 0, '='), ('S16', 'shell', 'screen', 0, '=')],
    'W5': [('1', '1', '23.5 V bus', 23.5, '>'), ('2', '2', '-', '', ''), ('3', '3', '23.5 V bus', 23.5, '>'), ('4', '4', 'ground', 0, '='), ('5', '5', '-', '', ''), ('6', '6', 'ground', 0, '=')],
    'W6a': [('1', '1', '12 V cameras A', 12, '>'), ('2', '2', 'ground', 0, '=')],
    'W6b': [('1', '1', '12 V cameras B', 12, '>'), ('2', '2', 'ground', 0, '=')],
    'W7': [('1', 'lidar supply -', 'ground', 0, '='), ('2', 'lidar supply +', 'lidar supply', 23.5, '>'), ('3', '-', '-', '', ''), ('4', '-', '-', '', '')],
    'W8': [('1', 'lidar DA+', 'DA+', 0, 'x'), ('2', 'lidar DA-', 'DA-', 0, 'x'), ('3', 'screen', 'screen', 0, '='), ('4', 'lidar DC+', 'DC+', 0, 'x'), ('5', 'lidar DC-', 'DC-', 0, 'x'),
           ('6', 'lidar DB+', 'DB+', 0, 'x'), ('7', 'lidar DB-', 'DB-', 0, 'x'), ('8', 'screen', 'screen', 0, '='), ('9', 'lidar DD+', 'DD+', 0, 'x'), ('10', 'lidar DD-', 'DD-', 0, 'x')],
    'W9p': [(str(i + 1), f'R{i} supply +', f'supply R{i}', 23.5, '>') for i in range(5)] + [(str(i + 6), f'R{i} supply -', 'ground', 0, '=') for i in range(5)] + [('11', '-', '-', '', ''), ('12', '-', '-', '', '')],
    'W9c': [(str(i + 1), f'R{i} CAN_H', f'R{i} CAN_H', 5, 'x') for i in range(5)] + [(str(i + 6), f'R{i} CAN_L', f'R{i} CAN_L', 5, 'x') for i in range(5)],
    'W10a': _FAN(23.5),
    'W10b': _FAN(23.5),
    'W11': [('1', '1', '12 V RK-NAV', 12, '>'), ('2', '2', 'ground', 0, '='), ('3', '3', 'TX_P', 5, '<'), ('4', '4', 'TX_N', 5, '<'), ('5', '5', 'RX_P', 5, '>'), ('6', '6', 'RX_N', 5, '>'),
            ('7', '7', 'PPS_P', 5, '<'), ('8', '8', 'PPS_N', 5, '<'), ('9', '9', 'FSYNC_P', 5, '<'), ('10', '10', 'FSYNC_N', 5, '<')],
    'W12a': _SYNC,
    'W12b': _SYNC,
    'W13': [('1', '1', '-', '', ''), ('2', '2', 'SUP_TX', 3.3, '>'), ('3', '3', 'SUP_RX', 3.3, '<'), ('4', '4', 'ground', 0, '=')],
    **{f'W15.{i}': _COAX for i in range(6)},
    'W16a': _ANT,
    'W16b': _ANT,
    'W17': _FAN(12),
}
NO_PINS = {'W2': 'RJ45 plug, wired by T568B on both ends, plugs into the SFP+ module', **{f'W9.{i}': 'branch of W9p and W9c' for i in range(5)}}


def wired(n, end):
    """Contacts with a wire at one end of a plug: 0 start, 1 end."""
    return [r[end] for r in PINS[n] if r[2] != '-' and 'not connected' not in r[end]]


def crimps():
    """Loose contacts of the inside plugs of the boards: order code -> {wire: number}."""
    out = {}
    for n, w in W.items():
        for i in (0, 1):
            m = re.match(r'(\S+) with (\S+?)(,|$)', w[4 + i])
            if m and n in PINS:
                out.setdefault(m[2], {}).setdefault(n, 0)
                out[m[2]][n] += len(wired(n, i))
    return out


def length(p):
    return sum(math.dist(a, b) for a, b in zip(p, p[1:]))


def cut(n):
    """Cut length: 5 % for the curves, 40 mm to work with, rounded up to 10 mm. W2 needs room for a loop. W7, W8 and W11 pass the lid: their plugs are fitted and plugged in with the lid beside the housing."""
    v = math.ceil((length(W[n][6]) * 1.05 + 40) / 10) * 10
    return max(v, 300) if n == 'W2' else v + (LID_LOOP if n in ('W7', 'W8', 'W11') else 0)


# ------------------------------------------------------------------ cable outside the pod
ROUTE = [EXIT, (-160, -250, 14), (-262, -208, 10.5), (-300, -180.2, 13.2), (-322, -179.5, 13.5), (-390, -179.5, 13.5), (-458, -179.5, 13.5), (-498, -180.5, 5), (-530, -187, -20), (-548, -200, -66),      # as in mechanical/pod/harness.py
         (-1150, -480, -72), (-1210, -520, -80), (-1290, -520, -260), (-1190, -540, -330)]      # over the roof to the inside of the tailgate of the reference vehicle, EST
CLAMP_B = 7                                 # number of points up to clamp B
WIRES = [('4 x 8 AWG', 4, 5.3), ('10GBASE-T', 1, 6.0), ('CAN FD pair', 1, 4.0), ('stop, contact, ignition', 1, 5.5), ('console', 1, 4.5)]      # outside diameters MEM or EST


def bundle():
    d = 1.2 * math.sqrt(sum(n * q * q for _, n, q in WIRES))
    return d, d + 3.0, sum(n * q for _, n, q in WIRES)


def view():
    """Do the plug and the cable stand in the view of radar R4 or camera C3?"""
    tip = [(CONN['x'] + a * PLUG_D / 2, CONN['y'] - OUT, CONN['z'] + b * PLUG_D / 2) for a in (-1, 1) for b in (-1, 1)] + [EXIT]
    c, n, s = (-169.3, -159.3, 93.0), (-_s, -_s), (_s, -_s)
    out = {}
    for name, off in (('middle of the radar', 0), ('near edge of the radar', 48.5)):
        o = (c[0] + s[0] * off, c[1] + s[1] * off)
        out[f'R4, angle from its axis, {name}'] = round(min(abs(math.degrees(math.atan2((t[0] - o[0]) * s[0] + (t[1] - o[1]) * s[1], (t[0] - o[0]) * n[0] + (t[1] - o[1]) * n[1]))) for t in tip), 1)
    out['R4, half field of view'] = 65
    z = [p for a, b in zip(ROUTE[:CLAMP_B - 1], ROUTE[1:CLAMP_B]) for p in [tuple(a[i] + (b[i] - a[i]) * k / 40 for i in range(3)) for k in range(41)]]
    e = []
    for p in z:
        f = (p[0] - c[0]) * n[0] + (p[1] - c[1]) * n[1]
        if f > 5 and abs((p[0] - c[0]) * s[0] + (p[1] - c[1]) * s[1]) < f * math.tan(math.radians(65)):
            e.append(math.degrees(math.atan2(p[2] + bundle()[1] / 2 - c[2], math.hypot(p[0] - c[0], p[1] - c[1]))))
    out['R4, highest point of the cable up to clamp B inside its horizontal view, elevation'] = round(max(e), 1)
    q = (98, -195)
    out['C3, angle of the plug from its axis'] = round(min(math.degrees(math.atan2(abs(t[0] - q[0]), -(t[1] - q[1]))) for t in tip), 1)
    out['C3, half field of view'] = 59
    return out


# ------------------------------------------------------------------ drawings
class Svg:
    def __init__(s, w, h, title):
        s.w, s.h, s.e = w, h, [f'<title>{title}</title>', f'<rect width="{w}" height="{h}" fill="#fff"/>']

    def line(s, a, b, c='#222', w=1.2, dash='', end=''):
        s.e.append(f'<line x1="{a[0]:.1f}" y1="{a[1]:.1f}" x2="{b[0]:.1f}" y2="{b[1]:.1f}" stroke="{c}" stroke-width="{w}"' + (f' stroke-dasharray="{dash}"' if dash else '') + (f' marker-start="url(#a)" marker-end="url(#a)"' if end else '') + '/>')

    def poly(s, p, c='#222', w=1.2, fill='none', close=False, dash='', op=1):
        s.e.append(f'<path d="M' + 'L'.join(f'{x:.1f} {y:.1f}' for x, y in p) + ('Z' if close else '') + f'" stroke="{c}" stroke-width="{w}" fill="{fill}" fill-opacity="{op}" stroke-linejoin="round" stroke-linecap="round" fill-rule="evenodd"' + (f' stroke-dasharray="{dash}"' if dash else '') + '/>')

    def circ(s, c, r, k='#222', w=1.2, fill='none', dash=''):
        s.e.append(f'<circle cx="{c[0]:.1f}" cy="{c[1]:.1f}" r="{r:.1f}" stroke="{k}" stroke-width="{w}" fill="{fill}"' + (f' stroke-dasharray="{dash}"' if dash else '') + '/>')

    def text(s, x, y, t, size=13, a='start', c='#222', b=False, rot=0):
        t = str(t).replace('&', '&amp;').replace('<', '&lt;')
        s.e.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{a}" fill="{c}"' + (' font-weight="600"' if b else '') + (f' transform="rotate({rot} {x:.1f} {y:.1f})"' if rot else '') + f'>{t}</text>')

    def dim(s, a, b, t, off=0, size=12):
        """Dimension line between two points in line with x or y, moved by off."""
        v = abs(a[0] - b[0]) < .1
        p, q = ((a[0] + off, a[1]), (b[0] + off, b[1])) if v else ((a[0], a[1] + off), (b[0], b[1] + off))
        if off:
            s.line(a, p, '#888', .7), s.line(b, q, '#888', .7)
        s.line(p, q, '#444', .9, end='y')
        if v:
            s.text(p[0] - 5, (p[1] + q[1]) / 2, t, size, 'middle', '#222', rot=-90)
        else:
            s.text((p[0] + q[0]) / 2, p[1] - 5, t, size, 'middle')

    def save(s, n):
        d = '<defs><marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0 1.5L9 5L0 8.5z" fill="#444"/></marker></defs>'
        (HERE / n).write_text(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {s.w} {s.h}" font-family="Inter, Arial, sans-serif">{d}' + '\n'.join(s.e) + '</svg>\n')


def draw_cutout():
    s, k = Svg(1340, 720, 'Cut-out for the pod connector'), 7.0
    s.text(30, 36, 'Cut-out in the right side wall of the pod, seen from outside', 17, b=True)
    s.text(30, 58, 'Dimensions in mm. Up is up on the car, the front of the car is on the right. Hole and depth: confirm in the maker drawing before machining.', 12, c='#555')
    cx, cy = 300, 350
    P = lambda x, z: (cx + (x - CONN['x']) * k, cy - (z - CONN['z']) * k)
    for z, t in ((42, 'underside z 42'), (96, 'lid seal plane z 96'), (106, 'lid top z 106')):
        s.line((cx - 235, P(0, z)[1]), (cx + 235, P(0, z)[1]), '#999', .9, '6 4'), s.text(cx - 235, P(0, z)[1] - 5, t, 11, c='#666')
    f = FLANGE / 2 * k
    s.poly([(cx - f, cy - f), (cx + f, cy - f), (cx + f, cy + f), (cx - f, cy + f)], '#2b6cb0', 1.4, close=True, dash='7 4')
    s.circ((cx, cy), HOLE / 2 * k, w=2)
    p = PITCH / 2 * k
    for a in (-1, 1):
        for b in (-1, 1):
            s.circ((cx + a * p, cy + b * p), 1.5 * k, w=1.6), s.circ((cx + a * p, cy + b * p), BOSS_D / 2 * k, '#888', .9, dash='4 3')
    s.line((cx - 190, cy), (cx + 190, cy), '#c53030', .7, '14 4 3 4'), s.line((cx, cy - 190), (cx, cy + 190), '#c53030', .7, '14 4 3 4')
    s.dim((cx - p, cy + p), (cx + p, cy + p), f'{PITCH:.2f} ±0.10', 105)
    s.dim((cx - f, cy + f), (cx + f, cy + f), f'flange {FLANGE:.2f}', 112)
    s.dim((cx + p, cy - p), (cx + p, cy + p), f'{PITCH:.2f} ±0.10', 100)
    s.line((cx - HOLE / 2 * k * _s, cy - HOLE / 2 * k * _s), (cx + HOLE / 2 * k * _s, cy + HOLE / 2 * k * _s), '#444', .9, end='y')
    s.text(cx + 12, cy - 12, f'Ø {HOLE:.1f} ±0.1', 14, b=True)
    s.text(40, 676, f'Centre of the hole: x {CONN["x"]:.0f}, y {CONN["y"]:.0f}, z {CONN["z"]:.0f} in the kit frame. Four M3 threads, blind, {SCREW_DEEP} deep, in bosses Ø {BOSS_D:.0f}.', 12)
    s.text(40, 696, 'Blue: flange of the connector on the outside. Contact face for the gasket: flat within 0.1, Ra 1.6, bare metal (no anodising) for the shield contact.', 12)
    # section, outside on the left
    ox, oy, m = 940, 350, 4.0
    X, Z = lambda y: ox - (y - CONN['y']) * -m, lambda z: oy - (z - CONN['z']) * m      # y grows to the right (inside)
    s.text(ox - 90, 96, 'Section through the middle', 14, b=True)
    h = HOLE / 2
    for a, b in ((42, CONN['z'] - h), (CONN['z'] + h, 96)):
        s.poly([(X(-200), Z(a)), (X(-196), Z(a)), (X(-196), Z(b)), (X(-200), Z(b))], '#222', 1.3, '#d9dde2', True)
    s.poly([(X(-196), Z(46)), (X(-196), Z(42)), (X(-110), Z(42)), (X(-110), Z(46))], '#222', 1.3, '#d9dde2', True)
    s.poly([(X(-195.4), Z(96)), (X(-110), Z(96)), (X(-110), Z(106)), (X(-195.4), Z(106))], '#222', 1.3, '#e9ecef', True)
    s.poly([(X(-200), Z(96)), (X(-196), Z(96)), (X(-196), Z(112)), (X(-200), Z(112))], '#222', 1.3, '#d9dde2', True)
    for sg in (-1, 1):
        z = CONN['z'] + sg * PITCH / 2
        s.poly([(X(-196), Z(z - 4.5)), (X(-196 + BOSS_H), Z(z - 4.5)), (X(-196 + BOSS_H), Z(z + 4.5)), (X(-196), Z(z + 4.5))], '#888', 1, '#eef1f4', True, '4 3')
        s.poly([(X(-200), Z(z - 1.5)), (X(-200 + SCREW_DEEP), Z(z - 1.5)), (X(-200 + SCREW_DEEP), Z(z + 1.5)), (X(-200), Z(z + 1.5))], '#888', 1, '#fff', True, '3 2')
    yf = CONN['y'] - T_GASKET                                                         # back of the flange
    s.poly([(X(CONN['y'] - T_GASKET), Z(70 - 23)), (X(CONN['y']), Z(70 - 23)), (X(CONN['y']), Z(70 + 23)), (X(CONN['y'] - T_GASKET), Z(70 + 23))], '#b7791f', 1, '#f6ad55', True)
    s.poly([(X(yf - FLANGE_T), Z(47)), (X(yf), Z(47)), (X(yf), Z(93)), (X(yf - FLANGE_T), Z(93))], '#2b6cb0', 1.3, '#bee3f8', True)
    back = LEN_TOTAL - LEN_FRONT - FLANGE_T
    s.poly([(X(yf), Z(70 - 18.5)), (X(yf + back), Z(70 - 18.5)), (X(yf + back), Z(70 + 18.5)), (X(yf), Z(70 + 18.5))], '#2b6cb0', 1.3, '#bee3f8', True, op=.7)
    s.poly([(X(yf - FLANGE_T - 17.8), Z(70 - 20.6)), (X(yf - FLANGE_T), Z(70 - 20.6)), (X(yf - FLANGE_T), Z(70 + 20.6)), (X(yf - FLANGE_T - 17.8), Z(70 + 20.6))], '#2b6cb0', 1.3, '#bee3f8', True, op=.7)
    s.poly([(X(-196), Z(70 - KEEP_D / 2)), (X(-196 + KEEP_L), Z(70 - KEEP_D / 2)), (X(-196 + KEEP_L), Z(70 + KEEP_D / 2)), (X(-196), Z(70 + KEEP_D / 2))], '#2f855a', 1.3, close=True, dash='6 4')
    s.text(X(-188), Z(70 - KEEP_D / 2) + 42, f'green: keep free, Ø {KEEP_D:.0f} x {KEEP_L:.0f}', 12, c='#2f855a')
    s.dim((X(-200), Z(42)), (X(-196), Z(42)), 'wall 4', 40)
    s.dim((X(-196), Z(42)), (X(-196 + KEEP_L), Z(42)), f'{KEEP_L:.0f}', 78)
    s.dim((X(-200 - OUT), Z(42)), (X(-200), Z(42)), f'plug and backshell about {OUT:.0f} (EST)', 112)
    s.poly([(X(-222), Z(46)), (X(-200 - OUT), Z(46)), (X(-200 - OUT), Z(94)), (X(-222), Z(94))], '#888', 1, close=True, dash='5 4')
    s.text(X(-277), Z(97), 'mated plug', 12, c='#666')
    s.text(X(-215), Z(120), 'outside', 13, 'end'), s.text(X(-190), Z(120), 'inside, sealed', 13)
    s.text(X(-204), Z(112), 'gasket 0.64', 11, 'end', '#b7791f')
    s.save('cutout.svg')


def draw_cable():
    s = Svg(1240, 700, 'One cable from the pod to the car')
    s.text(30, 36, 'Cable from the pod to the car', 17, b=True)
    s.text(30, 58, 'Lengths in m. Not to scale. From the plug to the battery posts 6.0 at most.', 12, c='#555')
    d0, d1, flat = bundle()
    y = 250
    s.poly([(40, y - 45), (100, y - 45), (100, y + 45), (40, y + 45)], '#2b6cb0', 1.6, '#bee3f8', True), s.text(70, y - 5, 'Plug', 14, 'middle', b=True), s.text(70, y + 14, 'sockets', 11, 'middle')
    s.text(40, y - 56, 'TV06QDT-25-17SA', 12, b=True)
    s.poly([(100, y), (620, y)], '#444', 16), s.poly([(620, y - 14), (650, y - 14), (650, y + 14), (620, y + 14)], '#222', 1.4, '#444', True)
    s.text(330, y - 22, f'screened bundle, about {d1:.0f} mm outside', 13, 'middle')
    for x, t in ((210, 'clamp A on the rail'), (300, 'clamp B behind the rear crossbar')):
        s.poly([(x - 9, y - 14), (x + 9, y - 14), (x + 9, y + 14), (x - 9, y + 14)], '#c05621', 1.4, '#fbd38d', True), s.text(x, y + 34 + (20 if x > 250 else 0), t, 11, 'middle', '#9c4221')
    s.poly([(440, y - 11), (560, y - 11), (560, y + 11), (440, y + 11)], '#2f855a', 1.4, '#c6f6d5', True), s.text(500, y + 34, f'flat section, 45 x 7, 0.6 long', 11, 'middle', '#276749'), s.text(500, y + 50, 'under the tailgate seal', 11, 'middle', '#276749')
    s.dim((100, y + 60), (635, y + 60), f'{LOOM:.1f}', 40), s.text(628, y - 24, 'split in the car', 12, 'end', b=True)
    ends = [(100, '#c53030', 'Battery + and -', '8 AWG, 2 wires for each pole, 2.0, at most 3.5. Fuse 40 A (T4000) or 50 A (T5000) in plus, within 0.2 of the battery. Ring lugs M8 or M6'),
            (250, '#2b6cb0', '10GBASE-T, RJ45', '3.0, screened Cat 6A, no joint between plug and RJ45. To the computer or switch'),
            (320, '#6b46c1', 'CAN FD, D-sub 9 socket', '0.5, pin 2 CAN_L, 7 CAN_H, 3 GND. 120 ohm at the far end of the bus'),
            (390, '#b7791f', 'Ignition tap', '3.0, 22 AWG with 1 A fuse at the tap'),
            (460, '#b7791f', 'Stop switch and kit off', '0.5, 4 way sealed plug: stop loop, PWR_EN, GND. Link plug for cars without a stop switch'),
            (530, '#b7791f', 'Motion permitted contact', '0.5, 2 way sealed plug, 60 V, 0.1 A'),
            (600, '#4a5568', 'Console, USB-A plug', '0.5, service only, no more than 3.0 from the pod')]
    for yy, c, t, u in ends:
        s.poly([(650, y), (700, yy + 20), (760, yy + 20)], c, 3)
        s.circ((764, yy + 20), 5, c, 2, '#fff'), s.text(780, yy + 16, t, 13, b=True)
        w, l = u.split(' '), ''
        rows = []
        for q in w:
            if len(l) + len(q) > 66:
                rows.append(l); l = ''
            l += (' ' if l else '') + q
        for i, r in enumerate(rows + [l]):
            s.text(780, yy + 32 + 14 * i, r, 11, c='#444')
    for i, r in enumerate(('Rule: the four battery wires stay tied together from the plug to', 'the battery, plus and minus side by side. Loop of plus and minus', '4 uH at most. Minus goes to the battery post, not to the body.')):
        s.text(780, 178 + 14 * i, r, 11, c='#c53030')
    s.text(40, 470, 'Inside the bundle', 13, b=True)
    for i, (n, q, dd) in enumerate(WIRES):
        s.text(40, 492 + 18 * i, f'{n}, outside diameter {dd} mm', 12)
    s.text(40, 592, f'Round {d0:.0f} mm, with braid and jacket {d1:.0f} mm.', 12), s.text(40, 610, f'Side by side {flat:.0f} mm wide, 6 mm high.', 12)
    s.text(40, 640, 'Bend radius: 90 mm fixed, 180 mm when moved.', 12)
    s.save('cable.svg')


def draw_position(sec):
    s, k = Svg(1100, 830, 'Position of the connector'), 1.42
    X = lambda x, y: (560 - y * k, 395 - x * k)                                      # seen from the top, front is up, left of the car is left
    s.text(30, 36, 'Position of the connector: section of the pod at z 70, seen from the top', 17, b=True)
    s.text(30, 58, 'Front of the car is up. Section from the CAD, purple: radars, green: boards.', 12, c='#555')
    for n, c, f in (('pod_body', '#444', '#d9dde2'),):
        if sec.get(n):
            s.e.append('<path d="' + ''.join('M' + 'L'.join('{:.1f} {:.1f}'.format(*X(*p)) for p in q) + 'Z' for q in sec[n]) + f'" fill="{f}" stroke="{c}" stroke-width="1.1" fill-rule="evenodd"/>')
    for n, q in sec.items():
        if n != 'pod_body':
            for p in q[:1]:
                s.poly([X(*v) for v in p], '#805ad5' if 'radar' in n else '#718096', 1, '#e9d8fd' if 'radar' in n else '#e2e8f0', True)
    for n, a, b, c, d in (('RK-PWR', -150, -60, -123, 37), ('RK-NET', -125, 25, 47, 111), ('RK-CAR', -56.8, 43.3, -83, 97.1), ('RK-CAM4-A', -32.8, 27.3, 105.9, 181), ('RK-CAM4-B', 50.9, 126, -83, -22.9)):
        s.poly([X(a, c), X(b, c), X(b, d), X(a, d)], '#2f855a', 1, '#c6f6d5', True, '5 3', .35)
        t = X((a + b) / 2, (c + d) / 2)
        s.text(t[0], t[1], n, 11, 'middle', '#276749')
    x, y = CONN['x'], CONN['y']
    s.poly([X(x - 23, y), X(x + 23, y), X(x + 23, y - 3), X(x - 23, y - 3)], '#2b6cb0', 1.5, '#90cdf4', True)
    s.poly([X(x - 24, y - 5), X(x + 24, y - 5), X(x + 24, y - 40), X(x - 24, y - 40)], '#2b6cb0', 1.5, '#bee3f8', True, op=.8)
    s.poly([X(x - 25, -196), X(x + 25, -196), X(x + 25, -196 + KEEP_L), X(x - 25, -196 + KEEP_L)], '#2f855a', 1.4, close=True, dash='6 4')
    s.poly([X(x, y - 40), X(x - 4, y - 53)] + [X(a, b) for a, b, _ in ROUTE[:CLAMP_B]], '#2b6cb0', 5)
    t = X(-60, -262); s.text(t[0], t[1] - 32, 'connector', 13, c='#2b6cb0', b=True), s.text(t[0], t[1] - 16, 'x -80, z 70', 12, c='#2b6cb0')
    a = X(-210, -100); s.circ(a, 15 * k, '#c53030', 2, dash='5 3')
    s.line((a[0] - 60, a[1] + 60), (a[0] - 12, a[1] + 16), '#c53030', 1.3), s.text(a[0] - 64, a[1] + 76, 'first place, given up: 9 mm', 12, 'end', '#c53030', True), s.text(a[0] - 64, a[1] + 92, 'between radar pocket and fan bay', 12, 'end', '#c53030')
    s.save('position.svg')


# ------------------------------------------------------------------ CAD
def line_dist(p, a, b):
    """Distance of a point from a piece of the way."""
    d = [y - x for x, y in zip(a, b)]
    n = sum(v * v for v in d)
    k = min(1, max(0, sum((q - x) * v for q, x, v in zip(p, a, d)) / n)) if n else 0
    return math.dist(p, [x + k * v for x, v in zip(a, d)])


def passages():
    """The passages of this file against those of the CAD: name -> (distance in mm, thread of the CAD)."""
    import body
    import top
    cad = {q: (p, m) for q, (p, d, m) in body.GL.items()}
    cad['lid, lidar'], cad['lid, RK-NAV'] = [((*p, top.ZL), 16) for p in top.LID_GL]
    cad['cup, front'], cad['cup, rear'], cad['cup, left'] = [(p, 12) for p, d in top.CUP_GL]
    if set(cad) != set(PASS):
        raise SystemExit(f'passages differ: CAD {sorted(cad)}, here {sorted(PASS)}')
    return {n: (round(math.dist(cad[n][0], PASS[n]['at']), 2), f'M{cad[n][1]}x1.5') for n in PASS}


def ways():
    """Ways that the CAD draws as well: name -> largest distance of the CAD points from the way in this file, mm."""
    import harness
    cad = {f'W15.{q[1]}': p for q, p in harness.coax().items()}
    u = harness.upper()
    cad.update({'W7': u['lidar_cable'][0], 'W8': u['lidar_cable'][0], 'W11': u['rk_nav_cable'][0], 'W16a': u['gnss_cable_a0'][0], 'W16b': u['gnss_cable_a1'][0]})
    return {n: round(max(min(line_dist(q, a, b) for a, b in zip(W[n][6], W[n][6][1:])) for q in p), 1) for n, p in cad.items()}


def cad():
    sys.path.insert(0, str(HERE.parent / 'pod'))
    import cadquery as cq
    import pod
    from util import bx, cyl
    parts = pod.build(False)
    ps = {p.name: p.shape for p in parts if p.group != 'cabling' and p.name not in ('connector', 'connector_gasket')}      # the cables of the CAD would lie in the cables of this table
    r = dict(left_out='connector and all cables of the CAD', wires={}, space={}, passages=passages(), ways=ways())

    def near(s, skip=(), lim=60, n=3):
        bb, o = s.BoundingBox(), []
        for q, p in ps.items():
            b = p.BoundingBox()
            if q in skip or any(getattr(b, c + 'min') > getattr(bb, c + 'max') + lim or getattr(b, c + 'max') < getattr(bb, c + 'min') - lim for c in 'xyz'):
                continue
            o.append((round(s.distance(p), 1), q))
        return sorted(o)[:n]
    x, y, z = CONN['x'], CONN['y'], CONN['z']
    r['connector'] = round(math.dist((x, y, z), pod.CONN), 2)
    r['space']['free space behind the wall'] = near(cyl((x, -195.9, z), (0, 1, 0), KEEP_D / 2, KEEP_L).val(), ('wordmark_right',))
    r['space']['bosses'] = near(cq.Compound.makeCompound([cyl((x + a * PITCH / 2, -195.9, z + b * PITCH / 2), (0, 1, 0), BOSS_D / 2, BOSS_H - .1).val() for a in (1, -1) for b in (1, -1)]))
    r['space']['flange on the wall'] = near(bx(x - 23, x + 23, y - 3.2, y - .7, z - 23, z + 23).val())
    r['space']['plug'] = near(cyl((x, y - 3.5, z), (0, -1, 0), PLUG_D / 2, OUT).val())
    # plug and wire bend at RK-PWR: 10 mm for the plug, 8 mm for the wires, sizes EST
    for n, b in {'RK-PWR J8, plug towards RK-NET': (-125, -108, 36.3, 46.3, 54.3, 61), 'RK-PWR J8, wires over the edge of RK-NET': (-125, -108, 46.3, 54.3, 58.3, 61), 'RK-PWR J5, plug and wires': (-168, -150.2, 22, 29, 54.3, 61),
                 'RK-PWR J9 and J10, plugs and wires': (-168, -150.2, -7, 7, 54.3, 61), 'RK-PWR J2, plug': (-59.8, -50, -2, 13, 54.3, 65)}.items():
        q = bx(*b).val()
        r['space'][n] = near(q, ('rk_pwr', 'rk_pwr_parts_black', 'rk_pwr_parts_grey', 'rk_pwr_parts_steel'), 8) + [('overlap in mm3', {k: round(q.intersect(ps[k]).Volume()) for k in ('rk_net', 'rk_net_parts_black', 'pod_body', 'rk_car', 'rk_car_parts_black', 'rk_car_spacers')})]
    through = {'W7': 'pod_lid', 'W8': 'pod_lid', 'W11': 'pod_lid', 'W10a': 'pod_body', 'W10b': 'pod_body'}      # the holes of the glands are measured in "passages"
    for n, w in W.items():
        p, od = w[6], w[3]
        # the plugs lie on their boards: leave out the first and the last part of the way
        lines = [(a, b) for a, b in zip(p, p[1:])]
        inner = lines[1:-1] if len(lines) > 2 else lines[-1:]
        glands = tuple(k for k in ps if 'gland' in k or k == 'fan_foam')      # the fan wires lie in a slit of the foam
        skip = glands + ((through[n],) if n in through else ()) + (('pod_body',) if n[:3] == 'W9.' else ()) + (('rk_nav_housing',) if n in ('W11', 'W16a', 'W16b') else ())
        e = cq.Wire.makePolygon([cq.Vector(*q) for q in [inner[0][0]] + [b for _, b in inner]])
        r['wires'][n] = [(round(d - od / 2, 1), k) for d, k in near(e, skip, 40, 2)]
        if n in through or n[:3] == 'W9.':              # housing: only the parts of the way that do not go through it
            hole = [i for i, (a, b) in enumerate(inner) if any(line_dist(PASS[k]['at'], a, b) < 12 for k in PASS)]
            k = 'pod_body' if n[:3] == 'W9.' else through[n]
            d = [cq.Edge.makeLine(cq.Vector(*a), cq.Vector(*b)).distance(ps[k]) for i, (a, b) in enumerate(inner) if i not in hole]
            r['wires'][n] = sorted(r['wires'][n] + ([(round(min(d) - od / 2, 1), k)] if d else []))[:2]
    f = cq.Workplane('XY').workplane(offset=70).rect(700, 700).extrude(.02)
    sec = {}
    for n in ['pod_body', 'fan_left', 'fan_right'] + [f'radar_r{i}_housing' for i in range(5)]:
        out = []
        for face in cq.Workplane(obj=ps[n]).intersect(f).faces('>Z').vals():
            for w in [face.outerWire()] + face.innerWires():
                pts, m0 = [], 0
                for ed in cq.Workplane(obj=w).val().Edges():
                    m = 2 if ed.geomType() == 'LINE' else 9
                    q = [(round(v.x, 1), round(v.y, 1)) for v in (ed.positionAt(i / (m - 1)) for i in range(m))]
                    if pts and math.dist(pts[-1], q[0]) > math.dist(pts[-1], q[-1]):
                        q = q[::-1]
                    if len(pts) == m0 and min(math.dist(pts[0], q[0]), math.dist(pts[0], q[-1])) < min(math.dist(pts[-1], q[0]), math.dist(pts[-1], q[-1])) if pts else False:
                        pts = pts[::-1]
                        if math.dist(pts[-1], q[0]) > math.dist(pts[-1], q[-1]):
                            q = q[::-1]
                    pts += q
                    m0 = m if len(pts) == m else 0
                out.append(pts)
        sec[n] = out
    r['section_z70'] = sec
    (HERE / 'cad_check.json').write_text(json.dumps(r) + '\n')
    return r


def table(head, rows):
    return '\n'.join(['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)] + ['| ' + ' | '.join(map(str, r)) + ' |' for r in rows])


def main():
    f = HERE / 'cad_check.json'
    c = cad() if '--cad' in sys.argv else json.loads(f.read_text()) if f.exists() else {}
    draw_cutout(), draw_cable(), draw_position(c.get('section_z70', {}))
    t = {}
    t['drop'] = table(['Load', 'Current (A)', 'Fuse (A)'] + [f'{n}: drop (V)' for n, _ in CASES] + ['Battery voltage needed for 9.5 V at the pod (V)'],
                      [[n, a, fu] + [f'{drop(a, fu, m):.2f}' for _, m in CASES] + [' / '.join(f'{9.5 + drop(a, fu, m):.1f}' for _, m in CASES)] for n, a, fu in LOADS])
    t['loop'] = table(['How the wires lie', 'Loop (µH per m)', '4.5 m (µH)', '6.0 m (µH)', 'Length that reaches 4 µH (m)', 'Allowed'],
                      [[n, f'{v:.2f}', f'{loop(TRUNK, v):.1f}', f'{loop(LIMIT, v):.1f}', f'{longest(v):.1f}', k] for n, v, k in LAYS] + [['**Value used for the design**', f'{L_RULE:.2f}', f'{loop(TRUNK):.1f}', f'{loop(LIMIT):.1f}', f'{longest(L_RULE):.1f}', 'yes, up to 6.0 m']])
    cl = c.get('wires', {})
    t['wires'] = table(['ID', 'From', 'To', 'Wires', 'Plug at the start', 'Plug at the end', 'Way in the CAD (mm)', 'Cut length (mm)', 'Smallest gap (mm)'],
                       [[n, w[0], w[1], w[2], w[4], w[5], f'{length(w[6]):.0f}', cut(n), (f'{cl[n][0][0]} to {cl[n][0][1]}' if cl.get(n) else 'not measured')] for n, w in W.items()])
    way = {'>': 'start feeds end', '<': 'end feeds start', '=': 'return', 'x': 'both ways', '': ''}
    volt = lambda v: '' if v == '' else '0' if v == 0 else f'{v:g}'
    t['pins'] = table(['ID', 'Contact at the start', 'Contact at the end', 'Signal', 'Volts', 'Direction'],
                      [[n, p, q, 'no wire' if u == '-' else u, volt(v) if n != 'W8' else '', way[d]] for n, rows in PINS.items() for p, q, u, v, d in rows])
    t['crimps'] = table(['Contact', 'Pieces', 'Where'], [[k, sum(v.values()), ', '.join(f'{n} {i}' for n, i in v.items())] for k, v in crimps().items()])
    t['pass'] = table(['Passage', 'Middle x, y, z', 'Axis', 'Thread', 'For'], [[n, ', '.join(f'{v:g}' for v in p['at']), 'vertical' if p['axis'][2] else 'along x' if abs(p['axis'][0]) == 1 else 'along y' if abs(p['axis'][1]) == 1 else '45 degrees, along the pocket', p['size'], p['why']] for n, p in PASS.items()])
    v = view()
    t['view'] = table(['Angle', 'Degrees'], v.items())
    d0, d1, flat = bundle()
    res = dict(connector=CONN, hole=HOLE, route_m=round(length(ROUTE) / 1000, 2), bundle_mm=[round(d0, 1), round(d1, 1), round(flat, 1)], drop_v={n: {f'{a} A': round(drop(a, fu, m), 3) for _, a, fu in LOADS} for n, m in CASES},
               battery=dict(wires='2 x 8 AWG for each pole, one tight bundle', max_length_m=LIMIT, max_loop_uh=L_LIMIT, loop_uh={f'{m:g} m': round(loop(m), 2) for _, m in CASES}, fuse_a=dict(T4000=40, T5000=50), fuse_from_post_m=FUSE_TAIL, minus='battery post'),
               lengths_mm={n: [round(length(w[6])), cut(n)] for n, w in W.items()}, contacts={k: sum(v.values()) for k, v in crimps().items()}, pins={n: [list(r) for r in rows] for n, rows in PINS.items()}, view=v)
    (HERE / 'cable.json').write_text(re.sub(r'\[\s+([^\[\]{}]*?)\s+\]', lambda m: '[' + re.sub(r'\s*\n\s*', ' ', m[1]) + ']', json.dumps(res, indent=1)) + '\n')
    r = HERE / 'README.md'
    if r.exists():
        s = r.read_text()
        for n, x in t.items():
            s = re.sub(rf'(<!-- begin {n} -->\n).*?(<!-- end {n} -->)', lambda m: m[1] + x + '\n' + m[2], s, flags=re.S)
        r.write_text(s)
    print(json.dumps({k: res[k] for k in ('route_m', 'bundle_mm', 'drop_v', 'battery', 'contacts', 'view')}, indent=1))
    for n, w in W.items():
        print(n, round(length(w[6])), cut(n), cl.get(n))


if __name__ == '__main__':
    main()
