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
HOLE = 40.0                                 # proposal: below the gasket bore, above the M37 rear thread
FLANGE_T = 2.5                              # MEM
LEN_TOTAL, LEN_FRONT = 32.94, 20.32         # receptacle, EX, column names of the table were lost: check in the drawing
PLUG_D = 48.0                               # coupling nut, max, EX
OUT = 80.0                                  # plug with 90 degree backshell, from the wall outward, EST
KEEP_D, KEEP_L = 46.0, 65.0                 # space behind the inner wall face for contacts and wires, EST
BOSS_D, BOSS_H, SCREW_DEEP = 9.0, 4.0, 6.5  # four bosses inside, blind M3
EXIT = (-108.0, -255.0, 42.0)               # end of the backshell, turned 45 degrees down and to the rear, EST

# ------------------------------------------------------------------ conductors, ohm per metre
T_WIRE = 60.0
K = 1 + 0.00393 * (T_WIRE - 20)
R_8AWG = 2.06e-3 * K                        # 8.37 mm2 copper at 20 C, MEM
R_25MM = 0.743e-3 * K                       # 25 mm2 vehicle cable, largest value at 20 C, MEM
R_CONTACT = 26e-3 / 46                      # size 8 contact pair: 26 mV at 46 A, EX
FUSE_V = 65e-3                              # bolt-down fuse at rated current, EX
R_JOINTS = 0.5e-3                           # all lugs and crimps in the loop, EST
LOOM = 2.5                                  # m, pod to the split in the car


def drop(amps, fuse, m8, m25=0.0):
    """Volts lost from the battery posts to the pod contacts. Two 8 AWG wires and two contacts for each pole."""
    r = 2 * (m8 * R_8AWG / 2 + m25 * R_25MM) + 2 * R_CONTACT / 2 + R_JOINTS + FUSE_V / fuse
    return amps * r


CASES = [('Battery in the trunk', 4.5, 0.0), ('Battery in front, 8 AWG all the way', 8.0, 0.0), ('Battery in front, 25 mm2 after the split', 2.5, 5.5)]
LOADS = [('T4000, 9.5 V, all loads (CALC in RK-PWR)', 24.7, 40), ('T5000, 9.5 V, all loads (CALC in RK-PWR)', 29.5, 50), ('Limit of RK-PWR', 33.6, 50), ('40 A, fuse rating T4000', 40.0, 40), ('50 A, fuse rating T5000', 50.0, 50)]

# ------------------------------------------------------------------ lid and wall passages. Proposals for the CAD: x, y, z, axis, thread, cables
PASS = {
    'G1': dict(at=(141, 60, 101), axis=(0, 0, 1), size='M25x1.5', why='coax of C0, C1, C2, C3'),
    'G2': dict(at=(-75, 156, 101), axis=(0, 0, 1), size='M32x1.5', why='lidar cable, RK-NAV cable, coax of C4'),
    'G3': dict(at=(20, -150, 101), axis=(0, 0, 1), size='M16x1.5', why='coax of C5'),
    'G4': dict(at=(-162, 72, 78), axis=(1, 0, 0), size='M12x1.5', why='left fan'),
    'G5': dict(at=(-162, -72, 78), axis=(1, 0, 0), size='M12x1.5', why='right fan'),
    'G6': dict(at=(163, 45, 72), axis=(1, 0, 0), size='M12x1.5', why='radar R0'),
}
_s = math.sqrt(.5)
for _g, _q, _sx, _sy in (('G7', 'R1', 1, 1), ('G8', 'R2', 1, -1), ('G9', 'R3', -1, 1), ('G10', 'R4', -1, -1)):
    # through the side wall of the corner pocket, along the pocket: 24.7 mm behind the radar face, 51.5 mm from its middle
    PASS[_g] = dict(at=(round(_sx * (169.3 - 24.7 * _s - 51.5 * _s), 1), round(_sy * (159.3 - 24.7 * _s + 51.5 * _s), 1), 72),
                    axis=(-_sx * _s, _sy * _s, 0), size='M12x1.5', why=f'radar {_q}')


def g(n, d=0.0):
    p = PASS[n]
    return tuple(round(a + d * b, 1) for a, b in zip(p['at'], p['axis']))


REAR = (-80, -186, 70)      # wire end of the external connector
G1, G2, G3 = (g('G1', 14), g('G1', -14)), (g('G2', 16), g('G2', -14)), (g('G3', 14), g('G3', -14))
LID = [(-60, 0, 228), (-73, 0, 214), (-73, 0, 190), (-50, 30, 152), (-50, 100, 150), (-62, 140, 148), G2[0], G2[1]]      # lidar plug to the inside of the lid
R_TRUNK = [(-66, 120, 88)]

# id: from, to, wires, outside diameter, plug at the start, plug at the end, points
W = {
    'W1a': ('Connector L1, L2', 'RK-PWR J1 (battery +)', '2 x 8 AWG', 11, 'pin 10-497448-075, two', 'two ring lugs 8 AWG, M5', [REAR, (-86, -150, 66), (-104, -122, 62), (-104, -107.5, 60)]),
    'W1b': ('Connector L3, L4', 'RK-PWR J101 (battery -)', '2 x 8 AWG', 11, 'pin 10-497448-075, two', 'two ring lugs 8 AWG, M5', [REAR, (-96, -150, 64), (-121.5, -124, 62), (-121.5, -107.5, 60)]),
    'W2': ('Connector L5', 'RJ45 of the SFP+ module in RK-CAR J12', '4 pairs 26 AWG, S/FTP', 6, 'pin 21-032904-051', 'shielded RJ45 plug, Cat 6A', [REAR, (-66, -158, 74), (-46.5, -155, 74), (-46.5, -106, 73.5)]),
    'W3a': ('Connector S1 to S9', 'RK-PWR J11', '8 x 22 AWG, S1 and S2 as twisted pair with screen', 6, 'pins size 22D', '43025-0800 with 43030-0007', [REAR, (-80, -140, 62), (-78, -114, 58)]),
    'W3b': ('Connector S10, S11', 'RK-PWR J14', '2 x 22 AWG, twisted', 3, 'pins size 22D', '43025-0200 with 43030-0007', [REAR, (-72, -150, 64), (-46, -122, 60), (-44, -96, 57.5), (-61, -96, 57.5)]),
    'W4': ('Connector S12 to S16', 'RK-CAR J7 (console)', 'USB 2.0 cable, 28/24 AWG, screened', 4.5, 'pins size 22D', 'USB-C plug, moulded', [REAR, (-72, -156, 66), (-20, -140, 68), (20.8, -122, 70), (20.8, -84, 69.5)]),
    'W5': ('RK-PWR J2', 'RK-CAR J2', '6 x 16 AWG', 9, '39-01-2060, terminals for 16 AWG', '39-01-2060, terminals for 16 AWG', [(-60, 13.8, 59), (-47, 12, 57), (-47, -28, 56), (-38, -45, 56), (-38, -92, 57), (-20, -122, 62), (33.3, -122, 72), (33.3, -84, 74)]),
    'W6a': ('RK-PWR J3', 'RK-CAM4-A J1', '2 x 20 AWG, twisted', 4, '105307-1202', '105307-1202', [(-60, 33.2, 57.5), (-46, 34, 54), (46, 38, 54), (62, 60, 58), (62, 116, 72), (32, 121, 71)]),
    'W6b': ('RK-PWR J4', 'RK-CAM4-B J1', '2 x 20 AWG, twisted', 4, '105307-1202', '105307-1202', [(-60, 25.8, 57.5), (-50, 24, 55), (-50, -28, 54), (-41, -45, 54), (-41, -90, 55), (-15, -128, 62), (66, -124, 72), (66, -88, 71)]),
    'W7': ('RK-PWR J5', 'Lidar L0, power', '2 x 20 AWG in the lidar cable', 8, '105307-1202', 'plug of the lidar cable', [(-149.3, 33.3, 57.5), (-155, 36, 64), (-140, 60, 84), (-80, 130, 86)] + LID[::-1]),
    'W8': ('RK-NET J2', 'Lidar L0, data', '4 pairs, screened, in the lidar cable', 8, 'ix type A plug 90 degrees, 09 45 181 2580', 'plug of the lidar cable', [(-128, 98.5, 60.6), (-140, 100, 66), (-132, 112, 82), (-90, 140, 88)] + LID[::-1]),
    'W9p': ('RK-PWR J8', 'Radar branch point', '10 x 22 AWG, five twisted pairs', 8, '105308-1210', 'branch', [(-118, 43.7, 58), (-118, 56, 62), (-100, 80, 84)] + R_TRUNK),
    'W9c': ('RK-NET J6', 'Radar branch point', '5 pairs 24 AWG 120 ohm, screened', 9, '105308-1210', 'branch', [(-65, 104, 78)] + R_TRUNK),
    'W9.0': ('Radar branch point', 'Radar R0', '1 power pair, 1 CAN pair', 6.5, 'branch', '8 way radar plug, MX series', R_TRUNK + [(58, 122, 88), (110, 80, 80), (140, 45, 72), (168, 45, 72), (172, 22, 82)]),
    'W9.1': ('Radar branch point', 'Radar R1', '1 power pair, 1 CAN pair', 6.5, 'branch', '8 way radar plug, TE', R_TRUNK + [(58, 122, 88), (90, 170, 82), g('G7', 16), g('G7', -8), (151, 143, 82)]),
    'W9.2': ('Radar branch point', 'Radar R2', '1 power pair, 1 CAN pair', 6.5, 'branch', '8 way radar plug, TE', R_TRUNK + [(58, 122, 88), (110, 80, 80), (142, 0, 74), (136, -110, 76), g('G8', 16), g('G8', -8), (151, -143, 82)]),
    'W9.3': ('Radar branch point', 'Radar R3', '1 power pair, 1 CAN pair', 6.5, 'branch', '8 way radar plug, TE', R_TRUNK + [(-90, 160, 82), g('G9', 16), g('G9', -8), (-151, 143, 82)]),
    'W9.4': ('Radar branch point', 'Radar R4', '1 power pair, 1 CAN pair', 6.5, 'branch', '8 way radar plug, TE', R_TRUNK + [(-100, 80, 86), (-128, 20, 84), (-128, -70, 84), (-108, -140, 84), g('G10', 16), g('G10', -8), (-151, -143, 82)]),
    'W10a': ('RK-PWR J9', 'Left fan', '4 x 24 AWG, leads of the fan', 5, '105308-1204', 'wired to the fan', [(-149.3, 11.4, 58), (-155, 20, 64), (-152, 60, 78), g('G4', 10), g('G4', -8), (-172, 80, 70), (-181, 80, 66)]),
    'W10b': ('RK-PWR J10', 'Right fan', '4 x 24 AWG, leads of the fan', 5, '105308-1204', 'wired to the fan', [(-149.3, 4.3, 58), (-155, -5, 64), (-152, -60, 78), g('G5', 10), g('G5', -8), (-172, -80, 70), (-181, -80, 66)]),
    'W11': ('RK-NET J7', 'RK-NAV J1', '5 pairs 24 AWG, screened', 7, '105308-1210', '105308-1210', [(-65, 95, 78), (-72, 125, 88), G2[1], G2[0], (-62, 140, 148), (-46, 100, 150), (-34, 20, 152), (-18, -11, 172)]),
    'W12a': ('RK-NET J8', 'RK-CAM4-A J7', '1 pair 28 AWG, screened', 3, 'SHR-04V-S', 'SHR-04V-S', [(-71, 69, 63), (-78, 80, 72), (-78, 114, 82), (-40, 118, 86), (8, 116, 84), (13.6, 101, 76), (13.6, 101, 69)]),
    'W12b': ('RK-NET J9', 'RK-CAM4-B J7', '1 pair 28 AWG, screened', 3, 'SHR-04V-S', 'SHR-04V-S', [(-61.6, 50, 63), (-62, 30, 78), (-62, -40, 86), (-58, -128, 86), (44, -126, 86), (47, -92, 84), (47, -69, 70)]),
    'W13': ('RK-PWR J12', 'RK-NET J12', '3 x 28 AWG', 3, 'SHR-04V-S', 'SHR-04V-S', [(-60, -85.5, 55.5), (-52, -80, 55), (-52, 0, 54), (-53, 40, 58), (-66, 44, 64), (-69.6, 50, 63)]),
    'W15.0': ('RK-CAM4-A J2', 'Camera C0', 'coax 50 ohm', 3.3, 'FAKRA jack code Z', 'FAKRA jack code Z', [(54, 167.2, 73), (100, 130, 84), G1[1], G1[0], (142, 88, 121), (155, 96, 120)]),
    'W15.1': ('RK-CAM4-A J3', 'Camera C1', 'coax 50 ohm', 3.3, 'FAKRA jack code Z', 'FAKRA jack code Z', [(54, 155.7, 73), (100, 120, 84), G1[1], G1[0], (142, -80, 121), (155, -96, 120)]),
    'W15.2': ('RK-CAM4-A J4', 'Camera C2', 'coax 50 ohm', 3.3, 'FAKRA jack code Z', 'FAKRA jack code Z', [(54, 144.2, 73), (100, 110, 84), G1[1], G1[0], (140, 136, 121), (110, 139, 121), (98, 146, 120)]),
    'W15.3': ('RK-CAM4-A J5', 'Camera C3', 'coax 50 ohm', 3.3, 'FAKRA jack code Z', 'FAKRA jack code Z', [(54, 132.7, 73), (100, 100, 84), G1[1], G1[0], (138, -115, 121), (100, -133, 121), (98, -146, 120)]),
    'W15.4': ('RK-CAM4-B J2', 'Camera C4', 'coax 50 ohm', 3.3, 'FAKRA jack code Z', 'FAKRA jack code Z', [(112.2, -110, 73), (108, -132, 84), (-45, -134, 88), (-64, -60, 88), (-64, 30, 88), (-78, 120, 88), G2[1], G2[0], (-130, 142, 122), (-146, 112, 121), (-155, 100, 120)]),
    'W15.5': ('RK-CAM4-B J3', 'Camera C5', 'coax 50 ohm', 3.3, 'FAKRA jack code Z', 'FAKRA jack code Z', [(100.7, -110, 73), (94, -134, 82), G3[1], G3[0], (-125, -140, 122), (-146, -112, 121), (-155, -100, 120)]),
    'W16a': ('RK-NAV J2 (main)', 'Antenna A0, rear', 'antenna cable, 50 ohm', 3, 'SMA plug', 'fixed to the antenna', [(27.3, -14.9, 167), (10, -22, 158), (-50, -22, 158), (-71, -10, 163)]),
    'W16b': ('RK-NAV J3 (heading)', 'Antenna A1, front', 'antenna cable, 50 ohm', 3, 'SMA plug', 'fixed to the antenna', [(27.3, -3.1, 167), (45, 0, 158), (71, 0, 163)]),
    'W17': ('RK-CAR J15', 'Inside fan, 60 x 60 x 20 mm', '4 x 26 AWG, leads of the fan', 4, '51021-0400 with 50058 terminals', 'wired to the fan', [(-57, -8, 69), (-63, -20, 80), (-63, -70, 88), (-50, -130, 90), (46, -130, 90), (60, -60, 90), (76, 0, 82), (90, 15, 72)]),
}


def length(p):
    return sum(math.dist(a, b) for a, b in zip(p, p[1:]))


def cut(n):
    """Cut length: 5 % for the curves, 40 mm to work with, rounded up to 10 mm. W2 needs room for a loop."""
    v = math.ceil((length(W[n][6]) * 1.05 + 40) / 10) * 10
    return max(v, 300) if n == 'W2' else v


# ------------------------------------------------------------------ cable outside the pod
ROUTE = [EXIT, (-160, -242, 8), (-265, -204, 2), (-320, -180, 12), (-420, -178, 12), (-460, -178, 10), (-540, -190, -74), (-1150, -480, -72), (-1210, -520, -80), (-1290, -520, -260), (-1190, -540, -330)]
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
    z = [p for a, b in zip(ROUTE[:5], ROUTE[1:6]) for p in [tuple(a[i] + (b[i] - a[i]) * k / 40 for i in range(3)) for k in range(41)]]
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
    s.text(cx + 12, cy - 12, f'Ø {HOLE:.1f} +0.2', 14, b=True)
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
    s.text(30, 58, 'Lengths in m. Not to scale. The two battery branches are alternatives.', 12, c='#555')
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
    ends = [(100, '#c53030', 'Battery + and -, trunk battery', '8 AWG, 2 wires for each pole, 2.0. Fuse 40 A (T4000) or 50 A (T5000) within 0.2 of the battery. Ring lugs M8 or M6'),
            (170, '#c53030', 'or battery in front', '25 mm2, one wire for each pole, 5.5. Crimped splice at the split. Same fuse at the battery'),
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
    s.text(40, 470, 'Inside the bundle', 13, b=True)
    for i, (n, q, dd) in enumerate(WIRES):
        s.text(40, 492 + 18 * i, f'{n}, outside diameter {dd} mm', 12)
    s.text(40, 592, f'Round {d0:.0f} mm, with braid and jacket {d1:.0f} mm.', 12), s.text(40, 610, f'Side by side {flat:.0f} mm wide, 6 mm high.', 12)
    s.text(40, 640, 'Bend radius: 90 mm fixed, 180 mm when moved.', 12)
    s.save('cable.svg')


def draw_position(sec):
    s, k = Svg(1100, 830, 'Position of the connector'), 1.42
    X = lambda x, y: (560 - y * k, 395 - x * k)                                      # seen from the top, front is up, left of the car is left
    s.text(30, 36, 'Why the connector moves: section of the pod at z 70, seen from the top', 17, b=True)
    s.text(30, 58, 'Front of the car is up. Section from the CAD, purple: radars, green: boards.', 12, c='#555')
    for n, c, f in (('pod_body', '#444', '#d9dde2'),):
        if sec.get(n):
            s.e.append('<path d="' + ''.join('M' + 'L'.join('{:.1f} {:.1f}'.format(*X(*p)) for p in q) + 'Z' for q in sec[n]) + f'" fill="{f}" stroke="{c}" stroke-width="1.1" fill-rule="evenodd"/>')
    for n, q in sec.items():
        if n != 'pod_body':
            for p in q[:1]:
                s.poly([X(*v) for v in p], '#805ad5' if 'radar' in n else '#718096', 1, '#e9d8fd' if 'radar' in n else '#e2e8f0', True)
    for n, a, b, c, d in (('RK-PWR', -150, -60, -115, 45), ('RK-NET', -125, 25, 47, 111), ('RK-CAR', -56.8, 43.3, -83, 97.1), ('RK-CAM4-A', -32.8, 27.3, 105.9, 181), ('RK-CAM4-B', 50.9, 126, -83, -22.9)):
        s.poly([X(a, c), X(b, c), X(b, d), X(a, d)], '#2f855a', 1, '#c6f6d5', True, '5 3', .35)
        t = X((a + b) / 2, (c + d) / 2)
        s.text(t[0], t[1], n, 11, 'middle', '#276749')
    x, y = CONN['x'], CONN['y']
    s.poly([X(x - 23, y), X(x + 23, y), X(x + 23, y - 3), X(x - 23, y - 3)], '#2b6cb0', 1.5, '#90cdf4', True)
    s.poly([X(x - 24, y - 5), X(x + 24, y - 5), X(x + 24, y - 40), X(x - 24, y - 40)], '#2b6cb0', 1.5, '#bee3f8', True, op=.8)
    s.poly([X(x - 25, -196), X(x + 25, -196), X(x + 25, -196 + KEEP_L), X(x - 25, -196 + KEEP_L)], '#2f855a', 1.4, close=True, dash='6 4')
    s.poly([X(x, y - 40), X(x - 4, y - 53)] + [X(a, b) for a, b, _ in ROUTE[:6]], '#2b6cb0', 5)
    t = X(-60, -262); s.text(t[0], t[1] - 32, 'new position', 13, c='#2b6cb0', b=True), s.text(t[0], t[1] - 16, 'x -80, z 70', 12, c='#2b6cb0')
    a = X(-210, -100); s.circ(a, 15 * k, '#c53030', 2, dash='5 3')
    s.line((a[0] - 60, a[1] + 60), (a[0] - 12, a[1] + 16), '#c53030', 1.3), s.text(a[0] - 64, a[1] + 76, 'position in the spec: 9 mm', 12, 'end', '#c53030', True), s.text(a[0] - 64, a[1] + 92, 'between radar pocket and fan bay', 12, 'end', '#c53030')
    s.save('position.svg')


# ------------------------------------------------------------------ CAD
def cad():
    sys.path.insert(0, str(HERE.parent / 'pod'))
    import cadquery as cq
    import pod
    from util import bx, cyl
    ps = {p.name: p.shape for p in pod.build(False) if p.name not in ('connector', 'cable_plug', 'cable')}
    r = dict(pod_py='connector, plug and cable of pod.py left out', wires={}, space={}, passages={})

    def near(s, skip=(), lim=60, n=3):
        bb, o = s.BoundingBox(), []
        for q, p in ps.items():
            b = p.BoundingBox()
            if q in skip or any(getattr(b, c + 'min') > getattr(bb, c + 'max') + lim or getattr(b, c + 'max') < getattr(bb, c + 'min') - lim for c in 'xyz'):
                continue
            o.append((round(s.distance(p), 1), q))
        return sorted(o)[:n]
    x, y, z = CONN['x'], CONN['y'], CONN['z']
    r['space']['free space behind the wall'] = near(cyl((x, -195.9, z), (0, 1, 0), KEEP_D / 2, KEEP_L).val(), ('wordmark_right',))
    r['space']['bosses'] = near(cq.Compound.makeCompound([cyl((x + a * PITCH / 2, -195.9, z + b * PITCH / 2), (0, 1, 0), BOSS_D / 2, BOSS_H - .1).val() for a in (1, -1) for b in (1, -1)]))
    r['space']['flange on the wall'] = near(bx(x - 23, x + 23, y - 3.2, y - .7, z - 23, z + 23).val())
    r['space']['plug'] = near(cyl((x, y - 3.5, z), (0, -1, 0), PLUG_D / 2, OUT).val())
    for n, b in {'RK-PWR J8, plug towards RK-NET': (-125, -111, 43.8, 54, 54.3, 61), 'RK-PWR J5, plug and wire bend 18 mm': (-167.3, -149.4, 30, 37, 54.3, 61), 'RK-PWR J9, plug and wire bend 18 mm': (-167.3, -149.4, 8, 15, 54.3, 61), 'RK-PWR J2, plug below RK-CAR': (-59.9, -40, 7, 21, 54.3, 65)}.items():
        q = bx(*b).val()
        r['space'][n] = near(q, ('rk_pwr', 'rk_pwr_parts_black', 'rk_pwr_parts_grey'), 8) + [('overlap in mm3', {k: round(q.intersect(ps[k]).Volume()) for k in ('rk_net', 'rk_net_parts_black', 'pod_body', 'rk_car', 'rk_car_parts_black')})]
    for n, p in PASS.items():
        d = float(re.match(r'M(\d+)', p['size'])[1])
        a = [near(cyl(g(n, sg * (6 if n in ('G1', 'G2', 'G3') else 3)), tuple(sg * c for c in p['axis']), d * .7, l).val(), ()) for sg, l in ((1, 18), (-1, 8))]
        r['passages'][n] = dict(along_axis=a[0], against_axis=a[1])
    for n, w in W.items():
        p, od = w[6], w[3]
        e = cq.Wire.makePolygon([cq.Vector(*q) for q in p])
        # the plugs lie on their boards: leave out the first and the last part of the way
        lines = [(a, b) for a, b in zip(p, p[1:])]
        inner = lines[1:-1] if len(lines) > 2 else lines[:1]
        e = cq.Wire.makePolygon([cq.Vector(*q) for q in [inner[0][0]] + [b for _, b in inner]])
        q = near(e, ('pod_lid', 'pod_body', 'nav_sma_plugs') if n in ('W7', 'W8', 'W11', 'W10a', 'W10b', 'W16a', 'W16b') or n[:3] in ('W9.', 'W15') else (), 40, 2)
        r['wires'][n] = [(round(d - od / 2, 1), k) for d, k in q]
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
    t['drop'] = table(['Load', 'Current (A)', 'Fuse (A)'] + [f'{n}: drop (V)' for n, _, _ in CASES] + ['Battery voltage needed for 9.5 V at the pod (V)'],
                      [[n, a, fu] + [f'{drop(a, fu, m, h):.2f}' for _, m, h in CASES] + [' / '.join(f'{9.5 + drop(a, fu, m, h):.1f}' for _, m, h in CASES)] for n, a, fu in LOADS])
    cl = c.get('wires', {})
    t['wires'] = table(['ID', 'From', 'To', 'Wires', 'Plug at the start', 'Plug at the end', 'Way in the CAD (mm)', 'Cut length (mm)', 'Smallest gap (mm)'],
                       [[n, w[0], w[1], w[2], w[4], w[5], f'{length(w[6]):.0f}', cut(n), (f'{cl[n][0][0]} to {cl[n][0][1]}' if cl.get(n) else 'not measured')] for n, w in W.items()])
    t['pass'] = table(['Hole', 'Middle x, y, z', 'Axis', 'Thread', 'For'], [[n, ', '.join(f'{v:g}' for v in p['at']), 'vertical' if p['axis'][2] else 'along x' if abs(p['axis'][0]) == 1 else '45 degrees, along the pocket', p['size'], p['why']] for n, p in PASS.items()])
    v = view()
    t['view'] = table(['Angle', 'Degrees'], v.items())
    d0, d1, flat = bundle()
    res = dict(connector=CONN, hole=HOLE, route_m=round(length(ROUTE) / 1000, 2), bundle_mm=[round(d0, 1), round(d1, 1), round(flat, 1)], drop_v={n: {f'{a} A': round(drop(a, fu, m, h), 3) for _, a, fu in LOADS} for n, m, h in CASES},
               lengths_mm={n: [round(length(w[6])), cut(n)] for n, w in W.items()}, view=v)
    (HERE / 'cable.json').write_text(json.dumps(res, indent=1) + '\n')
    r = HERE / 'README.md'
    if r.exists():
        s = r.read_text()
        for n, x in t.items():
            s = re.sub(rf'(<!-- begin {n} -->\n).*?(<!-- end {n} -->)', lambda m: m[1] + x + '\n' + m[2], s, flags=re.S)
        r.write_text(s)
    print(json.dumps({k: res[k] for k in ('route_m', 'bundle_mm', 'drop_v', 'view')}, indent=1))
    for n, w in W.items():
        print(n, round(length(w[6])), cut(n), cl.get(n))


if __name__ == '__main__':
    main()
