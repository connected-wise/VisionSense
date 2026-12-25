"""Dimensions of the pod for the CAD. Everything that spec/spec.yaml defines is read from there, this file only gives it short names.

Kit frame: x forward, y left, z up, origin on the crossbar top plane below the lidar axis. Units: mm, kg, degrees.
Needs no CAD library, so that other scripts can import it for the numbers alone.
"""
import math
import os
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
MECH = HERE.parent
ROOT = MECH.parent
KIGEN = Path(os.environ.get('RK1_BOARD_STEP', '/nonexistent'))  # folder with <board>/<board>.step

SPEC = yaml.safe_load((ROOT / 'spec' / 'spec.yaml').read_text(encoding='utf-8'))
POD, MOUNT = SPEC['pod'], SPEC['mounting']
SPREAD = SPEC['crossbars']['spread_nominal']


# --------------------------------------------------------------------------- sensors
def rot(rpy):
    """Rotation matrix for spec angles: roll, elevation (positive up), yaw."""
    r, e, y = [math.radians(v) for v in rpy]
    p = -e                                    # REP-103 pitch is positive nose down
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def sensors():
    """All sensors with a field of view, with id, kind, pos and rpy."""
    s = SPEC['sensors']
    return [dict(u, kind=k) for k in ('lidar', 'radar', 'camera') for u in s[k]['units']]


def antennas():
    return SPEC['sensors']['gnss_antennas']


SENS = {s['id']: s for s in sensors() + antennas()}
# Values that the CAD has already and spec.yaml not yet: (name in the spec, value there, new value, reason). Remove an entry when the spec has the new value.
PENDING = []


def pending(name, holder, key, value, why):
    if holder[key] != value:
        PENDING.append((name, holder[key], value, why))
        holder[key] = value


for _k, _y in (('C4', 97.5), ('C5', -97.5)):               # SENS holds copies, the spec itself stays as it is
    pending(f'sensors.camera.{_k}.pos', SENS[_k], 'pos', [-205, _y, 120], 'a wall fits between the camera, the corner radar and the fan bay')

# --------------------------------------------------------------------------- boards
LAYOUT = {k: dict(v) for k, v in SPEC['board_layout_in_carrier_coords'].items()}
pending('board_layout_in_carrier_coords.RK-PWR.x', LAYOUT['RK-PWR'], 'x', [120, 280], '8 mm to the right of the car, room for the plug on J8 beside RK-NET')
CARRIER_X0, CARRIER_Y0 = (float(SPEC['carrier_to_kit'][k]) for k in ('x0', 'y0'))


def c2k(xc, yc):
    """Carrier drawing coordinates (x right, y down, seen from the top) to the kit frame. The front of the car is up on the page."""
    return CARRIER_X0 - yc, CARRIER_Y0 - xc


PCB_T = float(SPEC['boards']['RK-CAM4']['thickness'])            # all boards but RK-CAR
CAR_T = float(SPEC['boards']['RK-CAR']['thickness'])
MOD_STANDOFF = 4.0                  # carrier top to module body, 203456 8 mm stack
MOD_H = float(SPEC['compute']['module_size'][2])
CAR_TOP, NET_TOP, CAM_TOP, PWR_TOP = (float(LAYOUT[k]['top_z']) for k in ('RK-CAR', 'RK-NET', 'RK-CAM4-A', 'RK-PWR'))
CAR_BOT = CAR_TOP - CAR_T
MOD_Z0 = CAR_TOP + MOD_STANDOFF
TTP_Z = MOD_Z0 + MOD_H               # top of the module plate
FMC_STACK = 10.0                    # mating height of ASP-184329-01 and ASP-208571-01
MODULE_C = (116.43, 103.71)         # centre of the 79 x 92 mm module hole pattern on the Antmicro carrier 1.1.3
HOLES = {
    'RK-CAR': [(216.93, 63.71), (222.43, 143.71), (152.43, 63.71), (152.43, 143.71), (80.43, 63.71)],      # five of the 8 mm spacers, carrier coordinates
    'CAM4': [(68.92, 53.96), (68.92, 6.96), (5.05, 5.05), (7.92, 53.96)],                                  # from the corner of the board
}
CAM_HOLE_D = 3.7                    # for M3 screws
CAM_EDGE = 0.1                      # the model of RK-CAM4 includes the width of the outline line and is this much larger than the board
CAM_W, CAM_H = (v + CAM_EDGE for v in SPEC['boards']['RK-CAM4']['size'])

# RK-NAV
NAV_IMU = tuple(float(v) for v in SPEC['boards']['RK-NAV']['imu_at'])      # IMU centre in board coordinates. It lies at the IMU position of the spec, on the lidar axis
NAV_TOP = float(SPEC['boards']['RK-NAV']['top_z'])
NAV_HOLES = [(5, 5), (55, 5), (5, 55), (55, 55)]
_IMU = SPEC['sensors']['imu']['pos']


def rects():
    """Outlines of the board models in the kit frame, x0, x1, y0, y1."""
    out = {}
    for n, l in LAYOUT.items():
        e = CAM_EDGE if n.startswith('RK-CAM4') else 0.0
        x1, y1 = c2k(l['x'][0], l['y'][0])
        x0, y0 = c2k(l['x'][1] + e, l['y'][1] + e)
        out[n] = (x0, x1, y0, y1)
    return out


def nav2k(xb, yb):
    """RK-NAV board coordinates to the kit frame. The edge of the board with J2 and J3 points forward."""
    return _IMU[0] + NAV_IMU[1] - yb, _IMU[1] + NAV_IMU[0] - xb


MAT = {  # density kg/m3
    '6061': 2700, '6063': 2700, '5052': 2680, 'steel': 7900, 'stainless': 7900, 'asa': 1070, 'pa12': 1010, 'pa12gb': 1300,
    'glass': 2500, 'silicone': 1150, 'epdm': 1200, 'fr4': 1900, 'none': 0,
}


def check():
    """Relations between values of the spec that must hold. Raises on the first one that does not."""
    e, lid = SPEC['envelope'], POD['lid_z']
    h = SPEC['sensors']['lidar']['units'][0]
    rail, body = MOUNT['rails'], POD['body_z']
    size = {n: SPEC['boards'][n[:7] if n.startswith('RK-CAM4') else n]['size'] for n in LAYOUT}
    for name, a, b in (
            ('RK-NET hangs one FMC stack below RK-CAR', NET_TOP, CAR_BOT - FMC_STACK),
            ('camera boards are level with RK-CAR', CAM_TOP, CAR_TOP), ('both camera boards are level', LAYOUT['RK-CAM4-B']['top_z'], CAM_TOP),
            ('pads fill the space between rail and body', body[0], rail['underside_z'] + rail['section'][1] + MOUNT['pads']['thickness']),
            ('top of the lidar', e['height_above_crossbar'], h['pos'][2] - h['body']['centre_above_base'] + h['body']['height']),
            ('base of the lidar stands on its plate', POD['lidar_support']['plate_top_z'], h['pos'][2] - h['body']['centre_above_base']),
            ('lid thickness', lid[1] - lid[0], SPEC['thermal']['heatsink']['base'][2]),
            ('fins end below the cover sheet', POD['cover_z'][0] - 1, lid[1] + SPEC['thermal']['heatsink']['fin_height']),
            *((f'{n} outline', sorted(size[n]), sorted((l['x'][1] - l['x'][0], l['y'][1] - l['y'][0]))) for n, l in LAYOUT.items())):
        if not np.allclose(a, b, atol=.011):
            raise ValueError(f'spec.yaml: {name}: {a} against {b}')
    for k, v in e['limits'].items():
        if e[k] > v:
            raise ValueError(f'spec.yaml: envelope {k} {e[k]} is above its limit {v}')


check()
