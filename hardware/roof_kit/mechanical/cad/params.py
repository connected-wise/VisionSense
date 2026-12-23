"""Dimensions for the RK1 mechanical build.

Everything that spec.yaml defines is read from there. Values that only the mechanical design owns are set here.
Kit frame: x forward, y left, z up, origin on the crossbar top plane. Units: mm, kg, degrees.
"""
import math
import os
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
MECH = HERE.parent
ROOT = MECH.parent
WORK = Path(os.environ.get('RK1_WORK', '/tmp/rk1_mech_work'))   # cache and previews, never in the repo
KIGEN = Path(os.environ.get('RK1_BOARD_STEP', '/nonexistent'))  # folder with <board>/<board>.step

SPEC = yaml.safe_load((ROOT / 'spec' / 'spec.yaml').read_text())

# --------------------------------------------------------------------------- deviations from spec.yaml
# Each entry is explained in DESIGN.md, section "Changes against spec.yaml".
ANT_Y = 470.0          # spec 500: a full 120 mm ground plane only fits inside the skin at 470
BOX_OUTER = (324.0, 320.0, 82.0)   # spec 300 x 320 x 82: 24 mm added in front of RK-CAM4-B for mated FAKRA plugs
BOX_X_REAR = -170.0    # rear outer wall stays where the spec puts it (centre -20, length 300)

# --------------------------------------------------------------------------- crossbars
SPREAD_MIN = SPEC['crossbars']['spread_min']
SPREAD_MAX = SPEC['crossbars']['spread_max']
SPREAD = SPEC['crossbars']['spread_nominal']
BAR_W, BAR_H, BAR_L = 80.0, 30.0, 1270.0     # WingBar Evo class, 127 cm
BAR_SLOT_W = 20.0

# --------------------------------------------------------------------------- frame
TUBE, TWALL = 40.0, 3.0
LONG_Y = float(SPEC['enclosure']['frame']['longeron_y'])
LONG_L = float(SPEC['enclosure']['frame']['longeron_length'])
LONG_Z0 = 12.0                      # underside of the longerons, foot plate below
LONG_Z1 = LONG_Z0 + TUBE
FOOT_PITCH = 28.0                   # hole pitch of the foot bolts in the longeron
FOOT_SLOT = 64.0                    # slot length in the foot cheek
CM_FRONT_X = 188.0                  # cross member centres
CM_REAR_X = -204.0
BEAM_X = 447.0                      # nose and tail beam centre

# --------------------------------------------------------------------------- compute box
WALL = float(SPEC['enclosure']['compute_box']['wall'])
BOX_Z0 = float(SPEC['enclosure']['compute_box']['position_z_bottom'])
BOX_Z1 = BOX_Z0 + BOX_OUTER[2]      # lid top face, fins start here
LID_T = 6.0
FLANGE_W = 10.0                     # flange outside the wall
FLANGE_T = 8.0
BOX_X0 = BOX_X_REAR
BOX_X1 = BOX_X0 + BOX_OUTER[0]
BOX_Y = BOX_OUTER[1] / 2
FLOOR_Z = BOX_Z0 + WALL
LID_Z0 = BOX_Z1 - LID_T
CORD, SQUEEZE = 3.0, 0.25
GROOVE_D = CORD * (1 - SQUEEZE)
GROOVE_W = 3.9

# carrier drawing coordinates (x right, y down, seen from above) to kit frame: front of the car is up on the page
CARRIER_X0 = 91.0                   # kit x = CARRIER_X0 - yc
CARRIER_Y0 = 127.0                  # kit y = CARRIER_Y0 - xc


def c2k(xc, yc):
    return CARRIER_X0 - yc, CARRIER_Y0 - xc


# board levels
PCB_T = 1.6
TTP_GAP = 0.6                       # gel bond line between module transfer plate and pedestal
PEDESTAL_H = 8.65
MOD_STANDOFF = 4.0                  # carrier top to module body, 203456 8 mm stack
MOD_H = float(SPEC['compute']['module_size'][2])
TTP_Z = LID_Z0 - PEDESTAL_H - TTP_GAP
MOD_Z0 = TTP_Z - MOD_H
CAR_TOP = MOD_Z0 - MOD_STANDOFF
CAR_BOT = CAR_TOP - PCB_T
NET_TOP = CAR_BOT - 10.0
NET_BOT = NET_TOP - PCB_T
CAM_TOP, CAM_BOT = CAR_TOP, CAR_BOT
PWR_BOT = FLOOR_Z + 6.0
PWR_TOP = PWR_BOT + PCB_T
LAYOUT = SPEC['board_layout_in_carrier_coords']
MODULE_C = (116.43, 103.71)         # centre of the 79 x 92 mm module hole pattern on the Antmicro carrier 1.1.3
# Hole centres in carrier coordinates. RK-CAR: 8 mm spacers H1..H4, H11..H13 of the Antmicro board 1.1.3.
HOLES = {
    'RK-CAR': [(216.93, 63.71), (222.43, 143.71), (152.43, 63.71), (152.43, 143.71), (80.43, 63.71)],
    # RK-CAM4 from the Antmicro deserializer: hole offsets from the board corner
    'CAM4': [(68.92, 53.96), (68.92, 6.96), (5.05, 5.05), (7.92, 53.96)],
}
HOLES['RK-CAM4-A'] = [(LAYOUT['RK-CAM4-A']['x'][0] + a, LAYOUT['RK-CAM4-A']['y'][0] + b) for a, b in HOLES['CAM4']]
HOLES['RK-CAM4-B'] = [(LAYOUT['RK-CAM4-B']['x'][0] + a, LAYOUT['RK-CAM4-B']['y'][0] + b) for a, b in HOLES['CAM4']]
_n = LAYOUT['RK-NET']
HOLES['RK-NET'] = [(x, y) for x in (_n['x'][0] + 4, _n['x'][1] - 4) for y in (_n['y'][1] - 4, _n['y'][0] + 78)]
_p = LAYOUT['RK-PWR']
HOLES['RK-PWR'] = [(x, y) for x in (_p['x'][0] + 5, (_p['x'][0] + _p['x'][1]) / 2, _p['x'][1] - 5)
                   for y in (_p['y'][0] + 5, _p['y'][1] - 5)]

# --------------------------------------------------------------------------- thermal
HS = SPEC['thermal']['heatsink']
FIN_L, FIN_W = HS['base'][0], HS['base'][1]
FIN_H, FIN_T, FIN_P = HS['fin_height'], HS['fin_thickness'], HS['fin_pitch']
HS_CX = c2k(*MODULE_C)[0]
FIN_X0, FIN_X1 = HS_CX - FIN_L / 2, HS_CX + FIN_L / 2
FIN_Z1 = BOX_Z1 + FIN_H
FAN, FAN_T = 80.0, 25.0
FAN_X = 246.0                       # centre plane of the fans
FAN_Z = 97.0
FAN_Y = 41.5
DUCT_W = FIN_W + 6                  # inside width
DUCT_T = 1.5

# --------------------------------------------------------------------------- mast
MAST_Z1 = float(SPEC['enclosure']['mast']['height_z'][1])
ADAPT_T = 8.0                       # lidar adapter plate on top of the turned mast
BRIDGE_Z0, BRIDGE_T = 140.0, 10.0   # bridge plate over the duct
MAST_Z0 = BRIDGE_Z0 + BRIDGE_T
MAST_BASE_D = float(SPEC['enclosure']['mast']['base_diameter'])
MAST_TOP_D = float(SPEC['enclosure']['mast']['top_diameter'])
MAST_BORE = 89.0
NAV_IMU = (30.0, 33.0)               # IMU centre on RK-NAV, board coordinates; the board is placed so that the IMU is on the mast axis
NAV_HOLES = [(5, 5), (55, 5), (5, 55), (55, 55)]
HATCH = dict(x1=58.0, y=29.0, z0=240.0, z1=287.0)   # flat front face of the mast with the RK-NAV service cover
IMU_Z = SPEC['sensors']['imu']['pos'][2]
NAV_TOP = IMU_Z - 1.5               # IMU package 3 mm high, sensing centre at half height
POST_X, POST_Y = 78.0, 181.0        # posts from the body ears to the bridge

# --------------------------------------------------------------------------- skin
SKIN_T = float(SPEC['enclosure']['skin']['thickness'])
SKIN_Z0 = float(SPEC['envelope']['skin_bottom_z'])
SK = dict(a=531.5, b=553.5, n=7.75, draft=2.0, zref=84.0, collar_r=57.5, collar_z=236.0,
          band_nose=110.0, band_mid=113.5, sh_nose=124.0, sh_mid=137.5, sh_tail=126.0, deck=153.5)

MAT = {  # density kg/m3
    '6061': 2700, '6063': 2700, '5052': 2680, 'steel': 7900, 'stainless': 7900, 'asa': 1070, 'pa12': 1010, 'pa12gb': 1300,
    'glass': 2500, 'silicone': 1150, 'epdm': 1200, 'fr4': 1900, 'none': 0,
}


def rot(rpy):
    """Rotation matrix for spec angles: roll, elevation (positive up), yaw."""
    r, e, y = [math.radians(v) for v in rpy]
    p = -e                                    # REP-103 pitch is positive nose down
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def sensors():
    """All field of view sensors with id, kind, pos and rpy. Antenna override applied."""
    out = []
    for u in SPEC['sensors']['lidar']['units']:
        out.append(dict(u, kind='lidar'))
    for u in SPEC['sensors']['radar']['units']:
        out.append(dict(u, kind='radar'))
    for u in SPEC['sensors']['camera']['units']:
        out.append(dict(u, kind='camera'))
    return out


def antennas():
    return [dict(u, pos=[u['pos'][0], math.copysign(ANT_Y, u['pos'][1]), u['pos'][2]]) for u in SPEC['sensors']['gnss_antennas']]


SENS = {s['id']: s for s in sensors()}


def nav2k(xb, yb):
    """RK-NAV board coordinates to kit frame. The SMA edge of the board points forward."""
    return NAV_IMU[1] - yb, NAV_IMU[0] - xb
