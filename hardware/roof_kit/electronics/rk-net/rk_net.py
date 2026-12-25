"""RK-NET: sensor network, CAN FD and time distribution mezzanine under the compute carrier.

Coordinates: x right, y down, mm, seen from the top side, which faces the carrier underside. Carrier coordinate = RK-NET
coordinate + (46, 72). The carrier covers y < 81.8, so tall parts and cable connectors sit at y > 82.
Pin tables come from the KiCad 10 and Antmicro libraries. J18 pins come from the Antmicro carrier board (j18_carrier.json,
j1_signals.py). Datasheet numbers were read in search excerpts, not in opened files; DESIGN.md lists what to check again.
"""
import json
import math
import os

from j1_signals import SIGNALS
from kigen import Board, libs, make_footprint, make_symbol, stackups
from kigen.build import SCR
from kigen.fpgeom import xform
from kigen.pairs import _offset

HERE = os.path.dirname(os.path.abspath(__file__))
RC, CC = 'Resistor_SMD:R_', 'Capacitor_SMD:C_'

# ---------------------------------------------------------------- component values, calculated
VFB = 0.8                                          # TPS62130 feedback voltage


def vout(rt, rb):
    return VFB * (1 + rt / rb)


V33, V50, V12 = vout(316, 100), vout(523, 100), vout(49.9, 100)
TSS = 3.3e-9 * 1.25 / 2.5e-6                       # soft start, 3.3 nF, 2.5 uA charge to 1.25 V
REN = 1 / (1 / 75 + 1 / 400)                        # kohm, 75k in parallel with the 400k pull-down that TPS62130 has on EN while it is off
VON = 0.9 * (470 + REN) / REN                      # 12 V level that guarantees start, V
VRST = 0.405 * (17.4 + 10) / 10                    # TPS3808G01 trip point on the 1.2 V rail
TRST = 10 / 175 + 0.0005                           # TPS3808 delay in s with 10 nF
VBIAS = 3.3 * 120 / (120 + 2 * 680)                # RS-422 idle bias across 120 ohm
XTAL_CL = 27 / 2 + 4.5                             # pF seen by a crystal with 2 x 27 pF and about 4.5 pF of pins and tracks
assert 7 < VON < 8.5 and 12.6 * 75 / 545 < 6 and 3.2 < V33 < 3.4 and 4.9 < V50 < 5.1 and 1.18 < V12 < 1.22 and 1.08 < VRST < 1.14 and TRST > 0.010 and VBIAS > 0.2 and 17 < XTAL_CL < 19

# pair geometry, impedance.py: MDI 100 ohm, PCIe 85 ohm, neck between connector pads
MDI, PCI, NECK = (0.12, 0.17), (0.17, 0.15), (0.10, 0.13)

J1_AT = (31.680532, 31.71)
U1 = (49.0, 48.0)                                  # I210, rot 270
U2 = (43.0, 84.0)                                  # KSZ9567S, rot 270
T5 = (55.0, 65.8)                                  # magnetics between U1 and switch port 1, chip side pads towards U1
T = {2: (9.7, 107.5), 3: (23.0, 125.5), 4: (41.0, 125.5), 5: (54.3, 107.5)}     # magnetics by switch port
JX = {2: 12.5, 3: 25.5, 4: 38.5, 5: 51.5}          # ix Industrial connectors by switch port
JY = 150 - 3.7                                     # the footprint marks the board edge 3.7 mm in front of its origin
PORT = {1: [(1, 2), (4, 5), (6, 7), (8, 9)], 2: [(12, 13), (15, 16), (17, 18), (20, 21)], 3: [(24, 25), (26, 27), (28, 29), (31, 32)],
        4: [(34, 35), (37, 38), (39, 40), (42, 43)], 5: [(112, 113), (115, 116), (117, 118), (120, 121)]}
MAGPIN = {'A': ((12, 11), (13, 14)), 'B': ((8, 7), (17, 18)), 'C': ((6, 5), (19, 20)), 'D': ((2, 1), (23, 24))}     # HX5120NL: port pair -> chip side P, N and cable side P, N
MAG1 = {'D': ((11, 12), (14, 13)), 'C': ((7, 8), (18, 17)), 'B': ((5, 6), (20, 19)), 'A': ((1, 2), (24, 23))}         # T5: pair -> U1 side P, N and U2 side P, N
JNAME = {2: ('J2', 'LIDAR-A'), 3: ('J3', 'LIDAR-B'), 4: ('J4', 'LIDAR-C'), 5: ('J5', 'AUX')}
FITTED = {2}                                       # the compact pod has one lidar; the parts of ports 3 to 5 are an unfitted assembly option
CAN = [(4.2, 10.2), (4.2, 22.0), (4.2, 33.8), (12.6, 8.5), (12.6, 20.3)]        # MCP251863 positions, channels 0 to 4
L_, T_, B_ = ((-.95, 0), 'right'), ((0, -1.25), 'center'), ((0, 1.25), 'center')
TESTPOINTS = [(n, at, t, *o) for n, at, t, o in (
    ('+12V_FMC', (62.2, 15.6), '12V', L_), ('+3V3', (62.2, 17.9), '3V3', L_), ('V_ADJ', (62.2, 20.2), 'VADJ', L_), ('GND', (62.2, 22.5), 'GND', L_), ('PG_3V3', (62.2, 24.8), 'PG3V3', L_),
    ('PPS_3V3', (62.2, 27.1), 'PPS', L_), ('UART2_TX_3V3', (55.6, 20.2), 'NAV TX', L_), ('NAV_RXD_3V3', (55.6, 22.5), 'NAV RX', L_), ('I210_1PPS_OUT', (61.8, 46.0), 'SDP1', T_),
    ('GND', (3.0, 58.4), 'GND', T_), ('+5V', (6.4, 58.4), '5V', T_), ('PG_5V', (9.8, 58.4), 'PG5V', T_), ('+1V2', (31.4, 67.2), '1V2', L_), ('+2V5', (20.9, 68.3), '2V5', B_),
    ('SW_RST_N', (35.6, 114.3), 'RST', B_), ('FSYNC_RX', (39.4, 114.3), 'FSYNC', B_), ('SW_GPIO1', (43.2, 114.3), 'GPIO', B_), ('EE_WP', (57.3, 80.9), 'WP', B_))]
CANX = [2.2 + 3.45 * i for i in range(5)]          # filter columns


def ix_footprint():
    """The Antmicro ix jack footprint forbids pads inside its own body area, where it has two locating pin holes of its own.
    This copy allows pads there, so the rule check has nothing to complain about. Copper and holes are unchanged."""
    name = 'ix_Industrial_Harting-09452812561'
    text = open(libs.find_footprint('ant:Ethernet_Jack_Harting-09452812561'), encoding='utf-8').read()
    text = text.replace('Ethernet_Jack_Harting-09452812561', name).replace('(pads not_allowed)', '(pads allowed)')
    os.makedirs(f'{libs.LOCAL}/local.pretty', exist_ok=True)
    libs.MADE_FP[name] = f'{libs.LOCAL}/local.pretty/{name}.kicad_mod'
    with open(libs.MADE_FP[name], 'w', encoding='utf-8') as f:
        f.write(text)
    return f'local:{name}'


def tqfp_footprint():
    """The Antmicro KSZ9567 footprint prints paste on the whole exposed pad, 10.15 x 10.15 mm. That is too much solder: the chip
    can float and the pins lose contact. This copy has 5 x 5 windows of 1.6 mm, 62 % of the pad. Copper and mask are unchanged."""
    name = 'TQFP-128_14x14mm_P0.4mm_paste-windows'
    text = open(libs.find_footprint('ant:TQFP-128_14x14mm_P0.4mm'), encoding='utf-8').read()
    text = text.replace('(footprint "TQFP-128_14x14mm_P0.4mm"', f'(footprint "{name}"', 1)
    a = text.index('(pad "129" smd rect')
    e = text.index('\n\t)\n', a) + 4
    pad = text[a:e]
    assert '(at 0 0)' in pad and '(size 10.15 10.15)' in pad and pad.count('"F.Cu" "F.Mask" "F.Paste"') == 1
    win = ''.join(f'\t(pad "" smd rect\n\t\t(at {2 * i} {2 * j})\n\t\t(size 1.6 1.6)\n\t\t(layers "F.Paste")\n\t)\n' for i in range(-2, 3) for j in range(-2, 3))
    text = text[:a] + pad.replace('"F.Cu" "F.Mask" "F.Paste"', '"F.Cu" "F.Mask"') + win + text[e:]
    os.makedirs(f'{libs.LOCAL}/local.pretty', exist_ok=True)
    libs.MADE_FP[name] = f'{libs.LOCAL}/local.pretty/{name}.kicad_mod'
    with open(libs.MADE_FP[name], 'w', encoding='utf-8') as f:
        f.write(text)
    return f'local:{name}'


def filled_vias():
    """The board file says that all vias are filled and copper capped. order-notes.txt says the same to the board maker."""
    if getattr(stackups.board_text, 'filled', False):
        return
    plain = stackups.board_text

    def text(*a, **kw):
        t = plain(*a, **kw)
        assert t.count('(tenting front back)') == 1
        return t.replace('(tenting front back)', '(tenting front back)\n\t\t(capping yes)\n\t\t(filling yes)')
    text.filled = True
    stackups.board_text = text


def build():
    filled_vias()
    b = Board('rk-net', 'RK-NET network, CAN and time', (64, 150), layers=6, stackup='6L', date='2026-12-25',
              desc='I210 PTP Ethernet, KSZ9567S switch, five CAN FD channels, PPS and FSYNC distribution',
              notes=['J1 mates with the carrier FMC+ connector J18. The carrier must have R247 (12 V) and R248 (1.8 V) fitted, RK-CAR change ECO-06.',
                     'Ground islands: CHASSIS is the cable side of the Ethernet magnetics. Keep 1.5 mm to every other net.',
                     f'Rails: 3.3 V set to {V33:.2f} V, 5 V to {V50:.2f} V, 1.2 V to {V12:.3f} V, 2.5 V from a linear regulator.',
                     f'Switch reset releases {TRST * 1000:.0f} ms after the 1.2 V rail passes {VRST:.2f} V.',
                     'Module side signals are 1.8 V and use the carrier V_ADJ rail. Everything else is 3.3 V.',
                     'Ports LIDAR-B, LIDAR-C and AUX (T2 to T4, J3 to J5 and their small parts) are not fitted in the compact pod.'])
    b.rail('+12V_FMC', '+3V3', '+5V', '+1V2', '+1V2A', '+2V5', 'V_ADJ', 'CHASSIS', '+0V9_I210', '+1V5_I210')
    b.spacing = 0.2
    b.dru = ('(rule "cable side isolation"\n\t(constraint clearance (min 1.5mm))\n'
             '\t(condition "A.NetClass == \'LINE\' && B.NetClass != \'LINE\'"))\n')

    def pad(ref, num):
        p = b.by_ref[ref]
        for q in p.fp.pads:
            if q.num == str(num):
                return xform(q.x, q.y, p.at, p.rot, p.side)
        raise KeyError((ref, num))

    def dec(net, ref, pin, *vals, **kw):
        for v in vals or ('100n 16V X7R',):
            size = '0402' if v.startswith(('100n', '10n', '1n', '1u')) else '0603'
            b.C(v, net, near=(ref, pin), size=size, **kw)

    # ================================================================ FMC connector
    b.sheet('FMC connector', 'J1 carries only the pins listed in j1_signals.py plus every ground pin. All other carrier pins stay open.')
    b.block('J1 to carrier J18')
    car = json.load(open(os.path.join(HERE, 'j18_carrier.json')))['pads']
    pins = {p: n for n, ps, _ in SIGNALS for p in ps}
    for k, v in car.items():
        if v[2].rsplit('/', 1)[-1] == 'GND':
            pins[k] = 'GND'
    b.part('J1', 'ant:ASP-184329-01', 'ASP-184329-01', 'ant:ASP-184329-01', {'#' + k: v for k, v in pins.items()},
           nc=['#' + k for k in car if k not in pins], at=J1_AT, rot=90, mpn='ASP-184329-01', mfr='Samtec',
           desc='FMC+ 14 x 40 array socket, mates with ASP-184330-01 or ASP-208571-01 on the carrier, 10 mm stack')
    # ================================================================ power
    b.sheet('Power', 'Three TPS62130 bucks from the carrier 12 V and one linear regulator. 3.3 V and 2.5 V come up first, then its power good starts 1.2 V and 5 V.')

    def buck(ref, name, x, y, rail, sw, fb, rt, rb, en, pg, cout, ind='L'):
        b.block(name)
        ss = f'SS_{ref}'
        b.part(ref, 'Regulator_Switching:TPS62130', 'TPS62130RGTR', None,
               {('1', '2', '3'): sw, '4': pg, '5': fb, ('6', '15', '16', '17'): 'GND', '7': rail, '8': 'GND', '9': ss, ('10', '11', '12'): '+12V_FMC', '13': en, '14': rail},
               at=(x, y), mpn='TPS62130RGTR', mfr='Texas Instruments')
        b.part(ind, 'Device:L', '2.2u 8A', 'ant:L_Coilcraft-XFL4020', {'1': rail, '2': sw}, at=(x - 4.75, y - .1), mpn='XFL4020-222MEC', mfr='Coilcraft')
        b.C('10u 25V X7R', '+12V_FMC', 'GND', size='0805', at=(x + .55, y - 3.25), rot=180, mpn='GRM21BZ71E106KE15L', mfr='Murata')
        b.C('100n 50V X7R', '+12V_FMC', 'GND', near=(ref, '10'))
        b.C('3.3n 50V X7R', ss, 'GND', near=(ref, '9'))
        b.R(rt, rail, fb, near=(ref, '5'))
        b.R(rb, fb, 'GND', near=(ref, '5'))
        for i, v in enumerate(cout):
            b.C(v, rail, 'GND', size='0805', at=(x - 8.95, y - 2.1 + 2.1 * i), rot=180, mpn='GRM21BZ71A226ME15L', mfr='Murata')
        b.zone(sw, ['F.Cu'], poly=[(x - 4.05, y - 1.75), (x - 1.05, y - 1.0), (x - 1.05, y + .5), (x - 4.05, y + 1.55)], priority=6, solid=True)
        b.zone(rail, ['F.Cu'], poly=[(x - 8.6, y - 3.0), (x - 5.4, y - 3.0), (x - 5.4, y + 2.9), (x - 8.6, y + 2.9)], priority=6, solid=True)
        b.zone('+12V_FMC', ['F.Cu'], poly=[(x + .95, y - 3.9), (x + 2.05, y - 3.9), (x + 2.05, y + .4), (x + 1.05, y + .4), (x + 1.05, y - .9), (x + .95, y - 2.4)], priority=6, solid=True)
        for i in range(3):
            b.via(rail, x - 7.0 + .55 * (i % 2), y - 2.65 + .55 * (i // 2), .5, .25)
            b.via(rail, x - 7.0 + .55 * (i % 2), y + 2.05 + .55 * (i // 2), .5, .25)
        for dx, dy in ((2.45, -3.6), (2.45, -2.95), (2.45, -2.3)):
            b.via('+12V_FMC', x + dx, y + dy, .5, .25)
        b.track('+12V_FMC', [(x + 1.6, y - 2.95), (x + 2.45, y - 2.95)], .6)
        b.track('+12V_FMC', [(x + 2.45, y - 3.6), (x + 2.45, y - 2.3)], .6)

    b.block('12 V input')
    b.C('10u 25V X7R', '+12V_FMC', 'GND', size='0805', near=(44.6, 58.7), mpn='GRM21BZ71E106KE15L', mfr='Murata')
    b.R('470k 1%', '+12V_FMC', 'EN_3V3', near=('U3', '13'))
    b.R('75k 1%', 'EN_3V3', 'GND', near=('U3', '13'))
    buck('U3', '3.3 V, 3 A buck', 56.6, 12.6, '+3V3', 'SW_3V3', 'FB_3V3', '316k 1%', '100k 1%', 'EN_3V3', 'PG_3V3', ['22u 10V X7R'] * 3)
    b.R('100k', 'PG_3V3', '+3V3', near=('U3', '4'))
    buck('U4', '5 V, 3 A buck for the CAN transceivers', 17.6, 54.4, '+5V', 'SW_5V', 'FB_5V', '523k 1%', '100k 1%', 'PG_3V3', 'PG_5V', ['22u 10V X7R'] * 2)
    b.R('100k', 'PG_5V', '+3V3', near=('U4', '4'))
    buck('U5', '1.2 V, 3 A buck for the switch core', 43.2, 65.3, '+1V2', 'SW_1V2', 'FB_1V2', '49.9k 1%', '100k 1%', 'PG_3V3', 'PG_M2C', ['22u 10V X7R'] * 3)
    b.R('10k', 'PG_M2C', 'V_ADJ', near=(37.0, 60.9))
    b.block('2.5 V, 1 A linear regulator')
    b.part('U6', 'Regulator_Linear:TLV75725PDRV', 'TLV75725PDRVR', None, {'IN': '+3V3', 'EN': '+3V3', 'OUT': '+2V5', 'GND': 'GND'}, at=(23.6, 64.4), rot=0,
           mpn='TLV75725PDRVR', mfr='Texas Instruments')
    b.C('10u 10V X7R', '+3V3', 'GND', size='0805', near=('U6', 'IN'))
    b.C('10u 10V X7R', '+2V5', 'GND', size='0805', near=('U6', 'OUT'))
    b.block('Analog 1.2 V filter')
    b.FB('120R 2A', '+1V2', '+1V2A', size='0603', side='bottom', at=(38.4, 67.6), rot=180, mpn='BLM18PG121SN1D', mfr='Murata')
    b.FB('120R 2A', '+1V2', '+1V2A', size='0603', side='bottom', at=(38.4, 66.0), rot=180, mpn='BLM18PG121SN1D', mfr='Murata')
    b.C('10u 10V X7R', '+1V2A', 'GND', size='0805', side='bottom', at=(42.4, 67.45), rot=180)
    b.zone('+1V2', ['B.Cu'], poly=[(35.85, 65.4), (38.1, 65.4), (38.1, 68.35), (35.85, 68.35)], priority=6, solid=True)
    b.zone('+1V2A', ['B.Cu'], poly=[(38.7, 65.4), (40.6, 65.4), (40.6, 66.7), (41.9, 66.7), (41.9, 68.4), (38.7, 68.4)], priority=6, solid=True)
    for x_ in (39.3, 39.9, 40.5):
        b.via('+1V2A', x_, 68.1)

    # ================================================================ I210
    b.sheet('PCIe Ethernet controller', 'Intel I210-IT on PCIe C2 x1. Its internal regulators make 1.5 V and 0.9 V from 3.3 V. Its clock is the PTP grandmaster.')
    b.block('U1 I210-IT, -40 to 85 °C version of I210-AT')
    b.part('U1', 'Interface_Ethernet:WGI210AT', 'WGI210IT', 'Package_DFN_QFN:QFN-64-1EP_9x9mm_P0.5mm_EP3.4x3.4mm',
           {'1': 'I210_PWRGD', ('2', '7', '8', '9'): 'NCSI_PD', '12': 'NVM_SI', '13': 'NVM_SK', '14': 'NVM_SO', '15': 'NVM_CS_N', '16': 'PE_WAKE_N', '17': 'PCIE_RST_N',
            ('18', '29'): 'JTAG_PU', '19': 'JTAG_CK', '20': 'PCIE_TX_N', '21': 'PCIE_TX_P', '23': 'PCIE_RX_N', '24': 'PCIE_RX_P', '25': 'PCIE_CLK_N', '26': 'PCIE_CLK_P',
            '28': 'DEV_OFF_N', '30': 'I210_LED_N', '34': 'SMB_CLK', '35': 'SMB_ALRT_N', '36': 'SMB_DATA', '37': 'CBOT', '40': 'CTOP', '38': '+0V9_I210', '39': '+1V5_I210', '43': 'ARB_PU',
            '45': 'XT1_O', '46': 'XT1_I', '48': 'I210_RSET', '49': 'IM_D_N', '50': 'IM_D_P', '52': 'IM_C_N', '53': 'IM_C_P', '54': 'IM_B_N', '55': 'IM_B_P', '57': 'IM_A_N', '58': 'IM_A_P',
            '61': 'I210_SDP1', '63': 'PPS_SDP0', '65': 'GND', ('10', '27', '41', '51', '64'): '+3V3', ('11', '32', '42', '59'): '+0V9_I210', ('47', '56'): '+1V5_I210'},
           nc=['3', '4', '5', '6', '22', '31', '33', '44', '60', '62'], at=U1, rot=270, mpn='WGI210IT', mfr='Intel', desc='PCIe gigabit Ethernet controller with PTP, -40 to 85 °C, QFN-64')
    for p_ in ('10', '27', '41', '51', '64'):
        dec('+3V3', 'U1', p_, side='bottom')
    dec('+3V3', 'U1', '41', '10u 10V X7R', side='bottom')
    for p_ in ('11', '32', '42', '59'):
        dec('+0V9_I210', 'U1', p_, side='bottom')
    dec('+0V9_I210', 'U1', '38', '10u 10V X7R', '10u 10V X7R', side='bottom')
    for p_ in ('47', '56'):
        dec('+1V5_I210', 'U1', p_, side='bottom')
    dec('+1V5_I210', 'U1', '39', '10u 10V X7R', side='bottom')
    b.C('39n 25V X7R', 'CTOP', 'CBOT', near=('U1', '40'))
    b.R('4.99k 1%', 'I210_RSET', 'GND', near=('U1', '48'))
    b.R('10k', 'I210_PWRGD', '+3V3', near=('U1', '1'))
    b.R('10k', 'PE_WAKE_N', '+3V3', near=('U1', '16'))
    b.R('3.3k', 'DEV_OFF_N', '+3V3', near=('U1', '28'))
    b.R('10k', 'NCSI_PD', 'GND', near=('U1', '8'))
    b.R('10k', 'JTAG_PU', '+3V3', near=('U1', '18'))
    b.R('10k', 'JTAG_CK', 'GND', near=('U1', '19'))
    for n_, p_ in (('SMB_CLK', '34'), ('SMB_ALRT_N', '35'), ('SMB_DATA', '36')):
        b.R('10k', n_, '+3V3', near=('U1', p_))
    b.R('10k', 'ARB_PU', '+3V3', near=('U1', '43'))
    b.R('1k', 'PCIE_CLKREQ_N', 'GND', near=(43.6, 27.5))
    b.block('25 MHz crystal')
    b.part('Y1', 'ant:Resonator_25MHz_ABM8G', '25 MHz 18 pF', 'ant:Resonator_SMD_Abracon_ABM8G_3.2x2.5mm', {'1': 'XT1_O', '3': 'XT1_I', ('2', '4'): 'GND'}, at=(50.6, 56.7), rot=0,
           mpn='ABM8G-25.000MHZ-18-D2Y-T3', mfr='Abracon')
    b.C('27p 50V C0G', 'XT1_O', 'GND', near=('Y1', '1'))
    b.C('27p 50V C0G', 'XT1_I', 'GND', near=('Y1', '3'))
    b.block('PCIe transmit coupling')
    yc = U1[1] - 2.0
    b.C('100n 16V X7R', 'PCIE_TXC_N', 'PCIE_TX_N', at=(42.72, yc - .475), rot=0, ref='C901')
    b.C('100n 16V X7R', 'PCIE_TXC_P', 'PCIE_TX_P', at=(42.72, yc + .475), rot=0, ref='C902')
    b.block('Configuration flash')
    b.part('U7', 'ant:W25Q16JV_SOIC-8', 'W25Q16JVSNIQ', 'ant:SOIC-8_3.9x4.9x1.75mm_P1.27mm', {'1': 'NVM_CS_N', '2': 'NVM_SO', '3': 'NVM_PU', '4': 'GND', '5': 'NVM_SI', '6': 'NVM_SK', '7': 'NVM_PU', '8': '+3V3'},
           at=(55.6, 35.8), rot=90, mpn='W25Q16JVSNIQ', mfr='Winbond',
           desc='SPI flash, 16 Mbit. PROGRAM BEFORE ASSEMBLY: Intel copper image for the I210-IT, with one MAC address of its own for each board')
    b.R('10k', 'NVM_PU', '+3V3', near=('U7', '3'))
    b.R('10k', 'NVM_CS_N', '+3V3', near=('U7', '1'))
    b.R('3.3k', 'NVM_SI', 'GND', near=('U7', '5'))
    dec('+3V3', 'U7', '8')
    b.block('Link light and time pins')
    b.R('470', 'I210_LED_A', '+3V3', near=(61.5, 31.0))
    b.part('D1', 'Device:LED', 'green', 'LED_SMD:LED_0603_1608Metric', {'K': 'I210_LED_N', 'A': 'I210_LED_A'}, near=(61.5, 32.5), mpn='LTST-C190GKT', mfr='Lite-On')
    b.R('33', 'PPS_3V3', 'PPS_SDP0', near=('U1', '63'))
    b.R('33', 'I210_SDP1', 'I210_1PPS_OUT', near=('U1', '61'))

    # ================================================================ switch
    b.sheet('Ethernet switch', 'Microchip KSZ9567S. Straps select I2C management and automatic switching, so ports forward frames before any software runs.')
    b.block('U2 KSZ9567S')
    sw = {str(p): n for k, prs in PORT.items() for ab, (pp, nn) in zip('ABCD', prs) for p, n in ((pp, f'P{k}{ab}_P'), (nn, f'P{k}{ab}_N'))}
    grp = {'+1V2A': (3, 14, 19, 30, 36, 41, 114, 119, 124, 71, 84), '+2V5': (10, 22, 33, 44, 111, 122, 128, 72, 83), '+1V2': (11, 23, 45, 56, 66, 70, 87, 104, 110),
           '+3V3': (61, 68, 99), 'GND': (46, 47, 69, 75, 77, 80, 107, 109, 123, 129)}
    for n, ps in grp.items():
        sw.update({str(p): n for p in ps})
    sw.update({'67': 'SW_IBA', '86': 'SW_LED4_1', '90': 'SW_GPIO1', '94': 'SW_INT_3V3', '96': 'SW_RST_N', '98': 'I2C_SDA_3V3', '101': 'I2C_SCL_3V3', '100': 'SW_SCS_N', '125': 'XT2_O', '126': 'XT2_I',
               '127': 'SW_ISET', '76': 'SW_REXT', '91': 'LED_P2_N', '88': 'LED_P3_N', '85': 'LED_P4_N', '102': 'LED_P5_N'})
    b.part('U2', 'ant:KSZ9567STXI', 'KSZ9567STXI', tqfp_footprint(), {'#' + k: v for k, v in sw.items()}, nc=['#' + str(i) for i in range(1, 130) if str(i) not in sw],
           at=U2, rot=270, mpn='KSZ9567STXI', mfr='Microchip')
    for n in ('+1V2A', '+2V5', '+1V2', '+3V3'):
        for p_ in grp[n]:
            dec(n, 'U2', str(p_), side='bottom')
    b.C('10u 10V X7R', '+2V5', 'GND', size='0805', side='bottom', near=(33.0, 74.8))
    b.C('10u 10V X7R', '+1V2', 'GND', size='0805', side='bottom', near=(43.0, 95.0))
    b.C('10u 10V X7R', '+1V2', 'GND', size='0805', side='bottom', near=(38.0, 95.0))
    b.C('10u 10V X7R', '+1V2A', 'GND', size='0805', side='bottom', near=(53.5, 76.5))
    b.C('10u 10V X7R', '+3V3', 'GND', size='0805', side='bottom', near=(48.0, 95.0))
    b.R('6.04k 1%', 'SW_ISET', 'GND', near=('U2', '127'))
    b.R('191 1%', 'SW_REXT', 'GND', near=('U2', '76'))
    b.block('25 MHz crystal')
    b.part('Y2', 'ant:Resonator_25MHz_ABM8G', '25 MHz 18 pF', 'ant:Resonator_SMD_Abracon_ABM8G_3.2x2.5mm', {'1': 'XT2_I', '3': 'XT2_O', ('2', '4'): 'GND'}, at=(54.8, 77.0), rot=90,
           mpn='ABM8G-25.000MHZ-18-D2Y-T3', mfr='Abracon')
    b.C('27p 50V C0G', 'XT2_O', 'GND', near=('Y2', '3'))
    b.C('27p 50V C0G', 'XT2_I', 'GND', near=('Y2', '1'))
    b.block('Straps')
    b.R('1k', 'SW_LED4_1', 'GND', near=('U2', '86'))
    b.R('1k', 'SW_IBA', 'GND', near=('U2', '67'))
    b.R('4.7k', 'SW_SCS_N', '+3V3', near=('U2', '100'))
    b.R('4.7k', 'SW_INT_3V3', '+3V3', near=('U2', '94'))
    b.block('Reset')
    b.part('U8', 'Power_Supervisor:TPS3808DBV', 'TPS3808G01DBVR', None, {'1': 'SW_RST_N', '2': 'GND', '3': 'SW_MR_N', '4': 'RST_CT', '5': 'RST_SENSE', '6': '+3V3'}, at=(49.7, 97.0), rot=0,
           mpn='TPS3808G01DBVR', mfr='Texas Instruments')
    b.R('17.4k 1%', '+1V2', 'RST_SENSE', near=('U8', '5'))
    b.R('10k 1%', 'RST_SENSE', 'GND', near=('U8', '5'))
    b.C('10n 50V X7R', 'RST_CT', 'GND', near=('U8', '4'))
    b.R('10k', 'SW_RST_N', '+3V3', near=('U8', '1'))
    b.C('100n 16V X7R', '+3V3', 'GND', at=(50.3, 94.6), rot=180)
    b.part('Q1', 'Transistor_FET:BSS138', 'BSS138', None, {'G': 'SW_RST_1V8', 'S': 'GND', 'D': 'SW_MR_N'}, at=(41.4, 110.5), mpn='BSS138', mfr='onsemi')
    b.R('10k', 'SW_RST_1V8', 'GND', near=('Q1', 'G'))          # stronger than any pull-up the module may have on this pin at start
    b.block('Power good and port lights')
    b.part('Q2', 'Transistor_FET:BSS138', 'BSS138', None, {'G': 'SW_RST_N', 'S': 'GND', 'D': 'LED_PG_K'}, at=(36.6, 110.5), mpn='BSS138', mfr='onsemi')
    for i, (n, a, c) in enumerate((('PWR', 'LED_PG_A', 'LED_PG_K'), ('A', 'LED_P2_A', 'LED_P2_N'), ('B', 'LED_P3_A', 'LED_P3_N'), ('C', 'LED_P4_A', 'LED_P4_N'), ('X', 'LED_P5_A', 'LED_P5_N'))):
        x = 35.2 + 2.2 * i
        b.part(f'D{2 + i}', 'Device:LED', 'green', 'LED_SMD:LED_0603_1608Metric', {'K': c, 'A': a}, at=(x, 103.8), rot=90, mpn='LTST-C190GKT', mfr='Lite-On', dnp=i > 0 and i + 1 not in FITTED)
        b.R('470', a, '+3V3', at=(x, 106.3), rot=270, dnp=i > 0 and i + 1 not in FITTED)
        b.text(n, x, 101.7, .8)
    b.block('I2C level translator')
    b.part('U9', 'Interface:PCA9306', 'PCA9306DCUR', 'Package_SO:VSSOP-8_2.3x2mm_P0.5mm', {'1': 'GND', '2': 'V_ADJ', '3': 'I2C7_SCL_1V8', '4': 'I2C7_SDA_1V8', '5': 'I2C_SDA_3V3', '6': 'I2C_SCL_3V3', ('7', '8'): 'I2C_VREF2'},
           at=(47.5, 31.0), rot=0, mpn='PCA9306DCUR', mfr='Texas Instruments')
    b.rail('I2C_VREF2')
    b.R('200k', 'I2C_VREF2', '+3V3', near=('U9', '7'))
    dec('I2C_VREF2', 'U9', '7')
    dec('V_ADJ', 'U9', '2')
    b.R('2.2k', 'I2C_SDA_3V3', '+3V3', near=('U9', '5'))
    b.R('2.2k', 'I2C_SCL_3V3', '+3V3', near=('U9', '6'))
    # The carrier has no pull-up on I2C7. Its other module I2C buses have 2.2k to 1.8 V beside the module, so this board does the same.
    b.R('2.2k', 'I2C7_SDA_1V8', 'V_ADJ', near=('U9', '4'))
    b.R('2.2k', 'I2C7_SCL_1V8', 'V_ADJ', near=('U9', '3'))
    b.block('Board identification memory')
    # On I2C7 and not on the FMC I2C pins, because the carrier leaves that bus without a master (R436 and R437 not fitted).
    b.part('U20', 'Memory_EEPROM:AT24CS02-STUM', 'AT24CS02-STUM', None, {'GND': 'GND', 'SDA': 'I2C_SDA_3V3', 'SCL': 'I2C_SCL_3V3', 'WP': 'EE_WP', 'VCC': '+3V3'}, at=(60.6, 79.2), rot=90,
           mpn='AT24CS02-STUM-T', mfr='Microchip', desc='2 kbit EEPROM with 128 bit serial number, I2C 0x50 (data) and 0x58 (serial number)')
    b.R('10k', 'EE_WP', '+3V3', near=('U20', 'WP'))
    dec('+3V3', 'U20', 'VCC')

    # ================================================================ Ethernet ports
    b.sheet('Ethernet links', 'Port 1 goes to the I210 through the magnetics T5. Ports 2 to 5 go through the same type of magnetics to the ix Industrial connectors.')
    b.block('Port 1 to I210, transformer coupling')
    # Both sides are on the same ground. T5 is there because the two PHYs are only specified with a 1:1 transformer at 1 Gbit/s, not for isolation.
    m = {str(q): f'T5CT_{q}' for q in (3, 4, 9, 10, 15, 16, 21, 22)}
    for k, ((ap, an), (bp, bn)) in MAG1.items():
        m.update({str(ap): f'IM_{k}_P', str(an): f'IM_{k}_N', str(bp): f'P1{k}_P', str(bn): f'P1{k}_N'})
    b.part('T5', 'ant:HX5120NL', 'HX5120NL', 'ant:Trans_PulseElectronics-HX5120NLT', {'#' + a: v for a, v in m.items()}, at=T5, rot=270, mpn='HX5120NLT', mfr='Pulse Electronics')
    for q, dy, r in [(q, -3.4, 90) for q in (3, 4, 9, 10)] + [(q, 3.4, 270) for q in (15, 16, 21, 22)]:
        b.C('100n 16V X7R', f'T5CT_{q}', 'GND', side='bottom', at=(pad('T5', q)[0], T5[1] + dy), rot=r)
    ixfp = ix_footprint()
    # Same pin numbers and names as ant:Mini-RJ45_Harting-09452812561, with passive pins so that the rule check has types to work with
    ixsym = make_symbol('IX_Industrial_A_Jack', left=[('1', 'BI_DA_P'), ('2', 'BI_DA_N'), None, ('6', 'BI_DB_P'), ('7', 'BI_DB_N'), None, ('4', 'BI_DC_P'), ('5', 'BI_DC_N'), None, ('9', 'BI_DD_P'), ('10', 'BI_DD_N')],
                        right=[('3', 'GND'), ('8', 'GND'), None, ('SH', 'SHELL')], mpn='09452812561', mfr='HARTING', datasheet='https://www.mouser.com/datasheet/2/179/PDF_DS_09450000003-3085158.pdf')
    # chip side pin pairs of the magnetics, left to right with the chip side up: pins 12/11, 8/7, 6/5, 2/1
    ix = {'A': (1, 2), 'B': (6, 7), 'C': (4, 5), 'D': (9, 10)}
    for k in (2, 3, 4, 5):
        jr, jn = JNAME[k]
        tx, ty = T[k]
        off = k not in FITTED
        b.block(f'Port {k}, {jr} {jn}')
        m = {}
        for q in 'ABCD':
            (cp, cn), (lp, ln) = MAGPIN[q]
            m.update({str(cp): f'P{k}{q}_P', str(cn): f'P{k}{q}_N', str(lp): f'L{k}{q}_P', str(ln): f'L{k}{q}_N'})
        m.update({str(p): f'CT{k}_{p}' for p in (3, 4, 9, 10, 15, 16, 21, 22)})
        b.part(f'T{k - 1}', 'ant:HX5120NL', 'HX5120NL', 'ant:Trans_PulseElectronics-HX5120NLT', {'#' + a: v for a, v in m.items()}, at=(tx, ty), rot=270, mpn='HX5120NLT', mfr='Pulse Electronics', dnp=off)
        for p in (3, 4, 9, 10):
            b.C('100n 16V X7R', f'CT{k}_{p}', 'GND', side='bottom', at=(pad(f'T{k - 1}', p)[0], ty - 3.4), rot=90, dnp=off)
        for p in (15, 16, 21, 22):
            b.R('75 1%', f'CT{k}_{p}', f'BS{k}', at=(pad(f'T{k - 1}', p)[0], ty + 6.75), rot=270, dnp=off)
        bs = {2: (2.2, 118.5), 3: (32.0, 135.0), 4: (45.0, 136.7), 5: (61.8, 118.5)}[k]
        b.C('1n 2kV X7R', f'BS{k}', 'CHASSIS', size='1206', at=bs, rot=90 if k in (2, 5) else 0, mpn='C1206C102KGRACTU', mfr='KEMET', dnp=off)
        j = {str(a): f'L{k}{q}_{s}' for q in 'ABCD' for a, s in zip(ix[q], 'PN')}
        j.update({'3': 'CHASSIS', '8': 'CHASSIS', 'SH': 'CHASSIS'})
        b.part(jr, ixsym, f'{jn} ix A', ixfp, {'#' + a: v for a, v in j.items()}, at=(JX[k], JY), mpn='09452812561', mfr='HARTING',
               desc='ix Industrial type A jack, 1000BASE-T, horizontal', dnp=off)
        b.text(f'{jr} {jn}', JX[k], 138.2, 1.0, bold=True)
    b.block('Chassis to ground')
    b.R('1M', 'CHASSIS', 'GND', size='1206', at=(21.2, 110.0), rot=0)
    b.C('1n 2kV X7R', 'CHASSIS', 'GND', size='1206', at=(21.2, 113.0), rot=0, mpn='C1206C102KGRACTU', mfr='KEMET')

    # ================================================================ CAN FD
    b.sheet('CAN FD controllers', 'Five MCP251863 controllers with built in transceivers, one per radar. One 40 MHz clock is buffered to all five.')
    spi = [('SPI1', 'CS0'), ('SPI1', 'CS1'), ('SPI2', 'CS0'), ('SPI3', 'CS0'), ('SPI3', 'CS1')]
    b.block('40 MHz clock')
    b.part('Y3', 'ant:Oscillator_40MHz_ECS_2520MV', '40 MHz 3.3 V', 'ant:Oscillator_SMD_ECS_2520MV_2.5x2mm', {'EN': '+3V3', 'GND': 'GND', 'OUT': 'CLK40', 'VDD': '+3V3'}, at=(9.6, 35.8), rot=0,
           mpn='ECS-2520MVLC-400-CN-TR', mfr='ECS', desc='Oscillator, 40 MHz, CMOS, 25 ppm, -40 to 85 °C, 2.5 x 2.0 mm')
    dec('+3V3', 'Y3', 'VDD')
    b.part('U15', 'Interface:5PB1108PGxx', '5PB1108PGGI', None, {'CLKIN': 'CLK40_IN', '1G': '+3V3', 'Y0': 'CKO0', 'Y1': 'CKO1', 'Y2': 'CKO2', 'Y3': 'CKO3', 'Y4': 'CKO4', 'VDD': '+3V3', 'GND': 'GND'}, nc=['Y5', 'Y6', 'Y7'],
           at=(12.0, 30.4), rot=0, mpn='5PB1108PGGI', mfr='Renesas')
    b.R('33', 'CLK40', 'CLK40_IN', near=('Y3', 'OUT'))
    dec('+3V3', 'U15', '5')
    dec('+3V3', 'U15', '14')
    dec('+3V3', 'U15', '10', '1u 16V X7S')
    # The KiCad symbol marks TXD (pin 20) as an output and leaves the exposed pad and pin 27 without a function. This copy has
    # the same pin numbers and names with the input and output directions of the two dies.
    can_sym = make_symbol('MCP251863', left=[('22', 'SCK', 'input'), ('23', 'SDI', 'input'), ('24', 'SDO', 'tri_state'), ('25', '~{CS}', 'input'), None, ('3', '~{INT}', 'output'), ('9', '~{INT0}', 'bidirectional'),
                                             ('8', '~{INT1}', 'bidirectional'), None, ('5', 'OSC1', 'input'), ('4', 'OSC2', 'output'), ('2', 'CLKO', 'output')],
                          right=[('17', 'CANH', 'bidirectional'), ('16', 'CANL', 'bidirectional'), None, ('28', 'TXCAN', 'output'), ('20', 'TXD', 'input'), None, ('11', 'RXD', 'output'), ('1', 'RXCAN', 'input'), None,
                                 ('18', 'STBY', 'input'), None, ('27', 'NC', 'no_connect')] + [(str(n), 'NC', 'no_connect') for n in (6, 12, 15, 19, 21)],
                          top=[('26', 'VDD', 'power_in'), ('14', 'VIO', 'power_in'), ('13', 'VCC', 'power_in')], bottom=[('7', 'VSS', 'power_in'), ('10', 'GND', 'power_in'), ('29', 'EP', 'passive')],
                          mpn='MCP251863T-E/9PX', mfr='Microchip')
    for i, (x, y) in enumerate(CAN):
        u = f'U1{i}'
        s, cs = spi[i]
        b.block(f'Radar channel {i}, {s} {cs}')
        b.part(u, can_sym, 'MCP251863T-E/9PX', 'Package_DFN_QFN:VQFN-28-1EP_5x5mm_P0.5mm_EP3.25x3.25mm',
               {'1': f'CAN{i}_RX', '11': f'CAN{i}_RX', '20': f'CAN{i}_TX', '28': f'CAN{i}_TX', '3': f'CAN{i}_INT_N', '5': f'CLK{i}', ('7', '10', '29'): 'GND', '8': f'CAN{i}_IO1', '9': f'CAN{i}_IO0', '13': '+5V', ('14', '26'): '+3V3',
                '16': f'CAN{i}_CL', '17': f'CAN{i}_CH', '18': 'GND', '22': f'{s}_SCK', '23': f'{s}_MOSI', '24': f'{s}_MISO', '25': f'{s}_{cs}_N'},
               nc=['2', '4'],
               at=(x, y), rot=270, mpn='MCP251863T-E/9PX', mfr='Microchip')
        b.R('33', f'CKO{i}', f'CLK{i}', near=('U15', f'Y{i}'))
        b.R('10k', f'{s}_{cs}_N', '+3V3', near=(u, '25'))
        b.R('10k', f'CAN{i}_IO0', '+3V3', near=(u, '9'))
        b.R('10k', f'CAN{i}_IO1', '+3V3', near=(u, '8'))
        dec('+5V', u, '13', '100n 16V X7R', '1u 16V X7S')
        dec('+3V3', u, '14')
        dec('+3V3', u, '26', '100n 16V X7R', '10n 50V X7R')
        # the bus pairs of channels 0 and 1 pass below the left side of U12, so the supply parts there sit in a fixed pattern
        for ref, at, rot in {1: (('C123', (1.75, 26.5), 270),), 2: (('C130', (1.75, 38.25), 270), ('C129', (4.0, 38.9), 0), ('C128', (4.0, 40.15), 0))}.get(i, ()):
            q = b.by_ref[ref]
            q.at, q.rot, q.near = at, rot, None
    b.block('MISO bias')
    for s, at in (('SPI1', (17.0, 24.0)), ('SPI2', (17.0, 37.5)), ('SPI3', (17.0, 43.0))):
        b.R('47k', f'{s}_MISO', 'GND', near=at)

    b.sheet('CAN FD bus side', 'Per channel: common mode choke, split 120 ohm termination, ESD clamp, then J6. RK-NET is one end of each radar bus.')
    for i, x in enumerate(CANX):
        b.block(f'Radar channel {i} bus filter')
        H, L = f'RADAR{i}_CANH', f'RADAR{i}_CANL'
        b.part(f'L1{i}', 'ant:Choke_ACT1210D-131-2P-TL00', 'ACT1210D-131-2P', 'ant:Choke_ACT1210D-TL00', {'1': f'CAN{i}_CH', '2': f'CAN{i}_CL', '4': H, '3': L}, at=(x, 64.4), rot=270, mpn='ACT1210D-131-2P-TL00', mfr='TDK')
        b.part(f'D1{i}', 'ant:ESD2CAN24DBZRQ1', 'ESD2CAN24DBZRQ1', 'Package_TO_SOT_SMD:SOT-23', {'1': L, '2': H, '3': 'GND'}, at=(x, 68.75), rot=270, mpn='ESD2CAN24DBZRQ1', mfr='Texas Instruments')
        b.R('60.4 1% 0.1W', L, f'CAN{i}_MID', size='0603', at=(x - .8, 72.25), rot=270)
        b.R('60.4 1% 0.1W', H, f'CAN{i}_MID', size='0603', at=(x + .8, 72.25), rot=270)
        b.C('4.7n 50V X7R', f'CAN{i}_MID', 'GND', at=(x, 74.5), rot=0)
    b.block('J6 radar CAN connector')
    b.part('J6', 'Connector_Generic:Conn_02x05_Top_Bottom', 'RADAR CAN Nano-Fit 2x5', 'Connector_Molex:Molex_Nano-Fit_105310-xx10_2x05_P2.50mm_Vertical',
           {**{str(i + 1): f'RADAR{i}_CANH' for i in range(5)}, **{str(i + 6): f'RADAR{i}_CANL' for i in range(5)}}, at=(5.75, 84.9), rot=0, mpn='105310-1110', mfr='Molex', desc='Nano-Fit 2x5 vertical header, black, tin')

    # ================================================================ level shifting
    b.sheet('Level shifting', 'Fixed direction translators between the module at 1.8 V (V_ADJ) and 3.3 V. When V_ADJ is off every output floats and the pull-ups hold the chip selects high.')

    # Pin table of ant:TXU0204BQAR (Texas Instruments TXU0204, BQA package) with the pin directions of the datasheet
    txu0204 = make_symbol('TXU0204BQAR', left=[('2', 'A1', 'input'), ('3', 'A2', 'input'), ('4', 'A3Y', 'output'), ('5', 'A4Y', 'output'), None, ('8', 'OE', 'input')],
                          right=[('13', 'B1Y', 'output'), ('12', 'B2Y', 'output'), ('11', 'B3', 'input'), ('10', 'B4', 'input'), None, ('6', 'NC', 'no_connect'), ('9', 'NC', 'no_connect')],
                          top=[('1', 'VCCA', 'power_in'), ('14', 'VCCB', 'power_in')], bottom=[('7', 'GND', 'power_in'), ('15', 'GND', 'passive')], mpn='TXU0204BQAR', mfr='Texas Instruments',
                          datasheet='https://www.ti.com/lit/ds/symlink/txu0204.pdf')

    def txu(ref, name, part, m, at, va, vb, rot):
        b.block(name)
        b.part(ref, txu0204 if part == 'TXU0204BQAR' else f'ant:{part}', part, 'ant:DHVQFN-14-1EP_2.5x3mm', {**m, 'VCCA': va, 'VCCB': vb, 'OE': va, 'GND': 'GND'}, at=at, rot=rot, mpn=part, mfr='Texas Instruments')
        dec(va, ref, 'VCCA')
        dec(vb, ref, 'VCCB')
    X = 19.5
    txu('U21', 'SPI1', 'TXU0304BQAR', {'A1': 'SPI1_CS0_1V8', 'A2': 'SPI1_MOSI_1V8', 'A3': 'SPI1_SCK_1V8', 'A4Y': 'SPI1_MISO_1V8', 'B1Y': 'SPI1_CS0_N', 'B2Y': 'SPI1_MOSI', 'B3Y': 'SPI1_SCK', 'B4': 'SPI1_MISO'}, (X, 27.0), 'V_ADJ', '+3V3', 180)
    txu('U22', 'SPI2', 'TXU0304BQAR', {'A1': 'SPI2_CS0_1V8', 'A2': 'SPI2_SCK_1V8', 'A3': 'SPI2_MOSI_1V8', 'A4Y': 'SPI2_MISO_1V8', 'B1Y': 'SPI2_CS0_N', 'B2Y': 'SPI2_SCK', 'B3Y': 'SPI2_MOSI', 'B4': 'SPI2_MISO'}, (X, 38.0), 'V_ADJ', '+3V3', 180)
    txu('U23', 'SPI3', 'TXU0304BQAR', {'A1': 'SPI3_CS0_1V8', 'A2': 'SPI3_SCK_1V8', 'A3': 'SPI3_MOSI_1V8', 'A4Y': 'SPI3_MISO_1V8', 'B1Y': 'SPI3_CS0_N', 'B2Y': 'SPI3_SCK', 'B3Y': 'SPI3_MOSI', 'B4': 'SPI3_MISO'}, (X, 43.5), 'V_ADJ', '+3V3', 180)
    txu('U24', 'Interrupts 0 to 2, SPI1 CS1', 'TXU0304BQAR', {'A1': 'CAN0_INT_N', 'A2': 'CAN1_INT_N', 'A3': 'CAN2_INT_N', 'A4Y': 'SPI1_CS1_N', 'B1Y': 'CAN_INT0_1V8', 'B2Y': 'CAN_INT1_1V8', 'B3Y': 'CAN_INT2_1V8', 'B4': 'SPI1_CS1_1V8'}, (X, 32.5), '+3V3', 'V_ADJ', 0)
    txu('U25', 'Interrupts 3 and 4, switch interrupt, SPI3 CS1', 'TXU0304BQAR', {'A1': 'CAN3_INT_N', 'A2': 'CAN4_INT_N', 'A3': 'SW_INT_3V3', 'A4Y': 'SPI3_CS1_N', 'B1Y': 'CAN_INT3_1V8', 'B2Y': 'CAN_INT4_1V8', 'B3Y': 'SW_INT_1V8', 'B4': 'SPI3_CS1_1V8'}, (X, 21.5), '+3V3', 'V_ADJ', 0)
    txu('U26', 'UART2 and UART5', 'TXU0204BQAR', {'A1': 'UART2_TX_1V8', 'A2': 'UART5_TX_1V8', 'A3Y': 'UART2_RX_1V8', 'A4Y': 'UART5_RX_1V8', 'B1Y': 'UART2_TX_3V3', 'B2Y': 'UART5_TX_3V3', 'B3': 'NAV_RXD_3V3', 'B4': 'SUP_TX_3V3'}, (46.0, 20.5), 'V_ADJ', '+3V3', 0)
    b.R('10k', 'UART2_TX_3V3', '+3V3', near=('U26', 'B1Y'))
    b.R('10k', 'UART5_TX_3V3', '+3V3', near=('U26', 'B2Y'))
    b.block('PPS to module')
    b.part('U27', 'Logic_LevelTranslator:SN74LVC1T45DBV', 'SN74LVC1T45DBVR', None, {'VCCA': '+3V3', 'GND': 'GND', 'A': 'PPS_3V3', 'B': 'PPS_MOD', 'DIR': '+3V3', 'VCCB': 'V_ADJ'}, at=(X, 16.2), rot=0,
           mpn='SN74LVC1T45DBVR', mfr='Texas Instruments')
    b.R('33', 'PPS_MOD', 'PPS_1V8', near=('U27', '4'))
    # Second path to an always-on module pin. 1k so that nothing on that pin can disturb the first path.
    b.R('1k', 'PPS_MOD', 'PPS_H13_1V8', near=('U27', '4'), ref='R121')
    dec('+3V3', 'U27', '1')
    dec('V_ADJ', 'U27', '6')

    # ================================================================ navigation and time
    b.sheet('Navigation link and time', 'RS-422 from RK-NAV: UART, PPS and FSYNC. The PPS goes to I210 SDP0 and to two module pins. FSYNC is buffered to both camera boards.')
    b.block('J7 to RK-NAV')
    b.part('J7', 'Connector_Generic:Conn_02x05_Top_Bottom', 'NAV Nano-Fit 2x5', 'Connector_Molex:Molex_Nano-Fit_105310-xx10_2x05_P2.50mm_Vertical',
           {'1': '+12V_NAV', '2': 'GND', '3': 'NAV_TX_P', '4': 'NAV_TX_N', '5': 'NAV_RX_P', '6': 'NAV_RX_N', '7': 'NAV_PPS_P', '8': 'NAV_PPS_N', '9': 'NAV_FSYNC_P', '10': 'NAV_FSYNC_N'},
           at=(15.75, 84.9), rot=0, mpn='105310-2210', mfr='Molex', desc='Nano-Fit 2x5 vertical header, natural colour, gold. Not the same part as J6')
    b.part('F1', 'Device:Polyfuse', '0.75 A hold 16 V', 'Fuse:Fuse_1206_3216Metric', {'1': '+12V_FMC', '2': '+12V_NAV'}, at=(19.6, 64.8), rot=270, mpn='MF-NSMF075/16X-2', mfr='Bourns')
    b.C('10u 25V X7R', '+12V_NAV', 'GND', size='0805', near=(21.0, 80.8), side='bottom', mpn='GRM21BZ71E106KE15L', mfr='Murata')
    b.block('Receivers')
    b.part('U28', 'Interface:AM26LV32xD', 'AM26LV32EIPWR', 'Package_SO:TSSOP-16_4.4x5mm_P0.65mm',
           {'1A': 'NAV_TX_P', '1B': 'NAV_TX_N', '1Y': 'NAV_RXD', '2A': 'NAV_PPS_P', '2B': 'NAV_PPS_N', '2Y': 'PPS_RX', '3A': 'NAV_FSYNC_P', '3B': 'NAV_FSYNC_N', '3Y': 'FSYNC_RX', '4A': '+3V3', '4B': 'GND',
            '#4': '+3V3', '#12': 'GND', 'GND': 'GND', 'VDD': '+3V3'}, nc=['4Y'], at=(17.4, 78.9), rot=0, mpn='AM26LV32EIPWR', mfr='Texas Instruments')
    dec('+3V3', 'U28', 'VDD')
    for n, up in (('NAV_TX', 'P'), ('NAV_PPS', 'N'), ('NAV_FSYNC', 'N')):
        a = {'NAV_TX': '1A', 'NAV_PPS': '2A', 'NAV_FSYNC': '3A'}[n]
        dn = 'N' if up == 'P' else 'P'
        b.R('120 1%', f'{n}_P', f'{n}_N', size='0402', near=('U28', a), side='bottom')
        b.R('680', f'{n}_{up}', '+3V3', near=('U28', a), side='bottom')
        b.R('680', f'{n}_{dn}', 'GND', near=('U28', a), side='bottom')
    b.R('33', 'NAV_RXD', 'NAV_RXD_3V3', near=('U28', '1Y'))
    b.R('33', 'PPS_RX', 'PPS_3V3', near=('U28', '2Y'))
    b.block('Driver to RK-NAV')
    b.part('U29', 'ant:THVD1450_VSON', 'THVD1450DRBR', 'ant:VSON-8_3x3x1mm_P0.65mm', {'~{RE}': '+3V3', 'DE': '+3V3', 'D': 'UART2_TX_3V3', 'GND': 'GND', 'A': 'NAV_RX_P', 'B': 'NAV_RX_N', 'VCC': '+3V3', 'EP': 'GND'}, nc=['R'],
           at=(9.4, 79.0), rot=0, mpn='THVD1450DRBR', mfr='Texas Instruments')
    dec('+3V3', 'U29', 'VCC')
    b.block('FSYNC fan-out')
    b.part('U30', '74xGxx:74LVC2G34', '74LVC2G34GW', 'Package_TO_SOT_SMD:SOT-363_SC-70-6', {('1', '3'): 'FSYNC_RX', '6': 'FSYNC_B1', '4': 'FSYNC_B2', '2': 'GND', '5': '+3V3'}, at=(35.9, 97.2), rot=0, mpn='74LVC2G34GW,125', mfr='Nexperia')
    dec('+3V3', 'U30', '5')
    b.R('33', 'FSYNC_B1', 'FSYNC_A', near=('U30', '6'))
    b.R('33', 'FSYNC_B2', 'FSYNC_B', near=('U30', '4'))

    def sh(ref, name, m, at, rot, nc=()):
        b.part(ref, 'Connector_Generic_MountingPin:Conn_01x04_MountingPin', name, 'Connector_JST:JST_SH_BM04B-SRSS-TB_1x04-1MP_P1.00mm_Vertical', {**m, 'MP': 'GND'}, nc=nc, at=at, rot=rot,
               mpn='BM04B-SRSS-TB(LF)(SN)', mfr='JST', desc='SH 1.0 mm 4 way top entry header')
    sh('J8', 'FSYNC CAM4-A', {'1': 'FSYNC_A', ('2', '3'): 'GND'}, (41.9, 96.4), 0, nc=['4'])
    sh('J9', 'FSYNC CAM4-B', {'1': 'FSYNC_B', ('2', '3'): 'GND'}, (61.0, 86.6), 90, nc=['4'])
    b.block('J12 service UART to RK-PWR')
    sh('J12', 'SERVICE UART', {'1': 'SVC_3V3', '2': 'SUP_TX_3V3', '3': 'SUP_RX_3V3', '4': 'GND'}, (61.0, 94.6), 90)
    b.R('100', 'SUP_RX_3V3', 'UART5_TX_3V3', at=(57.55, 92.0), rot=270)
    # RK-PWR stays on when the kit is off. R119 is 100k and R120 is not fitted, so that J12 cannot feed the switched off 3.3 V rail.
    b.R('100k', 'SUP_TX_3V3', '+3V3', at=(57.55, 94.3), rot=270)
    b.R('100', 'SVC_3V3', '+3V3', at=(57.55, 96.6), rot=90, dnp=True)

    # ================================================================ mechanical and test
    b.sheet('Mechanical and test', 'Mounting holes, fiducials and test points.')
    b.block('Mounting')
    m25 = 'MountingHole:MountingHole_2.7mm_M2.5_Pad_Via'
    b.hole(3.3, 3.3, 'GND', m25); b.hole(60.7, 3.3, 'GND', m25)
    b.hole(3.1, 146.8, 'CHASSIS', m25); b.hole(60.9, 146.8, 'CHASSIS', m25)
    so = make_footprint('MountingHole_2.7mm_M2.5_Standoff', [('', 'np_thru_hole', 'circle', 0, 0, 2.7, 2.7, 2.7)], (4.6, 4.6), (4.8, 4.8), desc='M2.5 clearance hole for a 10 mm board to board standoff', smd=False)
    b.part('H5', 'Mechanical:MountingHole', 'M2.5 standoff to carrier', so, {}, at=(29.80, 63.21), silk=False)
    b.keepout([(27.0, 60.8), (32.6, 60.8), (32.6, 66.0), (27.0, 66.0)], ['F.Cu', 'B.Cu'], pour=False)
    b.fiducials([(9.6, 2.6), (61.9, 41.0), (2.6, 138.6)])
    b.block('Test points')
    for x0, y0, x1, y1 in ((38.0, 99.2, 45.8, 100.6), (34.0, 101.1, 45.2, 102.4), (56.9, 82.8, 58.3, 90.4), (56.6, 99.0, 63.6, 100.5), (43.6, 1.8, 55.2, 5.2)):
        b.no_parts([(x0, y0), (x1, y1)], 'top')          # room for labels
    # net, position, label, label offset, justification
    for n, at, t, (dx, dy), ju in TESTPOINTS:
        b.TP(n, at=at)
        b.text(t, at[0] + dx, at[1] + dy, .8, justify=ju)
    layout(b, pad)
    stored_routes(b)
    return b


def routes():
    path = os.path.join(HERE, 'routes.json')
    return json.load(open(path)) if os.path.exists(path) else {}


def stored_routes(b):
    """Positions of the automatically placed parts and the tracks found by route.py, so that every build gives the same board.
    Run route.py again after every change of parts, nets or positions. Delete routes.json to place from the start."""
    r = routes()
    if not r:
        return
    for p in b.parts:
        if p.at is None and p.ref in r['place']:
            x, y, p.rot = r['place'][p.ref]
            p.at = (x, y)
    for net, layer, x1, y1, x2, y2, w in r['tracks']:
        b.track(net, [(x1, y1), (x2, y2)], w, layer)
    for net, x, y, d, drill in r['vias']:
        b.via(net, x, y, d, drill)
    if not r['tracks']:
        return
    # Nothing is left for the autorouter. An empty session file lets "kigen.build --reuse-route" skip it.
    tmp = os.path.join(SCR, 'kigen', b.name)
    os.makedirs(tmp, exist_ok=True)
    with open(os.path.join(tmp, 'b.ses'), 'w') as f:
        f.write('(session b (base_design b) (placement (resolution um 10)) (was_is) (routes (resolution um 10) '
                '(parser (host_cad "KiCad\'s Pcbnew") (host_version "10")) (library_out) (network_out)))\n')


def _dedupe(pts):
    return [p for i, p in enumerate(pts) if not i or math.dist(p, pts[i - 1]) > 1e-3]


def chamfer(pts, c=0.7):
    """Cut right angle corners of a centre line with 45 degree pieces."""
    pts = _dedupe(pts)
    out = [pts[0]]
    for a, p, q in zip(pts, pts[1:], pts[2:]):
        la, lb = math.dist(a, p), math.dist(p, q)
        ua, ub = ((a[0] - p[0]) / la, (a[1] - p[1]) / la), ((q[0] - p[0]) / lb, (q[1] - p[1]) / lb)
        if abs(ua[0] * ub[0] + ua[1] * ub[1]) < 1e-6:
            k = min(c, la * .5, lb * .5)
            out += [(p[0] + ua[0] * k, p[1] + ua[1] * k), (p[0] + ub[0] * k, p[1] + ub[1] * k)]
        else:
            out.append(p)
    return _dedupe(out + [pts[-1]])


def layout(b, pad):
    """Hand made copper: connector fan-out, all differential pairs, pours."""
    log = b.pair_log = {}

    def pair(net, geo, layer, start, pts, end, c=0.7):
        """Coupled pair net_P / net_N along the centre line pts. start and end are (P position, N position)."""
        w, g = geo
        path = chamfer(pts, c)
        hs = (w + g) / 2

        def side(p, n, u, v):
            dx, dy = v[0] - u[0], v[1] - u[1]
            return 1 if (p[0] - n[0]) * -dy + (p[1] - n[1]) * dx > 0 else -1
        s0, s1 = side(*start, path[0], path[1]), side(*end, path[-2], path[-1])
        if s0 != s1:
            raise ValueError(f'{net}: P and N cross between the two ends')
        P = _dedupe([start[0]] + _offset(path, s0 * hs) + [end[0]])
        N = _dedupe([start[1]] + _offset(path, -s0 * hs) + [end[1]])
        ln = [sum(math.dist(p, q) for p, q in zip(r, r[1:])) for r in (P, N)]
        log.setdefault(net, []).append((round(ln[0], 2), round(ln[1], 2), layer))
        b.track(net + '_P', P, w, layer); b.track(net + '_N', N, w, layer)
        return P[-1], N[-1]

    def two(ref, p, n):
        return pad(ref, p), pad(ref, n)

    # ---------------------------------------------------------------- port 1, I210 to switch
    ip = dict(D=(50, 49), C=(53, 52), B=(55, 54), A=(58, 57))
    mid = lambda e: (e[0][0] + e[1][0]) / 2
    for k in 'DCBA':
        s, t = two('U1', *ip[k]), two('T5', *MAG1[k][0])
        ym, xt, yt = (s[0][1] + s[1][1]) / 2, mid(t), t[0][1] - 1.1
        way1 = {'D': [(54.6, ym), (54.6, 58.75), (xt, 58.75)], 'C': [(55.4, ym), (55.4, 58.38), (xt, 58.38 + 55.4 - xt)]}.get(k, [(xt, ym)])
        pair(f'IM_{k}', MDI, 'F.Cu', s, [(s[0][0] + .75, ym)] + way1 + [(xt, yt)], t)
        s, e = two('T5', *MAG1[k][1]), two('U2', *PORT[1]['ABCD'.index(k)])
        xs, ys, xe, ye = mid(s), s[0][1] + 1.1, mid(e), e[0][1] - 1.0
        row, xy = {'D': (71.6, 0), 'C': (72.3, 121.4), 'B': (73.0, 122.55), 'A': (73.7, 123.7)}[k]     # horizontal run, then 45 degrees on the line x + y = xy
        way1 = [(xs, row), (xe, row + xs - xe)] if k == 'D' else [(xs, row), (xy - row, row), (xe, xy - xe)]
        pair(f'P1{k}', MDI, 'F.Cu', s, [(xs, ys)] + way1 + [(xe, ye)], e)
    b.keepout([(T5[0] - 8.2, T5[1] - 3.5), (T5[0] + 8.2, T5[1] - 3.5), (T5[0] + 8.2, T5[1] + 3.5), (T5[0] - 8.2, T5[1] + 3.5)], ['F.Cu'], vias=False, pour=False)     # no signals under the magnetics
    # ---------------------------------------------------------------- ports 2 to 4 around the left side of the switch
    for k, x0, row0 in ((4, 30.4, None), (3, 26.4, 72.1), (2, 22.4, 68.9)):
        for i, q in enumerate('ABCD'):
            s = two('U2', *PORT[k][i])
            m = ((s[0][0] + s[1][0]) / 2, (s[0][1] + s[1][1]) / 2)
            xc = x0 + i
            t = two(f'T{k - 1}', *{'A': (12, 11), 'B': (8, 7), 'C': (6, 5), 'D': (2, 1)}[q])
            xt, yt = (t[0][0] + t[1][0]) / 2, t[0][1]
            head = [(m[0] - 1.0, m[1]), (xc, m[1])] if k == 4 else [(m[0], m[1] - 1.0), (m[0], row0 + .8 * i), (xc, row0 + .8 * i)]
            row = {2: 97.9 + .8 * i, 3: 117.0 + .8 * i, 4: (119.2, 118.6, 117.8, 117.0)[i]}[k]
            pair(f'P{k}{q}', MDI, 'F.Cu', s, head + _jog(xc, xt, row) + [(xt, yt - 1.1)], t)
    for i, q in enumerate('ABCD'):
        s = two('U2', *PORT[5][i])
        ym, xc = (s[0][1] + s[1][1]) / 2, 53.0 + i
        t = two('T4', *{'A': (12, 11), 'B': (8, 7), 'C': (6, 5), 'D': (2, 1)}[q])
        xt, yt = (t[0][0] + t[1][0]) / 2, t[0][1]
        pair(f'P5{q}', MDI, 'F.Cu', s, [(s[0][0] + 1.0, ym), (xc, ym)] + _jog(xc, xt, (99.9, 99.9, 99.9, 99.1)[i]) + [(xt, yt - 1.1)], t)
    # ---------------------------------------------------------------- cable side of the magnetics
    way = {2: dict(A=[(None, 116.0), (4.5, None), (4.5, 133.2), (10.2, None)], B=[(None, 116.4), (11.6, None), (11.6, 132.6), (14.325, None)], C=[(None, 121.0), (9.175, None)],
                   D=[(None, 115.5), (13.35, None), (13.35, 131.8), (15.825, None)]),
           3: dict(A=[(None, 134.6), (23.2, None)], B=[(None, 134.0), (27.325, None)], C=[(None, 133.6), (22.175, None)], D=[]),
           4: dict(A=[(None, 134.6), (36.2, None)], B=[], C=[(None, 133.8), (35.175, None)], D=[(None, 134.4), (41.825, None)]),
           5: dict(A=[(None, 115.5), (50.8, None), (50.8, 132.6), (49.2, None)], B=[], C=[(None, 121.0), (51.5, None), (51.5, 129.0), (48.175, None)], D=[(None, 116.4), (59.5, None), (59.5, 132.6), (54.825, None)])}
    for k in (2, 3, 4, 5):
        jr, tr, jx = JNAME[k][0], f'T{k - 1}', JX[k]
        for n in ('3', '8'):
            x, y = pad(jr, n)
            v = (x if n == '3' else x - .075, y - 1.3)              # the jack footprint allows no track below its body, so the shield pins go up to a via
            b.track('CHASSIS', [(x, y), v], .2); b.via('CHASSIS', *v)
        for q, (lp, ln), (jp, jn), off in (('A', (13, 14), (1, 2), -2.3), ('B', (17, 18), (6, 7), 1.825), ('C', (19, 20), (4, 5), -3.325), ('D', (23, 24), (9, 10), 3.325)):
            s, e = two(tr, lp, ln), two(jr, jp, jn)
            xs, ys = (s[0][0] + s[1][0]) / 2, s[0][1]
            net, lay, xe = f'L{k}{q}', 'F.Cu', jx + off
            pts = [(xs, ys + 1.2)]
            if q == 'C':
                lay = 'B.Cu'
                for n, p in ((net + '_P', s[0]), (net + '_N', s[1])):
                    v = (p[0], p[1] + 1.55)
                    b.track(n, [p, v], MDI[0], 'F.Cu'); b.via(n, *v)
                s = tuple((p[0], p[1] + 1.55) for p in s)
                pts = [(xs, ys + 2.3)]
            x, y = pts[0]
            for px, py in way[k][q]:
                x, y = (px if px is not None else x), (py if py is not None else y)
                pts.append((x, y))
            yend = {'A': 135.6, 'B': 138.6, 'C': 135.3, 'D': 138.6}[q]
            if abs(x - xe) > 1e-6:
                xj = xe
                pts += [(x, yend - 1.2 - abs(xj - x)), (xj, yend - 1.2)]
            pts.append((xe, yend))
            if q in 'BD':
                pair(net, MDI, lay, s, pts, e)
            elif q == 'A':        # P hops under N to swap sides at the connector
                v1, v2 = (jx - 2.62, 136.7), (jx - 1.53, 136.7)
                P, N = net + '_P', net + '_N'
                pair(net, MDI, lay, s, pts, (v1, (jx - 2.075, 136.1)))
                b.via(P, *v1); b.via(P, *v2)
                b.track(P, [v1, v2], MDI[0], 'B.Cu')
                b.track(P, [v2, (e[0][0], 137.3), e[0]], MDI[0])
                b.track(N, [(jx - 2.075, 136.1), e[1]], MDI[0])
            else:                 # C comes up from the bottom layer, P to the left of N, and P crosses over N
                v1, v2 = (jx - 3.95, 136.2), (jx - 3.62, 138.6)
                pair(net, MDI, lay, s, pts, (v1, (jx - 3.18, 136.2)))
                P, N = net + '_P', net + '_N'
                b.via(P, *v1); b.via(N, *v2)
                b.track(N, [(jx - 3.18, 136.2), (jx - 3.18, 137.6), v2], MDI[0], 'B.Cu')
                b.track(N, [v2, e[1]], MDI[0])
                b.track(P, [v1, (e[0][0], 137.1), e[0]], MDI[0])
    # ---------------------------------------------------------------- PCIe
    xg = 39.3
    def gap(p, n):
        a, c = two('J1', p, n)
        return a, c, (a[1] + c[1]) / 2
    a, c, y = gap('Z29', 'Z28')
    e = pair('PCIE_TXC', NECK, 'F.Cu', (a, c), [(xg, y), (40.55, y)], ((40.65, y + .16), (40.65, y - .16)))
    pair('PCIE_TXC', PCI, 'F.Cu', e, [(40.65, y), (41.45, y), (41.45, U1[1] - 2.0), (41.75, U1[1] - 2.0)], (pad('C902', 1), pad('C901', 1)), c=.4)
    s = two('U1', 21, 20)
    pair('PCIE_TX', PCI, 'F.Cu', (pad('C902', 2), pad('C901', 2)), [(43.62, U1[1] - 2.0), (43.85, U1[1] - 2.0)], s)
    a, c, y = gap('Z33', 'Z32')
    e = pair('PCIE_CLK', NECK, 'F.Cu', (a, c), [(xg, y), (40.55, y)], ((40.65, y + .16), (40.65, y - .16)))
    v = ((41.3, 47.62), (41.3, 46.82))
    pair('PCIE_CLK', PCI, 'F.Cu', e, [(40.65, y), (40.85, y)], v)
    s = two('U1', 26, 25)
    w_ = ((43.4, 49.15), (43.4, 48.35))
    pair('PCIE_CLK', PCI, 'B.Cu', v, [(41.8, 47.3), (42.0, 47.3), (42.7, 48.65), (42.9, 48.65)], w_)
    pair('PCIE_CLK', PCI, 'F.Cu', w_, [(43.75, 48.55), (43.9, 48.5)], s)
    for n, q in (('PCIE_CLK_P', v[0]), ('PCIE_CLK_N', v[1]), ('PCIE_CLK_P', w_[0]), ('PCIE_CLK_N', w_[1])):
        b.via(n, *q)
    a, c, y = gap('Z37', 'Z36')
    e = pair('PCIE_RX', NECK, 'F.Cu', (a, c), [(xg, y), (40.55, y)], ((40.65, y + .16), (40.65, y - .16)))
    pair('PCIE_RX', PCI, 'F.Cu', e, [(40.65, y), (42.4, y), (42.4, U1[1] - .5), (43.9, U1[1] - .5)], two('U1', 24, 23), c=.5)
    # ---------------------------------------------------------------- CAN pairs on the bottom layer
    for i, ((x, y), xc) in enumerate(zip(CAN, (1.0, 1.95, 3.45, 9.85, 11.85))):
        u = f'U1{i}'
        h, l = pad(u, 17), pad(u, 16)
        vh, vl = (x - .35, y + 3.55), (x - 1.15, y + 3.55)
        for n, p, q in ((f'CAN{i}_CH', h, vh), (f'CAN{i}_CL', l, vl)):
            b.track(n, [p, (p[0], y + 3.0), q], .15); b.via(n, *q)
        xf, ye = CANX[i], 60.9
        ch, cl = pad(f'L1{i}', 1), pad(f'L1{i}', 2)
        eh, el = (ch[0], ye), (cl[0], ye)
        pts = [((vh[0] + vl[0]) / 2, y + 4.1), ((vh[0] + vl[0]) / 2, y + 4.9), (xc, y + 4.9)]
        if abs(xc - pts[0][0]) < .01:
            pts = pts[:2]
        ym = (59.2, 58.3, 57.4, 58.3, 57.4)[i]     # the pair that travels furthest right turns first
        if abs(xc - xf) > .01:
            pts += [(xc, ym), (xf, ym)]
        pts.append((xf, 60.3))
        _raw(b, f'CAN{i}_CH', f'CAN{i}_CL', chamfer(pts, .5), vh, vl, eh, el)
        for n, p, q in ((f'CAN{i}_CH', eh, ch), (f'CAN{i}_CL', el, cl)):
            b.via(n, *p); b.track(n, [p, q], .15)
    # ---------------------------------------------------------------- supply pins 13 and 14 of U11 and U12, between the edge and the bus pairs
    x, y = CAN[1]
    b.track('+3V3', [pad('U11', 14), (x - 2.45, y + 2.4)], .25); b.via('+3V3', x - 2.45, y + 2.4)
    b.track('+5V', [pad('U11', 13), (x - 3.25, y + 1.0), (x - 3.25, y + 3.6), (x - 2.83, y + 4.02), pad('C123', 1)], .25)
    x, y = CAN[2]
    b.track('+3V3', [pad('U12', 14), pad('C130', 1), (1.98, 38.0), (2.65, 38.0)], .25); b.via('+3V3', 2.65, 38.0)
    b.track('GND', [pad('C130', 2), (1.97, 38.95), (2.7, 38.95)], .25); b.via('GND', 2.7, 38.95)
    b.track('+5V', [pad('U12', 13), (.85, y + 1.0), (.85, 39.6), (1.1, 39.85), (3.2, 39.85), pad('C128', 1), pad('C129', 1)], .25)
    # ---------------------------------------------------------------- switch node of U5
    # A track of PG_M2C cuts the pour of SW_1V2 in two. route.py joins the parts on the bottom with one via at each end. This is the second via at each end.
    for old, new in (((40.65, 63.0), (41.2, 63.2)), ((39.3, 63.15), (38.7, 63.15))):
        b.via('SW_1V2', *new, .6, .3)
        b.track('SW_1V2', [old, new], .6)
        b.track('SW_1V2', [old, new], .6, 'B.Cu')
    # ---------------------------------------------------------------- connector fan-out
    fanout(b, pad)
    # ---------------------------------------------------------------- ground vias under the exposed pads
    x, y = U2
    b.via_grid('GND', x - 4.2, y - 4.2, x + 4.2, y + 4.2, 1.4, .5, .25)
    b.via_grid('GND', U1[0] - 1.2, U1[1] - 1.2, U1[0] + 1.2, U1[1] + 1.2, 1.2, .5, .25)
    for x, y in CAN:
        b.via_grid('GND', x - 1.0, y - 1.0, x + 1.0, y + 1.0, 1.0, .5, .25)
    for r in ('U21', 'U22', 'U23', 'U24', 'U25', 'U26'):
        x, y = b.by_ref[r].at
        b.via('GND', x, y - .4); b.via('GND', x, y + .4)
    x, y = b.by_ref['U29'].at
    b.via('GND', x, y - .6); b.via('GND', x, y + .6)
    # ---------------------------------------------------------------- planes and pours
    b.zone('GND', 'In1.Cu', clearance=.2)
    b.zone('GND', 'In4.Cu', clearance=.2)
    b.zone('GND', 'F.Cu', clearance=.2)
    b.zone('GND', 'B.Cu', clearance=.2)
    # outline of the CHASSIS copper, 1.5 mm to other copper on every layer in the top view, see check_isolation.py
    chs = [(.5, 108.4), (20.3, 108.4), (20.3, 114.6), (15.1, 115.2), (14.1, 116.5), (14.1, 126.6), (49.9, 126.6), (49.9, 116.5), (48.9, 115.2), (45.3, 114.6), (45.3, 108.4), (63.5, 108.4), (63.5, 149.5), (.5, 149.5)]
    for l in ('F.Cu', 'In1.Cu', 'In4.Cu', 'B.Cu'):
        b.zone('CHASSIS', [l], poly=chs, priority=9, clearance=.5)
    # no pour in the 1.5 mm gap on any layer, and no signal in the right part of it
    gap15 = [(63.5, 106.9), (43.8, 106.9), (43.8, 115.9), (47.0, 116.45), (47.2, 117.2), (48.4, 117.2), (48.4, 125.1), (15.6, 125.1), (15.6, 117.2), (16.6, 117.2), (17.0, 116.5), (21.8, 115.95), (21.8, 106.9), (.5, 106.9)]
    cu = ['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu']
    b.keepout(chs[:12] + gap15, cu, tracks=False, vias=False)
    b.keepout([(43.8, 106.9), (63.5, 106.9), (63.5, 108.3), (45.2, 108.3), (45.2, 114.6), (43.8, 114.6)], cu, pour=False)
    x, y = U2
    b.zone('+1V2', ['In2.Cu'], poly=[(33.2, 61.8), (41.0, 61.8), (41.0, 70.0), (x + 10.2, 73.6), (x + 10.2, y + 13.2), (x - 10.2, y + 13.2), (x - 10.2, 73.6), (33.2, 70.0)], priority=4, solid=False)
    b.zone('+1V2A', ['In3.Cu'], poly=[(38.9, 67.5), (43.0, 67.5), (x + 12.4, 73.6), (x + 12.4, y + 9.4), (x - 10.2, y + 9.4), (x - 10.2, 73.6), (38.9, 70.5)], priority=4)
    b.zone('+3V3', ['In3.Cu'], poly=[(.6, .6), (63.4, .6), (63.4, 104.6), (20.8, 104.6), (20.8, 101.0), (.6, 101.0), (.6, 60.0), (.6, 59.0), (34.0, 59.0), (34.0, 94.4), (x + 13.4, 94.4), (x + 13.4, 72.6), (46.0, 68.0), (34.3, 68.0), (34.3, 58.7), (.6, 58.7)]
           if False else [(.6, .6), (63.4, .6), (63.4, 104.6), (20.8, 104.6), (20.8, 101.0), (.6, 101.0)], priority=2)
    b.zone('+12V_FMC', ['In2.Cu'], poly=[(23.0, 49.2), (41.4, 49.2), (41.4, 8.4), (48.0, 8.4), (54.0, 6.6), (60.4, 6.6), (60.4, 11.2), (46.6, 12.2), (46.6, 63.9), (44.8, 63.9), (44.8, 60.9), (21.2, 60.9), (21.2, 63.8), (18.4, 63.8), (18.4, 50.4), (23.0, 50.4)], priority=4)
    b.zone('+5V', ['In2.Cu'], poly=[(.6, 7.0), (16.8, 7.0), (16.8, 50.0), (17.8, 50.0), (17.8, 59.6), (.6, 59.6)], priority=3)
    ring = 10.6
    b.zone('+2V5', ['B.Cu'], poly=[(22.6, 62.0), (26.6, 62.0), (26.6, 69.4), (32.6, 73.4), (x + ring, 73.4), (x + ring, y + 8.2), (x + 5.4, y + 8.2), (x + 5.4, y - 5.4), (x - 5.4, y - 5.4), (x - 5.4, y + 5.4),
                                   (x + 5.0, y + 5.4), (x + 5.0, y + 8.2), (32.4, y + 8.2), (32.4, 74.6), (22.6, 69.8)], priority=4)
    # ---------------------------------------------------------------- net classes
    cable = [f'L{k}*' for k in (2, 3, 4, 5)] + [f'BS{k}' for k in (2, 3, 4, 5)] + [f'CT{k}_{p}' for k in (2, 3, 4, 5) for p in (15, 16, 21, 22)] + ['CHASSIS']
    b.netclass('LINE', cable, width=.2, clearance=.15)
    b.netclass('PCIE', ['PCIE_TX*', 'PCIE_RX*', 'PCIE_CLK_*'], width=.17, clearance=.125, dp_width=.17, dp_gap=.15)
    b.netclass('MDI', ['IM_*'] + [f'P{k}{q}_*' for k in PORT for q in 'ABCD'], width=.12, clearance=.15, dp_width=.12, dp_gap=.17)
    b.netclass('SUPPLY', ['+12V_FMC', '+12V_NAV', 'SW_3V3', 'SW_5V', 'SW_1V2'], width=.4, clearance=.15, via=.6, drill=.3)
    b.netclass('RAIL', ['+3V3', '+5V', '+1V2', '+1V2A', '+2V5', 'V_ADJ', '+0V9_I210', '+1V5_I210'], width=.25, clearance=.15)
    b.stitching(pitch=4.0)
    # ---------------------------------------------------------------- silkscreen
    b.text('RK-NET rev A', 32.0, 2.2, 1.5, bold=True)
    b.text('THIS SIDE FACES', 49.4, 3.0, .9)
    b.text('THE CARRIER', 49.4, 4.4, .9)
    b.text('J6 RADAR CAN', 5.6, 98.2, .9, bold=True)
    b.text('J7 NAV', 15.6, 98.2, .9, bold=True)
    b.text('J8 FSYNC A', 41.9, 99.9, .8)
    b.text('J9 FSYNC B', 57.6, 86.6, .8, rot=90)
    b.text('J12 SERVICE', 60.2, 99.7, .8)
    b.text('RK-NET rev A', 32.0, 131.0, 1.5, layer='B.SilkS', bold=True)
    b.text('BOTTOM, FACES THE BOX FLOOR', 32.0, 133.2, .9, layer='B.SilkS')
    b.text('CHASSIS SIDE OF THE MAGNETICS', 32.0, 122.0 - 4.6, .8)


def _jog(xc, xt, row):
    """Vertical at xc, change to xt around y = row, as 45 degree or as a horizontal run."""
    d = xt - xc
    if abs(d) < 1e-6:
        return []
    if abs(d) < 1.5:
        return [(xc, row), (xt, row + abs(d))]
    return [(xc, row), (xt, row)]


def _raw(b, nh, nl, path, a0, b0, a1, b1, w=.15, g=.25):
    hs = (w + g) / 2
    s = 1 if (a0[0] - b0[0]) * -(path[1][1] - path[0][1]) + (a0[1] - b0[1]) * (path[1][0] - path[0][0]) > 0 else -1
    b.track(nh, [a0] + _offset(path, s * hs) + [a1], w, 'B.Cu')
    b.track(nl, [b0] + _offset(path, -s * hs) + [b1], w, 'B.Cu')


def fanout(b, pad):
    """Dog bone every used J1 pad to a via between the pads. Ground pads share vias."""
    P = 1.27
    p1 = b.by_ref['J1']
    pos = {q.num: xform(q.x, q.y, p1.at, p1.rot, p1.side) for q in p1.fp.pads if q.num}
    net = {k: p1.nets.get(k) for k in pos}
    x0, y0 = min(v[0] for v in pos.values()), min(v[1] for v in pos.values())

    def idx(v):
        return round((v[0] - x0) / P), round((v[1] - y0) / P)
    used = {}
    ban = set()
    zc = idx(pos['Z28'])[0]
    for a in ('Z28', 'Z32', 'Z36'):
        r = idx(pos[a])[1]
        for i in range(zc, zc + 3):
            ban.add((i + .5, r + .5))
    pcie = {'PCIE_TXC_N', 'PCIE_TXC_P', 'PCIE_CLK_N', 'PCIE_CLK_P', 'PCIE_RX_N', 'PCIE_RX_P'}

    def tie(k, s):
        x, y = x0 + s[0] * P, y0 + s[1] * P
        if s not in used:
            b.via(net[k], x, y, .5, .25)
        used[s] = net[k]
        b.track(net[k], [pos[k], (x, y)], .25 if net[k] == 'GND' or net[k][0] == '+' else .15)
    # nets that leave J1 on the top layer and need no via there, found by route.py
    flat = {'FMC_3V3_UNUSED', 'FMC_VIO_B_UNUSED'} | set(routes().get('flat', []))
    sig = [k for k in pos if net[k] and net[k] != 'GND' and net[k] not in pcie | flat]
    left = ('SPI', 'CAN_', 'PPS', 'SW_INT', '+12V')
    for k in sorted(sig, key=lambda k: idx(pos[k])):
        i, j = idx(pos[k])
        sx = -1 if net[k].startswith(left) else 1
        for dx, dy in ((sx, 1), (sx, -1), (-sx, 1), (-sx, -1)):
            s = (i + dx * .5, j + dy * .5)
            if s not in ban and used.get(s, net[k]) == net[k]:
                tie(k, s); break
        else:
            raise ValueError(f'no via site for {k}')
    gnd = [k for k in pos if net[k] == 'GND']
    todo = set(gnd)
    around = {}
    for k in gnd:
        i, j = idx(pos[k])
        for dx in (-.5, .5):
            for dy in (-.5, .5):
                s = (i + dx, j + dy)
                if s not in ban and used.get(s, 'GND') == 'GND':
                    around.setdefault(s, set()).add(k)
    while todo:
        s = max(around, key=lambda q: (len(around[q] & todo), -q[0], -q[1]))
        got = around[s] & todo
        if not got:
            raise ValueError(f'no ground via for {sorted(todo)}')
        for k in sorted(got):
            tie(k, s)
        todo -= got
