"""RK-NAV: dual antenna GNSS receiver, IMU, PPS and camera trigger board of the VisionSense RK1 roof kit.

The board lies in the neck of the pod, below the lidar. All parts are on top, inside a metal cover. The three cable connectors
J1, J2 and J3 are on the underside and point down, because the neck has 18 mm above the board and 48 mm below it.

Coordinates in mm, x right, y down, origin at the top-left corner. Marks in comments:
  [HM]  Septentrio mosaic-G5 Hardware Manual v1.1.1 (28 May 2025), copy in the SparkFun documentation repository,
        docs/assets/component_documentation/mosaic-g5_hardware_manual_v1.1.1.pdf. Section numbers follow.
  [LIB] pin table of the KiCad or Antmicro library symbol.
  [WEB] value read in a web search excerpt of the maker's datasheet, not in the full document.
  [MEM] value from general knowledge, to be checked against the datasheet.
"""
import math
import os
import re
import shutil
import sys

from kigen import Board, libs, make_footprint, make_symbol, stackups
from kigen.build import SCR

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ calculations used for part values


def _K(k):
    a, b = 1.0, math.sqrt(1 - k * k)
    for _ in range(40):
        a, b = (a + b) / 2, math.sqrt(a * b)
    return math.pi / 2 / a


def cpwg(w, s, h, er):
    """Impedance of a coplanar waveguide with ground (conformal mapping, zero copper thickness)."""
    k = w / (w + 2 * s)
    k3 = math.tanh(math.pi * w / 4 / h) / math.tanh(math.pi * (w + 2 * s) / 4 / h)
    a = _K(k) / _K(math.sqrt(1 - k * k))
    b = _K(k3) / _K(math.sqrt(1 - k3 * k3))
    e = (1 + er * b / a) / (1 + b / a)
    return 60 * math.pi / math.sqrt(e) / (a + b)


def ipc2221(i, dt=20, oz=1.0, inner=False):
    """Track width in mm for a current in A (IPC-2221)."""
    area = (i / ((0.024 if inner else 0.048) * dt ** 0.44)) ** (1 / 0.725)   # mil^2
    return area / (1.378 * oz) * 0.0254


CALC = {
    # 4L stack-up: 0.2104 mm prepreg, er 4.4, F.Cu to In1. Core 1.065 mm to In2.
    # Without copper thickness and solder mask this formula is too high. check_rk_nav.py solves the field with both: about 46 ohm.
    'rf_line_thin_ohm': cpwg(0.38, 0.25, 0.2104, 4.4),
    # pin of the SMA jack through the board: coaxial line of the 1.5 mm hole in a 3.8 mm opening, er 4.5, and its mismatch at 1.6 GHz
    'sma_pin_ohm': 60 / math.sqrt(4.5) * math.log(3.8 / 1.5),
    'sma_pin_return_loss_db': -20 * math.log10(math.pi * 1.6e9 * 1.6e-3 / (299.8e6 / math.sqrt(4.5)) * abs(50 / (60 / math.sqrt(4.5) * math.log(3.8 / 1.5)) - 60 / math.sqrt(4.5) * math.log(3.8 / 1.5) / 50)),
    'vpre': 0.8 * (1 + 40.2 / 10),                                 # TPS62933F, 0.8 V reference [WEB]
    'v3v3a': 0.8 * (1 + 11.5 / 3.65),                              # TPS7A91, 0.8 V reference [WEB]
    'uvlo_start': 300e3 * (1.21 / 49.9e3 - 0.7e-6) + 1.21,         # EN 1.21 V rising, 0.7 uA pull-up [WEB]
    'uvlo_stop': 300e3 * (1.17 / 49.9e3 - 2.1e-6) + 1.17,          # EN 1.17 V falling [WEB], 1.4 uA hysteresis [MEM]
    'ripple_a': 4.016 * (1 - 4.016 / 11.6) / (3.3e-6 * 1.2e6),
    'buck_ss_ms': 0.8 * 22e-9 / 5.5e-6 * 1e3,
    'ldo_ss_ms': 0.8 * 470e-9 / 6.2e-6 * 1e3,
    'lc_khz': 1 / (2 * math.pi * math.sqrt(2.2e-6 * 10e-6)) / 1e3,  # 2 x 10 uF, taken as half value at 12 V
    'vin_sense_ratio': (100 + 15) / 15,
    # crystal: CL 8 pF, 3 pF stray assumed. ESR 150 ohm at one distributor, 200 ohm at another [WEB]; 200 ohm used. C0 3 pF [MEM].
    'xtal_load_pf': 2 * (8 - 3.0),
    'xtal_gmcrit_ma_v': 4 * 200 * (2 * math.pi * 16e6) ** 2 * ((3 + 8) * 1e-12) ** 2 * 1e3,   # limit 1.5 mA/V [MEM]
    'w_0A6_mm': ipc2221(0.6), 'w_0A6_inner_mm': ipc2221(0.6, oz=0.43, inner=True),
}

# ------------------------------------------------------------------ parts that are in neither library


def mosaic_g5():
    """Septentrio mosaic-G5 P3H, order code 410502. Pin numbers, names, functions: [HM] section 4 figure and tables.
    Pad size and position: [HM] section 3.2 drawing (22.8 x 16.4 mm body, 0.8 x 1.5 mm edge pads at 1.2 mm pitch,
    1.1 mm square ground pads at 1.5 mm pitch). Solder mask opening 0.05 mm larger than the pads: [HM] section 6.7.1."""
    left = [('2', 'ANT_1', 'passive'), ('5', 'ANT_2', 'passive'), ('54', 'VANT', 'power_in'), None,
            ('44', 'VDD_3V3', 'power_in'), ('45', 'VDD_3V3', 'power_in'), None,
            ('7', '~{RST_IN}', 'input'), None,
            ('9', 'RXD1', 'input'), ('10', 'TXD1', 'output'), None,
            ('29', 'RXD2', 'input'), ('25', 'TXD2', 'output'), ('26', '~{RTS2}', 'output'), ('28', '~{CTS2}', 'input'), None,
            ('12', 'USB_DP', 'bidirectional'), ('13', 'USB_DN', 'bidirectional'), ('14', 'USB_VBUS', 'passive')]
    right = [('42', 'PPS1', 'output'), ('43', 'PPS2', 'output'), None,
             ('39', 'EVENTA', 'input'), ('40', 'EVENTB', 'input'), None,
             ('52', 'GPIO1', 'bidirectional'), ('53', 'GPIO2', 'bidirectional'), None,
             ('47', 'REF_O', 'passive'), ('48', 'REF_I', 'passive'), None,
             ('51', 'VREF_O', 'passive'), ('50', 'VREF_I', 'passive'), None] + \
            [(str(n), 'Reserved', 'no_connect') for n in (8, 15, 16, 18, 19, 20)]
    bottom = [(str(n), 'GND', 'power_in') for n in (1, 3, 4, 6, 11, 17, 21, 27, 34, 41, 46, 49)] + [('G', 'GND_PADS', 'power_in')]
    top = [(str(n), 'Reserved', 'no_connect') for n in (22, 23, 24, 30, 31, 32, 33, 35, 36, 37, 38)]
    pads = []
    for n in range(1, 16):
        pads.append((str(n), 'smd', 'rect', 8.4 - 1.2 * (n - 1), -7.15, 0.8, 1.5))
    for n in range(16, 28):
        pads.append((str(n), 'smd', 'rect', -10.35, -6.6 + 1.2 * (n - 16), 1.5, 0.8))
    for n in range(28, 43):
        pads.append((str(n), 'smd', 'rect', -8.4 + 1.2 * (n - 28), 7.15, 0.8, 1.5))
    for n in range(43, 55):
        pads.append((str(n), 'smd', 'rect', 10.35, 6.6 - 1.2 * (n - 43), 1.5, 0.8))
    for y in (-3.75, -2.25, 2.25, 3.75):
        for x in (-5.25, -3.75, -2.25, -0.75, 0.75, 2.25, 3.75, 5.25):
            pads.append(('G', 'smd', 'rect', x, y, 1.1, 1.1))
    for y in (-0.75, 0.75):
        for x in (-6.75, -5.25, 5.25, 6.75):
            pads.append(('G', 'smd', 'rect', x, y, 1.1, 1.1))
    fp = make_footprint('Septentrio_mosaic-G5_22.8x16.4mm', [tuple(round(v, 3) if isinstance(v, float) else v for v in p) for p in pads],
                        body=(22.8, 16.4), courtyard=(23.4, 17.0), pin1=(10.6, -8.9),
                        desc='mosaic-G5 LGA, 54 edge pads and 40 ground pads, drawn from Hardware Manual v1.1.1 section 3.2')
    path = libs.MADE_FP['Septentrio_mosaic-G5_22.8x16.4mm']
    s = open(path, encoding='utf-8').read()
    s = s.replace('(attr smd)', '(attr smd)\n\t(solder_mask_margin 0.05)', 1)
    open(path, 'w', encoding='utf-8').write(s)
    make_symbol('mosaic-G5-P3H', left=left, right=right, top=top, bottom=bottom, fp=fp, width=45.72,
                desc='Dual antenna multi-band GNSS receiver module with heading', mpn='410502', mfr='Septentrio',
                datasheet='Septentrio mosaic-G5 Hardware Manual v1.1.1')
    return 'local:mosaic-G5-P3H', fp


def sma_down():
    """KiCad footprint SMA_Amphenol_132134_Vertical, unchanged except for the 3D model: the library has none for the 132134, so the
    model of the 132134-11 is shown. It has the same flange, legs and pad pattern."""
    src = str(libs.find_footprint('Connector_Coaxial:SMA_Amphenol_132134_Vertical'))
    name = 'SMA_Amphenol_132134_Vertical_model11'
    s = open(src, encoding='utf-8').read()
    s = s.replace('"SMA_Amphenol_132134_Vertical"', f'"{name}"')
    s, n = re.subn(r'SMA_Amphenol_132134_Vertical\.step', 'SMA_Amphenol_132134-11_Vertical.step', s)
    assert n == 1, n
    return _local(name, s)


LAND = dict(length=55.6, width=1.2, centre=0.9)            # bare ground strip for the metal cover, distance of its centre line from the edge


def cover_land():
    """Bare gold plated ground strip on both sides of the board. The metal cover presses on the top one through a conductive gasket."""
    w, h = LAND['length'], LAND['width']
    name = f'Cover_Land_{w:g}x{h:g}mm'
    box = ''.join(f'(fp_line (start {x0:g} {y0:g}) (end {x1:g} {y1:g}) (stroke (width 0.05) (type solid)) (layer "{side}.CrtYd"))\n' for side in 'FB' for x0, y0, x1, y1 in
                  ((-w / 2, -h / 2, w / 2, -h / 2), (w / 2, -h / 2, w / 2, h / 2), (w / 2, h / 2, -w / 2, h / 2), (-w / 2, h / 2, -w / 2, -h / 2)))
    f = '(effects (font (size 0.8 0.8) (thickness 0.12)))'
    return _local(name, f'(footprint "{name}" (version 20260206) (generator "kigen") (generator_version "10.0") (layer "F.Cu") (descr "Ground strip for a metal cover, no solder paste")\n'
                  f'(property "Reference" "REF**" (at 0 -2 0) (layer "F.SilkS") {f})\n(property "Value" "{name}" (at 0 2 0) (layer "F.Fab") {f})\n(attr smd exclude_from_pos_files exclude_from_bom)\n{box}'
                  + ''.join(f'(pad "1" smd rect (at 0 0) (size {w:g} {h:g}) (layers "{side}.Cu" "{side}.Mask") (zone_connect 2))\n' for side in 'FB') + ')\n')


def _local(name, text):
    import os
    d = f'{libs.LOCAL}/local.pretty'
    os.makedirs(d, exist_ok=True)
    path = f'{d}/{name}.kicad_mod'
    open(path, 'w', encoding='utf-8').write(text)
    libs.MADE_FP[name] = path
    return f'local:{name}'


# ------------------------------------------------------------------ placement anchors
GX, GY = 33.6, 19.8            # GNSS module centre
XJ3, XJ2, YJ = 33.1, 44.9, 5.7  # SMA centres, underside. Two nuts of 9.2 mm over the corners fit side by side with 2.6 mm between them
PIN_OPEN = 1.9                 # radius of the plane opening around the SMA centre pin
IX, IY = 30.0, 33.0            # IMU centre: 3 mm from the board centre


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


def stored_route():
    """rk-nav.ses is the autorouter session of this board. With it "kigen.build --reuse-route" gives the same tracks again. Without
    --reuse-route the build makes a new route. Then copy the new session b.ses from the kigen work folder to rk-nav.ses."""
    ses = os.path.join(HERE, 'rk-nav.ses')
    if '--reuse-route' in sys.argv and os.path.exists(ses):
        os.makedirs(os.path.join(SCR, 'kigen', 'rk-nav'), exist_ok=True)
        shutil.copyfile(ses, os.path.join(SCR, 'kigen', 'rk-nav', 'b.ses'))


def build():
    filled_vias()
    stored_route()
    b = Board('rk-nav', 'RK-NAV GNSS heading, IMU and time base', (60, 60), layers=4, stackup='4L', date='2026-12-25', rev='A',
              desc='Dual antenna GNSS, IMU, PPS and 30 Hz camera trigger with an RS-422 link to RK-NET',
              notes=['Input 12 V nominal through J1, below 0.3 A.',
                     'GNSS and IMU run from +3V3A, logic and line drivers from +3V3D.',
                     'GNSS PPS disciplines the microcontroller timer. FSYNC is looped back to GNSS event input A.',
                     'J1, J2 and J3 are on the underside. A metal cover sits on the bare ground strip around the top side.'])
    P = lambda *a, **k: b.part(*a, **k)
    b.rail('+12V', 'VIN', 'VIN_FLT', 'VPRE', '+3V3D', '+3V3A', '+3V3_IMU', 'GND')
    # RF class first: 0.38 mm track with a 0.25 mm gap. About 46 ohm with solder mask, see check_rk_nav.py. Ordered as 50 ohm, the board maker tunes the width
    b.netclass('RF', ['RF_MAIN', 'RF_HEAD'], width=0.38, clearance=0.25)
    b.netclass('Supply12', ['+12V', 'VIN_F', 'VIN', 'VIN_FLT'], width=0.6, clearance=0.2, via=0.6, drill=0.3)
    b.netclass('Switch', ['SW'], width=0.4, clearance=0.2)
    b.netclass('Supply3', ['VPRE', '+3V3D', '+3V3A', '+3V3_IMU', 'VANT', 'VDDA'], width=0.3, clearance=0.15)

    # ================================================================ sheet 1
    b.sheet('Power', 'J1 brings 12 V. PTC, TVS and series diode protect the board. A forced continuous buck makes 4.0 V, '
                     'two linear regulators make the digital and the low noise 3.3 V rails.')
    b.block('Input protection and filter')
    P('F1', 'Device:Polyfuse', '1.1A hold 33V', 'Fuse:Fuse_1812_4532Metric', {'2': '+12V', '1': 'VIN_F'}, at=(30.6, 54.2), rot=0,
      mpn='1812L110/33MR', mfr='Littelfuse', desc='Resettable fuse 1.1 A hold, 1.95 A trip, 33 V')
    P('D1', 'Diode:SMAJ15A', 'SMAJ15A', 'Diode_SMD:D_SMA', {'1': 'VIN_F', '2': 'GND'}, at=(23.9, 54.6), rot=180,
      mpn='SMAJ15A', mfr='Littelfuse', desc='TVS 15 V stand-off, 24.4 V clamp')
    P('D2', 'Device:D_Schottky', 'PMEG3010CEJ', 'Diode_SMD:D_SOD-323F', {'2': 'VIN_F', '1': 'VIN'}, at=(21.6, 50.6), rot=0,
      mpn='PMEG3010CEJ,115', mfr='Nexperia', desc='Schottky 30 V 1 A, reverse polarity protection')
    b.C('1u 50V X7R', 'VIN', size='0805', at=(18.3, 51.0), rot=270)
    P('L1', 'Device:L', '2u2 4A', 'ant:L_Bourns-SRP3212A', {'1': 'VIN_FLT', '2': 'VIN'}, at=(15.0, 51.2), rot=0,
      mpn='SRP3212A-2R2M', mfr='Bourns', desc='Input filter inductor 2.2 uH')
    b.block('Buck converter 12 V to 4.0 V, 1.2 MHz')
    P('U1', 'Regulator_Switching:TPS62933F', 'TPS62933F', pins={'VIN': 'VIN_FLT', 'GND': 'GND', 'EN': 'BUCK_EN', 'RT': 'GND', 'SS': 'BUCK_SS',
      'BST': 'BUCK_BST', 'SW': 'SW', 'FB': 'BUCK_FB'}, at=(10.0, 42.6), rot=90, mpn='TPS62933FDRLR', mfr='Texas Instruments',
      desc='30 V 3 A buck, forced continuous conduction, RT to ground = 1.2 MHz')
    b.C('100n 50V X7R', 'VIN_FLT', at=(10.5, 44.45), rot=0)
    b.C('10u 50V X7R', 'VIN_FLT', size='1206', at=(10.3, 46.3), rot=0)
    b.C('10u 50V X7R', 'VIN_FLT', size='1206', at=(10.3, 48.8), rot=0)
    b.R('300k 1%', 'VIN_FLT', 'BUCK_EN', at=(7.6, 44.2), rot=90)
    b.R('49.9k 1%', 'BUCK_EN', 'GND', at=(6.5, 44.2), rot=90)
    b.C('22n 25V X7R', 'BUCK_SS', at=(8.0, 40.35), rot=180)
    b.C('100n 50V X7R', 'BUCK_BST', 'SW', at=(10.28, 40.3), rot=0)
    P('L2', 'Device:L', '3u3 3.5A', 'ant:L_Bourns-SRP4020TA', {'1': 'SW', '2': 'VPRE'}, at=(13.4, 37.4), rot=0,
      mpn='SRP4020TA-3R3M', mfr='Bourns', desc='Buck inductor 3.3 uH, 76 mohm max')
    b.C('22u 10V X7R', 'VPRE', size='1206', at=(18.9, 36.7), rot=0)
    b.C('22u 10V X7R', 'VPRE', size='1206', at=(18.9, 39.2), rot=0)
    b.R('40.2k 1%', 'VPRE', 'BUCK_FB', at=(7.7, 42.6), rot=0)
    b.R('10k 1%', 'BUCK_FB', 'GND', at=(7.7, 41.6), rot=180)
    b.block('Digital rail +3V3D')
    P('U2', 'Regulator_Linear:TLV75533PDBV', 'TLV75533', pins={'IN': 'VPRE', 'EN': 'VPRE', 'GND': 'GND', 'OUT': '+3V3D'}, nc=('NC',),
      at=(19.7, 32.2), rot=90, mpn='TLV75533PDBVR', mfr='Texas Instruments', desc='LDO 3.3 V 500 mA')
    b.C('1u 16V X7R', 'VPRE', size='0603', at=(22.2, 34.5), rot=270)
    b.C('10u 10V X7R', '+3V3D', size='0805', at=(19.8, 29.1), rot=0)
    b.block('Low noise rail +3V3A')
    P('U3', 'Regulator_Linear:TPS7A91', 'TPS7A9101', pins={'IN': 'VPRE', 'OUT': '+3V3A', 'FB': 'LDOA_FB', '#4': 'GND', '#11': 'GND', 'PG': '3V3A_PG',
      'SS_CTRL': 'GND', 'EN': '3V3A_EN', 'NR/SS': 'LDOA_NR'}, at=(11.2, 29.6), rot=180, mpn='TPS7A9101DSKR', mfr='Texas Instruments',
      desc='1 A low noise LDO, adjustable')
    b.C('10u 10V X7R', 'VPRE', size='0805', at=(7.5, 31.3), rot=180)
    b.C('22u 10V X7R', '+3V3A', size='1206', at=(15.5, 31.6), rot=0)
    b.C('470n 16V X7R', 'LDOA_NR', size='0603', near=('U3', 'NR/SS'))
    b.R('11.5k 1%', '+3V3A', 'LDOA_FB', near=('U3', 'FB'))
    b.R('3.65k 1%', 'LDOA_FB', 'GND', near=('U3', 'FB'))
    b.C('10n 25V X7R', '+3V3A', 'LDOA_FB', near=('U3', 'FB'))
    b.R('10k', '+3V3D', '3V3A_EN', near=('U6', '26'))
    b.R('10k', '+3V3D', '3V3A_PG', near=('U6', '17'))
    b.block('Test points and power LED')
    for i, (n, x, y) in enumerate([('VIN_FLT', 3.0, 47.6), ('VPRE', 3.0, 37.6), ('+3V3D', 23.4, 30.4), ('+3V3A', 3.0, 27.0), ('GND', 3.0, 35.0), ('GND', 57.0, 12.8)]):
        b.TP(n, at=(x, y))
    P('D3', 'Device:LED', 'green', 'LED_SMD:LED_0603_1608Metric', {'2': '+3V3D', '1': 'LED_PWR'}, at=(56.6, 16.2), rot=180,
      mpn='LTST-C190KGKT', mfr='Lite-On', desc='Power LED', silk=False)
    b.R('1k', 'LED_PWR', 'GND', at=(53.6, 16.2), rot=0)

    # ================================================================ sheet 2
    b.sheet('GNSS receiver', 'mosaic-G5 P3H with two antenna inputs. All pin data from the Hardware Manual v1.1.1. '
                             'The module has no backup supply pin; it keeps its ephemeris in its own flash memory.')
    b.block('Receiver module')
    sym, fp = mosaic_g5()
    P('U4', sym, 'mosaic-G5 P3H', fp, {'ANT_1': 'RF_MAIN', 'ANT_2': 'RF_HEAD', 'VANT': 'VANT', 'VDD_3V3': '+3V3A', '~{RST_IN}': 'GNSS_nRST',
      'RXD1': 'GNSS_RXD1', 'TXD1': 'GNSS_TXD1', 'RXD2': 'GNSS_RXD2', 'TXD2': 'GNSS_TXD2', 'PPS1': 'GNSS_PPS1', 'EVENTA': 'GNSS_EVENTA', 'EVENTB': 'GNSS_EVENTB',
      'GPIO1': 'GNSS_GPIO1', 'GPIO2': 'GNSS_GPIO2', 'REF_O': 'GNSS_REF', 'REF_I': 'GNSS_REF', 'VREF_O': 'GNSS_VREF', 'VREF_I': 'GNSS_VREF',
      'GND': 'GND', 'G': 'GND'}, nc=('12', '13', '14', '26', '28', '43'), at=(GX, GY), rot=0)
    b.block('Module supply')
    b.C('22u 10V X7R', '+3V3A', size='1206', at=(47.9, 24.0), rot=0)
    b.C('22u 10V X7R', '+3V3A', size='1206', at=(47.9, 26.5), rot=0)
    b.C('100n 16V X7R', '+3V3A', at=(46.4, 22.2), rot=0)
    b.C('100p 50V C0G', '+3V3A', at=(46.4, 21.1), rot=0)
    b.block('Antenna supply filter')
    P('FB1', 'Device:FerriteBead', '600R 0.5A', 'Inductor_SMD:L_0603_1608Metric', {'1': '+3V3A', '2': 'VANT'}, at=(49.9, 14.2), rot=180,
      mpn='BLM18AG601SN1D', mfr='Murata', desc='Ferrite bead 600 ohm at 100 MHz')
    b.C('10u 10V X7R', 'VANT', size='0805', at=(47.3, 16.1), rot=0)
    b.C('100n 16V X7R', 'VANT', at=(47.0, 14.2), rot=0)
    b.C('100p 50V C0G', 'VANT', at=(47.0, 13.1), rot=0)
    b.block('Antenna connectors')
    sma = sma_down()
    P('J2', 'Connector:Conn_Coaxial', 'SMA MAIN', sma, {'1': 'RF_MAIN', '2': 'GND'}, at=(XJ2, YJ), side='bottom', silk=False, mpn='132134', mfr='Amphenol RF',
      desc='SMA jack, straight, through hole, 50 ohm, on the underside')
    P('J3', 'Connector:Conn_Coaxial', 'SMA HEADING', sma, {'1': 'RF_HEAD', '2': 'GND'}, at=(XJ3, YJ), side='bottom', silk=False, mpn='132134', mfr='Amphenol RF',
      desc='SMA jack, straight, through hole, 50 ohm, on the underside')
    for ref, net, x, r in (('D4', 'RF_MAIN', XJ2 + .485, 0), ('D5', 'RF_HEAD', XJ3 - .485, 180)):
        P(ref, 'Device:D_TVS', 'SESD0402X1BN', 'Diode_SMD:D_0402_1005Metric', {'1': net, '2': 'GND'}, at=(x, YJ + 1.65), rot=r,
          mpn='SESD0402X1BN-0010-098', mfr='Littelfuse', desc='ESD diode 0.10 pF, named in the mosaic-G5 Hardware Manual appendix C')
    b.block('Reset, PPS and status')
    b.R('10k', '+3V3A', 'GNSS_nRST', at=(26.0, 9.9), rot=0)
    b.R('33', 'GNSS_PPS1', 'GNSS_PPS', near=('U4', '42'))
    b.R('10k', 'GNSS_PPS', 'GND', near=('U9', '3'))
    for d, r, net, y, t in (('D6', 'GNSS_LED1', 'GNSS_GPIO1', 18.3, 'GNSS position LED'), ('D7', 'GNSS_LED2', 'GNSS_GPIO2', 20.4, 'GNSS RTK LED')):
        P(d, 'Device:LED', 'green', 'LED_SMD:LED_0603_1608Metric', {'2': r, '1': net}, at=(56.6, y), rot=180, mpn='LTST-C190KGKT', mfr='Lite-On', desc=t, silk=False)
        b.R('1k', '+3V3A', r, at=(53.6, y), rot=0)
    b.block('Event input buffer, no back-feeding when +3V3A is off')
    P('U5', '74xGxx:74LVC2G34', '74LVC2G34', 'Package_TO_SOT_SMD:SOT-363_SC-70-6', {'1': 'FSYNC', '6': 'GNSS_EVENTA', '3': 'PPS_SYN', '4': 'GNSS_EVENTB',
      'VCC': '+3V3A', 'GND': 'GND'}, at=(39.4, 31.0), rot=90, mpn='SN74LVC2G34DCKR', mfr='Texas Instruments', desc='Dual buffer with Ioff')
    b.C('100n 16V X7R', '+3V3A', near=('U5', 'VCC'))

    # ================================================================ sheet 3
    b.sheet('Microcontroller', 'STM32G474CET3. TIM2 captures GNSS PPS and IMU data-ready and makes FSYNC and the hold-over PPS on one 32-bit time base.')
    b.block('STM32G474CET3')
    P('U6', 'ant:STM32G474CET6', 'STM32G474CET3', 'Package_QFP:LQFP-48_7x7mm_P0.5mm', {
        '#1': '+3V3D', '#5': 'HSE_IN', '#6': 'HSE_OUT', '#7': 'NRST', '#8': 'GNSS_PPS', '#9': 'IMU_INT1', '#10': 'FSYNC_MCU', '#11': 'PPS_SYN',
        '#12': 'IMU_nCS', '#13': 'SPI_SCK_MCU', '#14': 'IMU_MISO', '#15': 'SPI_MOSI_MCU', '#16': 'VIN_SENSE', '#17': '3V3A_PG', '#18': 'IMU_INT2_MCU',
        '#19': 'GND', '#20': 'VDDA', '#21': 'VDDA', '#22': 'USART3_TX', '#23': 'GND', '#24': '+3V3D', '#25': 'USART3_RX', '#26': '3V3A_EN',
        '#27': 'LED_SYNC', '#28': 'LED_FAULT', '#31': 'LINK_TX', '#32': 'LINK_RX', '#35': 'GND', '#36': '+3V3D', '#37': 'SWDIO', '#38': 'SWCLK',
        '#39': 'I2C_SCL', '#40': 'USART2_TX', '#41': 'USART2_RX', '#42': 'GNSS_nRST', '#44': 'I2C_SDA', '#45': 'BOOT0', '#46': 'PPS_SEL', '#47': 'GND',
        '#48': '+3V3D'}, nc=('#2', '#3', '#4', '#29', '#30', '#33', '#34', '#43'), at=(28.0, 42.7), rot=270,
      mpn='STM32G474CET3', mfr='STMicroelectronics', desc='Cortex-M4F 170 MHz, 512 KB flash, -40 to 125 °C')
    b.block('MCU supply')
    for p in ('24', '36', '48', '1'):
        b.C('100n 16V X7R', '+3V3D', near=('U6', p))
    b.C('10u 10V X7R', '+3V3D', size='0805', near=('U6', '36'))
    P('FB2', 'Device:FerriteBead', '600R 0.3A', 'Inductor_SMD:L_0402_1005Metric', {'1': '+3V3D', '2': 'VDDA'}, near=('U6', '21'),
      mpn='BLM15AG601SN1D', mfr='Murata', desc='Ferrite bead 600 ohm at 100 MHz')
    b.C('1u 16V X7R', 'VDDA', size='0603', near=('U6', '21'))
    b.C('100n 16V X7R', 'VDDA', near=('U6', '20'))
    b.block('Crystal, reset and boot')
    P('Y1', 'Device:Crystal_GND24', '16MHz', 'Crystal:Crystal_SMD_2016-4Pin_2.0x1.6mm', {'1': 'HSE_IN', '3': 'HSE_OUT', '2': 'GND', '4': 'GND'},
      at=(28.4, 36.0), rot=180, mpn='ABM11W-16.0000MHZ-8-D1X-T3', mfr='Abracon', desc='Crystal 16 MHz, 8 pF, 10 ppm, -40 to 85 C')
    b.C('10p 50V C0G', 'HSE_IN', at=(30.85, 35.07), rot=0)
    b.C('10p 50V C0G', 'HSE_OUT', at=(25.75, 36.5), rot=180)
    b.C('100n 16V X7R', 'NRST', near=('U6', '7'))
    b.R('10k', 'BOOT0', 'GND', near=('U6', '45'))
    P('JP1', 'Jumper:SolderJumper_2_Open', 'BOOT', 'Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm', {'1': '+3V3D', '2': 'BOOT0'}, at=(35.8, 36.5), rot=0,
      desc='Bridge during reset to start the ROM loader')
    P('J4', 'Connector:Conn_ARM_JTAG_SWD_10', 'SWD', 'Connector_PinHeader_1.27mm:PinHeader_2x05_P1.27mm_Vertical_SMD', {'1': '+3V3D', '2': 'SWDIO', '4': 'SWCLK',
      '3': 'GND', '5': 'GND', '9': 'GND', '10': 'NRST'}, nc=('6', '7', '8'), at=(53.6, 31.4), rot=0, mpn='FTSH-105-01-L-DV', mfr='Samtec', desc='SWD header 1.27 mm')
    b.block('Pulse per second selection')
    P('U9', 'ant:74LVC1G157-Q100_SOT457', '74LVC1G157', 'Package_TO_SOT_SMD:SC-74-6_1.55x2.9mm_P0.95mm', {'I0': 'GNSS_PPS', 'I1': 'PPS_SYN', 'S': 'PPS_SEL',
      'Y': 'PPS_OUT', 'VCC': '+3V3D', 'GND': 'GND'}, at=(44.6, 32.2), rot=0, mpn='74LVC1G157GV-Q100', mfr='Nexperia', desc='2-input multiplexer')
    b.C('100n 16V X7R', '+3V3D', near=('U9', 'VCC'))
    b.R('10k', 'PPS_SEL', 'GND', near=('U9', 'S'))
    b.R('10k', 'PPS_SYN', 'GND', near=('U5', '3'))
    b.R('33', 'FSYNC_MCU', 'FSYNC', near=('U6', '10'))
    b.R('10k', 'FSYNC', 'GND', near=('U5', '1'))
    b.TP('PPS_OUT', at=(47.8, 35.0))
    b.TP('FSYNC', at=(41.6, 35.0))
    b.TP('GND', at=(44.7, 35.2))
    b.block('GNSS serial ports')
    b.R('1k', 'USART3_TX', 'GNSS_RXD1', near=('U6', '22'))
    b.R('33', 'GNSS_TXD1', 'USART3_RX', at=(20.7, 13.4), rot=90)
    b.R('1k', 'USART2_TX', 'GNSS_RXD2', near=('U6', '40'))
    b.R('33', 'GNSS_TXD2', 'USART2_RX', near=('U4', '25'))
    b.block('Supply monitor')
    b.R('100k 1%', 'VIN_FLT', 'VIN_SENSE', at=(15.1, 48.5), rot=0)
    b.R('15k 1%', 'VIN_SENSE', 'GND', near=('U6', '16'))
    b.C('100n 16V X7R', 'VIN_SENSE', near=('U6', '16'))
    b.block('Status LEDs')
    for d, net, y, c, m, t in (('D8', 'LED_SYNC', 22.5, 'green', 'LTST-C190KGKT', 'Time lock LED'), ('D9', 'LED_FAULT', 24.6, 'red', 'LTST-C190KRKT', 'Fault LED')):
        P(d, 'Device:LED', c, 'LED_SMD:LED_0603_1608Metric', {'2': net + '_A', '1': net}, at=(56.6, y), rot=180, mpn=m, mfr='Lite-On', desc=t, silk=False)
        b.R('1k', '+3V3D', net + '_A', at=(53.6, y), rot=0)

    # ================================================================ sheet 4
    b.sheet('IMU and temperature', 'Six axis IMU on SPI1. Data-ready line 1 goes to a TIM2 capture input, line 2 to TIM5 capture or to the 32 kHz clock output.')
    b.block('IMU')
    P('U7', 'Sensor_Motion:IIM-42652', 'IIM-42652', 'Package_LGA:Bosch_LGA-14_3x2.5mm_P0.5mm', {'1': 'IMU_MISO', '4': 'IMU_INT1', '5': '+3V3_IMU', '6': 'GND', '7': 'GND',
      '8': '+3V3_IMU', '9': 'IMU_INT2', '12': 'IMU_nCS', '13': 'IMU_SCK', '14': 'IMU_MOSI'}, nc=('2', '3', '10', '11'), at=(IX, IY), rot=0,
      mpn='IIM-42652', mfr='TDK InvenSense', desc='Six axis IMU, industrial grade')
    P('FB3', 'Device:FerriteBead', '600R 0.3A', 'Inductor_SMD:L_0402_1005Metric', {'1': '+3V3A', '2': '+3V3_IMU'}, at=(33.6, 31.0), rot=180,
      mpn='BLM15AG601SN1D', mfr='Murata', desc='Ferrite bead 600 ohm at 100 MHz')
    b.C('2u2 10V X7R', '+3V3_IMU', size='0603', at=(33.7, 32.6), rot=0)
    b.C('100n 16V X7R', '+3V3_IMU', at=(33.0, 34.0), rot=0)
    b.C('10n 25V X7R', '+3V3_IMU', near=('U7', '5'))
    b.R('10k', '+3V3_IMU', 'IMU_nCS', near=('U7', '12'))
    b.R('33', 'SPI_SCK_MCU', 'IMU_SCK', at=(21.9, 39.3), rot=90)
    b.R('33', 'SPI_MOSI_MCU', 'IMU_MOSI', at=(21.9, 41.6), rot=270)
    b.R('1k', 'IMU_INT2', 'IMU_INT2_MCU', near=('U7', '9'))
    b.block('Board temperature')
    P('U8', 'Sensor_Temperature:TMP102xxDRL', 'TMP102', 'Package_TO_SOT_SMD:SOT-563', {'SCL': 'I2C_SCL', 'SDA': 'I2C_SDA', 'V+': '+3V3D', 'GND': 'GND', 'ADD0': 'GND'},
      nc=('ALERT',), at=(24.75, 33.4), rot=0, mpn='TMP102AIDRLR', mfr='Texas Instruments', desc='I2C temperature sensor, address 0x48')
    b.C('100n 16V X7R', '+3V3D', near=('U8', 'V+'))
    b.R('4.7k', '+3V3D', 'I2C_SCL', near=('U6', '39'))
    b.R('4.7k', '+3V3D', 'I2C_SDA', near=('U6', '44'))

    # ================================================================ sheet 5
    b.sheet('Cable link', 'J1 to RK-NET. RS-422 levels. RX is terminated here, TX, PPS and FSYNC are terminated on RK-NET with 120 ohm and '
                          'two 680 ohm bias resistors per pair.')
    b.block('J1 to RK-NET')
    J1 = {'1': '+12V', '2': 'GND', '3': 'TX_P', '4': 'TX_N', '5': 'RX_P', '6': 'RX_N', '7': 'PPS_P', '8': 'PPS_N', '9': 'FSYNC_P', '10': 'FSYNC_N'}
    P('J1', 'Connector_Generic:Conn_02x05_Top_Bottom', 'NAV', 'Connector_Molex:Molex_Nano-Fit_105310-xx10_2x05_P2.50mm_Vertical', J1, at=(36.0, 51.5), rot=90, side='bottom', silk=False,
      mpn='105310-2210', mfr='Molex', desc='Nano-Fit 2x5 vertical header, natural colour, gold, same part as RK-NET J7, on the underside')
    b.block('Data link transceiver')
    P('U10', 'Interface_UART:THVD1451D', 'THVD1451', pins={'VCC': '+3V3D', 'GND': 'GND', 'R': 'LINK_RX', 'D': 'LINK_TX', 'Y': 'TX_P', 'Z': 'TX_N', 'A': 'RX_P', 'B': 'RX_N'},
      at=(40.0, 40.6), rot=270, mpn='THVD1451DR', mfr='Texas Instruments', desc='Full duplex RS-485/422 transceiver 50 Mbit/s')
    b.C('100n 16V X7R', '+3V3D', near=('U10', 'VCC'))
    b.R('100 1%', 'RX_P', 'RX_N', size='0603', near=('U10', 'A'))
    b.block('PPS and FSYNC line drivers')
    for u, sig, x, t in (('U11', 'PPS', 46.0, 'PPS'), ('U12', 'FSYNC', 52.0, 'FSYNC')):
        P(u, 'Interface_UART:THVD1450D', 'THVD1450', pins={'VCC': '+3V3D', 'GND': 'GND', 'DI': {'PPS': 'PPS_OUT', 'FSYNC': 'FSYNC'}[sig], 'DE': '+3V3D', '~{RE}': '+3V3D',
          'A': sig + '_P', 'B': sig + '_N'}, nc=('RO',), at=(x, 40.6), rot=270, mpn='THVD1450DR', mfr='Texas Instruments',
          desc='RS-485/422 transceiver used as line driver')
        b.C('100n 16V X7R', '+3V3D', near=(u, 'VCC'))
    b.C('10u 10V X7R', '+3V3D', size='0805', at=(56.6, 37.6), rot=90)
    b.block('ESD protection')
    for i, (p, x, y) in enumerate((('RX', 36.6, 46.9), ('PPS', 40.7, 46.9), ('TX', 44.8, 46.9), ('FSYNC', 48.9, 46.9))):
        P(f'D{10 + i}', 'Diode:SM712_SOT23', 'SM712', 'Package_TO_SOT_SMD:SOT-23', {'1': p + '_P', '2': p + '_N', '3': 'GND'}, at=(x, y), rot=90,
          mpn='SM712-02HTG', mfr='Littelfuse', desc='RS-485 TVS +12/-7 V')

    # ================================================================ mechanics, copper
    for x, y in ((5, 5), (55, 5), (5, 55), (55, 55)):
        b.hole(x, y)
    b.block('Ground strip for the cover')
    land, c = cover_land(), LAND['centre']
    for x, y, rot in ((30, c, 0), (30, 60 - c, 0), (c, 30, 90), (60 - c, 30, 90)):
        P('H', 'Mechanical:MountingHole_Pad', 'COVER LAND', land, {'1': 'GND'}, at=(x, y), rot=rot, silk=False, desc='Bare ground strip for the metal cover, part of the board')
        for i in range(-9, 10):
            b.via('GND', *((x + 3 * i, y) if rot == 0 else (x, y + 3 * i)), 0.5, 0.25)
    b.fiducials([(3.4, 11.5), (56.6, 47.5), (12.5, 56.8)])
    rf_copper(b)
    power_copper(b)
    b.zone('GND', 'In1.Cu', clearance=0.2)
    b.zone('+3V3D', 'In2.Cu', clearance=0.2)
    b.zone('GND', 'In2.Cu', poly=[(0.3, 0.3), (59.7, 0.3), (59.7, 11.4), (0.3, 11.4)], priority=2)
    b.zone('+3V3A', 'In2.Cu', poly=[(7.0, 22.5), (20.5, 22.5), (20.5, 11.8), (52.0, 11.8), (52.0, 17.3), (54.4, 17.3), (54.4, 21.4), (52.0, 21.4), (52.0, 28.2), (41.8, 28.2), (41.8, 33.0), (33.4, 33.0), (33.4, 28.0), (16.6, 28.0), (16.6, 33.2), (7.0, 33.2)], priority=1)
    b.zone('GND', ['F.Cu', 'B.Cu'], clearance=0.2)
    b.stitching(pitch=4)

    # ================================================================ silkscreen
    b.text('RK-NAV  REV A', 16.6, 3.0, 1.35, bold=True)
    b.text('GNSS, IMU, TIME BASE', 16.6, 5.0, 0.8)
    b.text('VisionSense RK1  2026-12', 16.6, 6.8, 0.8)
    b.text('J3 HEADING', 24.6, 8.6, 0.8)
    b.text('J2 MAIN', 52.4, 9.6, 0.8)
    b.text('J1 NAV LINK (BELOW)', 42.0, 56.6, 0.8)
    for t, x, y, h in (('J3 HEADING', 33.1, 11.0, 1.0), ('FRONT ANTENNA', 33.1, 12.5, 0.8), ('J2 MAIN', 44.9, 11.0, 1.0), ('REAR ANTENNA', 44.9, 12.5, 0.8), ('J1 NAV LINK TO RK-NET J7', 41.0, 44.2, 0.9),
                       ('12 V  RS-422', 41.0, 45.6, 0.8), ('1', 32.4, 51.5, 0.9), ('RK-NAV  REV A  UNDERSIDE', 14.0, 15.7, 1.0), ('CONNECT CABLES BEFORE MOUNTING', 14.0, 18.4, 0.7)):
        b.text(t, x, y, h, layer='B.SilkS')
    b.text('SWD', 53.6, 27.0, 0.8)
    for t, y in (('PWR', 16.2), ('FIX', 18.3), ('RTK', 20.4), ('SYN', 22.5), ('FLT', 24.6)):
        b.text(t, 51.4, y, 0.8)
    for t, x, y in (('VIN', 5.0, 47.6), ('4V0', 5.0, 37.6), ('3V3D', 23.0, 31.6), ('3V3A', 5.4, 27.0), ('GND', 5.0, 35.0), ('GND', 57.0, 11.4),
                    ('FSYNC', 41.6, 36.4), ('PPS', 47.8, 36.3), ('GND', 44.7, 36.5), ('BOOT', 35.8, 38.0)):
        b.text(t, x, y, 0.7)
    # references that the automatic label placer has no room for, and pin 1 marks of the two headers
    for t, x, y, a in (('D11', 42.8, 46.9, 90), ('D12', 46.9, 46.9, 90), ('U11', 49.1, 40.6, 90), ('1', 34.4, 49.9, 0), ('1', 49.6, 28.9, 0)):
        b.text(t, x, y, 0.7, rot=a)
    return b


def circle(x, y, r, n=32):
    return [(round(x + r * math.cos(2 * math.pi * i / n), 3), round(y + r * math.sin(2 * math.pi * i / n), 3)) for i in range(n)]


def rf_copper(b):
    """50 ohm tracks from the SMA pins to the module, ground via fence, plane openings around the SMA pins."""
    yp = GY - 7.15                                # antenna pad row of the module
    y0 = YJ + 2.23                                # the 45 degree part starts here: 0.25 mm gap to the ground leg of the jack
    lines = {'RF_MAIN': (XJ2, GX + 7.2), 'RF_HEAD': (XJ3, GX + 3.6)}
    legs = [(xj + i * 2.54, YJ + k * 2.54) for xj in (XJ2, XJ3) for i in (-1, 1) for k in (-1, 1)]
    segs = []
    for net, (xj, xm) in lines.items():
        d = abs(xj - xm)
        pts = [(xj, YJ), (xj, y0), (xm, y0 + d), (xm, yp)]
        b.track(net, pts, 0.38, 'F.Cu')
        segs += list(zip(pts, pts[1:]))

    def dist(x, y):
        o = 99
        for (ax, ay), (bx, by) in segs:
            dx, dy = bx - ax, by - ay
            t = max(0, min(1, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
            o = min(o, math.hypot(x - ax - t * dx, y - ay - t * dy))
        return o
    fence = []
    for net, (xj, xm) in lines.items():
        s = 1 if xm > xj else -1
        n = 0.7071
        for side in (-1, 1):                      # both sides of the 45 degree part, 1.0 mm from its centre line
            for t in range(0, 6):
                d = 0.4 + t * 1.1
                x, y = xj + s * d * n, y0 + d * n
                fence.append((round(x + side * s * n, 2), round(y - side * n, 2)))
    for y in (2.4, 3.6, 4.8, 6.0, 7.2, 8.4, 9.6, 10.8):
        fence.append((39.0, y))                   # wall between the two inputs
    for x, y in ((37.4, 9.4), (40.6, 9.4), (37.6, 4.2), (40.4, 4.2), (37.6, 6.7), (40.4, 6.7), (29.0, 5.7), (49.0, 5.7), (XJ3, 2.6), (XJ2, 2.6)):
        fence.append((x, y))
    done = []
    for x, y in fence:
        if dist(x, y) > 0.88 and y < yp - 1.05 and all(math.hypot(x - a, y - c) > 0.62 for a, c in done) and all(math.hypot(x - a, y - c) > 1.5 for a, c in legs):
            if any(math.hypot(x - xj, y - YJ) < PIN_OPEN + 0.3 for xj in (XJ2, XJ3)):
                continue
            done.append((x, y))
            b.via('GND', x, y, 0.5, 0.25)
    for xj in (XJ3, XJ2):
        # opening in the planes around the centre pin, so that the pin runs as a short coaxial line inside the four ground legs
        b.keepout(circle(xj, YJ, PIN_OPEN), ['In1.Cu', 'In2.Cu', 'B.Cu'])
        b.keepout(circle(xj, YJ, 1.45), ['F.Cu'], tracks=False, vias=False)
    # no tracks on the bottom under the metal flanges of the jacks and below the antenna tracks
    b.keepout([(28.4, 1.8), (49.6, 1.8), (49.6, 11.7), (28.4, 11.7)], ['B.Cu'], vias=False, pour=False)
    b.zone('GND', ['F.Cu'], poly=[(36.9, 2.0), (41.1, 2.0), (41.1, 9.2), (49.4, 9.2), (43.3, 13.4), (35.5, 13.4), (35.5, 11.0), (28.6, 9.2), (36.9, 9.2)], priority=5, clearance=0.25, solid=True)
    for xj, s in ((XJ2, 1), (XJ3, -1)):           # ground side of the ESD diodes goes straight into the ground leg of the jack
        b.track('GND', [(xj + s * .97, YJ + 1.65), (xj + s * 2.2, YJ + 2.3)], 0.5, 'F.Cu')
    b.no_parts([(26, 0), (52, 0), (52, 11.0), (26, 11.0)])
    # module ground pads: a via in the middle of every group of four, short ties to the pads
    for y in (-3.0, 3.0):
        for x in (-4.5, -3.0, -1.5, 0, 1.5, 3.0, 4.5):
            _tie(b, GX + x, GY + y)
    for x in (-6.0, 6.0):
        _tie(b, GX + x, GY)
    for x in (-3.0, -1.5, 0, 1.5, 3.0):
        b.via('GND', GX + x, GY, 0.5, 0.25)
    # no copper detail or vias directly below the IMU package
    b.keepout([(IX - 0.9, IY - 0.62), (IX + 0.9, IY - 0.62), (IX + 0.9, IY + 0.62), (IX - 0.9, IY + 0.62)], ['F.Cu'], tracks=True, vias=True, pour=True)
    # links between neighbouring module pads for the internal oscillator, [HM] section 4.5.1
    b.track('GNSS_REF', [(GX + 10.35, GY + 1.8), (GX + 10.35, GY + 0.6)], 0.3, 'F.Cu')
    b.track('GNSS_VREF', [(GX + 10.35, GY - 1.8), (GX + 10.35, GY - 3.0)], 0.3, 'F.Cu')
    # no signal tracks on the top layer below the module: a ring between the edge pads and the ground pads
    for x0, y0, x1, y1 in ((-8.6, -5.4, 8.6, -4.6), (-8.6, 4.6, 8.6, 5.4), (-8.6, -5.4, -7.6, 5.4), (7.6, -5.4, 8.6, 5.4)):
        b.keepout([(GX + x0, GY + y0), (GX + x1, GY + y0), (GX + x1, GY + y1), (GX + x0, GY + y1)], ['F.Cu'], tracks=True, vias=False, pour=False)


def _tie(b, x, y):
    b.via('GND', x, y, 0.5, 0.25)
    for dx in (-0.75, 0.75):
        for dy in (-0.75, 0.75):
            b.track('GND', [(x, y), (x + dx, y + dy)], 0.4, 'F.Cu')


def power_copper(b):
    Z = lambda net, poly, pr=3: b.zone(net, ['F.Cu'], poly=poly, priority=pr, solid=True)
    Z('+12V', [(31.6, 52.6), (32.6, 50.6), (37.2, 50.6), (37.2, 52.4), (34.9, 52.8), (34.4, 56.0), (31.6, 56.0)])
    Z('VIN_F', [(22.1, 50.0), (24.2, 50.0), (24.6, 52.4), (29.3, 52.4), (29.3, 56.0), (24.4, 56.0), (24.4, 53.4), (22.1, 51.4)])
    Z('VIN', [(15.6, 49.6), (20.9, 49.6), (20.9, 51.0), (17.2, 51.0), (17.2, 52.7), (15.6, 52.7)])
    # buck input loop: capacitors directly below the VIN and GND pins of U1
    Z('VIN_FLT', [(10.05, 43.05), (10.42, 43.05), (10.42, 45.0), (9.95, 45.4), (9.95, 49.8), (13.8, 49.8), (13.8, 48.0), (14.8, 48.0), (14.8, 49.5), (14.4, 49.8), (14.4, 52.7), (12.6, 52.7), (10.4, 51.0), (8.0, 50.0),
                  (8.0, 45.3), (9.7, 44.9), (9.7, 44.2), (10.05, 44.0)])
    Z('GND', [(10.62, 43.05), (12.0, 43.05), (13.4, 44.0), (13.4, 49.6), (11.1, 49.6), (11.1, 45.2), (10.62, 45.0)], 4)
    for y in (44.3, 45.1, 45.9, 46.7, 47.5, 48.3, 49.1):
        b.via('GND', 13.0, y, 0.5, 0.25)
    b.via('GND', 11.6, 43.55, 0.5, 0.25)
    b.via('GND', 12.0, 44.5, 0.5, 0.25)
    Z('SW', [(10.52, 42.0), (10.52, 41.3), (10.6, 39.9), (10.6, 38.6), (10.5, 36.3), (12.4, 36.3), (12.4, 38.5), (11.35, 39.9), (11.1, 41.3), (11.0, 42.0)], 4)
    Z('VPRE', [(14.3, 38.6), (14.3, 35.0), (9.0, 35.0), (9.0, 32.2), (8.2, 32.0), (8.2, 30.4), (9.0, 29.9), (10.35, 29.9), (10.35, 33.5), (17.8, 33.5), (17.95, 32.7),
               (21.3, 32.7), (21.3, 35.1), (18.3, 35.2), (18.2, 40.3), (16.3, 40.3), (16.3, 38.6)])
    for x, y in ((20.4, 37.95), (21.1, 37.95), (19.7, 37.95), (19.0, 37.95), (20.7, 40.5)):
        b.via('GND', x, y, 0.5, 0.25)
    # regulator outputs to the inner planes
    Z('+3V3A', [(12.0, 29.95), (13.3, 29.95), (13.6, 30.7), (15.0, 30.7), (15.0, 32.5), (12.2, 32.5), (12.0, 31.0)])
    for x, y in ((12.6, 31.4), (12.6, 32.1), (13.3, 31.75), (13.3, 31.05)):
        b.via('+3V3A', x, y, 0.5, 0.25)
    for y in (29.1, 29.8, 30.4):
        b.via('GND', 11.2, y - 0.15, 0.5, 0.25)
    Z('+3V3D', [(16.9, 28.4), (19.4, 28.4), (19.4, 31.6), (18.1, 31.6), (18.1, 30.5), (16.9, 30.5)])
    for y in (28.8, 29.5, 30.2):
        b.via('+3V3D', 17.2, y, 0.5, 0.25)
    # Locked tracks inside the pours. The autorouter does not see a pour as an obstacle, it does see these.
    for net, w, pts in (
            ('+12V', 1.5, [(32.74, 54.2), (33.5, 52.2), (36.0, 51.5)]),
            ('VIN_F', 1.5, [(28.46, 54.2), (25.9, 54.6)]),
            ('VIN_F', 0.8, [(25.9, 54.6), (25.0, 52.9), (23.0, 50.9)]), ('VIN_F', 0.5, [(23.0, 50.9), (22.7, 50.6)]),
            ('VIN', 0.5, [(20.5, 50.6), (19.9, 50.3)]), ('VIN', 0.9, [(19.9, 50.3), (18.3, 50.2), (16.175, 50.6)]),
            ('VIN_FLT', 1.2, [(13.825, 51.6), (11.6, 51.2), (8.9, 49.4), (8.9, 46.3)]), ('VIN_FLT', 0.6, [(8.9, 46.3), (10.02, 45.0), (10.02, 44.45)]),
            ('VIN_FLT', 0.3, [(10.02, 44.45), (10.25, 43.9), (10.25, 43.34)]), ('VIN_FLT', 0.6, [(13.825, 50.6), (14.35, 48.5)]),
            ('GND', 0.3, [(10.75, 43.34), (10.98, 44.2), (10.98, 44.45)]), ('GND', 0.6, [(10.98, 44.45), (11.775, 45.6), (11.775, 48.8)]),
            ('SW', 0.3, [(10.75, 41.86), (10.76, 40.3)]), ('SW', 0.6, [(10.76, 40.3), (10.9, 39.2)]), ('SW', 1.0, [(11.15, 38.6), (11.45, 37.4)]),
            ('SW', 0.6, [(10.9, 39.2), (11.15, 38.6)]),
            ('VPRE', 1.4, [(15.35, 37.4), (17.425, 36.7), (17.425, 39.2)]), ('VPRE', 1.2, [(15.35, 37.4), (15.35, 34.3), (9.7, 34.3), (9.7, 31.5)]),
            ('VPRE', 0.6, [(9.7, 31.5), (9.8, 30.35)]), ('VPRE', 0.6, [(9.7, 31.5), (8.45, 31.3)]), ('VPRE', 0.9, [(15.35, 34.7), (20.6, 34.7)]),
            ('VPRE', 0.5, [(18.75, 34.7), (18.75, 33.34)]), ('VPRE', 0.5, [(20.65, 33.34), (20.65, 34.7)]), ('VPRE', 0.6, [(20.6, 34.7), (22.2, 33.725)]),
            ('+3V3A', 0.25, [(12.41, 30.1), (12.41, 30.6)]), ('+3V3A', 0.8, [(12.7, 30.7), (13.0, 31.55), (14.03, 31.6)]), ('+3V3A', 0.25, [(12.41, 30.6), (12.7, 30.7)]),
            ('+3V3D', 0.6, [(18.75, 31.06), (18.75, 29.1)]), ('+3V3D', 0.8, [(18.6, 29.1), (17.3, 29.1), (17.3, 30.1)]),
            ('+3V3A', 0.6, [(43.95, 24.0), (45.15, 24.0), (46.42, 24.0)]), ('+3V3A', 0.6, [(43.95, 25.2), (45.15, 25.2), (45.15, 24.0)]), ('+3V3A', 0.8, [(46.42, 24.0), (46.42, 26.5)])):
        b.track(net, pts, w, 'F.Cu')
    # SPI clock of the IMU stays on the top side, under the cover. The underside faces the antennas
    b.track('SPI_SCK_MCU', [(23.84, 39.95), (22.04, 39.95), (21.9, 39.81)], 0.15, 'F.Cu')
    b.track('IMU_SCK', [(21.9, 38.79), (21.9, 37.17), (22.95, 36.12), (22.95, 32.75), (21.9, 31.7), (21.9, 29.8), (22.5, 29.2), (28.25, 29.2), (30.0, 30.95), (30.0, 31.99)], 0.15, 'F.Cu')
    # short escapes of U6 pins 47, 44 and 7 at full width. The autorouter necks them down below the minimum track width
    b.via('GND', 30.9, 40.45, 0.5, 0.25)
    b.track('GND', [(32.16, 40.45), (30.9, 40.45)], 0.15, 'F.Cu')
    b.track('I2C_SDA', [(32.16, 41.95), (31.1, 41.95)], 0.15, 'F.Cu')
    b.track('NRST', [(27.75, 38.54), (27.75, 37.7), (27.35, 37.3), (25.128, 37.3)], 0.15, 'F.Cu')
    # crystal to its load capacitors on the top side
    b.track('HSE_IN', [(29.1, 35.45), (29.99, 35.45), (30.37, 35.07)], 0.15, 'F.Cu')
    b.track('HSE_OUT', [(27.7, 36.55), (26.28, 36.55), (26.23, 36.5)], 0.15, 'F.Cu')
    # module supply pads 44 and 45 and their bulk capacitors
    Z('+3V3A', [(43.4, 23.5), (47.2, 23.5), (47.2, 27.5), (45.3, 27.5), (45.3, 25.7), (43.4, 25.7)])
    for y in (23.8, 24.5, 25.2):
        b.via('+3V3A', 45.15, y, 0.5, 0.25)
    for y in (24.0, 26.5):
        b.via('GND', 50.4, y, 0.5, 0.25)


if __name__ == '__main__':
    for k, v in CALC.items():
        print(f'{k:18s} {v:.3f}')
