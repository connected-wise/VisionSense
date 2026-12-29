"""RK-CAR engineering change data, shared by every script in this folder."""
import os
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
BOARD_DIR = os.path.dirname(HERE)


def _first(*paths):
    for p in paths:
        if os.path.isdir(p):
            return p
    raise SystemExit('missing folder: ' + ' or '.join(paths))


# /ref and /scratch exist inside the KiCad chroot, the long paths on the host.
UPSTREAM = os.environ.get('RKCAR_UPSTREAM') or _first(
    '/ref/jetson-agx-thor-baseboard', '/home/user/antmicro/jetson-agx-thor-baseboard')
HWCOMP = os.path.join(os.path.dirname(UPSTREAM), 'hardware-components')
WORK = os.environ.get('RKCAR_WORK', '/scratch/rk-car/build')

UP_NAME = 'jetson-agx-thor-baseboard'
NAME = 'rk-car'
SHEETS = ['csi', 'dcdc', 'expansion_connector', 'm2', 'peripherals', 'power', 'recovery_usb', 'sfp',
          'som_io', 'som_io2', 'som_power', 'usb_debug_pd', 'usb_dp', 'usb_hub']

TITLE = 'RK-CAR compute carrier for Jetson T4000/T5000'
REV = 'A'
DATE = '2026-12-25'
COMPANY = 'VisionSense RK1'
COMMENTS = {1: 'Derived from Antmicro jetson-agx-thor-baseboard 1.1.3, Apache-2.0',
            2: 'Upstream design Copyright (c) 2025-2026 Antmicro, see LICENSE and NOTICE',
            3: 'Changes to upstream are listed in CHANGES.md'}

NS = uuid.UUID('6f1d1c0e-52a7-4a37-8f0e-2b7f3f0c1a00')


def uid(name):
    """Deterministic UUID, so that a rebuild gives the same files."""
    return str(uuid.uuid5(NS, name))


# ----------------------------------------------------------------- value changes
J1_OLD, J1_NEW = '203456-0003', '203456-0008'
R41 = {'lib_id': 'antmicroResistors0402:R_499k_0402', 'Value': 'R_499k_0402', 'MPN': 'CR0402-FX-4993GLF',
       'Val': '499k', 'Description': 'SMD Chip Resistor, 499 kohm, ± 1%, 63 mW, 0402 [1005 Metric], Thick Film, General Purpose'}
R251 = {'lib_id': 'antmicroResistors0402:R_4k99_0402', 'Value': 'R_4k99_0402', 'MPN': 'CR0402-FX-4991GLF',
        'Val': '4k99', 'Description': 'SMD Chip Resistor, 4.99 kohm, ± 1%, 63 mW, 0402 [1005 Metric], Thick Film, General Purpose'}
# automatic start (ECO-09): values of parts that the design already uses elsewhere
CAP_4U7 = {'lib_id': 'antmicroCapacitors0402:C_4u7_25V_0402', 'Value': 'C_4u7_25V_0402', 'MPN': 'GRM155C61E475ME15J', 'Val': '4u7', 'Dielectric': 'X5S',
           'Datasheet': 'https://www.murata.com/products/productdetail?partno=GRM155C61E475ME15%23',
           'Description': 'SMD Multilayer Ceramic Capacitor, 4.7 µF, 25 V, 0402 [1005 Metric], ± 20%, X5S, GRM Series'}
START = {'R288': {'lib_id': 'antmicroResistors0402:R_100k_0402', 'Value': 'R_100k_0402', 'MPN': 'CR0402-FX-1003GLF', 'Val': '100k',
                  'Description': 'SMD Chip Resistor, 100 kohm, ± 1%, 62.5 mW, 0402 [1005 Metric], Thick Film, General Purpose'},
         'R308': {'lib_id': 'antmicroResistors0402:R_10k_0402', 'Value': 'R_10k_0402', 'MPN': 'CR0402-FX-1002GLF', 'Val': '10k',
                  'Description': 'SMD Chip Resistor, 10 kohm, ± 1%, 62.5 mW, 0402 [1005 Metric], Thick Film, General Purpose'},
         'C251': CAP_4U7, 'C226': CAP_4U7}

# parts with another order code (ECO-13 to ECO-17). One entry: change, order code upstream, references (None: every other part with that
# code), new fields, text for the BOM. The first entry that fits a part wins. "lib" puts a copy of the symbol into the project library.


def _cap(name, mpn, val, uf, volt, diel, size, tol):
    metric = {'0402': '1005', '0603': '1608', '0805': '2012'}[size]
    return {'lib': True, 'Value': name, 'MPN': mpn, 'Manufacturer': 'Murata', 'Val': val, 'Voltage': volt + 'V', 'Dielectric': diel,
            'Datasheet': f'https://www.murata.com/products/productdetail?partno={mpn[:-1]}%23',
            'Description': f'SMD Multilayer Ceramic Capacitor, {uf} µF, {volt} V, {size} [{metric} Metric], ± {tol}%, {diel}, GRM Series'}


VCC_CAPS = [f'C{n}' for n in (28, 29, 42, 43, 45, 46, 241, 242, 267, 268, 269, 270, 271, 273, 274, 275, 276, 277, 308, 309, 370, 371, 372, 373)]
CAP_22U_5V = [f'C{n}' for n in (7, 19, 20, 21, 22, 23, 24, 31, 32, 35, 62, 63, 66, 69, 72, 76)]       # 22 uF 0603 on +5V, +5V_SOM, +5V_AON, 5V_OUT
CAP_10U_5V = [f'C{n}' for n in (3, 4, 12, 13, 14, 15, 16, 25, 139, 147, 231)]                          # 10 uF 0402 on +5V, +5V_SOM
CAP_VDRV = [f'C{n}' for n in (55, 56, 218, 245, 280, 376)]                                              # driver supply of the SiC437, 5.25 V
WARM = 'ECO-16 order code, warmer range'
PARTS = [
    ('ECO-13', 'CR0402-FX-1002GLF', ['R24'],
     {'lib_id': 'antmicroResistors0402:R_2k2_0402', 'Value': 'R_2k2_0402', 'MPN': 'CR0402-FX-2201GLF', 'Val': '2k2',
      'Description': 'SMD Chip Resistor, 2.2 kohm, ± 1%, 62.5 mW, 0402 [1005 Metric], Thick Film, General Purpose'}, 'ECO-13 value, off level of VIN_PWR_ON'),
    ('ECO-14', 'ASP-208571-01', None,
     {'Value': 'ASP-184330-01_mounting_holes', 'MPN': 'ASP-184330-01', 'Datasheet': 'https://www.samtec.com/products/asp-184330-01',
      'Description': 'FMC+ connector, VITA 57.4, 560 positions, lead-free solder balls'},
     'ECO-14 order code, lead-free. Maker to confirm gender and 10 mm stack. Buy one pair with ASP-184329-01 and mate it by hand first'),
    ('ECO-15', 'CL21A226MAYNNNE', VCC_CAPS, _cap('C_10u_35V_X6S_0805', 'GRM21BC8YA106KE11L', '10u', '10', '35', 'X6S', '0805', 10), 'ECO-15 order code, 35 V on the 23.5 V bus'),
    ('ECO-16', 'CL21A226MAYNNNE', None, _cap('C_22u_25V_X6S_0805', 'GRM21BC81E226ME44L', '22u', '22', '25', 'X6S', '0805', 20), WARM),
    ('ECO-16', 'GRM155R61H104KE14D', None, _cap('C_100n_50V_X7R_0402', 'GRM155R71H104KE14D', '100n', '0.1', '50', 'X7R', '0402', 10), WARM),
    ('ECO-16', 'CL10A226MO7JZNC', CAP_22U_5V, _cap('C_22u_10V_X6S_0603', 'GRM188C81A226ME01D', '22u', '22', '10', 'X6S', '0603', 20), WARM + ', 10 V on the 5 V rails'),
    ('ECO-16', 'CL10A226MO7JZNC', None, _cap('C_22u_6.3V_X6S_0603', 'GRM188C80J226ME15D', '22u', '22', '6.3', 'X6S', '0603', 20), WARM),
    ('ECO-16', 'CC0402MRX5R5BB106', CAP_10U_5V, _cap('C_10u_10V_X5R_0402', 'GRM155R61A106ME11D', '10u', '10', '10', 'X5R', '0402', 20), 'ECO-16 order code, 10 V on the 5 V rails'),
    ('ECO-16', 'CC0402MRX5R5BB106', None, _cap('C_10u_6.3V_X6S_0402', 'GRM155C80J106ME11D', '10u', '10', '6.3', 'X6S', '0402', 20), WARM),
    ('ECO-16', 'GRM155C61E475ME15J', CAP_VDRV, _cap('C_4u7_10V_X7T_0402', 'GRM155D71A475ME15J', '4u7', '4.7', '10', 'X7T', '0402', 20), WARM),
    ('ECO-16', 'LTC6994CDCB-1#TRMPBF', None,
     {'Value': 'LTC6994HDCB-1_DFN', 'MPN': 'LTC6994HDCB-1#TRMPBF', 'Description': 'Programmable delay block, H grade, -40 to 125 °C'}, WARM),
    ('ECO-17', 'C1608X5R1V475M080AC', None, {'Value': 'C_4u7_35V_X5R_0603', 'Voltage': '35V', 'Dielectric': 'X5R'}, 'ECO-17 value text, same order code'),
]


def new_part(ref, mpn):
    """entry of PARTS for a part of the upstream schematic, or None"""
    return next((e for e in PARTS if e[1] == mpn and (e[2] is None or ref in e[2])), None)

# ----------------------------------------------------------------- fitted / not fitted
FMC_LINKS = ['R247', 'R248', 'R249', 'R320']            # not fitted upstream, fitted on RK-CAR
CAM_POWER = ['R165', 'R174']                           # same: 10k pull-ups to +3V3 on the enable of the J11 and J10 supplies
FIT = FMC_LINKS + CAM_POWER
AUTO_START = ['SW2', 'R307']                            # not fitted on RK-CAR: always automatic start
PD_20V = (['U65', 'L4', 'R94', 'R125', 'R29', 'R30', 'R217', 'C279', 'C280', 'C281', 'R284', 'U66', 'R365', 'R371',
           'C304', 'C386', 'D56', 'U63', 'U64', 'Q24', 'Q25', 'C263', 'C264', 'C265', 'C266', 'Q39', 'D6', 'R424',
           'R425', 'R427']
          + [f'C{n}' for n in (283, 284, 285, 287, 288, 289, 291, 292, 293, 295, 296, 297, 301, 302, 303)])
DISPLAYPORT = (['U33'] + [f'C{n}' for n in (127, 128, 129, 130, 141, 142, 144, 145)]
               + [f'C{n}' for n in range(314, 324)])
CLOCK_CELL = ['BT1']                                    # rated -20 to 60 C, the kit needs -40 to 70 C
NOT_USED = ['J8']                                       # power connector for large FMC cards, RK-NET does not reach it
DNP = AUTO_START + PD_20V + DISPLAYPORT + CLOCK_CELL + NOT_USED
CABLE_PADS = ['J4', 'J20']                              # bare pads for a Tag-Connect cable: no part, not in the BOM and not in the placement file
REASON = {**{r: 'ECO-05 automatic start' for r in AUTO_START},
          **{r: 'ECO-07a no 20 V USB PD source in the kit' for r in PD_20V},
          **{r: 'ECO-07b no DisplayPort in the kit' for r in DISPLAYPORT},
          **{r: 'ECO-10 temperature range too small' for r in CLOCK_CELL},
          **{r: 'ECO-19 not used in the kit' for r in NOT_USED}}
FIT_REASON = {**{r: 'ECO-06 power for RK-NET on the FMC+ connector' for r in FMC_LINKS},
              **{r: 'ECO-11 camera supplies on without software' for r in CAM_POWER}}

# ----------------------------------------------------------------- bulk capacitors on SYS_VIN_HV
DCDC_SHEET = '24bfa3d1-0a03-41a0-8beb-0ef00bfb4ba3'     # uuid of the DCDC sheet symbol
CAP = {'lib': 'rk-car', 'symbol': 'C_Pol_1000u_25V_Panasonic-ZU-D10mm-H16.8mm',
       'footprint': 'rk-car:C_Pol_Panasonic-ZU-D10mm-H16.8mm',
       'fields': {'Datasheet': 'https://industrial.panasonic.com/ww/products/pt/hybrid-aluminum/models/EEHZU1E102UP',
                  'Description': 'SMD conductive polymer hybrid aluminium capacitor, 1000 uF, +/-20%, 25 V, 8 mohm at 100 kHz, 10 x 16.8 mm',
                  'MPN': 'EEHZU1E102UP', 'Manufacturer': 'Panasonic', 'License': 'Apache-2.0', 'Author': 'VisionSense',
                  'Val': '1m', 'Voltage': '25V'}}
CAPS = [  # reference, schematic position, board centre, side of pad 1 (SYS_VIN_HV); all on the bottom, south of the M.2 2280 card
    ('C405', (22.86, 64.77), (168.2, 125.5), 'right'),
    ('C406', (35.56, 64.77), (180.5, 121.7), 'left'),
    ('C407', (48.26, 64.77), (180.7, 133.4), 'left'),
]
CAP_BODY = (10.3, 16.8)     # base side and height over the board, mm
# Volumes on the bottom side that tall parts must stay out of: M.2 cards on their 2.5 mm spacers (x0, y0, x1, y1)
KEEP_OUT = {'M.2 2280 in J13': (117.46, 93.56, 197.67, 115.72), 'M.2 2242 in J14': (117.46, 118.51, 159.46, 140.51)}

# ----------------------------------------------------------------- board changes, mm, KiCad board coordinates
VIA = (0.6, 0.3)            # added power vias: pad, drill
SIGNAL_VIA = (0.45, 0.2)    # added signal vias, same as every other signal via
# ECO-12: every 0.10 mm hole of the upstream board becomes a 0.20 mm tool, filled and capped. Pads, tracks and planes stay as they are.
DRILL_OLD, DRILL_NEW = 0.1, 0.2
RULES = {'min_through_hole_diameter': 0.2, 'min_hole_clearance': 0.17, 'min_hole_to_hole': 0.29}     # was 0.1, 0.22, 0.25
# only the 0.20 mm holes use the smaller distance, all larger holes keep the upstream value. A new zone fill then gives the same copper.
HOLE_RULE = '''
#-------------- larger holes keep the upstream clearance (RK-CAR ECO-12) --------------

(rule "pad_holes_above_0.20_mm"
	(condition "A.Type == 'Pad' && A.Hole_Size_X > 0.25mm")
	(constraint hole_clearance (min 0.22mm))
)
(rule "via_holes_above_0.20_mm"
	(condition "A.Type == 'Via' && A.Hole > 0.25mm")
	(constraint hole_clearance (min 0.22mm))
)
'''
# ECO-18: In5 and In6 share one core, both get 18 um. The board file and the job file ask for controlled impedance.
COPPER = {'In6.Cu': (0.035, 0.018)}
THICKNESS = (1.711, 1.694)
VIAS = {'SYS_VIN_HV': [(x, y) for y in (105.65, 106.4, 107.15) for x in (162.05, 162.8, 163.55, 164.3)],
        'GND': [(162.0, 123.6), (162.9, 123.6), (163.8, 123.6), (164.7, 123.6), (165.6, 123.6), (162.6, 127.2), (163.35, 127.2), (164.1, 127.2),
                (185.2, 118.3), (185.2, 119.1), (185.2, 119.9), (186.3, 123.0),
                (183.2, 131.0), (183.2, 131.75), (184.0, 131.75), (186.4, 130.2), (187.2, 130.2), (186.4, 130.95), (187.2, 130.95), (185.6, 135.6), (186.4, 135.4)]}
ADD_SIGNAL_VIA = [('/Recovery USB/~{USBC2_INT}', (169.9, 120.7)), ('/Recovery USB/~{USBC2_INT}', (179.3, 120.7))]
ZONES = [  # net, outline on B.Cu
    ('SYS_VIN_HV', [(161.7, 105.2), (166.6, 105.2), (170.0, 108.6), (178.2, 108.6), (178.2, 122.75), (177.6, 123.4), (177.6, 131.4), (178.4, 132.3),
                    (178.4, 134.6), (173.4, 134.6), (172.0, 133.2), (172.0, 126.6), (170.4, 126.6), (170.4, 124.4), (171.8, 124.4), (171.8, 121.6), (170.6, 120.4),
                    (170.6, 113.6), (165.8, 113.6), (165.0, 112.8), (165.0, 112.2), (161.7, 108.9)]),
    ('GND', [(161.6, 123.1), (166.15, 123.1), (166.15, 126.8), (164.6, 127.8), (162.9, 127.8), (161.6, 126.5)]),
    ('GND', [(181.2, 120.7), (182.6, 119.3), (184.7, 117.8), (185.7, 117.8), (186.95, 120.0), (186.95, 122.9), (186.6, 123.5), (184.8, 124.6), (183.2, 124.6), (181.2, 124.3)]),
    ('GND', [(182.75, 130.5), (184.4, 131.2), (185.7, 131.2), (185.9, 129.7), (187.7, 129.7), (187.7, 134.6), (187.0, 136.0), (185.1, 136.0), (184.6, 134.7), (182.75, 134.7)]),
]
# (net, layer, width, points to remove as consecutive segments, points to add)
REROUTE = [
    ('+3V3_AON', 'B.Cu', 0.3, [(162.4, 101.9), (164.6, 104.1), (164.6, 116.2)],
     [(162.4, 101.9), (164.15, 103.65), (164.15, 104.3), (163.6, 104.85), (161.65, 104.85), (161.3, 105.2), (161.3, 108.7), (164.6, 112.0), (164.6, 116.2)]),
    ('/Recovery USB/~{USBC2_INT}', 'B.Cu', 0.1, [(167.1, 120.1), (176.7, 120.1), (187.4, 109.4)], [(167.1, 120.1), (169.3, 120.1), (169.9, 120.7)]),
    ('/Recovery USB/~{USBC2_INT}', 'In5.Cu', 0.1, None, [(169.9, 120.7), (179.3, 120.7)]),
    ('/Recovery USB/~{USBC2_INT}', 'B.Cu', 0.1, None, [(179.3, 120.7), (179.3, 117.5), (187.4, 109.4)]),
    ('+12V', 'B.Cu', 0.1, [(162.4, 134.6), (165.2, 131.8), (165.2, 128.8), (168.6, 125.4), (174.8, 125.4), (190.9, 109.3)],
     [(190.9, 109.3), (180.9, 119.3), (180.9, 123.8), (178.385, 126.315), (178.385, 129.6), (180.3, 131.515), (180.3, 137.4), (179.7, 138.0),
      (165.8, 138.0), (162.4, 134.6)]),
    ('GND', 'F.Cu', 0.2, [(180.554468, 86.245), (179.604468, 86.245)], None),     # R41 pin 1 leaves GND (ECO-03)
    ('/DCDC/16V_VDD', 'F.Cu', 0.15, None, [(180.554468, 86.245), (180.554468, 85.799)]),
    # ECO-09: R308 pin 2 leaves PWR_BTN and joins +5V_AON between the pads of R288 and R308. PWR_BTN goes round on the left.
    ('/SoM_Power/~{PWR_BTN}', 'F.Cu', 0.1, [(93.52, 60.5), (93.52, 58.5)], [(93.52, 58.5), (93.2, 58.5), (92.91, 58.79), (92.91, 60.0), (92.91, 60.454)]),
    ('/SoM_Power/~{PWR_BTN}', 'F.Cu', 0.1, [(93.52, 59.5), (93.0, 59.5)], None),
    ('/SoM_Power/~{PWR_BTN}', 'In5.Cu', 0.1, [(93.0, 59.5), (93.0, 60.4), (93.5, 60.9)], [(92.91, 60.0), (92.91, 60.31), (93.5, 60.9)]),
    ('+5V_AON', 'F.Cu', 0.1, None, [(93.52, 59.5), (93.52, 59.3), (93.82, 59.0), (94.18, 59.0), (94.48, 58.7), (94.48, 58.5)]),
]
MOVE_VIA = [('/SoM_Power/~{PWR_BTN}', (93.0, 59.5), (92.91, 60.0))]
# silkscreen: old text -> (new text or None to delete)
SILK = {'PCB SHA ########': 'RK-CAR rev A', '24 V DC 15 A\nPeak 20 A': '23.5 V DC 11 A\nMax 24 V DC',
        'ON | OFF Auto-startup': None}
