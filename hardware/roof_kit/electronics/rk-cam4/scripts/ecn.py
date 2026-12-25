"""Data shared by the RK-CAM4 change scripts: names, removed parts, added parts, net renames."""
import os
import uuid

NAME = 'rk-cam4'
UP = 'gmsl-deserializer'
TITLE = 'RK-CAM4 quad GMSL2 camera deserializer'
REV = 'A'
DATE = '2026-12-25'
FINISH = 'ENIG'
COMPANY = 'VisionSense RK1 roof kit'
ORIGIN = 'Derived from Antmicro gmsl-deserializer 1.0.4 (2025-10-09), Apache-2.0'
SHEETS = ('connectors', 'deserializer', 'power')
SHEET_NAME = {'connectors': 'Connectors', 'deserializer': 'Deserializer', 'power': 'Power'}

HERE = os.path.dirname(os.path.abspath(__file__))
BOARD = os.path.dirname(HERE)

_NS = uuid.UUID('5f0d5d36-7c0e-4d0b-9d6e-0a4b0c5e4a01')


def uid(*parts):
    """Stable identifiers, so that a rebuild gives the same files."""
    return str(uuid.uuid5(_NS, '/'.join(str(p) for p in parts)))


REMOVED = {
    # 5 V to 12 V boost converter with its LED, test points and series link
    'boost': ['U3', 'L17', 'D3', 'C14', 'C15', 'C16', 'C60', 'R28', 'R29', 'R30', 'R62',
              'D18', 'R78', 'TP12', 'TP18'],
    # FFC 5 V current limiter, and the transistor that disabled it when DC_IN was present
    'ffc_5v_limiter': ['U6', 'C59', 'C23', 'R33', 'R34', 'R39', 'R42', 'Q1', 'R15', 'R16'],
    # LED and test points of the +5V net, which no longer exists
    'plus5v_indicator': ['D16', 'R77', 'TP11', 'TP19'],
    # Antmicro logo and open hardware logo, footprints without a schematic symbol
    'logos': ['N1', 'N2'],
}
REMOVED_REFS = [r for g in REMOVED.values() for r in g]

# channel letter: (MAX20087 output, inductor whose pin 1 takes the feed, bypass capacitors of the old +12V feed)
CHANNELS = {
    'A': ('OUT1', '6', 'L1', 'R19', ('C6', 'C10')),
    'B': ('OUT2', '20', 'L2', 'R20', ('C7', 'C11')),
    'C': ('OUT3', '7', 'L3', 'R21', ('C8', 'C12')),
    'D': ('OUT4', '19', 'L4', 'R22', ('C9', 'C13')),
}

# reference: (sheet, library symbol, footprint)
ADDED = {
    'U9': ('power', 'ant:MAX20087ATPA_VY+', 'SWTQFN-20-1EP_4x4mm_P0.5mm'),
    'C61': ('power', 'ant:C_10u_25V_0603', 'C_0603_1608Metric'),
    'C62': ('power', 'ant:C_10u_25V_0603', 'C_0603_1608Metric'),
    'C63': ('power', 'ant:C_100n_0402', 'C_0402_1005Metric'),
    'C64': ('power', 'ant:C_1u_100V_X7T_0603', 'C_0603_1608Metric'),
    'C65': ('power', 'ant:C_1u_100V_X7T_0603', 'C_0603_1608Metric'),
    'C66': ('power', 'ant:C_1u_100V_X7T_0603', 'C_0603_1608Metric'),
    'C67': ('power', 'ant:C_1u_100V_X7T_0603', 'C_0603_1608Metric'),
    'C68': ('power', 'ant:C_1u_0402', 'C_0402_1005Metric'),
    'C69': ('power', 'ant:C_100n_0402', 'C_0402_1005Metric'),
    'D21': ('power', 'up:PMEG3010CEJ,115', 'D_SOD-323F'),
    'D22': ('power', 'up:PMEG3010CEJ,115', 'D_SOD-323F'),
    'D23': ('power', 'up:PMEG3010CEJ,115', 'D_SOD-323F'),
    'D24': ('power', 'up:PMEG3010CEJ,115', 'D_SOD-323F'),
    'R85': ('power', 'ant:R_10k_0402', 'R_0402_1005Metric'),
    'R86': ('power', 'ant:R_10k_0402', 'R_0402_1005Metric'),
    'R88': ('power', 'ant:R_60k4_0402', 'R_0402_1005Metric'),
    'TP29': ('power', 'up:TP_0.75mm_SMD', 'TP_SMD_0.75mm'),
    'TP30': ('power', 'up:TP_0.75mm_SMD', 'TP_SMD_0.75mm'),
    'J7': ('connectors', 'ant:JST_SH_1x4_SM04B-SRSS-TB-LF-SN', 'Conn_JST_SH_1x4_SM04B-SRSS-TB-LF-SN'),
    'R83': ('connectors', 'ant:R_100R_0402', 'R_0402_1005Metric'),
    'R84': ('connectors', 'ant:R_10k_0402', 'R_0402_1005Metric'),
}
# not fitted on rev A in addition to the parts Antmicro already marks as not fitted
NEW_DNP = {
    'R10': 'isolates the carrier GPIO from the external frame sync',
    # the I2C low level at the module must stay below 0.36 V, see check_i2c_level.py
    'R12': 'second mux channel of the carrier off the bus, its pull-up adds 1.5 mA', 'R14': 'same for SCL',
    'R58': 'U8 has 10 kohm inside, R58 adds 0.8 mA that U7 must sink', 'R59': 'same for SCL',
    # 6 mm spacers do not fit above RK-NET, the pod uses M3 screws from the top
    'H1': 'M3 screw', 'H2': 'M3 screw', 'H3': 'M3 screw', 'H4': 'M3 screw',
}
# kept parts with another value: reference to the symbol of a part with that value
NEW_VALUE = {
    # LED series resistors on 12 V nets: upstream's 470R would burn 0.21 W in an 0402, its 1k65 0.10 W at 15 V
    'R7': 'R_4k99_0402', 'R75': 'R_4k99_0402', 'R76': 'R_4k99_0402',
    # lower half of the enable dividers of U4 and U5: 4.0 V at 12 V input instead of 6.0 V, older datasheets allow 6.0 V
    'R64': 'R_4k99_0402', 'R65': 'R_4k99_0402',
    # series resistors of the I2C bus: every pull-up current runs through them, 100R lifted the low level at the module to 0.86 V
    'R11': 'R_0R_0402', 'R13': 'R_0R_0402', 'R66': 'R_0R_0402', 'R67': 'R_0R_0402',
}


def _cap(mpn, uf, volt, diel, size, tol, maker='Murata', url=None):
    metric = {'0402': '1005', '0603': '1608'}[size]
    return {'MPN': mpn, 'Manufacturer': maker, 'Voltage': f'{volt}V', 'Dielectric': diel,
            'Datasheet': url or f'https://www.murata.com/products/productdetail?partno={mpn[:-1]}%23',
            'Description': f'SMD Multilayer Ceramic Capacitor, {uf} µF, {volt} V, {size} [{metric} Metric], ± {tol}%, {diel}'}


# same value, same footprint, another order code: (references, new value text or None, new fields)
ORDER = [
    # tin contacts: the harness terminals of the kit are tin plated, gold against tin wears
    (['J1'], 'Molex_Nano-Fit_1x2_SMD_1054301102', {'MPN': '105430-1102', 'Description': 'Pin Header, Pitch 2.5 mm, 1 Row, 2 Contacts, Nano-Fit, right angle, SMT, tin'}),
    # full order codes, the short ones of upstream name only the series and the value
    ([f'L{n}' for n in range(1, 5)], None, {'MPN': 'MSS6132T-223MLC'}),
    ([f'L{n}' for n in range(5, 9)], None, {'MPN': '1210POC-682MRC'}),
    ([f'L{n}' for n in range(9, 17)], None, {'MPN': 'PFL1609-471MEW'}),
    # capacitors for 105 degC or more. X5R ends at 85 degC
    (['C1', 'C17', 'C18', 'C61', 'C62'], 'C_10u_25V_X6S_0603', _cap('06033W106MAT2A', 10, 25, 'X6S', '0603', 20, 'KYOCERA AVX', 'https://datasheets.kyocera-avx.com/X6SDielectric.pdf')),
    (['C21', 'C22', 'C24', 'C25'], 'C_22u_4V_X6S_0402', _cap('GRM158C80G226ME01D', 22, 4, 'X6S', '0402', 20)),
    (['C36', 'C37', 'C38', 'C44', 'C54', 'C55'], 'C_10u_6.3V_X6S_0402', _cap('GRM155C80J106ME11D', 10, '6.3', 'X6S', '0402', 20)),
    ([f'C{n}' for n in (2, 3, 4, 6, 7, 8, 9, 19, 20, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 39, 40, 41, 45, 46, 47, 52, 53, 63, 69)], 'C_100n_50V_X7R_0402',
     _cap('GRM155R71H104KE14D', '0.1', 50, 'X7R', '0402', 10)),
]
