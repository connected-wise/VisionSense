"""RK-PWR: vehicle power front end, main converter, output switches and supervisor.

Component values are calculated in calc.py (same folder) and explained in DESIGN.md.
Pin tables come from the KiCad and Antmicro library symbols; no local symbols are used.
Placement follows the current: battery on the right edge, surge stopper, input filter, two buck-boost
phases in the middle, 23.5 V bus column, output switches and connectors on the left.
Revision B keeps every part of revision A in its place: positions.json holds the places that the automatic
placement of revision A had found. New parts have a fixed place and a fixed reference.
"""
import json
import os

from kigen import Board
from kigen.fpgeom import xform as xf

TI, ADI, ST, MOLEX = 'Texas Instruments', 'Analog Devices', 'STMicroelectronics', 'Molex'
SOD123F, SMA, SMC = 'Diode_SMD:D_SOD-123F', 'Diode_SMD:D_SMA', 'Diode_SMD:D_SMC'
D2PAK = 'Package_TO_SOT_SMD:TO-263-3_TabPin2'
NANO1, NANO2, NANO6 = ('Connector_Molex:Molex_Nano-Fit_105313-xx02_1x02_P2.50mm_Horizontal',
                       'Connector_Molex:Molex_Nano-Fit_105314-xx04_2x02_P2.50mm_Horizontal',
                       'Connector_Molex:Molex_Nano-Fit_105314-xx12_2x06_P2.50mm_Horizontal')


def build():
    b = Board('rk-pwr', 'RK-PWR vehicle power and supervisor', (160, 90), rev='B', date='2026-12-25', layers=4,
              stackup='4L-2oz',
              desc='Battery to 23.5 V 300 W, 12 V 5 A, 5 V standby, supervisor',
              notes=['Calculations: calc.py and DESIGN.md. Simulations: sim/.',
                     'Load dump Test A (101 V): the main bus shuts off and restarts; the 5 V standby rides through.',
                     'All capacitors and resistors marked HV sit ahead of the cut-off FET and must keep their voltage rating.'])
    b.rules.update(clearance=0.16, track=0.16, via=0.5, drill=0.25)
    b.rail('VBAT_RAW', 'VPROT', 'VIN_PWR', '+23V5', '+12V', '+5VSB', '+3V3', '+3V3S', 'VDDA', 'VSBY_IN', 'AGND_A', 'AGND_B')

    # ---- small helpers ------------------------------------------------------------------------------------------
    def nfet(ref, g, d, s='GND', **kw):
        return b.part(ref, 'Transistor_FET:BSS138', 'BSS138', pins={'G': g, 'D': d, 'S': s}, mpn='BSS138',
                      mfr='onsemi', **kw)

    def pfet(ref, g, d, s, **kw):
        return b.part(ref, 'Transistor_FET:AO3401A', 'AO3401A', pins={'G': g, 'D': d, 'S': s}, mpn='AO3401A',
                      mfr='Alpha & Omega', **kw)

    def diode(ref, a, k, value, fp, mpn, mfr, sym='Device:D_Schottky', **kw):
        return b.part(ref, sym, value, fp, {'K': k, 'A': a}, mpn=mpn, mfr=mfr, **kw)

    def tvs(ref, hot, value, fp, mpn, mfr='Littelfuse', cold='GND', **kw):
        """Unidirectional TVS drawn as a zener: cathode on the protected net."""
        return b.part(ref, 'Device:D_Zener', value, fp, {'K': hot, 'A': cold}, mpn=mpn, mfr=mfr, **kw)

    def tie(net, kelvin, at, rot):
        """Kelvin tap: a bare-copper net tie that touches the shunt pad, so sense lines cannot join the pour elsewhere."""
        b.part('NT', 'Device:NetTie_2', 'Kelvin tap', 'NetTie:NetTie-2_SMD_Pad0.5mm', {'1': net, '2': kelvin}, at=at, rot=rot, silk=False)

    def led(net, r, colour='green', k='LED_K', near=None, grade=''):
        n = 'LED_' + net.strip('+').replace('.', '')
        b.R(r, net, n, near=near, grade=grade)
        b.part('D', 'Device:LED', colour, 'LED_SMD:LED_0603_1608Metric', {'K': k, 'A': n}, near=near,
               mpn='LTST-C191KGKT' if colour == 'green' else 'LTST-C191KRKT', mfr='Lite-On')

    def ina290(ref, p, n, out, **kw):
        b.part(ref, 'Amplifier_Current:INA290A2xDCK', 'INA290A2 (50 V/V)',
               pins={'1': out, '2': 'GND', '3': '+3V3S', '4': p, '5': n}, mpn='INA290A2IDCKR', mfr=TI, **kw)
        b.C('100n 16V X7R', '+3V3S', near=(ref, '3'))

    # ============================================================================================== front end
    b.sheet('Battery input and surge stopper', 'J1 to VPROT. LTC4364 with a 150 V linear FET pair and an ideal diode FET.')
    b.block('Battery terminals and transient clamps')
    for ref, net, y, d in (('J1', 'VBAT_RAW', 44, 'BAT_IN'), ('J101', 'GND', 61.5, 'GND')):
        b.part(ref, 'ant:MP_Terminal_M5_SMD_7466005R', f'M5 terminal {d} (70 A)', pins={'1': net}, at=(152.5, y),
               mpn='7466005R', mfr='Wuerth Elektronik', desc='REDCUBE SMT terminal M5, 70 A, 2.2 Nm, ring lug 8 AWG')
    tvs('D101', 'VBAT_RAW', 'SMCJ120A', SMC, 'SMCJ120A', cold='TVS_MID', at=(132, 69), rot=0)
    b.part('D102', 'Device:D_Zener', 'SMCJ18A', SMC, {'A': 'TVS_MID', 'K': 'GND'}, mpn='SMCJ18A', mfr='Littelfuse',
           at=(142.5, 69), rot=180)
    for x in (148.6, 151.3):
        b.C('100n 250V X7R HV', 'VBAT_RAW', size='1206', at=(x, 52.9), rot=270)
    b.TP('VBAT_RAW', at=(157, 51.5))
    b.block('Surge stopper LTC4364-2')
    for ref, y in (('Q1', 44), ('Q2', 56)):
        b.part(ref, 'Transistor_FET:Q_NMOS_GDS', 'IPB048N15N5LF', D2PAK,
               {'G': f'HG_{ref}', 'D': 'VBAT_RAW', 'S': 'VSRC'}, at=(139.5, y), mpn='IPB048N15N5LFATMA1', mfr='Infineon',
               desc='150 V 4.8 mOhm linear FET, D2PAK')
        b.R('10', 'HGATE', f'HG_{ref}', size='0603', near=(ref, 'G'))
    b.part('Q3', 'Transistor_FET:Q_NMOS_GDS', 'IPB020N10N5', D2PAK, {'G': 'DGATE', 'D': 'VSNS_FE', 'S': 'VSRC'},
           at=(116.5, 50), rot=180, mpn='IPB020N10N5ATMA1', mfr='Infineon', desc='100 V 2.0 mOhm FET, D2PAK')
    b.R('0.75m 1% 3W', 'VSNS_FE', 'VPROT', size='2512', ref='R201', at=(105.9, 50), rot=180, mpn='WSLP2512L7500FEA',
        mfr='Vishay')
    tie('VSNS_FE', 'VSNS_K', (107.7, 47.4), 180)
    tie('VPROT', 'VPROT_K', (104.1, 47.4), 0)
    b.part('U1', 'Power_Management:LTC4364HMS', 'LTC4364HMS-2', 'Package_SO:MSOP-16_3x4.039mm_P0.5mm',
           pins={'OUT': 'VPROT_K', 'SENSE': 'VSNS_K', 'DGATE': 'DGATE', 'SOURCE': 'VSRC', 'HGATE': 'HGATE',
                 'VCC': 'FE_VCC', '9': 'FE_VCC', 'UV': 'FE_UV', 'OV': 'FE_OV', 'GND': 'GND', '13': 'FE_FLT',
                 'ENOUT': 'FE_PG', 'TMR': 'FE_TMR', 'FB': 'FE_FB'}, nc=['3', '7'], at=(115, 39.5), rot=270,
           mpn='LTC4364HMS-2#PBF', mfr=ADI)
    b.R('2.2k 1% 0.5W HV', 'VBAT_RAW', 'FE_VCC', size='1210', near=('U1', '8'))
    tvs('D103', 'FE_VCC', 'SMAJ58A', SMA, 'SMAJ58A', near=('U1', '8'))
    b.C('100n 100V X7R', 'FE_VCC', size='0805', near=('U1', '8'))
    b.R('187k 1% HV', 'VBAT_RAW', 'FE_UV', size='1206', near=('U1', '10'))
    b.R('44.2k 1%', 'FE_UV', 'FE_OV', near=('U1', '10'))
    b.R('2.1k 1%', 'FE_OV', 'FE_DV', near=('U1', '11'))        # FE_DV reaches 1.24 V at 38 V, see U36
    b.R('7.87k 1%', 'FE_DV', 'GND', near=('U1', '11'))
    b.C('10n 50V X7R', 'FE_UV', near=('U1', '10'))
    b.C('1n 50V X7R', 'FE_OV', near=('U1', '11'))
    b.R('140k 1%', 'VPROT', 'FE_FB', size='0603', near=('U1', '16'))
    b.R('4.99k 1%', 'FE_FB', 'GND', near=('U1', '16'))
    b.C('22n 50V X7R', 'FE_TMR', size='0603', near=('U1', '15'))
    b.R('33', 'HGATE', 'HGATE_C', size='0603', near=('U1', '6'))
    b.C('6.8n 100V X7R', 'HGATE_C', size='0603', near=('U1', '6'))
    b.R('100k', '+3V3', 'FE_FLT', near=('U1', '13'))
    b.R('100k', '+3V3S', 'FE_PG', near=('U1', '14'))
    b.TP('HGATE', near=(122, 41))
    b.TP('VSRC', near=(127.5, 50))
    b.block('Battery current and protected rail')
    ina290('U2', 'VSNS_K', 'VPROT_K', 'IMON_BAT', near=(105.5, 44.5))
    for x in (103.0, 106.4, 109.8):
        b.C('10u 50V X7R', 'VPROT', size='1210', at=(x, 58.6), rot=270)
    b.TP('VPROT', near=(100, 57))
    b.block('Input filter')
    b.part('L1', 'Device:L', '0.45u 40A', 'Inductor_SMD:L_Coilcraft_XAL1010-XXX', {'1': 'VPROT', '2': 'VIN_PWR'},
           at=(95.8, 50), rot=180, mpn='XAL1010-451MED', mfr='Coilcraft')
    b.TP('VIN_PWR', near=(88, 50))
    # 40 V stand-off: the surge stopper lets 37.7 V through. Catches the energy that a restart may pump back from the 23.5 V bus
    tvs('D113', 'VIN_PWR', 'SMCJ40A', SMC, 'SMCJ40A', at=(92.25, 6.0), rot=180)

    b.block('Analogue grounds of the two converter controllers, one tie each')
    for s_, u in (('A', 'U3'), ('B', 'U4')):
        b.part('NT', 'Device:NetTie_2', 'AGND to GND', 'NetTie:NetTie-2_SMD_Pad0.5mm', {'1': f'AGND_{s_}', '2': 'GND'},
               near=(u, 'AGND'), silk=False)

    # ============================================================================================== main converter
    common = dict(EN='EN_UVLO', SS='SS_AB')

    def phase(n, x0, y0, u, q, l_ref, rs, ri, uina, slave):
        """One LM5176 phase. (x0, y0) is the inductor centre; the FET row is above it, the controller above that."""
        s = 'B' if slave else 'A'
        vo, sw1, sw2, cs, ag = f'VO_{s}', f'SW1_{s}', f'SW2_{s}', f'CS_{s}', f'AGND_{s}'
        yf, yu = y0 - 12.2, y0 - 23.8
        b.sheet(f'Main converter phase {s}', ('Slave' if slave else 'Master') + ' LM5176 four-switch buck-boost, '
                '8.3 A output limit, 260 kHz from the supervisor (245 kHz free running), forced CCM without hiccup.')
        b.block('Power stage')
        b.part(l_ref, 'Device:L', '4.7u 39A', 'Inductor_SMD:L_Coilcraft_XAL1510-472', {'1': sw1, '2': sw2}, at=(x0, y0),
               rot=180, mpn='XAL1510-472MED', mfr='Coilcraft')
        fets = [(f'Q{q}', f'HG1_{s}', 'VIN_PWR', sw1, x0 + 12.5, 90), (f'Q{q+1}', f'LG1_{s}', sw1, cs, x0 + 6.2, 270),
                (f'Q{q+2}', f'LG2_{s}', sw2, cs, x0 - 6.2, 270), (f'Q{q+3}', f'HG2_{s}', vo, sw2, x0 - 12.5, 90)]
        for ref, g, d, src, x, rot in fets:
            b.part(ref, 'Transistor_FET:CSD18540Q5B', 'CSD18540Q5B', pins={'G': g, 'S': src, 'D': d}, at=(x, yf), rot=rot,
                   mpn='CSD18540Q5B', mfr=TI)
        b.R('4m 1% 3W', cs, 'GND', size='2512', ref=rs, at=(x0 - 0.06, yf - 0.15), rot=270, mpn='WSLP25124L000FEA', mfr='Vishay')
        for i in range(4):
            b.C('4.7u 100V X7R', 'VIN_PWR', size='1210', at=(x0 + 10.6 + 3.22 * i, yf - 6.6), rot=90)
        for i in range(4):
            b.C('10u 50V X7R', vo, size='1210', at=(x0 - 10.6 - 3.22 * i, yf - 6.6), rot=90)
        b.C('100n 100V X7R', 'VIN_PWR', cs, size='0603', near=(x0 + 9.4, yf - 3.6))
        b.C('100n 50V X7R', vo, cs, size='0603', near=(x0 - 9.4, yf - 3.6))
        for x, up in ((x0 + 15.2, 0.0), (x0 + 26.4, 3.6)):       # outer pair moved up to clear the M3 holes
            b.part('C', 'Device:C_Polarized', '56u 63V hybrid', 'Capacitor_SMD:CP_Elec_10x10.5',
                   {'1': 'VIN_PWR', '2': 'GND'}, at=(x, y0 - 0.4 - up), rot=270, mpn='EEHZC1J560P', mfr='Panasonic')
        for x, up in ((x0 - 15.4, 0.0), (x0 - 26.4, 3.6)):
            b.part('C', 'Device:C_Polarized', '470u 35V hybrid', 'Capacitor_SMD:CP_Elec_10x12.6',
                   {'1': vo, '2': 'GND'}, at=(x, y0 - 0.2 - up), rot=270, mpn='EEHZU1V471UP', mfr='Panasonic')
        b.R('6m 1% 3W', vo, '+23V5', size='2512', ref=ri, at=(x0 - 26.0, yf - 6.2), rot=180, mpn='WSLP25126L000FEA',
            mfr='Vishay')
        b.block('Controller')
        b.part(u, 'Regulator_Switching:LM5176PWP', 'LM5176PWP', at=(x0, yu), rot=270, mpn='LM5176PWPR', mfr=TI, pins={
            'EN/UVLO': common['EN'], 'VIN': f'VINF_{s}', 'VISNS': f'VISNS_{s}', 'MODE': f'MODE_{s}', 'DITH': ag,
            '6': f'RT_{s}', 'SLOPE': f'SLOPE_{s}', 'SS': common['SS'], 'COMP': f'COMP_{s}', 'AGND': ag, 'FB': f'FB_{s}',
            'VOSNS': vo, '13': f'ISN_{s}', '14': f'ISP_{s}', 'CSG': f'CSGF_{s}', 'CS': f'CSF_{s}', 'PGOOD': f'PG_{s}',
            'SW2': sw2, 'HDRV2': f'HD2_{s}', 'BOOT2': f'BT2_{s}', 'LDRV2': f'LD2_{s}', 'PGND': 'GND', 'VCC': f'VCC_{s}',
            'BIAS': '+12V', 'LDRV1': f'LD1_{s}', 'BOOT1': f'BT1_{s}', 'HDRV1': f'HD1_{s}', 'SW1': sw1, '29': 'GND'})
        for fet, drv, gate in ((q, 'HD1', 'HG1'), (q + 1, 'LD1', 'LG1'), (q + 2, 'LD2', 'LG2'), (q + 3, 'HD2', 'HG2')):
            pos = {'LD1': dict(at=(x0 + 5.2, yf - 4.6), rot=0), 'LD2': dict(at=(x0 - 4.0, yf - 4.6), rot=180)}.get(drv, dict(near=(f'Q{fet}', 'G')))
            b.R('2.2', f'{drv}_{s}', f'{gate}_{s}', size='0603', **pos)
        for i, sw in ((1, sw1), (2, sw2)):
            b.C('100n 50V X7R', f'BT{i}_{s}', sw, size='0603', at=(x0 + (3.575 if i == 1 else -1.625), yu + 4.47), rot=0 if i == 1 else 180)
            b.part('D', 'Diode:PMEG6010CEH', 'PMEG6010CEH', pins={'K': f'BT{i}_{s}', 'A': f'VCC_{s}'}, at=(x0 + (6.9 if i == 1 else -6.35), yu + 2.45), rot=90,
                   mpn='PMEG6010CEH', mfr='Nexperia')
        b.C('4.7u 16V X7R', f'VCC_{s}', size='0805', at=(x0 + 0.9, yu + 5.42), rot=270)    # VCC pad under the pin, HDRV and LDRV pass beside it
        b.C('1u 50V X7R', '+12V', size='0603', at=(x0 + 2.635, yu + 6.7), rot=270)
        b.R('10', 'VIN_PWR', f'VINF_{s}', size='0603', near=(u, 'VIN'))
        b.C('1u 100V X7S', f'VINF_{s}', size='0805', at=(x0 + 5.3, yu - 5.4), rot=90)
        b.R('10', 'VIN_PWR', f'VISNS_{s}', near=(u, 'VISNS'))
        b.C('100n 100V X7R', f'VISNS_{s}', ag, size='0603', near=(u, 'VISNS'))
        b.R('200k 1%', f'MODE_{s}', ag, near=(u, 'MODE'))      # CCM without hiccup: the 1 ms module peak may sit in current limit for more than 128 cycles
        b.R('32.4k 1%', f'RT_{s}', ag, near=(u, '6'))
        b.C('470p 50V C0G', f'SLOPE_{s}', ag, near=(u, 'SLOPE'))
        b.C('220n 16V X7R', 'SS_AB', ag, near=(u, 'SS')) if not slave else None
        b.R('27k 1%', f'COMP_{s}', f'COMPZ_{s}', near=(u, 'COMP'))
        b.C('100n 16V X7R', f'COMPZ_{s}', ag, near=(u, 'COMP'))
        b.C('180p 50V C0G', f'COMP_{s}', ag, near=(u, 'COMP'))
        b.R('102k 0.1%', vo, f'FB_{s}', size='0603', near=(u, 'FB'))
        b.R('3.6k 0.1%', f'FB_{s}', ag, near=(u, 'FB'))
        b.R('49.9', vo, f'ISP_{s}', at=(x0 - 22.9, yf - 9.1), rot=90)     # at the shunt pad (Kelvin)
        b.R('49.9', '+23V5', f'ISN_{s}', at=(x0 - 29.1, yf - 9.1), rot=90)
        b.C('100n 50V X7R', f'ISP_{s}', f'ISN_{s}', near=(u, '13'))
        b.R('100', cs, f'CSF_{s}', at=(x0 - 1.55, yf - 4.95), rot=90)               # at the shunt pad (Kelvin)
        b.R('100', 'GND', f'CSGF_{s}', at=(x0 + 2.45, yf + 2.3), rot=90)
        b.C('100p 50V C0G', f'CSF_{s}', f'CSGF_{s}', at=(x0 - 4.1, yu + 5.78), rot=180)
        b.R('10k', '+3V3S', f'PG_{s}', near=(u, 'PGOOD'))
        b.C('220p 50V C0G', f'SYNC_{s}', f'RT_{s}', near=(u, '6'))
        b.block('Phase current monitor')
        ina290(uina, vo, '+23V5', f'IMON_{s}', at=(x0 - 26.0, yf - 10.4), rot=270)
        if slave:
            b.R('150k 1%', f'FB_{s}', ag, near=(u, 'FB'))     # centres the trim range, see calc.py

    phase(1, 76, 34.3, 'U3', 4, 'L2', 'R202', 'R204', 'U5', False)
    phase(2, 76, 78.3, 'U4', 8, 'L3', 'R203', 'R205', 'U6', True)
    b.block('Current sharing amplifier')
    b.part('U7', 'Amplifier_Operational:TLV9061xDBV', 'TLV9061IDBVR', pins={'V+': '+3V3S', 'V-': 'GND', '+': 'SH_P',
           '-': 'SH_N', '1': 'SHARE'}, near=(66, 52), mpn='TLV9061IDBVR', mfr=TI)
    b.C('100n 16V X7R', '+3V3S', near=('U7', '5'))
    b.R('100k 1%', 'IMON_B', 'SH_P', near=('U7', '3'))
    b.C('100n 16V X7R', 'SH_P', near=('U7', '3'))
    b.R('100k 1%', 'IMON_A', 'SH_N', near=('U7', '4'))
    b.C('100n 16V X7R', 'SH_N', 'SHARE', near=('U7', '4'))
    b.R('169k 1%', 'SHARE', 'FB_B', near=('U4', 'FB'))
    b.TP('SHARE', near=('U7', '1'))

    b.sheet('Converter enable and overvoltage cut', 'Converters are off unless EN_HOLD is high. The 24.7 V bus cut works without firmware.')
    b.block('Undervoltage lockout and enable')
    b.R('71.5k 1%', 'VIN_PWR', 'EN_UVLO', size='0603', near=(86, 46))
    b.R('11.8k 1%', 'EN_UVLO', 'GND', near=(86, 46))
    b.C('100n 16V X7R', 'EN_UVLO', near=(86, 46))
    nfet('Q12', 'EN_N', 'EN_UVLO', near=(86, 46))
    b.R('470k', 'VPROT', 'EN_N', size='0603', near=('Q12', 'G'))
    b.part('D', 'Diode:BZT52Bxx', 'BZT52B10', pins={'K': 'EN_N', 'A': 'GND'}, mpn='BZT52B10', mfr='Diotec',
           near=('Q12', 'G'))
    nfet('Q13', 'EN_HOLD', 'EN_N', near=('Q12', 'G'))
    b.R('1k', 'EN_MAIN', 'EN_MAIN_R', near=(118, 30))
    diode('D', 'EN_MAIN_R', 'EN_HOLD', 'BAT54WS', 'Diode_SMD:D_SOD-323', 'BAT54WS', 'Diodes Inc', near=(118, 30))
    b.C('1u 16V X7R', 'EN_HOLD', size='0603', near=(118, 30))
    b.R('1M', 'EN_HOLD', 'GND', near=(118, 30))
    b.part('JP1', 'Connector_Generic:Conn_01x02', 'FORCE ON (bench)', 'Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical',
           {'1': '+3V3', '2': 'EN_FORCE'}, at=(112.6, 31))
    b.R('1k', 'EN_FORCE', 'EN_HOLD', near=('JP1', '2'))
    b.block('Overvoltage cut at 24.7 V')
    b.part('U8', 'ant:LMV431_SOT-23-5', 'LMV431BIM5', 'Package_TO_SOT_SMD:SOT-23-5', pins={'3': 'VREF_OV', '4': 'VREF_OV', '5': 'GND'},
           near=(95, 60.5), mpn='LMV431BIM5/NOPB', mfr=TI)
    b.R('2.2k', '+3V3S', 'VREF_OV', near=('U8', '3'))
    b.part('U9', 'Comparator:LMV331', 'LMV331IDBVR', 'Package_TO_SOT_SMD:SOT-23-5',
           {'+': 'OV_SNS', '-': 'VREF_OV', 'V+': '+3V3S', 'V-': 'GND', '4': 'OVP'}, near=(95, 60.5), mpn='LMV331IDBVR', mfr=TI)
    b.C('100n 16V X7R', '+3V3S', near=('U9', '5'))
    b.R('189k 0.1%', '+23V5', 'OV_SNS', size='0603', near=('U9', '1'))
    b.R('10k 0.1%', 'OV_SNS', 'GND', near=('U9', '1'))
    b.C('1n 50V X7R', 'OV_SNS', near=('U9', '1'))
    b.R('10k', '+3V3S', 'OVP', near=('U9', '4'))
    nfet('Q14', 'OVP', 'EN_UVLO', near=('U9', '4'))
    b.TP('EN_UVLO', near=(86, 46))
    b.TP('OVP', near=('U9', '4'))
    b.block('Load dump cut: converters stop above 38 V at the battery')
    b.part('U36', 'Comparator:LMV331', 'LMV331IDBVR', 'Package_TO_SOT_SMD:SOT-23-5',
           {'+': 'VREF_OV', '-': 'FE_DV', 'V+': '+3V3S', 'V-': 'GND', '4': 'EN_UVLO'}, near=(103, 61.5), mpn='LMV331IDBVR', mfr=TI)
    b.C('100n 16V X7R', '+3V3S', near=('U36', '5'))
    b.C('1n 50V X7R', 'FE_DV', near=('U36', '3'))
    # EN_UVLO would reach 5.6 V while VIN_PWR sits at the 37.7 V clamp; the open outputs of U36 stand 5.5 V. Low leakage type:
    # it is reverse biased at the 1.22 V threshold and must not move it (calc.py)
    diode('D114', 'EN_UVLO', '+3V3S', 'BAS416', 'Diode_SMD:D_SOD-323', 'BAS416,115', 'Nexperia', sym='Device:D', at=(107.3, 65.0), rot=270)

    # ============================================================================================== standby
    b.sheet('Standby supply', '5 V 1 A always on. Fed from VPROT, or from the battery through a 200 V follower while VPROT is down.')
    b.block('Load dump bypass')
    diode('D104', 'VBAT_RAW', 'BYP_D', 'ES1D 200V', SMA, 'ES1D', 'onsemi', sym='Device:D', at=(121.5, 65.6))
    b.part('Q15', 'Transistor_FET:Q_NMOS_GDS', 'IRFR220N', 'Package_TO_SOT_SMD:TO-252-2',
           {'G': 'BYP_G', 'D': 'BYP_D', 'S': 'BYP_S'}, at=(119.5, 71.5), rot=0, mpn='IRFR220NTRPBF', mfr='Infineon')
    b.R('470k HV', 'BYP_D', 'BYP_G', size='1206', near=('Q15', 'G'))
    b.part('D', 'Diode:BZT52Bxx', 'BZT52B27', pins={'K': 'BYP_G', 'A': 'GND'}, mpn='BZT52B27', mfr='Diotec', near=('Q15', 'G'))
    b.part('D', 'Diode:BZT52Bxx', 'BZT52B12', pins={'K': 'BYP_G', 'A': 'BYP_S'}, mpn='BZT52B12', mfr='Diotec', near=('Q15', 'S'))
    b.C('10n 100V X7R', 'BYP_G', size='0603', near=('Q15', 'G'))
    diode('D105', 'BYP_S', 'VSBY_IN', 'SS1H10', SMA, 'SS1H10-E3/61T', 'Vishay', at=(116.5, 78.3), rot=0)
    diode('D106', 'VPROT', 'VSBY_IN', 'SS1H10', SMA, 'SS1H10-E3/61T', 'Vishay', at=(116.5, 82), rot=0)
    b.block('5 V buck')
    b.part('U10', 'Regulator_Switching:LMR36510ADDA', 'LMR36510ADDAR', pins={'PGND': 'GND', 'VIN': 'VSBY_IN', 'EN': 'VSBY_IN',
           'FB': 'FB_5V', 'VCC': 'VCC_5V', 'BOOT': 'BT_5V', 'SW': 'SW_5V', '9': 'GND'}, nc=['PG'], at=(126.5, 80), rot=0,
           mpn='LMR36510ADDAR', mfr=TI)
    b.C('2.2u 100V X7R', 'VSBY_IN', size='1210', near=('U10', 'VIN'))
    b.C('2.2u 100V X7R', 'VSBY_IN', size='1210', near=('U10', 'VIN'))
    b.C('220n 100V X7R', 'VSBY_IN', size='0805', near=('U10', 'VIN'))
    b.C('1u 16V X7R', 'VCC_5V', size='0603', near=('U10', 'VCC'))
    b.C('100n 50V X7R', 'BT_5V', 'SW_5V', size='0603', near=('U10', 'BOOT'))
    b.part('L4', 'Device:L', '22u 3.6A', 'Inductor_SMD:L_Coilcraft_XAL5050-XXX', {'1': 'SW_5V', '2': '+5VSB'}, at=(134.8, 80),
           mpn='XAL5050-223MEC', mfr='Coilcraft')
    b.R('100k 1%', '+5VSB', 'FB_5V', near=('U10', 'FB'))
    b.R('24.9k 1%', 'FB_5V', 'GND', near=('U10', 'FB'))
    for _ in range(2):
        b.C('22u 16V X7R', '+5VSB', size='1210', near=('L4', '2'))
    b.TP('+5VSB', near=(140, 74))
    b.block('3.3 V supervisor rail')
    b.part('U11', 'Regulator_Linear:TLV75533PDBV', 'TLV75533PDBVR', pins={'IN': '+5VSB', 'EN': '+5VSB', 'GND': 'GND', 'OUT': '+3V3'},
           near=(142, 34), mpn='TLV75533PDBVR', mfr=TI)
    b.C('1u 16V X7R', '+5VSB', near=('U11', 'IN'), size='0603')
    b.C('10u 10V X7R', '+3V3', near=('U11', 'OUT'), size='0805')
    b.TP('+3V3', near=('U11', 'OUT'))
    b.block('Switched 3.3 V, on with the converters')
    pfet('Q16', '3V3S_G', '+3V3S', '+3V3', near=(116, 27))
    # 1M and 2.2 uF keep +3V3S up after EN_HOLD has stopped the converters, for any pair of Q13 and Q17 thresholds (calc.py)
    b.R('1M', '+3V3', '3V3S_G', near=('Q16', 'G'))
    b.R('1k', '3V3S_G', '3V3S_ON', near=('Q16', 'G'))
    b.C('2.2u 10V X7S', '+3V3', '3V3S_G', near=('Q16', 'G'))
    nfet('Q17', 'EN_HOLD', '3V3S_ON', near=('Q16', 'G'))
    b.C('4.7u 10V X7R', '+3V3S', size='0603', near=('Q16', 'D'))
    b.TP('+3V3S', near=('Q16', 'D'))
    b.block('Cabin unit supply switch')
    b.part('U12', 'Power_Management:TPS26600PWP', 'TPS26600PWPR', pins={'IN': '+5VSB', 'UVLO': 'VST_UV', 'OVP': 'GND', 'MODE': 'GND',
           '7': 'VST_EN', '8': 'GND', '17': 'GND', 'GND': 'GND', 'IMON': 'VST_IMON', 'ILIM': 'VST_ILIM', 'dVdT': 'VST_SS', '14': 'VST_FLT',
           'OUT': 'VSTBY'}, nc=['4', '13'], at=(139.5, 27), rot=0, mpn='TPS26600PWPR', mfr=TI)
    b.R('100k 1%', '+5VSB', 'VST_UV', near=('U12', 'UVLO'))
    b.R('40.2k 1%', 'VST_UV', 'GND', near=('U12', 'UVLO'))
    b.R('24k 1%', 'VST_ILIM', 'GND', near=('U12', 'ILIM'))
    b.R('30.1k 1%', 'VST_IMON', 'GND', near=('U12', 'IMON'))
    b.C('10n 50V X7R', 'VST_SS', near=('U12', 'dVdT'))
    b.C('1u 50V X7R', 'VSTBY', size='0603', near=('U12', 'OUT'))
    b.TP('VST_IMON', near=('U12', 'IMON'))

    # ============================================================================================== 12 V bus
    b.sheet('Camera bus 12 V 5 A', 'LMR51460-Q1 from the 23.5 V bus, 400 kHz.')
    b.block('12 V buck')
    b.part('U13', 'ant:LMR51460SQDRRRQ1', 'LMR51460SQDRRRQ1', 'Package_SON:WSON-12-1EP_3x3mm_P0.5mm_EP1.5x2.5mm_ThermalVias', pins={'SW': 'SW_12', 'BOOT': 'BT_12', 'PG': 'PG_12V', '6': 'RT_12',
           'FB': 'FB_12', 'GND': 'GND', '13': 'GND', 'EN': 'EN_12', 'VIN': '+23V5'}, at=(14.4, 31), rot=0, mpn='LMR51460SQDRRRQ1', mfr=TI)
    b.C('10u 50V X7R', '+23V5', size='1210', at=(16.8, 25.5), rot=90)
    b.C('10u 50V X7R', '+23V5', size='1210', at=(19.05, 30.35), rot=0)
    b.C('100n 50V X7R', '+23V5', size='0603', at=(19.9, 27.7), rot=0)
    b.C('100n 50V X7R', 'BT_12', 'SW_12', size='0603', at=(13.6, 33.9), rot=180)
    b.part('L5', 'Device:L', '10u 17.5A', 'Inductor_SMD:L_Coilcraft_XAL1010-XXX', {'1': 'SW_12', '2': '+12V'}, at=(6.6, 30.5), rot=180,
           mpn='XAL1010-103MED', mfr='Coilcraft')
    for _ in range(4):
        b.C('22u 25V X7R', '+12V', size='1210', near=(5, 22))
    b.R('100k 1%', '+12V', 'FB_12', near=('U13', 'FB'))
    b.R('7.15k 1%', 'FB_12', 'GND', near=('U13', 'FB'))
    b.R('34.8k 1%', 'RT_12', 'GND', near=('U13', '6'))
    b.R('100k 1%', '+23V5', 'EN_12', near=('U13', 'EN'))
    b.R('7.5k 1%', 'EN_12', 'GND', near=('U13', 'EN'))
    nfet('Q18', 'OFF_12V', 'EN_12', near=('U13', 'EN'))
    b.R('100k', 'OFF_12V', 'GND', near=('Q18', 'G'))
    b.R('10k', '+3V3S', 'PG_12V', near=('U13', 'PG'))
    b.TP('+12V', near=(5, 22))

    # ============================================================================================== outputs
    def nano1(ref, net, at, rot, name, desc, dnp=False):
        b.part(ref, 'Connector_Generic:Conn_01x02', name, NANO1, {'1': net, '2': 'GND'}, at=at, rot=rot,
               mpn='105313-1102', mfr=MOLEX, desc=desc, dnp=dnp)

    def out_parts(net, ref, near, at=None, dnp=False):
        b.C('1u 50V X7R', net, size='0805', near=(ref, 'OUT'), side='bottom', dnp=dnp)
        tvs('D', net, 'SMF26A', SOD123F, 'SMF26A', dnp=dnp, **(at or dict(near=near, side='bottom')))

    b.sheet('Carrier output', 'Hot swap controller for the compute carrier, 11 A continuous, 27.5 A fault limit, 25.0 V second overvoltage cut.')
    b.block('Hot swap')
    b.R('2m 1% 3W', '+23V5', 'VCAR_S', size='2512', ref='R206', at=(40.6, 30.5), rot=90, mpn='WSLP25122L000FEA', mfr='Vishay')    # 27.5 A: lets the 1 ms peak of a T5000 pass
    b.part('Q19', 'Transistor_FET:Q_NMOS_GDS', 'IPB048N15N5LF', D2PAK, {'G': 'CAR_G', 'D': 'VCAR_S', 'S': 'VCAR'}, at=(31.6, 29),
           mpn='IPB048N15N5LFATMA1', mfr='Infineon', desc='150 V 4.8 mOhm linear FET, D2PAK')
    b.part('U14', 'Power_Management:LM5069MM-2', 'LM5069MM-2', pins={'SENSE': 'VCAR_SK', 'VIN': 'V23_K', 'UVLO': 'CAR_UV', 'OVLO': 'CAR_OV',
           'GND': 'GND', 'TIMER': 'CAR_T', 'PWR': 'CAR_PWR', 'PGD': 'CAR_PG', 'OUT': 'VCAR', 'GATE': 'CAR_GD'}, fp='ant:MSOP-10_W3mm', at=(33, 37.9), rot=0,
           mpn='LM5069MM-2/NOPB', mfr=TI)
    b.R('10', 'CAR_GD', 'CAR_G', size='0603', near=('Q19', 'G'), side='bottom')
    b.C('100n 50V X7R', 'V23_K', size='0603', near=('U14', 'VIN'))
    tie('+23V5', 'V23_K', (43.1, 31.9), 90)
    tie('VCAR_S', 'VCAR_SK', (43.1, 29.1), 270)
    b.R('95.3k 1%', '+23V5', 'CAR_UV', near=('U14', 'UVLO'))
    b.R('16.5k 1%', 'CAR_UV', 'GND', near=('U14', 'UVLO'))
    b.R('47k 0.1%', '+23V5', 'CAR_OV', near=('U14', 'OVLO'))
    b.R('5.23k 0.1%', 'CAR_OV', 'GND', near=('U14', 'OVLO'))
    b.R('26.1k 1%', 'CAR_PWR', 'GND', near=('U14', 'PWR'))
    b.C('220n 16V X7R', 'CAR_T', near=('U14', 'TIMER'), size='0603')
    nfet('Q20', 'CAR_OFF', 'CAR_UV', near=('U14', 'UVLO'))
    b.R('100k', '+3V3S', 'CAR_OFF', near=('Q20', 'G'))
    b.R('10k', '+3V3S', 'CAR_PG', near=('U14', 'PGD'))
    ina290('U15', 'V23_K', 'VCAR_SK', 'IMON_CAR', near=(42.5, 25))
    b.block('Carrier connector')
    b.part('J2', 'Connector_Generic:Conn_02x03_Top_Bottom', 'CARRIER +23V5', 'Connector_Molex:Molex_Mini-Fit_Jr_5569-06A2_2x03_P4.20mm_Horizontal',
           {('1', '2', '3'): 'VCAR', ('4', '5', '6'): 'GND'}, at=(27, 14.7), mpn='39-30-1060', mfr=MOLEX, desc='Mini-Fit Jr 5569, 2x3, right angle')
    tvs('D107', 'VCAR', 'SMBJ26A', 'Diode_SMD:D_SMB', 'SMBJ26A', at=(41.2, 17.2), rot=270)
    b.C('10u 50V X7R', 'VCAR', size='1210', near=(24, 25), side='bottom')
    b.TP('VCAR', near=(24, 25))

    def efuse(ref, ch, out, ilim, imon, uv, at, rot, near, dat=None, dnp=False, cin=None):
        b.part(ref, 'Power_Management:TPS26600PWP', 'TPS26600PWPR', pins={'IN': '+23V5', 'UVLO': uv, 'OVP': 'GND', 'MODE': 'GND',
               '7': f'EN_{ch}', '8': 'GND', '17': 'GND', 'GND': 'GND', 'IMON': f'IMON_{ch}', 'ILIM': f'ILIM_{ch}', 'dVdT': f'SS_{ch}',
               '14': f'FLT_{ch}', 'OUT': out}, nc=['4', '13'], at=at, rot=rot, mpn='TPS26600PWPR', mfr=TI, dnp=dnp)
        b.C('100n 50V X7R', '+23V5', size='0603', dnp=dnp, **(cin or dict(near=(ref, '1'))))
        b.R(ilim, f'ILIM_{ch}', 'GND', near=(ref, 'ILIM'), side='bottom', dnp=dnp)
        b.R(imon, f'IMON_{ch}', 'GND', near=(ref, 'IMON'), side='bottom', dnp=dnp)
        b.C('10n 50V X7R', f'IMON_{ch}', near=(ref, 'IMON'), side='bottom', dnp=dnp)
        b.C('47n 50V X7R', f'SS_{ch}', near=(ref, 'dVdT'), side='bottom', dnp=dnp)
        b.R('22k', f'EN_{ch}', 'GND', near=(ref, '7'), side='bottom', dnp=dnp)
        out_parts(out, ref, near, dat, dnp)

    b.sheet('Lidar outputs', '3 channels, 23.5 V, 2.14 A limit. Lidar B and C are an unfitted option (DNP) in the compact pod.')
    for i, (x, xj) in enumerate(((11.7, 12.9), (19.0, 20.2), (26.3, 27.5))):
        opt = i > 0                                     # the pod has one lidar; fit both blocks for lidar B and C
        b.block(f'Lidar {"ABC"[i]}' + (', option, not fitted' if opt else ''))
        # same pin order as the fan connectors: a plug in the wrong place finds ground on ground and +23.5 V on +23.5 V
        b.part(f'J{5+i}', 'Connector_Generic:Conn_02x02_Top_Bottom', f'LIDAR {"ABC"[i]}', NANO2, {'1': 'GND', '2': f'+V_LIDAR{i}'}, nc=['3', '4'],
               at=(xj, 76.4), rot=270, mpn='105314-1104', mfr=MOLEX, desc='Nano-Fit 2x2 right angle, black', dnp=opt)
        efuse(f'U{16+i}', f'LID{i}', f'+V_LIDAR{i}', '5.62k 1%', '15k 1%', 'UV_SENS', (x, 70), 270, (xj, 76), dnp=opt, cin=dict(at=(x + 3.6, 66.9), rot=270))

    b.sheet('Radar outputs', '5 channels, 23.5 V, 1.09 A limit.')
    b.block('Radar connector')
    b.part('J8', 'Connector_Generic:Conn_02x06_Top_Bottom', 'RADAR 0..4', NANO6,
           {**{str(i + 1): f'+V_RADAR{i}' for i in range(5)}, tuple(str(i) for i in range(6, 13)): 'GND'}, at=(14.2, 63.2), rot=180,
           mpn='105314-1112', mfr=MOLEX, desc='Nano-Fit 2x6 right angle, black')
    pos = [(22.6, 62.4), (22.6, 55.6), (22.6, 48.8), (33.4, 62.4), (33.4, 55.6)]
    for i, at in enumerate(pos):
        b.block(f'Radar {i}')
        efuse(f'U{19+i}', f'RAD{i}', f'+V_RADAR{i}', '11k 1%', '30.1k 1%', 'UV_SENS', at, 180, None,
              dat=dict(at=(17.4, 63.2 - 2.5 * i), rot=90, side='top') if i in (1, 3) else dict(at=(18.0, 63.2 - 2.5 * i), rot=180, side='bottom'))

    b.sheet('Fan outputs', '2 channels, 23.5 V, 1.09 A limit, PWM and tachometer.')
    for i, (x, xj) in enumerate(((33.6, 34.9), (40.9, 41.95))):
        b.block(f'Fan {i + 1}')
        b.part(f'J{9+i}', 'Connector_Generic:Conn_02x02_Top_Bottom', f'FAN {i+1}', NANO2, {'1': 'GND', '2': f'+V_FAN{i}', '3': f'TACH{i}_J', '4': f'PWM{i}_J'},
               at=(xj, 76.4), rot=270, mpn='105314-1104', mfr=MOLEX, desc='Nano-Fit 2x2 right angle')
        efuse(f'U{24+i}', f'FAN{i}', f'+V_FAN{i}', '11k 1%', '30.1k 1%', 'UV_FAN', (x, 70), 270, (xj, 74))
        b.R('10k', '+3V3S', f'TACH{i}_J', near=(f'J{9+i}', '3'), side='bottom')
        b.R('1k', f'TACH{i}_J', f'TACH{i}', near=(f'J{9+i}', '3'), side='bottom')
        b.C('1n 50V X7R', f'TACH{i}', near=(f'J{9+i}', '3'), side='bottom')
        nfet(f'Q{21+i}', f'PWM{i}', f'PWM{i}_D', near=(f'J{9+i}', '4'), side='bottom')
        b.R('100', f'PWM{i}_D', f'PWM{i}_J', near=(f'J{9+i}', '4'), side='bottom')
        b.R('100k', f'PWM{i}', 'GND', near=(f'Q{21+i}', 'G'), side='bottom')

    b.sheet('Camera outputs', '2 channels, 12 V, 2.64 A limit.')
    for i, (x, xj) in enumerate(((11.9, 10.5), (19.6, 18.0))):
        b.block(f'Camera board {"AB"[i]}')
        ref, ch, out = f'U{26+i}', f'CAM{i}', f'+V_CAM{i}'
        nano1(f'J{3+i}', out, (xj, 11.2), 90, f'CAM {"AB"[i]} 12V', 'Nano-Fit 1x2 right angle')
        b.part(ref, 'Power_Management:TPS26631PWP', 'TPS26631PWPR', pins={'IN': '+12V', 'IN_SYS': '+12V', 'UVLO': 'UV_CAM', 'OVP': 'GND', 'GND': 'GND',
               '21': 'GND', 'dVdT': f'SS_{ch}', 'ILIM': f'ILIM_{ch}', 'MODE': 'GND', '13': f'EN_{ch}', 'IMON': f'IMON_{ch}', '15': f'FLT_{ch}',
               'PGTH': 'GND', 'OUT': out}, nc=['4', '5', 'PGOOD'], at=(x, 18), rot=90, mpn='TPS26631PWPR', mfr=TI)
        b.C('1u 50V X7R', '+12V', size='0603', near=(ref, '1'), side='bottom')
        b.R('6.81k 1%', f'ILIM_{ch}', 'GND', near=(ref, 'ILIM'), side='bottom')
        b.R('33.2k 1%', f'IMON_{ch}', 'GND', near=(ref, 'IMON'), side='bottom')
        b.C('10n 50V X7R', f'IMON_{ch}', near=(ref, 'IMON'), side='bottom')
        b.C('22n 50V X7R', f'SS_{ch}', near=(ref, 'dVdT'), side='bottom')
        b.R('22k', f'EN_{ch}', 'GND', near=(ref, '13'), side='bottom')
        b.C('10u 25V X7R', out, size='1206', near=(ref, 'OUT'), side='bottom')
        tvs('D', out, 'SMF15A', SOD123F, 'SMF15A', near=(xj, 13.5), side='bottom')

    # ============================================================================================== output control
    b.sheet('Output control and telemetry', 'I2C expanders for enables and faults, analogue multiplexers for current monitors.')
    b.block('Enable expander 0x20')
    def pcal(ref, addr, p0, p1, at, rot=0, nc=()):
        pins = {'1': 'EXP_INT', '2': '+3V3', '24': '+3V3', '3': '+3V3', '12': 'GND', '21': addr, 'SCL': 'SCL', 'SDA': 'SDA'}
        pins.update({str(4 + i): n for i, n in enumerate(p0)})
        pins.update({str(13 + i): n for i, n in enumerate(p1) if n})
        b.part(ref, 'Interface_Expansion:PCAL6416APW', 'PCAL6416APW', pins=pins, nc=nc, at=at, rot=rot, mpn='PCAL6416APW,118', mfr='NXP')
        b.C('100n 16V X7R', '+3V3', near=(ref, '24'))
    pcal('U28', 'GND', [f'EN_LID{i}' for i in range(3)] + [f'EN_RAD{i}' for i in range(5)],
         ['EN_CAM0', 'EN_CAM1', 'EN_FAN0', 'EN_FAN1', 'CAR_OFF', 'LED_RUN', 'LED_ERR', None], (6.4, 43), nc=['20'])
    b.block('Fault expander 0x21')
    pcal('U29', '+3V3', [f'FLT_LID{i}' for i in range(3)] + [f'FLT_RAD{i}' for i in range(5)],
         ['FLT_CAM0', 'FLT_CAM1', 'FLT_FAN0', 'FLT_FAN1', 'VST_FLT', 'CAR_PG', 'PG_12V', None], (14.6, 43), nc=['20'])
    b.block('System expander 0x22')
    b.part('U30', 'Interface_Expansion:TCA9534', 'TCA9534PWR', 'Package_SO:TSSOP-16_4.4x5mm_P0.65mm', {
        'A0': 'GND', 'A1': '+3V3', 'A2': 'GND', 'P0': 'FE_PG', 'P1': 'VST_EN', 'P2': 'CAN_STB', 'P3': 'LOOP_DRV', 'P4': 'OFF_12V',
        'P5': 'PG_A', 'P6': 'PG_B', 'P7': 'STOP_DROP', '13': 'EXP_INT', 'SCL': 'SCL', 'SDA': 'SDA', 'VDD': '+3V3', 'GND': 'GND'},
        at=(130.5, 32.5), rot=90, mpn='TCA9534PWR', mfr=TI)
    b.C('100n 16V X7R', '+3V3', near=('U30', '16'))
    b.R('4.7k', '+3V3', 'SCL', near=('U30', '14'), side='bottom')
    b.R('4.7k', '+3V3', 'SDA', near=('U30', '15'), side='bottom')
    b.R('10k', '+3V3', 'EXP_INT', near=('U30', '13'), side='bottom')
    b.block('Current monitor multiplexers')
    def mux(ref, d, s, near):
        b.part(ref, 'Analog_Switch:TMUX1208PW', 'TMUX1208PWR', pins={'A0': 'MUX_S0', 'A1': 'MUX_S1', 'A2': 'MUX_S2', 'EN': '+3V3S',
               'VDD': '+3V3S', 'VSS': 'GND', 'GND': 'GND', 'D': d, **{f'S{i+1}': n for i, n in enumerate(s)}}, mpn='TMUX1208PWR', mfr=TI, **near)
        b.C('100n 16V X7R', '+3V3S', near=(ref, 'VDD'))
    mux('U31', 'MUX_A', [f'IMON_LID{i}' for i in range(3)] + [f'IMON_RAD{i}' for i in range(5)], dict(at=(33.0, 47.4), rot=0))
    mux('U32', 'MUX_B', ['IMON_CAM0', 'IMON_CAM1', 'IMON_FAN0', 'IMON_FAN1', 'IMON_CAR', 'IMON_A', 'IMON_B', 'IMON_BAT'], dict(at=(24.0, 41.6), rot=0))
    b.block('Common turn-on thresholds')
    for net, src, top, bot in (('UV_SENS', '+23V5', '140k 1%', '10k 1%'), ('UV_FAN', '+23V5', '140k 1%', '10k 1%'), ('UV_CAM', '+12V', '73.2k 1%', '10k 1%')):
        spot = {'UV_SENS': (28, 58), 'UV_FAN': (37, 65.5), 'UV_CAM': (15.8, 23)}[net]
        b.R(top, src, net, near=spot, side='bottom')
        b.R(bot, net, 'GND', near=spot, side='bottom')
        b.C('10n 50V X7R', net, near=spot, side='bottom')

    # ============================================================================================== supervisor
    b.sheet('Supervisor', 'STM32G474CET6 on the standby rail.')
    b.block('Microcontroller')
    b.part('U33', 'ant:STM32G474CET6', 'STM32G474CET6', 'Package_QFP:LQFP-48_7x7mm_P0.5mm', at=(125, 20), rot=0, mpn='STM32G474CET6', mfr=ST, pins={
        'VBAT': '+3V3', 'VDD': '+3V3', 'VSS': 'GND', 'VSSA': 'GND', 'VDDA': 'VDDA', 'VREF+': 'VDDA',
        'PC13': 'EXP_INT', '3': 'FE_FLT', '4': 'OVP', '5': 'XTAL_I', '6': 'XTAL_O', '7': 'NRST',
        'PA0': 'MUX_A', 'PA1': 'MUX_B', 'PA2': 'V_BAT', 'PA3': 'V_PROT', 'PA4': 'V_23', 'PA5': 'V_12', 'PA6': 'T_A', 'PA7': 'T_B',
        'PB0': 'T_FE', 'PB1': 'STOP_STATE', 'PB2': 'IGN_ADC', 'PB10': 'TACH1', 'PB11': 'SUP_OK', 'PB12': 'MUX_S0', 'PB13': 'SYNC_BD',
        'PB14': 'MUX_S1', 'PB15': 'MUX_S2', 'PA8': 'SYNC_AD', 'PA9': 'UART_TX', 'PA10': 'UART_RX', 'PA11': 'CAN_RX', 'PA12': 'CAN_TX',
        'PA13': 'SWDIO', 'PA14': 'SWCLK', 'PA15': 'SCL', 'PB3': 'TACH0', 'PB4': 'PWM0', 'PB5': 'PWM1', 'PB6': 'EN_MAIN', 'PB7': 'SDA',
        '45': 'BOOT0', 'PB9': 'PWR_EN'})
    for p in ('1', '24', '36', '48'):
        b.C('100n 16V X7R', '+3V3', near=('U33', p))
    b.C('4.7u 10V X7R', '+3V3', size='0603', near=('U33', '48'))
    b.FB('600R 500mA', '+3V3', 'VDDA', near=('U33', '21'))
    b.C('1u 16V X7R', 'VDDA', size='0603', near=('U33', '21'))
    b.C('100n 16V X7R', 'VDDA', near=('U33', '20'))
    b.C('100n 16V X7R', 'NRST', near=('U33', '7'))
    b.part('Y1', 'Device:Crystal_GND24', '24 MHz 8 pF', 'Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm', {'1': 'XTAL_I', '3': 'XTAL_OR', '2': 'GND', '4': 'GND'},
           near=('U33', '5'), mpn='ABM8-24.000MHZ-8-D1X-T', mfr='Abracon')
    b.R('0', 'XTAL_O', 'XTAL_OR', near=('U33', '6'))
    b.C('10p 50V C0G', 'XTAL_I', near=('Y1', '1'))
    b.C('10p 50V C0G', 'XTAL_OR', near=('Y1', '3'))
    b.R('10k', 'BOOT0', 'GND', near=('U33', '45'), side='bottom')
    b.R('22', 'SYNC_AD', 'SYNC_A', near=('U33', '30'))
    b.R('22', 'SYNC_BD', 'SYNC_B', near=('U33', '27'))
    b.block('Debug connector')
    b.part('J13', 'Connector:Conn_ARM_JTAG_SWD_10', 'SWD', 'Connector_PinHeader_1.27mm:PinHeader_2x05_P1.27mm_Vertical_SMD', {
        '1': '+3V3', '2': 'SWDIO', '3': 'GND', '4': 'SWCLK', '5': 'GND', '9': 'GND', '10': 'NRST'}, nc=['6', '7', '8'], at=(115.5, 14),
        mpn='FTSH-105-01-L-DV-K', mfr='Samtec')
    b.block('Voltage and temperature sensing')
    for net, src, rt, rb, sz in (('V_PROT', 'VPROT', '150k 1%', '10k 1%', '0603'), ('V_23', '+23V5', '100k 1%', '10k 1%', '0603'),
                                 ('V_12', '+12V', '47k 1%', '10k 1%', '0402')):
        b.R(rt, src, net, size=sz, near=('U33', '14'), side='bottom')
        b.R(rb, net, 'GND', near=('U33', '14'), side='bottom')
        b.C('100n 16V X7R', net, near=('U33', '14'), side='bottom')
    b.R('150k 1% HV', 'VBAT_RAW', 'V_BAT_M', size='1206', near=(134, 38))
    b.R('150k 1% HV', 'V_BAT_M', 'V_BAT', size='1206', near=(130, 37.5))
    b.R('10k 1%', 'V_BAT', 'GND', near=('U33', '10'), side='bottom')
    b.C('100n 16V X7R', 'V_BAT', near=('U33', '10'), side='bottom')
    for net, at in (('T_A', (88.5, 25.8)), ('T_B', (88.5, 69.8)), ('T_FE', (128.5, 50))):
        b.part('TH', 'Device:Thermistor_NTC', '10k B3435', 'Resistor_SMD:R_0402_1005Metric', {'1': net, '2': 'GND'}, near=at,
               mpn='NCP15XH103F03RC', mfr='Murata')
        b.R('10k 1%', '+3V3S', net, near=('U33', '16'), side='bottom')
        b.C('100n 16V X7R', net, near=('U33', '16'), side='bottom')
    b.block('Status LEDs')
    nfet('Q23', '3V3S_LED', 'LED_K', near=(106, 14))
    b.R('1k', '+3V3S', '3V3S_LED', near=('Q23', 'G'))
    for net, r in (('VPROT', '10k'), ('+23V5', '15k'), ('+12V', '6.8k'), ('+5VSB', '2.2k'), ('+3V3', '1k')):
        led(net, r, near=(106, 12), grade='power' if net == 'VPROT' else '')     # R153 takes 58 mW at the 26 V jump start
    for net, col in (('LED_RUN', 'green'), ('LED_ERR', 'red')):
        b.R('1k', '+3V3S', net + '_A', near=(106, 17))
        b.part('D', 'Device:LED', col + ' ' + net[4:], 'LED_SMD:LED_0603_1608Metric', {'A': net + '_A', 'K': net}, near=(106, 17),
               mpn='LTST-C191KGKT' if col == 'green' else 'LTST-C191KRKT', mfr='Lite-On')

    # ============================================================================================== cabin and service
    b.sheet('Cabin interface, stop loop and service', 'J11 to RK-CAB, J12 to RK-NET, J14 motion permitted contact.')
    b.block('Cabin connector')
    b.part('J11', 'Connector_Generic:Conn_02x04_Top_Bottom', 'CABIN', 'Connector_Molex:Molex_Micro-Fit_3.0_43045-0800_2x04_P3.00mm_Horizontal', {
        '1': 'VSTBY', '2': 'GND', '3': 'SVC_CAN_H', '4': 'SVC_CAN_L', '5': 'ESTOP_OUT', '6': 'ESTOP_RET', '7': 'PWR_EN_J', '8': 'IGN_J'},
        at=(149.8, 13.2), rot=270, mpn='43045-0800', mfr=MOLEX, desc='Micro-Fit 3.0 2x4 right angle')
    tvs('D108', 'VSTBY', 'SMF18A', SOD123F, 'SMF18A', near=('J11', '1'), side='bottom')
    b.block('Power enable and ignition sense')
    b.R('15k 1% HV', 'PWR_EN_J', 'PWR_EN', size='1206', near=('J11', '7'), side='bottom')
    b.R('1M 1%', 'PWR_EN', 'GND', near=('J11', '7'), side='bottom')
    b.part('JP4', 'Jumper:SolderJumper_2_Bridged', 'AUTO START', 'Jumper:SolderJumper-2_P1.3mm_Bridged_RoundedPad1.0x1.5mm',
           {'1': '+3V3', '2': 'PWR_AUTO'}, at=(150.2, 30.9), rot=180)
    b.R('47k 1%', 'PWR_AUTO', 'PWR_EN', near=('JP4', '2'))      # open pin 7 reads 3.15 V (run), pin 7 to ground reads 0.79 V (off)
    b.C('100n 16V X7R', 'PWR_EN', near=('J11', '7'), side='bottom')
    b.part('D', 'Diode:BZT52Bxx', 'BZT52B5V1', pins={'K': 'PWR_EN', 'A': 'GND'}, mpn='BZT52B5V1', mfr='Diotec', near=('J11', '7'), side='bottom')
    b.R('150k 1% HV', 'IGN_J', 'IGN_M', size='1206', near=('J11', '8'), side='bottom')
    b.R('150k 1% HV', 'IGN_M', 'IGN_ADC', size='1206', near=('J11', '8'), side='bottom')
    b.R('100k 1%', 'IGN_ADC', 'GND', near=('U33', '18'), side='bottom')
    diode('D', 'IGN_ADC', '+3V3', 'BAT54WS', 'Diode_SMD:D_SOD-323', 'BAT54WS', 'Diodes Inc', near=('U33', '18'), side='bottom')
    b.C('100n 16V X7R', 'IGN_ADC', near=('U33', '18'), side='bottom')
    b.block('Service CAN FD')
    b.part('U34', 'ant:TCAN3413DR', 'TCAN3413DR', 'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm', pins={'TXD': 'CAN_TX', 'RXD': 'CAN_RX', 'GND': 'GND', '3': '+3V3', '5': '+3V3', 'CAN_L': 'SVC_CAN_L',
           'CAN_H': 'SVC_CAN_H', 'STB': 'CAN_STB'}, at=(138.6, 18.5), rot=0, mpn='TCAN3413DR', mfr=TI)
    b.C('100n 16V X7R', '+3V3', near=('U34', '3'))
    b.C('100n 16V X7R', '+3V3', near=('U34', '5'))
    b.R('10k', '+3V3', 'CAN_STB', near=('U34', '8'))
    b.R('60.4 1%', 'SVC_CAN_H', 'CAN_TH', size='0805', near=('U34', '7'), side='bottom')
    b.part('JP2', 'Jumper:SolderJumper_2_Bridged', 'CAN TERM', 'Jumper:SolderJumper-2_P1.3mm_Bridged_RoundedPad1.0x1.5mm',
           {'1': 'CAN_TH', '2': 'CAN_TM'}, near=(138, 12))
    b.R('60.4 1%', 'CAN_TM', 'SVC_CAN_L', size='0805', near=('U34', '6'), side='bottom')
    b.C('4.7n 50V X7R', 'CAN_TM', near=('U34', '6'), side='bottom')
    b.part('D109', 'Power_Protection:NUP2105L', 'NUP2105L', pins={'1': 'SVC_CAN_H', '2': 'SVC_CAN_L', '3': 'GND'}, near=('J11', '3'), mpn='NUP2105LT1G', mfr='onsemi')
    b.block('Stop loop drive and sense')
    pfet('Q24', 'LOOP_G', 'LOOP_5V', '+5VSB', near=(142, 8))
    b.R('100k', '+5VSB', 'LOOP_G', near=('Q24', 'G'))
    nfet('Q25', 'LOOP_DRV', 'LOOP_G', near=('Q24', 'G'))
    b.R('100k', 'LOOP_DRV', 'GND', near=('Q25', 'G'))
    diode('D110', 'LOOP_5V', 'LOOP_D', 'PMEG6010CEH', SOD123F, 'PMEG6010CEH', 'Nexperia', near=('Q24', 'D'), side='bottom')
    b.R('150 0.5W', 'LOOP_D', 'ESTOP_OUT', size='1210', near=('J11', '5'), side='bottom')
    tvs('D111', 'ESTOP_OUT', 'SMF18A', SOD123F, 'SMF18A', near=('J11', '5'), side='bottom')
    tvs('D112', 'ESTOP_RET', 'SMF18A', SOD123F, 'SMF18A', near=('J11', '6'), side='bottom')
    b.R('470 0.5W', 'ESTOP_RET', 'PERMIT_A', size='1210', near=('J11', '6'), side='bottom')
    b.R('100k 1%', 'ESTOP_RET', 'STOP_STATE', size='0603', near=('J11', '6'), side='bottom')
    b.R('22k 1%', 'STOP_STATE', 'GND', near=('U33', '17'), side='bottom')
    b.C('100n 16V X7R', 'STOP_STATE', near=('U33', '17'), side='bottom')
    b.part('JP5', 'Jumper:SolderJumper_2_Open', 'LOOP LINK', 'Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm',
           {'1': 'ESTOP_OUT', '2': 'ESTOP_RET'}, at=(150.2, 28.2), rot=0)
    b.block('Motion permitted contact')
    b.part('U35', 'Relay_SolidState:CPC1017N', 'CPC1017N', pins={'1': 'PERMIT_A', '2': 'PERMIT_K', '3': 'MOTION_B', '4': 'MOTION_A'}, near=(140, 14),
           mpn='CPC1017NTR', mfr='Littelfuse')
    nfet('Q26', 'SUP_OK', 'PERMIT_K', near=('U35', '2'))
    b.R('100k', 'SUP_OK', 'GND', near=('Q26', 'G'))
    b.part('J14', 'Connector_Generic:Conn_01x02', 'MOTION PERMITTED', 'Connector_Molex:Molex_Micro-Fit_3.0_43045-0200_2x01_P3.00mm_Horizontal',
           {'1': 'MOTION_A', '2': 'MOTION_B'}, at=(141, 9.8), mpn='43045-0200', mfr=MOLEX, desc='Micro-Fit 3.0 2x1 right angle')
    b.block('Optional sensor power drop')
    b.R('22k', 'ESTOP_RET', 'LOOP_OK', near=(118, 27), side='bottom')
    b.R('100k', 'LOOP_OK', 'GND', near=(118, 27), side='bottom')
    nfet('Q27', 'LOOP_OK', 'LOOP_OPEN', near=(118, 27), side='bottom')
    b.R('100k', '+3V3S', 'LOOP_OPEN', near=('Q27', 'D'), side='bottom')
    b.C('1u 16V X7R', 'LOOP_OPEN', size='0603', near=('Q27', 'D'), side='bottom')
    b.part('JP3', 'Jumper:SolderJumper_2_Open', 'STOP DROPS SENSORS', 'Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm',
           {'1': 'LOOP_OPEN', '2': 'STOP_DROP'}, near=(107, 10))
    b.R('100k', 'STOP_DROP', 'GND', near=('JP3', '2'))
    nfet('Q28', 'STOP_DROP', 'UV_SENS', near=(28, 58), side='bottom')
    nfet('Q29', 'STOP_DROP', 'UV_CAM', near=(15.8, 23), side='bottom')
    b.block('Service UART')
    b.part('J12', 'Connector_Generic_MountingPin:Conn_01x04_MountingPin', 'SERVICE UART', 'Connector_JST:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal', {
        '1': 'UART_3V3', '2': 'UART_TX_J', '3': 'UART_RX_J', '4': 'GND', 'MP': 'GND'}, at=(130.5, 3.6), rot=180, mpn='SM04B-SRSS-TB(LF)(SN)', mfr='JST')
    b.R('100', '+3V3', 'UART_3V3', near=('J12', '1'))
    b.R('330', 'UART_TX', 'UART_TX_J', near=('J12', '2'))
    b.R('330', 'UART_RX_J', 'UART_RX', near=('J12', '3'))
    b.R('100k', '+3V3', 'UART_RX', near=('U33', '32'), side='bottom')

    b.block('Bus decoupling and test points')
    for x in (42.0, 45.2, 48.4):
        b.C('10u 50V X7R', '+23V5', size='1210', at=(x, 45.6), rot=90)
    b.TP('+23V5', near=(43, 50))
    for _ in range(3):
        b.TP('GND', near=[(43, 53), (108, 46), (118, 9)][_])
    b.part('C301', 'Device:C_Polarized', '470u 35V hybrid', 'Capacitor_SMD:CP_Elec_10x12.6', {'1': '+23V5', '2': 'GND'}, at=(59.95, 5.9),
           mpn='EEHZU1V471UP', mfr='Panasonic', dnp=True)      # option: more storage on the 23.5 V bus, fitted only if a measurement asks for it

    layout(b)
    places = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'positions.json')))
    # the second pin row of J5, J6 and J7 needs the room of these seven parts on the bottom side
    places.update(C105=(14.9, 75.75, 90, 'bottom'), D9=(15.3, 79.75, 90, 'bottom'), C108=(19.3, 74.85, 180, 'bottom'), C109=(19.7, 72.85, 0, 'bottom'),
                  R89=(25.1, 74.4, 90, 'bottom'), Q21=(33.2, 81.8, 0, 'bottom'), R112=(32.8, 84.0, 0, 'bottom'))
    for p in b.parts:                                        # after layout(): its via arrays look at the hand-placed parts only
        if p.at is None:
            x, y, p.rot, p.side = places[p.ref]
            p.at = (x, y)
    return b


def layout(b):
    for x, y in ((4, 4), (156, 4), (4, 86), (156, 86), (49.6, 4.4), (102.4, 4.4), (49.6, 85.9), (102.4, 85.9)):
        b.hole(x, y)
    b.fiducials([(2.0, 9.5), (111, 3), (150, 88.5)])

    for p in b.parts:                                        # room for a via between two rows of 0402 parts
        if p.at is None and '0402' in p.fp.name and isinstance(p.near, tuple) and p.near[0] in ('U33', 'U3', 'U4'):
            p.clear = max(p.clear, 0.125)

    # ---- net classes. Heavy current runs in the pours below; class widths only cover the short branches. -----------
    b.netclass('HV', ['VBAT_RAW', 'BYP_D', 'V_BAT_M', 'TVS_MID'], width=0.5, clearance=0.5, via=0.7, drill=0.35)
    b.netclass('GATE', ['HD1_*', 'HD2_*', 'LD1_*', 'LD2_*', 'HG1_*', 'HG2_*', 'LG1_*', 'LG2_*', 'BT1_*', 'BT2_*', 'VCC_A', 'VCC_B',
                        'HGATE', 'DGATE'], width=0.4, clearance=0.16, via=0.6, drill=0.3)
    b.netclass('OUT', ['+V_LIDAR*', '+V_CAM*', '+V_RADAR*', '+V_FAN*'], width=0.5, clearance=0.16, via=0.7, drill=0.35)
    b.netclass('POWER', ['VPROT', 'VIN_PWR', '+23V5', '+12V', 'VSBY_IN', '+5VSB', 'VSTBY', 'SW_5V', 'SW_12', 'BYP_S', 'VCAR', 'VCAR_S',
                         'VSRC', 'VSNS_FE', 'VO_A', 'VO_B', 'CS_A', 'CS_B', 'SW1_*', 'SW2_*'], width=0.4, clearance=0.16, via=0.6, drill=0.3)
    b.netclass('RAIL', ['+3V3', '+3V3S', 'GND'], width=0.25, clearance=0.16, via=0.5, drill=0.25)

    F, I2, B = 'F.Cu', 'In2.Cu', 'B.Cu'
    b.zone('GND', 'In1.Cu')
    # In2 carries signal tracks as well. A polygon (not poly=None) makes the autorouter see it as a signal layer; the two
    # track keepouts protect the heavy pours: VIN_PWR from L1 to both phases, +23V5 from the phases to the carrier switch.
    b.zone('GND', I2, [(0.4, 0.4), (159.6, 0.4), (159.6, 89.6), (0.4, 89.6)], priority=0)
    b.keepout([(84.6, 14.0), (109.4, 14.0), (109.4, 77.0), (84.6, 77.0)], I2, vias=False, pour=False)
    b.keepout([(38.0, 12.0), (50.5, 12.0), (50.5, 65.0), (38.0, 65.0)], I2, vias=False, pour=False)
    for x, y in ((36.2, 86.2), (121.2, 66.2)):               # stitching vias that would come too close to a hole of J9 and to D104
        b.keepout([(x - .05, y - .05), (x + .05, y - .05), (x + .05, y + .05), (x - .05, y + .05)], [F, B], tracks=False, pour=False)
    b.zone('GND', [F, B], priority=0)

    def pour(net, layers, poly, prio=3, clearance=0.2):
        b.zone(net, layers, poly, priority=prio, clearance=clearance, solid=True, min_width=0.25)

    boxes = [(xf(pd.x, pd.y, p.at, p.rot, p.side), pd.w / 2, pd.h / 2, p.rot % 180) for p in b.parts if p.at is not None for pd in p.fp.pads]

    def vias(net, x0, y0, x1, y1, pitch=1.1, d=0.6, drill=0.3):
        """Via array that leaves out every position on a pad of a hand-placed part (no open via in a solder joint)."""
        nx, ny = round((x1 - x0) / pitch), round((y1 - y0) / pitch)
        for i in range(nx + 1):
            for j in range(ny + 1):
                x, y = x0 + (x1 - x0) * i / max(nx, 1), y0 + (y1 - y0) * j / max(ny, 1)
                if any(abs(x - q[0]) < (hw if a == 0 else hh) + d / 2 + 0.2 and abs(y - q[1]) < (hh if a == 0 else hw) + d / 2 + 0.2
                       for q, hw, hh, a in boxes):
                    continue
                b.via(net, x, y, d, drill)

    # ---- battery input and surge stopper ---------------------------------------------------------------------------
    raw = [(136.6, 38.4), (157.7, 38.4), (157.7, 50.2), (152.9, 50.2), (152.9, 52.3), (147.2, 52.3), (147.2, 64.4), (130.4, 64.4),
           (130.4, 70.4), (126.8, 70.4), (126.8, 66.7), (122.2, 66.7), (122.2, 62.4), (136.6, 62.4)]
    pour('VBAT_RAW', F, raw, clearance=0.6)
    pour('VBAT_RAW', B, [(136.6, 38.4), (147.2, 38.4), (147.2, 62.4), (136.6, 62.4)], clearance=0.6)
    vias('VBAT_RAW', 146.6, 39.5, 146.6, 60.5, 1.75)
    vias('VBAT_RAW', 137.6, 50.0, 144.8, 50.0, 1.2)
    src = [(121.4, 45.2), (134.2, 45.2), (134.2, 52.0), (129.2, 52.0), (129.2, 57.4), (134.2, 57.4), (134.2, 60.7), (121.4, 60.7)]
    pour('VSRC', [F, B], src)
    vias('VSRC', 127.9, 46.2, 127.9, 59.4, 1.1)
    vias('VSRC', 129.4, 48.4, 133.4, 50.8, 1.1)
    vias('VSRC', 122.4, 55.0, 126.4, 58.4, 1.1)
    vias('VSRC', 122.6, 46.25, 126.6, 46.25, 1.0)            # both sides of the Q3 source pin
    vias('VSRC', 122.6, 48.73, 126.6, 48.73, 1.0)
    vias('VSRC', 129.4, 59.95, 133.6, 59.95, 1.05)
    # both pours keep clear of the Kelvin taps. A short track takes each tap from the inner corner of the shunt pad, where no load current flows
    pour('VSNS_FE', F, [(108.85, 44.6), (120.2, 44.6), (120.2, 55.4), (107.8, 55.4), (107.8, 48.1), (108.85, 48.1)])
    pour('VPROT', F, [(98.5, 43.4), (102.95, 43.4), (102.95, 48.1), (104.0, 48.1), (104.0, 55.8), (112.0, 55.8), (112.0, 58.5), (98.5, 58.5)])
    b.track('VSNS_FE', [(108.4, 47.4), (108.4, 48.6)], 0.25, F)
    b.track('VPROT', [(103.4, 47.4), (103.4, 48.6)], 0.25, F)

    # ---- the two phases ----------------------------------------------------------------------------------------------
    for s, dy in (('A', 0.0), ('B', 44.0)):
        def sh(poly):
            return [(x, y + dy) for x, y in poly]
        pour(f'SW1_{s}', F, sh([(79.4, 20.7), (85.1, 20.7), (85.1, 23.95), (89.65, 23.95), (89.65, 27.8), (88.4, 28.6), (83.1, 28.6), (83.1, 41.0), (79.4, 41.0)]), 4)
        pour(f'SW2_{s}', F, sh([(60.9, 23.95), (67.0, 23.95), (67.0, 20.7), (72.6, 20.7), (72.6, 41.0), (68.9, 41.0), (68.9, 28.6), (62.5, 28.6), (62.5, 26.9), (60.9, 26.9)]), 4)
        pour(f'CS_{s}', F, sh([(67.2, 16.9), (84.8, 16.9), (84.8, 20.4), (67.2, 20.4)]), 4)
        pour('VIN_PWR', F, sh([(85.1, 15.9), (108.9, 15.9), (108.9, 31.8), (89.7, 31.8), (89.7, 28.0), (92.4, 28.0), (92.4, 23.65), (85.1, 23.65)]))
        vias('VIN_PWR', 93.2, 24.6 + dy, 107.8, 27.0 + dy, 1.2)
        vias('VIN_PWR', 93.0, 19.0 + dy, 97.4, 21.2 + dy, 1.1)
        if s == 'A':
            vias('VIN_PWR', 98.4, 16.8, 108.0, 19.2, 1.2)
        ax = 89.0 if s == 'A' else 85.8                          # phase B: stay clear of the VIN_PWR vias
        pour(f'AGND_{s}', B, sh([(63.0, 1.6), (ax, 1.6), (ax, 8.2), (63.0, 8.2)]), 4)
        if s == 'A': b.no_parts([(73.9, 4.9), (74.6, 5.6)])      # room for a via of the analogue ground at each net tie
        else: b.via('AGND_B', 73.6, 50.0)
        pour(f'VO_{s}', F, sh([(51.5, 13.2), (54.0, 13.2), (54.0, 15.9), (67.0, 15.9), (67.0, 23.65), (60.5, 23.65), (60.5, 27.3), (62.2, 27.3),
                              (62.2, 32.2), (47.8, 32.2), (47.8, 21.4), (51.5, 21.4)]))
        pour('+23V5', F, sh([(43.2, 13.0), (48.6, 13.0), (48.6, 20.8), (43.2, 20.8)]))
        vias('+23V5', 43.8, 13.8 + dy, 45.6, 19.8 + dy, 1.0)
        for x0, x1 in ((73.9, 78.1),):
            vias('GND', x0, 26.55 + dy, x1, 31.0 + dy, 1.05)
        # phase B: gaps in this row, because the VIN_PWR current on In2 has to pass through it
        for x0_, x1_ in ((85.6, 96.8),) if s == 'A' else ((87.4, 89.2), (91.0, 92.8), (94.6, 96.4)):
            vias('GND', x0_, 11.6 + dy, x1_, 12.5 + dy, 0.9)
        vias('GND', 55.2, 11.6 + dy, 66.2, 12.5 + dy, 0.9)
        for x, y in ((49.6, 38.0), (60.6, 41.8), (91.2, 41.4), (102.4, 37.8)):
            vias('GND', x - 1.6, y + dy, x + 1.6, y + dy, 0.8)
        # solid ground copper at the shunt, the ceramic capacitors and their vias (no thermal spokes in the hot loops)
        pour('GND', F, sh([(72.9, 23.4), (79.1, 23.4), (79.1, 31.8), (72.9, 31.8)]), 5)
        b.keepout(sh([(72.9, 20.5), (79.1, 20.5), (79.1, 23.4), (72.9, 23.4)]), [F, B], tracks=False, pour=False)     # no single via under the shunt
        pour('GND', F, sh([(84.9, 11.2), (98.0, 11.2), (98.0, 14.9), (84.9, 14.9)]), 5)
        pour('GND', F, sh([(54.4, 11.2), (67.1, 11.2), (67.1, 14.9), (54.4, 14.9)]), 5)
    # battery return: solid copper from the J101 stud into all four layers
    for lay in (F, 'In1.Cu', I2, B):
        pour('GND', lay, [(147.6, 54.6), (159.4, 54.6), (159.4, 71.5), (147.6, 71.5)], 1)
    vias('GND', 148.4, 68.4, 158.6, 70.6, 1.1)
    # the part above y = 14 leads to the transient diode D113
    pour('VIN_PWR', I2, [(84.6, 14.0), (97.5, 14.0), (97.5, 8.0), (94.2, 8.0), (94.2, 3.5), (98.9, 3.5), (98.9, 8.0), (100.7, 8.0), (100.7, 14.0),
                         (109.4, 14.0), (109.4, 77.0), (84.6, 77.0)])
    pour('VIN_PWR', F, [(93.7, 3.5), (98.6, 3.5), (98.6, 7.6), (93.7, 7.6)], 5)
    vias('VIN_PWR', 94.6, 3.95, 97.6, 3.95, 1.0)
    for y in (4.95, 5.95, 6.95):
        b.via('VIN_PWR', 98.05, y, 0.6, 0.3)
    pour('GND', F, [(86.9, 4.4), (91.9, 4.4), (91.9, 7.6), (86.9, 7.6)], 5)
    vias('GND', 91.1, 4.9, 91.1, 7.1, 1.1)
    pour('VIN_PWR', F, [(85.9, 42.8), (90.4, 42.8), (90.4, 45.0), (93.0, 45.0), (93.0, 55.0), (85.9, 55.0)])
    vias('VIN_PWR', 86.5, 43.4, 89.8, 54.4, 1.1)

    # ---- 23.5 V bus and carrier output ----------------------------------------------------------------------------------
    pour('+23V5', I2, [(1.0, 9.0), (53.2, 9.0), (53.2, 4.8), (58.6, 4.8), (58.6, 9.0), (67.6, 9.0), (67.6, 80.0), (1.0, 80.0)], 2)    # the tab leads to C301
    pour('+23V5', F, [(53.3, 4.7), (58.5, 4.7), (58.5, 8.2), (53.3, 8.2)], 5)
    vias('+23V5', 53.8, 7.6, 58.0, 7.6, 1.05)
    pour('GND', F, [(59.9, 4.7), (66.7, 4.7), (66.7, 7.1), (59.9, 7.1)], 5)
    vias('GND', 60.5, 5.35, 61.5, 6.45, 1.0)
    pour('+23V5', F, [(38.6, 32.0), (44.2, 32.0), (44.2, 37.2), (38.6, 37.2)])
    vias('+23V5', 39.2, 34.8, 43.6, 36.6, 0.88)
    pour('VCAR_S', F, [(28.3, 23.4), (43.9, 23.4), (43.9, 29.0), (38.1, 29.0), (38.1, 34.6), (28.3, 34.6)])
    # pins 1 and 2 of Q19 cut the front pour, so the source current changes to B.Cu around pin 3
    pour('VCAR', F, [(21.4, 12.9), (42.5, 12.9), (42.5, 16.6), (25.6, 16.6), (25.6, 25.4), (21.4, 25.4)])
    pour('VCAR', F, [(21.3, 29.9), (27.1, 29.9), (27.1, 34.3), (21.3, 34.3)])
    pour('VCAR', B, [(21.4, 12.9), (37.3, 12.9), (37.3, 16.9), (27.0, 16.9), (27.0, 34.3), (21.3, 34.3), (21.3, 27.5), (18.2, 27.5), (18.2, 26.0), (21.4, 26.0)])
    vias('VCAR', 21.9, 32.75, 26.5, 33.75, 1.0)
    vias('VCAR', 22.0, 30.27, 26.0, 30.27, 1.0)
    vias('VCAR', 22.0, 17.4, 25.0, 25.0, 1.1)
    b.no_parts([(21.2, 12.7), (27.2, 34.5)], 'bottom')
    b.no_parts([(21.2, 17.0), (25.6, 25.4)], 'top')
    b.no_parts([(21.2, 29.8), (27.2, 34.5)], 'top')
    b.no_parts([(36.5, 12.7), (42.6, 20.8)], 'top')

    # ---- 12 V bus ----------------------------------------------------------------------------------------------------------
    # from L5 past the output capacitors to the IN pins of U26 and U27
    pour('+12V', F, [(0.9, 11.2), (7.0, 11.2), (7.0, 13.3), (5.6, 13.3), (5.6, 23.6), (8.55, 23.6), (8.55, 20.0), (10.55, 20.0), (10.55, 21.95),
                     (16.4, 21.95), (16.4, 20.0), (18.25, 20.0), (18.25, 23.1), (10.55, 23.1), (10.55, 25.2), (5.2, 25.2), (5.2, 35.6), (0.9, 35.6)])
    b.no_parts([(8.5, 20.0), (18.3, 23.2)], 'top')
    pour('SW_12', F, [(8.7, 25.9), (11.2, 25.9), (11.2, 29.35), (13.5, 29.35), (13.5, 31.0), (11.2, 31.0), (11.2, 33.4), (13.35, 33.4), (13.35, 34.4),
                      (11.2, 34.4), (11.2, 35.1), (8.7, 35.1)], 4)
    pour('+23V5', F, [(14.2, 27.6), (15.4, 27.6), (15.4, 26.3), (18.2, 26.3), (18.2, 27.1), (19.7, 27.1), (19.7, 28.3), (18.0, 28.3), (18.0, 31.8),
                      (16.7, 31.8), (16.7, 30.95), (15.3, 30.95), (15.3, 28.6), (14.2, 28.6)], 4)
    vias('+23V5', 14.7, 28.12, 17.5, 28.12, 0.93)
    pour('GND', F, [(14.4, 23.3), (19.2, 23.3), (19.2, 25.0), (14.4, 25.0)], 5)
    pour('GND', F, [(19.6, 28.9), (21.1, 28.9), (21.1, 32.7), (19.6, 32.7)], 5)
    for x, y in ((14.9, 23.7), (14.9, 24.6), (18.75, 23.7), (18.75, 24.6), (19.95, 32.3), (20.8, 32.3)):
        vias('GND', x, y, x, y)
    b.no_parts([(11.1, 29.2), (13.6, 31.1)], 'top')
    b.no_parts([(14.1, 23.2), (21.2, 32.8)], 'top')
    # ---- lidar switches, 2 A each: IN pins straight into the 23.5 V pour
    for i in range(3):
        x = b.by_ref[f'U{16 + i}'].at[0]
        pour('+23V5', F, [(x + 0.5, 64.95), (x + 3.0, 64.95), (x + 3.0, 65.6), (x + 4.1, 65.6), (x + 4.1, 66.7), (x + 2.6, 66.7), (x + 2.6, 67.0), (x + 1.35, 67.0),
                          (x + 1.35, 65.8), (x + 0.5, 65.8)], 4)
        vias('+23V5', x + 1.7, 65.6, x + 2.55, 65.6, 0.85)       # pin 3 leaves to the left of them
    # ---- radar 3 and fan 1 share this corner: one via each
    pour('+23V5', F, [(35.4, 63.85), (37.1, 63.85), (37.1, 65.95), (36.2, 65.95), (36.2, 67.5), (35.05, 67.5), (35.05, 65.15), (35.4, 65.15)], 4)
    for x in (35.55, 36.45):
        b.via('+23V5', x, 65.55, 0.6, 0.3)
    # In2 between the switches stays free of tracks, so the bus reaches the lidar, radar and fan switches in one piece
    b.keepout([(11.05, 64.8), (44.0, 64.8), (44.0, 67.6), (11.05, 67.6)], I2, vias=False, pour=False)
    # ---- camera switches, 2.6 A each: OUT pins straight to the connector
    for x, xj in ((9.0, 10.5), (16.7, 18.0)):
        pour(f'+V_CAM{int(x > 10)}', F, [(xj - 0.85, 11.5), (xj + 0.85, 11.5), (xj + 0.85, 13.6), (x + 1.5, 14.2), (x + 1.5, 15.7), (x - 0.2, 15.7), (x - 0.2, 13.4), (xj - 0.85, 12.6)], 4)
        b.keepout([(xj - 0.8, 12.5), (xj + 0.8, 12.5), (xj + 0.8, 13.5), (x + 1.4, 14.1), (x - 0.1, 14.1), (x - 0.1, 13.4)], F, vias=False, pour=False)
    pour('+3V3', I2, [(110.6, 1.2), (145.0, 1.2), (145.0, 37.0), (110.6, 37.0)], 2)
    b.stitching('GND', 5.0, 0.5, 0.25)
    for x in (11.2, 16.2, 21.2, 31.2, 41.2, 106.2):          # the grid leaves out the frame of the pours with a tab, so these stand here
        b.via('GND', x, 6.2, 0.5, 0.25)
    # Second via beside the one of +V_RADAR1 at U20. Only a 0.5/0.25 via fits between D15 and D14. The session file cannot hold it, because the
    # import gives every via of this net class a 0.35 mm drill.
    b.via('+V_RADAR1', 18.4, 57.7, 0.5, 0.25)
    b.no_parts([(48, 0), (112, 0), (112, 90), (48, 90)], 'bottom')      # contact area of the thermal gap pad

    # ---- silkscreen ----------------------------------------------------------------------------------------------------------
    T = b.text
    BS = 'B.SilkS'
    T('RK-PWR REV B', 51.4, 50.2, 1.1, bold=True)
    for s_, x, y, size, rot in (('CAM A', 11.6, 13.3, 0.8, 0), ('CAM B', 19.2, 13.3, 0.8, 0), ('CARRIER 23.5V', 40.9, 8.0, 0.9, 90),
                                ('LIDAR A', 11.7, 74.6, 0.8, 0), ('LIDAR B', 19.0, 74.6, 0.8, 0), ('LIDAR C', 26.3, 74.6, 0.8, 0),
                                ('FAN 1', 33.6, 74.6, 0.8, 0), ('FAN 2', 40.9, 74.6, 0.8, 0), ('RADAR 0-4', 5.4, 47.85, 0.9, 0),
                                ('BAT +  9-16V', 151.4, 37.4, 1.0, 0), ('GND -', 152.8, 72.6, 1.2, 0), ('CABIN', 154.0, 8.3, 0.8, 0), ('LOOP LINK', 155.4, 28.2, 0.7, 0), ('AUTO START', 155.6, 30.9, 0.7, 0),
                                ('FORCE ON', 114.4, 32.0, 0.7, 90),
                                ('MOTION OK', 136.3, 6.0, 0.8, 90), ('RK-NET', 126.2, 3.6, 0.8, 90), ('SWD', 120.9, 12.1, 0.8, 0)):
        T(s_, x, y, size, rot=rot)
    T('VisionSense RK-PWR  REV B', 76, 39, 2.0, BS, bold=True)
    T('Vehicle power, protection and supervisor', 76, 43.2, 1.2, BS)
    T('Battery side sees 101 V during a load dump', 68, 46.0, 1.0, BS)
    for s_, x, y in (('J1 BAT IN +', 152.0, 37.0), ('J101 GND', 152.0, 72.4), ('J2 1-3 +23V5 4-6 GND', 35.0, 10.6),
                     ('J11 CABIN 1 VSTBY 2 GND', 146.5, 34.2), ('J8 RADAR 1-5 +V 6-12 GND', 12.6, 42.4)):
        T(s_, x, y, 0.8, BS)
    for i, s_ in enumerate(('JP1 FORCE ON, BENCH ONLY', 'JP2 CAN TERMINATION', 'JP3 STOP LOOP CUTS SENSORS',
                            'JP4 AUTO START, CLOSED AS BUILT', 'JP5 LOOP LINK, IF NO STOP SWITCH')):
        T(s_, 129.0, 37.0 + 1.9 * i, 0.8, BS)


if __name__ == '__main__':
    build().check()
