"""RF-PWR: main switch between the car battery and the bought 12 to 24 V converter of revision F.

It blocks swapped battery wires, cuts a load dump, reads the ignition, talks to the computer over CAN and passes the 24 V on.
The input stage (LTC4364, three FETs, shunt) and its copper come from RK-PWR (../rk-pwr/rk_pwr.py, right third of that board),
moved by (-41, -30) mm, with new values for the limits. The standby supply is a linear regulator instead of the two converters.
Values: calc.py in this folder. Battery on the right edge, output studs in the middle, controller on the left.
"""
import os
import sys

from kigen import Board

TI, ADI, ST, MOLEX = 'Texas Instruments', 'Analog Devices', 'STMicroelectronics', 'Molex'
SOD123F, SMA, SMC = 'Diode_SMD:D_SOD-123F', 'Diode_SMD:D_SMA', 'Diode_SMD:D_SMC'
D2PAK = 'Package_TO_SOT_SMD:TO-263-3_TabPin2'
W, H = 119.0, 67.0
F, I2, B = 'F.Cu', 'In2.Cu', 'B.Cu'


def build():
    b = Board('rf-pwr', 'RF-PWR battery switch and ignition control', (W, H), rev='A', date='2026-12-29', layers=4, stackup='4L-2oz',
              desc='12 V battery input, 28 A, reverse and load dump protection, ignition, CAN',
              notes=['Calculations: calc.py. Description: DESIGN.md.', 'Parts marked HV sit ahead of the cut-off FET and must keep their voltage rating.',
                     'All parts on top. A 6 mm gap pad under Q1 to Q3 leads the heat into the floor of the box.'])
    b.zoom = 1.7
    b.rules.update(clearance=0.16, track=0.16, via=0.5, drill=0.25, min_track=0.16)
    b.rail('VBAT_RAW', 'VOUT', '+24V', '+3V3', 'VDDA', 'VSBY')

    def nfet(ref, g, d, **kw):
        return b.part(ref, 'Transistor_FET:BSS138', 'BSS138', pins={'G': g, 'D': d, 'S': 'GND'}, mpn='BSS138', mfr='onsemi', **kw)

    def diode(ref, a, k, value, fp, mpn, mfr, sym='Device:D_Schottky', **kw):
        return b.part(ref, sym, value, fp, {'K': k, 'A': a}, mpn=mpn, mfr=mfr, **kw)

    def tvs(ref, hot, value, fp, cold='GND', **kw):
        return b.part(ref, 'Device:D_Zener', value, fp, {'K': hot, 'A': cold}, mpn=value, mfr='Littelfuse', **kw)

    def stud(ref, net, at, name):
        b.part(ref, 'ant:MP_Terminal_M5_SMD_7466005R', f'M5 {name}', pins={'1': net}, at=at, mpn='7466005R', mfr='Wuerth Elektronik',
               desc='REDCUBE SMT terminal M5, 70 A, 2.2 Nm')

    def tie(net, kelvin, at, rot):
        b.part('NT', 'Device:NetTie_2', 'Kelvin tap', 'NetTie:NetTie-2_SMD_Pad0.5mm', {'1': net, '2': kelvin}, at=at, rot=rot, silk=False)

    # ============================================================================================== battery side
    b.sheet('Battery input and main switch', 'J1 to J4. LTC4364 with a 150 V FET pair and an ideal diode FET. The controller switches it over OFF.')
    b.block('Battery studs and transient clamp')
    stud('J1', 'VBAT_RAW', (111.5, 14), 'BATTERY +')
    stud('J2', 'GND', (111.5, 31.5), 'BATTERY -')
    tvs('D1', 'VBAT_RAW', 'SMCJ120A', SMC, cold='TVS_MID', at=(91, 39), rot=0)
    b.part('D2', 'Device:D_Zener', 'SMCJ18A', SMC, {'A': 'TVS_MID', 'K': 'GND'}, mpn='SMCJ18A', mfr='Littelfuse', at=(101.5, 39), rot=180)
    for x in (107.6, 110.3):
        b.C('100n 250V X7R HV', 'VBAT_RAW', size='1206', at=(x, 22.9), rot=270)
    b.TP('VBAT_RAW', near=(115, 22))
    b.block('Main switch LTC4364-2')
    for ref, y in (('Q1', 14), ('Q2', 26)):
        b.part(ref, 'Transistor_FET:Q_NMOS_GDS', 'IPB048N15N5LF', D2PAK, {'G': f'HG_{ref}', 'D': 'VBAT_RAW', 'S': 'VSRC'}, at=(98.5, y),
               mpn='IPB048N15N5LFATMA1', mfr='Infineon', desc='150 V 4.8 mOhm linear FET, D2PAK')
        b.R('10', 'HGATE', f'HG_{ref}', size='0603', near=(ref, 'G'))
    b.part('Q3', 'Transistor_FET:Q_NMOS_GDS', 'IPB020N10N5', D2PAK, {'G': 'DGATE', 'D': 'VSNS', 'S': 'VSRC'}, at=(75.5, 20), rot=180,
           mpn='IPB020N10N5ATMA1', mfr='Infineon', desc='100 V 2.0 mOhm FET, D2PAK')
    b.R('1m 1% 3W', 'VSNS', 'VOUT', size='2512', ref='R201', at=(64.9, 20), rot=180, mpn='WSLP25121L000FEA', mfr='Vishay')
    tie('VSNS', 'VSNS_K', (66.7, 17.4), 180)
    tie('VOUT', 'VOUT_K', (63.1, 17.4), 0)
    b.part('U1', 'Power_Management:LTC4364HMS', 'LTC4364HMS-2', 'Package_SO:MSOP-16_3x4.039mm_P0.5mm',
           pins={'OUT': 'VOUT_K', 'SENSE': 'VSNS_K', 'DGATE': 'DGATE', 'SOURCE': 'VSRC', 'HGATE': 'HGATE', 'VCC': 'FE_VCC', '9': 'FE_SHDN',
                 'UV': 'FE_UV', 'OV': 'FE_OV', 'GND': 'GND', '13': 'FE_FLT', 'ENOUT': 'FE_PG', 'TMR': 'FE_TMR', 'FB': 'FE_FB'},
           nc=['3', '7'], at=(74, 9.5), rot=270, mpn='LTC4364HMS-2#PBF', mfr=ADI)
    b.R('2.2k 1% 0.5W HV', 'VBAT_RAW', 'FE_VCC', size='1210', near=('U1', '8'))
    tvs('D3', 'FE_VCC', 'SMAJ58A', SMA, near=('U1', '8'))
    b.C('100n 100V X7R', 'FE_VCC', size='0805', near=('U1', '8'))
    b.R('187k 1% HV', 'VBAT_RAW', 'FE_UV', size='1206', near=('U1', '10'))
    b.R('22k 1%', 'FE_UV', 'FE_OV', near=('U1', '10'))
    b.R('15k 1%', 'FE_OV', 'GND', near=('U1', '11'))
    b.C('10n 50V X7R', 'FE_UV', near=('U1', '10'))
    b.C('1n 50V X7R', 'FE_OV', near=('U1', '11'))
    b.R('71.5k 1%', 'VOUT', 'FE_FB', size='0603', near=('U1', '16'))
    b.R('4.99k 1%', 'FE_FB', 'GND', near=('U1', '16'))
    b.C('10n 50V X7R', 'FE_TMR', near=('U1', '15'))
    b.R('33', 'HGATE', 'HGATE_C', size='0603', near=('U1', '6'))
    b.C('6.8n 100V X7R', 'HGATE_C', size='0603', near=('U1', '6'))
    b.block('Control of the switch')
    nfet('Q4', 'OFF_G', 'FE_SHDN', near=('U1', '9'))
    b.R('1k', 'OFF', 'OFF_G', near=('Q4', 'G'))
    b.R('100k', '+3V3', 'OFF', near=('Q4', 'G'))
    b.C('1u 16V X7R', 'OFF_G', size='0603', near=('Q4', 'G'))          # a reset of the controller does not cut the computer
    b.part('JP1', 'Jumper:SolderJumper_2_Open', 'FORCE ON', 'Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm', {'1': 'OFF_G', '2': 'GND'}, near=(58, 6))
    b.R('100k', '+3V3', 'FE_FLT', near=('U1', '13'))
    b.R('100k', '+3V3', 'FE_PG', near=('U1', '14'))
    b.block('Output to the converter')
    stud('J4', 'VOUT', (50.5, 20), 'CONVERTER +')
    stud('J5', 'GND', (50.5, 33.5), 'CONVERTER -')
    for x in (62.0, 65.4, 68.8):
        b.C('10u 50V X7R', 'VOUT', size='1210', at=(x, 28.6), rot=270)
    tvs('D4', 'VOUT', 'SMCJ24A', SMC, at=(58, 9.0), rot=180)
    b.block('Battery current')
    b.part('U2', 'Amplifier_Current:INA290A2xDCK', 'INA290A2 (50 V/V)', pins={'1': 'IMON', '2': 'GND', '3': '+3V3', '4': 'VSNS_K', '5': 'VOUT_K'},
           mpn='INA290A2IDCKR', mfr=TI, near=(64.5, 13.5))
    b.C('100n 16V X7R', '+3V3', near=('U2', '3'))

    # ============================================================================================== standby
    b.sheet('Standby supply', '3.3 V, always on. Fed from the output, or over a 200 V follower from the battery while the output is off.')
    b.block('Follower')
    diode('D5', 'VBAT_RAW', 'BYP_D', 'ES1D 200V', SMA, 'ES1D', 'onsemi', sym='Device:D', at=(80.5, 35.6))
    b.part('Q5', 'Transistor_FET:Q_NMOS_GDS', 'IRFR220N', 'Package_TO_SOT_SMD:TO-252-2', {'G': 'BYP_G', 'D': 'BYP_D', 'S': 'BYP_S'}, at=(78.5, 42.0),
           mpn='IRFR220NTRPBF', mfr='Infineon')
    b.R('470k HV', 'BYP_D', 'BYP_G', size='1206', near=('Q5', 'G'))
    b.part('D', 'Diode:BZT52Bxx', 'BZT52B27', pins={'K': 'BYP_G', 'A': 'GND'}, mpn='BZT52B27', mfr='Diotec', near=('Q5', 'G'))
    b.part('D', 'Diode:BZT52Bxx', 'BZT52B12', pins={'K': 'BYP_G', 'A': 'BYP_S'}, mpn='BZT52B12', mfr='Diotec', near=('Q5', 'S'))
    b.C('10n 100V X7R', 'BYP_G', size='0603', near=('Q5', 'G'))
    diode('D8', 'BYP_S', 'VSBY', 'SS1H10', SMA, 'SS1H10-E3/61T', 'Vishay', at=(65, 41.5), rot=0)
    diode('D9', 'VOUT', 'VSBY', 'SS1H10', SMA, 'SS1H10-E3/61T', 'Vishay', at=(65, 37.0), rot=0)
    b.block('3.3 V regulator')
    b.part('U3', 'Regulator_Linear:MCP1792x-3302xDB', 'MCP1792T-3302H/DB', pins={'VI': 'VSBY', 'GND': 'GND', 'VO': '+3V3'}, at=(62, 49.5), rot=180,
           mpn='MCP1792T-3302H/DB', mfr='Microchip')
    b.C('2.2u 100V X7R', 'VSBY', size='1210', near=('U3', 'VI'))
    b.C('10u 10V X7R', '+3V3', size='0805', near=('U3', 'VO'))
    b.C('1u 16V X7R', '+3V3', size='0603', near=('U3', 'VO'))
    b.TP('+3V3', near=('U3', 'VO'))

    # ============================================================================================== 24 V
    b.sheet('24 V', 'From the converter at J6 to the computer box at J7.')
    b.block('Plugs')
    for ref, x, name, d in (('J6', 100.0, '24 V IN', 'Mini-Fit Jr. 2x2 vertical, from the converter'), ('J7', 81.0, '24 V OUT', 'Mini-Fit Jr. 2x2 vertical, to the computer box')):
        b.part(ref, 'Connector_Generic:Conn_02x02_Top_Bottom', name, 'Connector_Molex:Molex_Mini-Fit_Jr_5566-04A2_2x02_P4.20mm_Vertical',
               {'1': '+24V', '2': '+24V', '3': 'GND', '4': 'GND'}, at=(x, 54.5), mpn='39-29-9046', mfr=MOLEX, desc=d)
    tvs('D10', '+24V', 'SMCJ26A', SMC, at=(92.5, 47.6), rot=0)
    b.TP('+24V', near=(109, 52))
    b.TP('GND', near=(109, 48))

    # ============================================================================================== controller
    b.sheet('Controller', 'STM32G474, the type of the older boards, so their firmware base fits.')
    b.block('Microcontroller')
    b.part('U4', 'ant:STM32G474CET6', 'STM32G474CET6', 'Package_QFP:LQFP-48_7x7mm_P0.5mm', at=(15, 27), mpn='STM32G474CET6', mfr=ST, pins={
        'VBAT': '+3V3', 'VDD': '+3V3', 'VSS': 'GND', 'VSSA': 'GND', 'VDDA': 'VDDA', 'VREF+': 'VDDA', '3': 'FE_FLT', '4': 'FE_PG', '5': 'XTAL_I',
        '6': 'XTAL_O', '7': 'NRST', 'PA1': 'IMON_F', 'PA2': 'V_BAT', 'PA3': 'V_OUT', 'PA4': 'V_24', 'PB0': 'T_FE', 'PB2': 'IGN', 'PB6': 'OFF', 'PA8': 'CAN_STB',
        'PA9': 'UART_TX', 'PA10': 'UART_RX', 'PA11': 'CAN_RX', 'PA12': 'CAN_TX', 'PA13': 'SWDIO', 'PA14': 'SWCLK', 'PB10': 'LED_RUN', 'PB11': 'LED_ERR', '45': 'BOOT0'},
        nc=['PC13', 'PA0', 'PA5', 'PA6', 'PA7', 'PB1', 'PB12', 'PB13', 'PB14', 'PB15', 'PA15', 'PB3', 'PB4', 'PB5', 'PB7', 'PB9'])
    for p in ('1', '24', '36', '48'):
        b.C('100n 16V X7R', '+3V3', near=('U4', p))
    b.C('4.7u 10V X7R', '+3V3', size='0603', near=('U4', '48'))
    b.FB('600R 500mA', '+3V3', 'VDDA', near=('U4', '21'))
    b.C('1u 16V X7R', 'VDDA', size='0603', near=('U4', '21'))
    b.C('100n 16V X7R', 'VDDA', near=('U4', '20'))
    b.C('100n 16V X7R', 'NRST', near=('U4', '7'))
    b.part('Y1', 'Device:Crystal_GND24', '24 MHz 8 pF', 'Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm', {'1': 'XTAL_I', '3': 'XTAL_OR', '2': 'GND', '4': 'GND'},
           near=('U4', '5'), mpn='ABM8-24.000MHZ-8-D1X-T', mfr='Abracon')
    b.R('0', 'XTAL_O', 'XTAL_OR', near=('U4', '6'))
    b.C('10p 50V C0G', 'XTAL_I', near=('Y1', '1'))
    b.C('10p 50V C0G', 'XTAL_OR', near=('Y1', '3'))
    b.R('10k', 'BOOT0', 'GND', near=('U4', '45'))
    b.block('Programming')
    b.part('J9', 'Connector:Conn_ARM_JTAG_SWD_10', 'SWD', 'Connector_PinHeader_1.27mm:PinHeader_2x05_P1.27mm_Vertical_SMD', {
        '1': '+3V3', '2': 'SWDIO', '3': 'GND', '4': 'SWCLK', '5': 'GND', '9': 'GND', '10': 'NRST'}, nc=['6', '7', '8'], at=(15, 9), rot=90,
        mpn='FTSH-105-01-L-DV-K', mfr='Samtec')
    b.TP('UART_TX', near=(30, 12))
    b.TP('UART_RX', near=(33, 12))
    b.block('Measuring')
    b.R('150k 1% HV', 'VBAT_RAW', 'V_BAT_M', size='1206', near=(86, 5))
    b.R('150k 1% HV', 'V_BAT_M', 'V_BAT', size='1206', near=(54, 4))
    b.R('10k 1%', 'V_BAT', 'GND', near=('U4', '10'))
    b.C('100n 16V X7R', 'V_BAT', near=('U4', '10'))
    b.R('150k 1%', 'VOUT', 'V_OUT', near=(44, 13))
    b.R('10k 1%', 'V_OUT', 'GND', near=('U4', '11'))
    b.C('100n 16V X7R', 'V_OUT', near=('U4', '11'))
    b.R('150k 1%', '+24V', 'V_24', near=(72, 56))
    b.R('10k 1%', 'V_24', 'GND', near=('U4', '12'))
    b.C('100n 16V X7R', 'V_24', near=('U4', '12'))
    b.R('1k', 'IMON', 'IMON_F', near=('U4', '9'))
    b.C('100n 16V X7R', 'IMON_F', near=('U4', '9'))
    b.part('TH1', 'Device:Thermistor_NTC', '10k B3435', 'Resistor_SMD:R_0402_1005Metric', {'1': 'T_FE', '2': 'GND'}, near=(87.5, 20), mpn='NCP15XH103F03RC', mfr='Murata')
    b.R('10k 1%', '+3V3', 'T_FE', near=('U4', '16'))
    b.C('100n 16V X7R', 'T_FE', near=('U4', '16'))
    b.block('Lamps')
    for net, col in (('LED_RUN', 'green'), ('LED_ERR', 'red')):
        b.R('1k', '+3V3', net + '_A', near=(28, 9))
        b.part('D', 'Device:LED', col + ' ' + net[4:], 'LED_SMD:LED_0603_1608Metric', {'A': net + '_A', 'K': net}, near=(28, 9),
               mpn='LTST-C191KGKT' if col == 'green' else 'LTST-C191KRKT', mfr='Lite-On')
    b.R('15k', '+24V', 'LED_24', near=(72, 60))
    b.part('D', 'Device:LED', 'green 24V', 'LED_SMD:LED_0603_1608Metric', {'A': 'LED_24', 'K': 'GND'}, near=(72, 60), mpn='LTST-C191KGKT', mfr='Lite-On')

    # ============================================================================================== signals
    b.sheet('Ignition and CAN', 'J3 from the car, J8 to the computer box.')
    b.block('Plugs')
    b.part('J3', 'Connector_Generic:Conn_01x03', 'CAR', 'Connector_Molex:Molex_Micro-Fit_3.0_43650-0315_1x03_P3.00mm_Vertical',
           {'1': 'IGN_J', '2': 'CAR_CAN_H', '3': 'CAR_CAN_L'}, at=(48, 60.5), mpn='43650-0315', mfr=MOLEX, desc='Micro-Fit 3.0 1x3 vertical')
    b.part('J8', 'Connector_Generic:Conn_01x04', 'CAN', 'Connector_Molex:Molex_Micro-Fit_3.0_43650-0415_1x04_P3.00mm_Vertical',
           {'1': 'CAN_H', '2': 'CAN_L', '3': 'CAR_CAN_H', '4': 'CAR_CAN_L'}, at=(28, 60.5), mpn='43650-0415', mfr=MOLEX, desc='Micro-Fit 3.0 1x4 vertical')
    for net in ('CAN', 'CAR_CAN'):
        b.part('D', 'Power_Protection:NUP2105L', 'NUP2105L', pins={'1': net + '_H', '2': net + '_L', '3': 'GND'}, near=('J8', '1' if net == 'CAN' else '3'),
               mpn='NUP2105LT1G', mfr='onsemi')
    b.block('Ignition')
    b.R('150k 1% HV', 'IGN_J', 'IGN_M', size='1206', near=('J3', '1'))
    b.R('150k 1% HV', 'IGN_M', 'IGN', size='1206', near=(38, 50))
    b.R('100k 1%', 'IGN', 'GND', near=('U4', '18'))
    diode('D', 'IGN', '+3V3', 'BAT54WS', 'Diode_SMD:D_SOD-323', 'BAT54WS', 'Diodes Inc', near=('U4', '18'))
    b.C('100n 16V X7R', 'IGN', at=(17.2, 35.25), rot=270)
    b.block('CAN FD to the computer')
    b.part('U5', 'ant:TCAN3413DR', 'TCAN3413DR', 'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm', pins={'TXD': 'CAN_TX', 'RXD': 'CAN_RX', 'GND': 'GND', '3': '+3V3', '5': '+3V3',
           'CAN_L': 'CAN_L', 'CAN_H': 'CAN_H', 'STB': 'CAN_STB'}, at=(28, 45), rot=0, mpn='TCAN3413DR', mfr=TI)
    b.C('100n 16V X7R', '+3V3', near=('U5', '3'))
    b.C('100n 16V X7R', '+3V3', near=('U5', '5'))
    b.R('10k', '+3V3', 'CAN_STB', near=('U5', '8'))
    b.R('60.4 1%', 'CAN_H', 'CAN_TH', size='0805', near=('U5', '7'))
    b.part('JP2', 'Jumper:SolderJumper_2_Open', 'CAN TERM', 'Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm', {'1': 'CAN_TH', '2': 'CAN_TM'}, near=(38, 44))
    b.R('60.4 1%', 'CAN_TM', 'CAN_L', size='0805', near=('U5', '6'))
    b.C('4.7n 50V X7R', 'CAN_TM', near=('U5', '6'))
    layout(b)
    return b


def layout(b):
    for x, y in ((4, 4), (W - 4, 4), (4, H - 4), (W - 4, H - 4)):
        b.hole(x, y)
    b.fiducials([(9.5, 3), (109, 3), (9.5, H - 3)])
    b.netclass('HV', ['VBAT_RAW', 'BYP_D', 'V_BAT_M', 'TVS_MID', 'IGN_J'], width=0.5, clearance=0.5, via=0.7, drill=0.35)
    b.netclass('GATE', ['HGATE', 'DGATE', 'HG_*'], width=0.4, clearance=0.16, via=0.6, drill=0.3)
    b.netclass('POWER', ['VOUT', '+24V', 'VSBY', 'BYP_S', 'VSRC', 'VSNS'], width=0.4, clearance=0.16, via=0.6, drill=0.3)
    b.netclass('RAIL', ['+3V3', 'GND'], width=0.25, clearance=0.16, via=0.5, drill=0.25)
    b.zone('GND', 'In1.Cu')
    b.zone('GND', I2, [(0.4, 0.4), (W - .4, 0.4), (W - .4, H - .4), (0.4, H - .4)], priority=0)
    b.zone('GND', [F, B], priority=0)

    def pour(net, layers, poly, clearance=0.2, prio=3):
        b.zone(net, layers, poly, priority=prio, clearance=clearance, solid=True, min_width=0.25)

    boxes = []
    for p in b.parts:
        if p.at is not None:
            from kigen.fpgeom import xform as xf
            boxes += [(xf(d.x, d.y, p.at, p.rot, p.side), (d.w if p.rot % 180 == 0 else d.h) / 2, (d.h if p.rot % 180 == 0 else d.w) / 2) for d in p.fp.pads]

    def vias(net, x0, y0, x1, y1, pitch=1.1, d=0.6, drill=0.3):
        nx, ny = round((x1 - x0) / pitch), round((y1 - y0) / pitch)
        for i in range(nx + 1):
            for j in range(ny + 1):
                x, y = x0 + (x1 - x0) * i / max(nx, 1), y0 + (y1 - y0) * j / max(ny, 1)
                if not any(abs(x - q[0]) < hw + d / 2 + 0.2 and abs(y - q[1]) < hh + d / 2 + 0.2 for q, hw, hh in boxes):
                    b.via(net, x, y, d, drill)

    m = lambda pts: [(x - 41, y - 30) for x, y in pts]           # polygons of RK-PWR
    v = lambda net, x0, y0, x1, y1, *a: vias(net, x0 - 41, y0 - 30, x1 - 41, y1 - 30, *a)
    pour('VBAT_RAW', F, m([(136.6, 38.4), (157.7, 38.4), (157.7, 50.2), (152.9, 50.2), (152.9, 52.3), (147.2, 52.3), (147.2, 64.4), (130.4, 64.4), (130.4, 70.4), (126.8, 70.4),
                           (126.8, 66.7), (122.2, 66.7), (122.2, 62.4), (136.6, 62.4)]), 0.6)
    pour('VBAT_RAW', B, m([(136.6, 38.4), (157.7, 38.4), (157.7, 50.2), (147.2, 50.2), (147.2, 62.4), (136.6, 62.4)]), 0.6)
    v('VBAT_RAW', 146.6, 39.5, 146.6, 60.5, 1.75)
    v('VBAT_RAW', 137.6, 50.0, 144.8, 50.0, 1.2)
    pour('VSRC', [F, B], m([(121.4, 45.2), (134.2, 45.2), (134.2, 52.0), (129.2, 52.0), (129.2, 57.4), (134.2, 57.4), (134.2, 60.7), (121.4, 60.7)]))
    for a in ((127.9, 46.2, 127.9, 59.4, 1.1), (129.4, 48.4, 133.4, 50.8, 1.1), (122.4, 55.0, 126.4, 58.4, 1.1), (122.6, 46.25, 126.6, 46.25, 1.0), (122.6, 48.73, 126.6, 48.73, 1.0),
              (129.4, 59.95, 133.6, 59.95, 1.05)):
        v('VSRC', *a)
    pour('VSNS', F, m([(108.85, 44.6), (120.2, 44.6), (120.2, 55.4), (107.8, 55.4), (107.8, 48.1), (108.85, 48.1)]))
    b.track('VSNS', m([(108.4, 47.4), (108.4, 48.6)]), 0.25, F)
    b.track('VOUT', m([(103.4, 47.4), (103.4, 48.6)]), 0.25, F)
    # output: from the shunt to the stud J4, on both outer layers
    pour('VOUT', F, [(44.9, 13.4), (61.95, 13.4), (61.95, 18.1), (63, 18.1), (63, 25.8), (71, 25.8), (71, 28.5), (57.5, 28.5), (57.5, 26.0), (44.9, 26.0)])
    pour('VOUT', B, [(44.9, 13.4), (61.95, 13.4), (61.95, 26.0), (44.9, 26.0)])
    vias('VOUT', 56.8, 14.4, 60.6, 24.8, 1.1)
    # ground: solid copper at the two studs, in all four layers
    for lay in (F, 'In1.Cu', I2, B):
        pour('GND', lay, [(106.6, 24.6), (118.4, 24.6), (118.4, 41.5), (106.6, 41.5)], prio=1)
        pour('GND', lay, [(44.9, 27.9), (57, 27.9), (57, 39.5), (44.9, 39.5)], prio=1)
    vias('GND', 107.4, 38.4, 117.6, 40.6, 1.1)
    vias('GND', 45.6, 28.2, 45.6, 38.8, 1.1)
    vias('GND', 56.4, 29.4, 56.4, 38.8, 1.1)
    # 24 V from J6 to J7
    pour('+24V', F, [(79.2, 51.9), (86.6, 51.9), (86.6, 45.4), (91.4, 45.4), (91.4, 51.9), (106.6, 51.9), (106.6, 56.8), (79.2, 56.8)])
    pour('+24V', B, [(79.2, 52.2), (106.6, 52.2), (106.6, 56.8), (79.2, 56.8)])
    for lay in (F, B):
        pour('GND', lay, [(79.2, 58.0), (106.6, 58.0), (106.6, 62.2), (79.2, 62.2)], prio=1)
    vias('GND', 90.5, 58.6, 96.5, 61.6, 1.1)
    b.stitching('GND', 5.0, 0.5, 0.25, clearance=0.5)
    for x in (66.7, 63.1):                                   # no track between the pads of the two taps at the shunt
        b.keepout([(x - .2, 17.1), (x + .2, 17.1), (x + .2, 17.7), (x - .2, 17.7)], F, vias=False, pour=False)
    b.no_parts([(77, 51.6), (109, 65.0)], 'top')

    T = b.text
    T('VisionSense', 13, 47.5, 1.3, bold=True)
    T('RF-PWR  REV A', 13, 50.2, 1.3, bold=True)
    T('Battery side sees', 13, 53.2, 0.8)
    T('101 V in a load dump', 13, 54.8, 0.8)
    for s, x, y in (('BAT +', 111.5, 20.6), ('BAT -', 111.5, 37.7), ('CONV +', 42, 20), ('CONV -', 41.6, 33.5), ('24V IN', 102.1, 65.3), ('24V OUT', 83.1, 65.3),
                    ('1 IGN 2 CAN-H 3 CAN-L', 51, 65.6), ('CAN  1 H 2 L  CAR 3 H 4 L', 32.5, 65.6)):
        T(s, x, y, 1.0 if 'CAN' not in s else 0.7, bold='CAN' not in s)


if __name__ == '__main__':
    build().check()
