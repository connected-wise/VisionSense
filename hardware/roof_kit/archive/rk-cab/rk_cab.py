"""RK-CAB: cabin unit. Control cable, power switch, stop button loop, ignition sense, status lights, buzzer, marker
button, service CAN and isolated listen-only vehicle CAN.

Coordinates: rear edge (cables) is y = 0, front edge (user) is y = 70. x = 0 is the left side seen from above.
Pin tables come from the KiCad 10 and Antmicro libraries. STM32 alternate functions come from the KiCad symbol
MCU_ST_STM32G4:STM32G474CETx, which is generated from ST pin data. Datasheet numbers quoted below were read in search
excerpts of the vendor datasheets, not in opened files; DESIGN.md lists what to check again before ordering.
"""
from kigen import Board

RC = 'Resistor_SMD:R_'
YELLOW = 'Yageo'

# ---------------------------------------------------------------- component values, calculated
ILIM_R = 2000.0                                   # TPS25962x: ILIM = 903 / RILM + 0.0112 A
ILIM = 903 / ILIM_R + 0.0112                      # 0.463 A typical
UVLO = 1.2 * (100 + 44.2) / 44.2                  # eFuse turn-on, EN threshold taken as 1.2 V
MUX = 1.0 * (100 + 31.6) / 31.6                   # TPS2116 leaves the cable supply below this voltage (VREF 1.0 V)
SENSE = 100 / (390 + 100)                         # every analogue sense divider. PA0-PA7 and PB0-PB2 are 3.6 V pins (type TT_a)
assert 16 * SENSE < 3.3                           # a wire shorted to a 16 V battery still reads inside the supply range


def par(*r):
    return 1 / sum(1 / x for x in r)


IGN_LOAD = par(22, 490, 400)                      # kOhm: 22k, own ADC divider, RK-PWR input (150k + 150k + 100k)
IGN_RATIO = IGN_LOAD / (20 + IGN_LOAD)            # IGN_SENSE volts per ignition volt with RK-PWR connected
IGN_PWR = IGN_RATIO * 100 / 400                   # volts at the RK-PWR ADC pin per ignition volt
IGN_DUMP = (101 - 15) / 20                        # mA through the zener chain in a 101 V load dump
assert 0.44 < ILIM < 0.47 and 3.8 < UVLO < 4.1 and 4.0 < MUX < 4.3 and 0.48 < IGN_RATIO < 0.51 and 15.6 * SENSE < 3.3 and 16 * IGN_PWR < 3.0

# Stop loop, RK-PWR side read from rk_pwr.py: 5 V, PFET, Schottky 0.35 V, 150 R, loop, 470 R, relay LED 1.2 V, NFET
LOOP_R = 220.0                                    # series resistor behind the button, marks a healthy loop
def loop(r, vf=1.2, v=5.0, vd=0.35):              # -> loop current in mA, ESTOP_RET volts at RK-PWR
    i = (v - vd - vf) / (150 + r + 470)
    return i * 1e3, vf + i * 470
assert loop(LOOP_R, 1.5, 4.85, 0.45)[0] > 2 * 1.0           # relay LED needs 1 mA at most
assert loop(LOOP_R, 0.9, 4.85, 0.45)[1] * 100 / 122 > 2.0   # gate of Q27 on RK-PWR (BSS138, 1.5 V maximum threshold)
assert loop(0, 1.2)[1] - loop(LOOP_R, 1.2)[1] > 0.5         # a cable short is visible to RK-PWR


def build():
    b = Board('rk-cab', 'RK-CAB cabin unit', (100, 70), layers=4, stackup='4L',
              desc='Power switch, stop loop, status lights, marker, isolated listen-only CAN',
              notes=['The stop button is a convenience stop for the sensor kit. It is not safety rated and does not control the vehicle.',
                     'Vehicle CAN cannot transmit unless solder link JP1 is closed on purpose. JP1 must be open when shipped.',
                     'GND_ISO belongs to the vehicle CAN bus. Keep it away from GND: no copper in the gap on any layer.',
                     'J1 follows spec.yaml interfaces.control. The M12 pigtail is wired pin to pin.',
                     f'Input eFuse limits the board to {ILIM * 1000:.0f} mA typical. The USB port is a device port and never sources power.',
                     f'IGN_SENSE carries {IGN_RATIO:.2f} V per volt of ignition with RK-PWR connected: 12 V gives {12 * IGN_RATIO:.1f} V on the wire and {12 * IGN_PWR:.2f} V at the RK-PWR ADC.'])
    b.rail('+5V_CAB', '+5V', '+3V3', '+5V_VCAN', '+3V3_VCAN', 'GND_ISO')
    b.spacing = 0.3

    def nfet(ref, gate, drain, at, rot=0):
        b.part(ref, 'Transistor_FET:BSS138', 'BSS138', None, {'G': gate, 'S': 'GND', 'D': drain}, at=at, rot=rot,
               mpn='BSS138', mfr='onsemi')
        b.R('100k', gate, 'GND', near=(ref, 'G'))

    def sense(src, dst, pin, near=None):
        """390k over 100k with 10 nF: 5 V reads 1.02 V, a wire shorted to 16 V reads 3.27 V. The 390k sits at the source."""
        b.R('390k 1%', src, dst, near=near or pin)
        b.R('100k 1%', dst, 'GND', near=pin)
        b.C('10n 50V X7R', dst, 'GND', near=pin)

    # ================================================================ sheet 1
    b.sheet('Cables', 'J1 goes to the roof kit; its pin order is fixed by spec.yaml interfaces.control, external M12 A-coded 8 pin on a pigtail wired 1 to 1. J2 goes to the vehicle CAN bus and is isolated.')
    b.block('J1 control cable')
    b.part('J1', 'Connector_Generic:Conn_02x04_Top_Bottom', 'CONTROL Micro-Fit 2x4', 'Connector_Molex:Molex_Micro-Fit_3.0_43045-0800_2x04_P3.00mm_Horizontal',
           {'1': 'VSTBY_IN', '2': 'GND', '3': 'SVC_CAN_H', '4': 'SVC_CAN_L', '5': 'ESTOP_OUT', '6': 'ESTOP_RET', '7': 'PWR_EN', '8': 'IGN_SENSE'},
           at=(78.6, 9.2), mpn='43045-0800', mfr='Molex', desc='Micro-Fit 3.0 2x4 right angle header')
    b.block('Line protection')
    b.part('D1', 'ant:ESD2CAN24DBZRQ1', 'ESD2CAN24DBZRQ1', 'Package_TO_SOT_SMD:SOT-23', {'1': 'SVC_CAN_L', '2': 'SVC_CAN_H', '3': 'GND'},
           at=(89.5, 17.2), rot=270, mpn='ESD2CAN24DBZRQ1', mfr='Texas Instruments')
    b.part('D2', 'Power_Protection:NUP2105L', 'NUP2105L', None, {'1': 'ESTOP_RET', '2': 'ESTOP_OUT', '3': 'GND'},
           at=(77.8, 17.2), rot=270, mpn='NUP2105LT1G', mfr='onsemi')
    b.part('D3', 'Power_Protection:NUP2105L', 'NUP2105L', None, {'1': 'IGN_SENSE', '2': 'PWR_EN', '3': 'GND'},
           at=(83.6, 17.2), rot=270, mpn='NUP2105LT1G', mfr='onsemi')
    b.part('F1', 'Device:Polyfuse', '0.75A hold 24V PTC', 'Fuse:Fuse_1812_4532Metric', {'1': 'VSTBY_IN', '2': 'VSTBY'},
           at=(71.6, 15.6), rot=180, mpn='MF-MSMF075/24-2', mfr='Bourns')
    b.part('D4', 'Diode:SMAJ13A', 'SMAJ13A', None, {'1': 'VSTBY', '2': 'GND'}, at=(66.4, 20.2), rot=0, mpn='SMAJ13A', mfr='Littelfuse',
           desc='TVS 13 V standoff, so a supply wire shorted to a running car battery does not burn it. The eFuse behind it takes 19 V')

    b.block('J2 vehicle CAN, isolated')
    b.part('D5', 'ant:ESD2CAN24DBZRQ1', 'ESD2CAN24DBZRQ1', 'Package_TO_SOT_SMD:SOT-23', {'1': 'VCAN_H', '2': 'VCAN_L', '3': 'GND_ISO'},
           at=(18.6, 13.9), rot=0, mpn='ESD2CAN24DBZRQ1', mfr='Texas Instruments')
    b.part('J2', 'Connector:Screw_Terminal_01x03', 'VEHICLE CAN', 'Connector_Phoenix_MC:PhoenixContact_MC_1,5_3-G-3.81_1x03_P3.81mm_Horizontal',
           {'1': 'GND_ISO', '2': 'VCAN_L', '3': 'VCAN_H'}, at=(19.0, 8.4), rot=180, mpn='1803280', mfr='Phoenix Contact',
           desc='MC 1,5/3-G-3,81 header, mates with MC 1,5/3-ST-3,81')

    # ================================================================ sheet 2
    b.sheet('Power', 'Cable supply through an eFuse, or USB for bench work. The mux never feeds one source from the other. One 3.3 V LDO.')
    b.block('Input eFuse, 5.7 V clamp')
    b.part('U1', 'Power_Management:TPS2596xx', 'TPS259621', 'Package_SO:TI_SO-PowerPAD-8_ThermalVias',
           {'GND': 'GND', 'dV/dT': 'EF_DVDT', 'EN/UVLO': 'EF_EN', 'VIN': 'VSTBY', 'OUT': '+5V_CAB', 'FLT': 'EF_FLT_N', 'ILM': 'EF_ILM', 'OVLO/OVCSEL': 'EF_OVC'},
           at=(66, 26.6), rot=0, mpn='TPS259621DDAR', mfr='Texas Instruments')
    b.R('100k 1%', 'VSTBY', 'EF_EN', at=(61.1, 27.24))
    b.R('44.2k 1%', 'EF_EN', 'GND', at=(61.1, 26.1), rot=180)
    b.R('2.0k 1%', 'EF_ILM', 'GND', near=('U1', '7'))
    b.R('402k 1%', 'EF_OVC', 'GND', near=('U1', '8'))
    b.C('10n 50V X7R', 'EF_DVDT', 'GND', at=(61.1, 24.96), rot=180)
    b.C('100n 50V X7R', 'VSTBY', at=(63.4, 30.95), rot=270, size='0603')
    b.C('1u 50V X7R', 'VSTBY', at=(61.4, 31.1), rot=270, size='0805')
    b.C('10u 16V X7R', '+5V_CAB', at=(69.3, 31.1), rot=270, size='0805')
    b.R('10k', '+3V3', 'EF_FLT_N', near=('U1', '6'))
    b.block('Cable or USB supply')
    b.part('U2', 'Power_Management:TPS2116DRL', 'TPS2116DRL', None,
           {'GND': 'GND', 'VOUT': '+5V', 'VIN1': '+5V_CAB', 'PR1': 'MUX_PR1', 'MODE': '+5V_CAB', 'VIN2': 'VBUS'}, nc=['ST'],
           at=(75.0, 31.0), rot=0, mpn='TPS2116DRLR', mfr='Texas Instruments')
    b.R('100k 1%', '+5V_CAB', 'MUX_PR1', near=('U2', '4'))
    b.R('31.6k 1%', 'MUX_PR1', 'GND', near=('U2', '4'))
    b.C('1u 16V X7R', '+5V_CAB', at=(71.6, 31.4), rot=270, size='0603')
    b.C('1u 16V X7R', 'VBUS', near=('U2', '6'), size='0603')
    b.C('22u 10V X7R', '+5V', at=(78.4, 28.0), rot=90, size='1206')
    b.C('100n 16V X7R', '+5V', near=('U2', '2'))
    b.block('3.3 V LDO')
    b.part('U3', 'Regulator_Linear:TLV75533PDRV', 'TLV75533PDRV', None, {'IN': '+5V', 'EN': '+5V', 'OUT': '+3V3', 'GND': 'GND'},
           at=(83.5, 31.0), rot=180, mpn='TLV75533PDRVR', mfr='Texas Instruments')
    b.C('10u 16V X7R', '+5V', at=(80.9, 28.5), rot=90, size='0805')
    b.C('10u 10V X7R', '+3V3', at=(86.6, 32.0), size='0805')
    b.block('Supply monitor')
    sense('+5V_CAB', 'V5_ADC', ('U4', '9'), ('U1', '5'))

    # ================================================================ sheet 3
    b.sheet('Microcontroller', 'STM32G474CET6, 24 MHz crystal, SWD. PA10 is held low so the USB Type-C dead battery logic of PB4 stays off at reset.')
    b.block('MCU')
    b.part('U4', 'ant:STM32G474CET6', 'STM32G474CET6', 'Package_QFP:LQFP-48_7x7mm_P0.5mm', {
        'VBAT': '+3V3', 'VDD': '+3V3', 'VSS': 'GND', 'VDDA': '+3V3A', 'VREF+': '+3V3A', 'VSSA': 'GND',
        'PF0-OSC_IN': 'HSE_IN', 'PF1-OSC_OUT': 'HSE_OUT', 'PG10-NRST': 'NRST', 'PB8-BOOT0': 'BOOT0',
        'PC13': 'VCAN_FLT_N', 'PC14-OSC32_IN': 'EF_FLT_N', 'PC15-OSC32_OUT': 'SPARE1',
        'PA0': 'IGN_ADC', 'PA1': 'V5_ADC', 'PA2': 'LOOP_OUT_ADC', 'PA3': 'LOOP_MID_ADC', 'PA4': 'LOOP_END_ADC', 'PA5': 'ALS_ADC',
        'PA6': 'SW_ADC', 'PA7': 'LOOP_TEST', 'PB0': 'BUZ_EN_SENSE', 'PB1': 'LED6_PWM', 'PB2': 'BUZ_PWM', 'PB10': 'MARKER_N',
        'PB11': 'VBUS_SENSE', 'PB12': 'SVC_RXD', 'PB13': 'SVC_TXD', 'PB14': 'SVC_STB', 'PB15': 'VCAN_PWR',
        'PA8': 'VCAN_RXD', 'PA9': 'VCAN_STB', 'PA10': 'SPARE2', 'PA11': 'USB_DM', 'PA12': 'USB_DP',
        'PA13': 'SWDIO', 'PA14': 'SWCLK', 'PA15': 'VCAN_TX_MCU', 'PB3': 'SWO',
        'PB4': 'LED1_PWM', 'PB5': 'LED2_PWM', 'PB6': 'LED3_PWM', 'PB7': 'LED4_PWM', 'PB9': 'LED5_PWM'},
        at=(47, 35), rot=180, mpn='STM32G474CET6', mfr='STMicroelectronics')
    b.block('Supply decoupling')
    for p in ('24', '36', '48', '1'):
        b.C('100n 16V X7R', '+3V3', near=('U4', p))
    b.C('4.7u 10V X7R', '+3V3', near=('U4', '48'), size='0603')
    b.FB('600R 100MHz 0.5A', '+3V3', '+3V3A', near=('U4', '21'), mpn='BLM18AG601SN1D', mfr='Murata')
    b.C('1u 10V X7R', '+3V3A', near=('U4', '21'), size='0603')
    b.C('100n 16V X7R', '+3V3A', near=('U4', '20'))
    b.C('10n 50V X7R', '+3V3A', near=('U4', '21'))
    b.block('Clock, 24 MHz, CL 8 pF')
    b.part('Y1', 'ant:Resonator_24MHz_NX3225SA', '24MHz 8pF 15ppm', 'ant:Resonator_SMD_NX3225SA_3.2x2.5mm', {'1': 'HSE_IN', '3': 'HSE_X', '2': 'GND', '4': 'GND'},
           at=(56.4, 38.2), rot=90, mpn='NX3225SA-24.000M-STD-CSR-3', mfr='NDK')
    b.C('10p 50V C0G', 'HSE_IN', near=('Y1', '1'))
    b.C('10p 50V C0G', 'HSE_X', near=('Y1', '3'))
    b.R('0R', 'HSE_OUT', 'HSE_X', near=('U4', '6'))
    b.block('Reset and boot')
    b.C('100n 16V X7R', 'NRST', near=('U4', '7'))
    b.R('10k', 'BOOT0', 'GND', near=('U4', '45'))
    b.R('1k', 'BOOT0', 'BOOT_SW', near=('SW2', '1'))
    b.part('SW2', 'Switch:SW_Push', 'BOOT', 'Button_Switch_SMD:SW_SPST_PTS645Sx43SMTR92', {'1': 'BOOT_SW', '2': '+3V3'}, at=(27.5, 48.6),
           mpn='PTS645SM43SMTR92LFS', mfr='C&K')
    b.R('10k', 'SPARE2', 'GND', near=('U4', '32'))
    b.TP('SPARE1', near=('U4', '4'))
    b.TP('SPARE2', near=('U4', '32'))
    b.block('SWD')
    b.part('J7', 'Connector:Conn_ARM_JTAG_SWD_10', 'SWD 2x5 1.27', 'Connector_PinHeader_1.27mm:PinHeader_2x05_P1.27mm_Vertical_SMD',
           {'VTref': '+3V3', 'SWDIO/TMS': 'SWDIO', 'GND': 'GND', 'SWCLK/TCK': 'SWCLK', 'SWO/TDO': 'SWO', 'GNDDetect': 'GND', 'RESET': 'NRST'},
           nc=['KEY', 'NC/TDI'], at=(40.5, 48.6), rot=90, mpn='FTSH-105-01-F-DV-K', mfr='Samtec')

    # ================================================================ sheet 4
    b.sheet('Service CAN', 'CAN FD to RK-PWR over the control cable. RK-CAB is one end of the bus, so the split termination is always fitted.')
    b.block('Transceiver')
    b.part('U5', 'ant:TCAN3414DR', 'TCAN3414DR', 'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm',
           {'TXD': 'SVC_TXD', 'GND': 'GND', 'VCC': '+3V3', 'RXD': 'SVC_RXD', 'SHDN': 'GND', 'CAN_L': 'SVC_CAN_L', 'CAN_H': 'SVC_CAN_H', 'STB': 'SVC_STB'},
           at=(89.5, 24.6), rot=90, mpn='TCAN3414DR', mfr='Texas Instruments')
    b.C('100n 16V X7R', '+3V3', near=('U5', '3'))
    b.C('4.7u 10V X7R', '+3V3', near=('U5', '3'), size='0603')
    b.block('Termination, 120 ohm split')
    b.R('60.4R 1%', 'SVC_CAN_H', 'SVC_CT', near=('U5', '7'), size='0805')
    b.R('60.4R 1%', 'SVC_CAN_L', 'SVC_CT', near=('U5', '6'), size='0805')
    b.C('4.7n 50V X7R', 'SVC_CT', near=('U5', '6'), size='0603')

    # ================================================================ sheet 5
    b.sheet('Vehicle CAN', 'Isolated and listen only. JP1 open removes the only path from the MCU to TXD, so no firmware fault can transmit. The ISOW1044 has standby but no silent mode.')
    b.block('Switched supplies, off at reset')
    b.part('U7', 'Power_Management:TPS22917DBV', 'TPS22917DBV', None, {'VIN': '+5V', 'GND': 'GND', 'ON': 'VCAN_PWR', 'CT': 'VC5_CT', 'QOD': 'VC5_QOD', 'VOUT': '+5V_VCAN'},
           at=(28.2, 38.6), rot=180, mpn='TPS22917DBVR', mfr='Texas Instruments')
    b.C('1n 50V C0G', '+5V', 'VC5_CT', near=('U7', '4'))
    b.R('100R', '+5V_VCAN', 'VC5_QOD', size='0603', near=('U7', '5'))
    b.C('1u 16V X7R', '+5V', near=('U7', '1'), size='0603')
    b.part('U8', 'Power_Management:TPS22917DBV', 'TPS22917DBV', None, {'VIN': '+3V3', 'GND': 'GND', 'ON': 'VCAN_PWR', 'CT': 'VC3_CT', 'QOD': 'VC3_QOD', 'VOUT': '+3V3_VCAN'},
           at=(5.6, 41.2), rot=90, mpn='TPS22917DBVR', mfr='Texas Instruments')
    b.C('1n 50V C0G', '+3V3', 'VC3_CT', near=('U8', '4'))
    b.R('100R', '+3V3_VCAN', 'VC3_QOD', near=('U8', '5'))
    b.C('1u 16V X7R', '+3V3', near=('U8', '1'), size='0603')
    b.R('100k', 'VCAN_PWR', 'GND', near=('U7', '3'))
    b.block('Isolated transceiver with isolated supply')
    b.part('U6', 'Interface_CAN_LIN:ISOW1044', 'ISOW1044DFMR', None, {
        'VIO': '+3V3_VCAN', 'IN': 'GND', 'TXD': 'VCAN_TXD', 'STB': 'VCAN_STB', 'RXD': 'VCAN_RXD', 'GNDIO': 'GND', 'EN/FLT': 'VCAN_FLT_N',
        'VDD': '+5V_VCAN', 'GND1': 'GND', 'GND2': 'VISO_GND', 'VISOOUT': 'VISO', 'VSIN': 'VISO', 'GISOIN': 'GND_ISO',
        'CANL': 'VCAN_L_IC', 'CANH': 'VCAN_H_IC', 'VISOIN': 'VISO_CAN'}, nc=['OUT'],
        at=(16.0, 31.0), rot=90, mpn='ISOW1044DFMR', mfr='Texas Instruments')
    b.C('10n 50V X7R', '+5V_VCAN', at=(21.08, 37.6))
    b.C('10u 16V X7R', '+5V_VCAN', at=(21.0, 39.3), size='0805')
    b.C('47u 10V X5R', '+5V_VCAN', at=(20.6, 42.0), size='1210')
    b.C('100n 16V X7R', '+3V3_VCAN', near=('U6', '1'))
    b.C('10n 50V X7R', 'VISO', 'VISO_GND', at=(21.08, 24.5))
    b.C('10u 16V X7R', 'VISO', 'VISO_GND', at=(20.7, 22.95), size='0805')
    b.C('47u 10V X5R', 'VISO', 'VISO_GND', at=(19.9, 20.3), size='1210')
    b.FB('330R 100MHz', 'VISO', 'VISO_CAN', size='0402', at=(17.0, 23.4), rot=180, mpn='BLM15EX331SN1D', mfr='Murata')
    b.FB('330R 100MHz', 'VISO_GND', 'GND_ISO', size='0402', at=(22.75, 19.6), rot=90, mpn='BLM15EX331SN1D', mfr='Murata')
    b.C('100n 16V X7R', 'VISO_CAN', 'GND_ISO', near=('U6', '20'))
    b.C('4.7u 10V X7R', 'VISO_CAN', 'GND_ISO', near=('U6', '20'), size='0603')
    b.R('10k', '+3V3_VCAN', 'VCAN_FLT_N', near=('U6', '8'))
    b.block('Transmit link, open as built')
    b.part('JP1', 'Jumper:SolderJumper_2_Open', 'CAN TX ENABLE (open)', 'Jumper:SolderJumper-2_P1.3mm_Open_TrianglePad1.0x1.5mm', {'1': 'VCAN_TX_MCU', '2': 'VCAN_TXD'},
           at=(14.6, 43.6), rot=180, desc='Solder link. Open: the vehicle bus cannot be driven')
    b.R('10k', '+3V3_VCAN', 'VCAN_TXD', near=('U6', '3'))
    b.block('Common mode choke')
    # Windings are 1-4 and 2-3: distributor data for DR331-513AE gives L(1-4) = 51 uH and leakage L(1-4) with 2-3 shorted.
    # The KiCad 1423 symbol draws exactly that. The Antmicro symbol for this part draws coils 1-2 and 4-3, so it is not used.
    b.part('T1', 'Filter:Choke_CommonMode_FerriteCore_1423', 'DR331-513AE 51uH', 'Inductor_SMD:L_CommonMode_Bourns_DR331', {'1': 'VCAN_H_IC', '4': 'VCAN_H', '2': 'VCAN_L_IC', '3': 'VCAN_L'},
           at=(12.2, 18.0), rot=90, mpn='DR331-513AE', mfr='Bourns')
    b.block('Termination, off as built')
    b.part('JP2', 'Connector:Conn_01x02_Pin', '120R TERM (no shunt)', 'Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical', {'1': 'VCAN_H', '2': 'VCAN_TERM'},
           at=(3.2, 13.4), mpn='TSW-102-07-G-S', mfr='Samtec')
    b.R('120R 1% 0.25W', 'VCAN_TERM', 'VCAN_L', size='1206', at=(3.4, 20.6), rot=90)
    b.block('Barrier capacitor')
    b.C('1n Y1 500VAC', 'GND_ISO', 'GND', fp='Capacitor_THT:C_Disc_D9.0mm_W5.0mm_P10.00mm', at=(22.3, 15.7), rot=0,
        mpn='VY1102M35Y5UG63V0', mfr='Vishay')

    # ================================================================ sheet 6
    b.sheet('Switch, stop loop, ignition', 'Stop loop: two normally closed contacts in series in the two loop wires of the cable. NOT a safety function. Ignition input is 12 V nominal and survives an unsuppressed load dump.')
    b.block('Main power switch')
    b.part('J4', 'Connector:Screw_Terminal_01x02', 'POWER SWITCH', 'Connector_Phoenix_MC:PhoenixContact_MC_1,5_2-G-3.81_1x02_P3.81mm_Horizontal',
           {'1': 'SW_FEED', '2': 'SW_RET'}, at=(69.9, 8.4), rot=180, mpn='1803277', mfr='Phoenix Contact', desc='MC 1,5/2-G-3,81 header')
    b.part('D9', 'Diode:MBR0520LT', 'MBR0520LT1G', None, {'A': '+5V_CAB', 'K': 'SW_SRC'}, near=(72.4, 21.0), mpn='MBR0520LT1G', mfr='onsemi',
           desc='Keeps a PWR_EN wire shorted to 12 V from lifting the 5 V rail')
    b.R('220R 0.25W', 'SW_SRC', 'SW_FEED', size='1206', near=('J4', '1'))
    b.R('2.0k 1%', 'SW_RET', 'GND', size='0805', near=('J4', '2'))
    b.R('470R', 'SW_RET', 'PWR_EN', size='0805', near=('J4', '2'))
    sense('SW_RET', 'SW_ADC', ('U4', '14'), ('J4', '2'))
    b.block('Stop button loop')
    b.part('J3', 'Connector:Screw_Terminal_01x04', 'STOP BUTTON', 'Connector_Phoenix_MC:PhoenixContact_MC_1,5_4-G-3.81_1x04_P3.81mm_Horizontal',
           {'1': 'ESTOP_OUT', '2': 'LOOP_MID', '3': 'LOOP_MID', '4': 'LOOP_END'}, at=(59.3, 8.4), rot=180, mpn='1803293', mfr='Phoenix Contact',
           desc='MC 1,5/4-G-3,81 header. Contact block A on 1-2, contact block B on 3-4')
    b.R(f'{LOOP_R:.0f}R 1% 0.25W', 'LOOP_END', 'ESTOP_RET', size='1206', near=('J3', '4'))
    b.block('Loop monitor')
    sense('ESTOP_OUT', 'LOOP_OUT_ADC', ('U4', '10'), ('J3', '1'))
    sense('LOOP_MID', 'LOOP_MID_ADC', ('U4', '11'), ('J3', '2'))
    sense('LOOP_END', 'LOOP_END_ADC', ('U4', '12'), ('J3', '4'))
    b.part('D17', 'Diode:1N4148W', '1N4148W', None, {'A': 'LOOP_TEST', 'K': 'LOOP_TST_K'}, near=(51.5, 24.5), mpn='1N4148W-7-F', mfr='Diodes Incorporated',
           desc='Lets the MCU lift the middle of an open loop and keeps loop voltage off its 3.6 V pin')
    b.R('100k', 'LOOP_TST_K', 'LOOP_MID', near=('J3', '3'))
    b.R('100k', 'LOOP_TEST', 'GND', near=('U4', '15'))
    b.block('Ignition input')
    b.part('J5', 'Connector:Screw_Terminal_01x02', 'IGNITION 12V', 'Connector_Phoenix_MSTB:PhoenixContact_MSTBA_2,5_2-G-5,08_1x02_P5.08mm_Horizontal',
           {'1': 'IGN_12V', '2': 'GND'}, at=(40.4, 10.4), rot=180, mpn='1757242', mfr='Phoenix Contact', desc='MSTBA 2,5/2-G-5,08 header')
    b.C('22n 250V X7R', 'IGN_12V', size='1206', near=('J5', '1'))
    b.R('10k 1% 0.25W', 'IGN_12V', 'IGN_M', size='1206', near=('J5', '1'))
    b.R('10k 1% 0.25W', 'IGN_M', 'IGN_DIV', size='1206')
    b.R('22k 1%', 'IGN_DIV', 'GND', size='0603')
    b.part('D6', 'Diode:BZT52Bxx', 'BZT52C15', 'Diode_SMD:D_SOD-123', {'K': 'IGN_DIV', 'A': 'GND'}, mpn='BZT52C15-7-F', mfr='Diodes Incorporated',
           near=(40, 23), desc='Zener 15 V, clamps the divider in a load dump')
    b.C('100n 50V X7R', 'IGN_DIV', size='0603')
    b.R('470R', 'IGN_DIV', 'IGN_SENSE', size='0805', near=('D6', '1'))
    sense('IGN_DIV', 'IGN_ADC', ('U4', '8'), ('D6', '1'))

    # ================================================================ sheet 7
    b.sheet('User interface', 'Six status lights, each on its own timer channel for dimming, ambient light sensor, buzzer with a hardware mute slide switch, marker button.')
    b.block('Status lights, about 9 mA each at full duty')
    G = ('ant:LED_G_0603_LTST-C190KGKT', 'LTST-C190KGKT', 'Lite-On', '330R')
    R = ('ant:LED_R_0603_LTST-C190KRKT', 'LTST-C190KRKT', 'Lite-On', '330R')
    Y = ('ant:LED_Y_0603_LTST-C191KSKT', 'LTST-C191KSKT', 'Lite-On', '330R')
    B = ('ant:LED_B_0603_KP-1608QBC-D', 'KP-1608QBC-D', 'Kingbright', '180R')
    lights = [('POWER green', G), ('READY green', G), ('REC red', R), ('FAULT yellow', Y), ('STOP red', R), ('SYNC blue', B)]
    for i, (name, (sym, mpn, mfr, r)) in enumerate(lights):
        x = 12 + 9 * i
        k = i + 1
        b.part(f'D{10 + k}', sym, name, 'LED_SMD:LED_0603_1608Metric', {'C': f'LED{k}_K', 'A': f'LED{k}_A'}, at=(x, 57.0), rot=0, mpn=mpn, mfr=mfr)
        b.R(r, '+5V', f'LED{k}_A', size='0603', at=(x + 2.0, 60.4), rot=90)
        nfet(f'Q{k}', f'LED{k}_PWM', f'LED{k}_K', at=(x - 1.4, 60.6), rot=90)
    b.block('Ambient light')
    b.part('Q8', 'ant:TEMT6000X01', 'TEMT6000X01', 'ant:Phototransistor_SMD_4x2mm_TEMT', {'C': '+3V3', 'E': 'ALS_ADC'}, pads={}, at=(63.6, 62.6), mpn='TEMT6000X01', mfr='Vishay')
    b.R('10k 1%', 'ALS_ADC', 'GND', near=('Q8', '1'))
    b.C('100n 16V X7R', 'ALS_ADC', near=('Q8', '1'))
    b.block('Buzzer with mute')
    b.part('SW3', 'ant:SW_SPDT_PCM12SMTR', 'MUTE', 'ant:PCM12SMTR', {'2': 'BUZ_VS', '1': '+5V', 'S1': 'GND', 'S2': 'GND', 'S3': 'GND', 'S4': 'GND'}, nc=['3'],
           at=(85.4, 68.2), mpn='PCM12SMTR', mfr='C&K', desc='Slide switch. Position 3 disconnects the buzzer supply')
    b.R('22R 0.5W', 'BUZ_VS', 'BUZ_P', size='1210', near=('BZ1', '1'))
    b.part('BZ1', 'Device:Buzzer', 'CMT-8504-100', 'Buzzer_Beeper:MagneticBuzzer_CUI_CMT-8504-100-SMT', {'+': 'BUZ_P', '-': 'BUZ_K'}, pads={},
           at=(91.5, 56.0), mpn='CMT-8504-100-SMT-TR', mfr='Same Sky')
    b.part('D7', 'Diode:MBR0520LT', 'MBR0520LT1G', None, {'K': 'BUZ_P', 'A': 'BUZ_K'}, near=('BZ1', '2'), mpn='MBR0520LT1G', mfr='onsemi')
    b.part('Q7', 'Transistor_FET:DMG2302U', 'DMG2302U', None, {'G': 'BUZ_G', 'S': 'GND', 'D': 'BUZ_K'}, near=('BZ1', '2'), mpn='DMG2302U-7', mfr='Diodes Incorporated')
    b.R('100R', 'BUZ_PWM', 'BUZ_G', near=('Q7', 'G'))
    b.R('100k', 'BUZ_G', 'GND', near=('Q7', 'G'))
    b.R('100k', 'BUZ_VS', 'BUZ_EN_SENSE', near=('SW3', '2'))
    b.R('150k', 'BUZ_EN_SENSE', 'GND', near=('SW3', '2'))
    b.block('Marker button')
    b.part('SW1', 'Switch:SW_Push', 'MARKER', 'Button_Switch_THT:SW_SPST_Omron_B3F-40xx', {'1': 'MARK_SW', '2': 'GND'}, at=(69.6, 52.5),
           mpn='B3F-4055', mfr='Omron', desc='12 x 12 mm key switch, takes a snap-on key top')
    b.part('J8', 'Connector:Conn_01x02_Pin', 'EXT MARKER', 'Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical', {'1': 'MARK_SW', '2': 'GND'},
           at=(56.4, 47.8), rot=90, mpn='B2B-PH-K-S(LF)(SN)', mfr='JST', desc='For a marker button in the enclosure lid, in parallel with SW1')
    b.R('10k', '+3V3', 'MARK_SW', near=('SW1', '1'))
    b.R('1k', 'MARK_SW', 'MARKER_N', near=('SW1', '1'))
    b.C('100n 16V X7R', 'MARKER_N', near=('U4', '22'))

    # ================================================================ sheet 8
    b.sheet('USB service port', 'USB 2.0 full speed device for logs and firmware (ST system bootloader, hold BOOT while plugging in). 5.1 k on each CC line. The port only sinks current.')
    b.block('USB-C receptacle')
    b.part('J6', 'Connector:USB_C_Receptacle_USB2.0_16P', 'USB4105-GF-A', 'Connector_USB:USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal',
           {'GND': 'GND', 'VBUS': 'VBUS', 'CC1': 'USB_CC1', 'CC2': 'USB_CC2', 'D+': 'USB_DP_C', 'D-': 'USB_DM_C', 'SHIELD': 'GND'}, nc=['SBU1', 'SBU2'],
           at=(3.7, 50.6), rot=270, mpn='USB4105-GF-A', mfr='GCT')
    b.R('5.1k 1%', 'USB_CC1', 'GND', near=('J6', 'A5'))
    b.R('5.1k 1%', 'USB_CC2', 'GND', near=('J6', 'B5'))
    b.block('ESD and VBUS')
    b.part('U9', 'Power_Protection:USBLC6-2SC6', 'USBLC6-2SC6', None, {'1': 'USB_DM_C', '6': 'USB_DM', '3': 'USB_DP_C', '4': 'USB_DP', 'GND': 'GND', 'VBUS': 'VBUS'},
           at=(13.4, 50.1), rot=0, mpn='USBLC6-2SC6', mfr='STMicroelectronics')
    b.part('D8', 'Diode:SMF5V0A', 'SMF5.0A', 'Diode_SMD:D_SMF', {'1': 'VBUS', '2': 'GND'}, near=('J6', 'A9'), mpn='SMF5.0A', mfr='Littelfuse')
    b.C('1u 16V X7R', 'VBUS', near=('J6', 'A9'), size='0603')
    b.R('100k 1%', 'VBUS', 'VBUS_SENSE', near=('U4', '25'))
    b.R('150k 1%', 'VBUS_SENSE', 'GND', near=('U4', '25'))

    # ================================================================ sheet 9
    b.sheet('Mechanical and test', 'M3 holes 4 mm from the edges, fiducials, test pads.')
    b.block('Holes')
    b.hole(4, 4, net=None)
    b.hole(96, 4)
    b.hole(4, 66)
    b.hole(96, 66)
    b.block('Test pads')
    for net, at in (('VSTBY', (61.0, 17.4)), ('+5V_CAB', (75, 25.4)), ('+5V', (79.4, 36.0)), ('+3V3', (87.6, 36.0)), ('GND', (91.6, 36.0)),
                    ('VISO', (16.5, 20.7)), ('PWR_EN', (96, 20.0)), ('IGN_SENSE', (96, 16.6)), ('ESTOP_RET', (96, 13.2)), ('LOOP_MID', (52.6, 15.6))):
        b.TP(net, at=at)
    b.fiducials([(97, 41), (3, 57.6), (60.5, 66.6)])

    # ================================================================ layout
    ISO = (0, 0, 23.6, 27.3)
    gap = [[(0, 27.5), (30.6, 27.5), (30.6, 34.5), (0, 34.5)], [(23.6, 0), (30.6, 0), (30.6, 34.5), (23.6, 34.5)]]
    allcu = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
    for g in gap:
        b.keepout(g, allcu)
        b.no_parts(g)
    x0, y0, x1, y1 = ISO
    iso = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    b.zone('GND_ISO', allcu, poly=iso, priority=5)
    b.zone('GND', 'In1.Cu')
    b.zone('+3V3', 'In2.Cu')
    b.zone('GND', 'F.Cu', clearance=0.2)
    b.zone('GND', 'B.Cu', clearance=0.2)
    b.netclass('ISO', ['VCAN_H', 'VCAN_L', 'VCAN_H_IC', 'VCAN_L_IC', 'VCAN_TERM', 'GND_ISO', 'VISO*'], width=0.3)
    b.netclass('PWR5', ['VSTBY', 'VSTBY_IN', '+5V_CAB', '+5V', '+5V_VCAN', 'VBUS'], width=0.5, via=0.7, drill=0.35)
    b.netclass('PWR3', ['+3V3', '+3V3_VCAN', '+3V3A', 'BUZ_P', 'BUZ_K', 'BUZ_VS'], width=0.3)
    b.netclass('IGN', ['IGN_12V', 'IGN_M'], width=0.3, clearance=0.4)
    b.netclass('LOOP', ['ESTOP_OUT', 'ESTOP_RET', 'LOOP_MID', 'LOOP_END', 'PWR_EN', 'IGN_SENSE', 'SW_FEED', 'SW_SRC', 'SW_RET', 'IGN_DIV'], width=0.2, clearance=0.2)
    b.netclass('BUS', ['SVC_CAN_H', 'SVC_CAN_L'], width=0.25)
    b.diff('USB_C', 'USB_DP_C', 'USB_DM_C', ('J6', 'A6', 'B7'), ('U9', '3', '1'), 0.3, 0.2)
    b.diff('USB', 'USB_DP', 'USB_DM', ('U9', '4', '6'), ('U4', '34', '33'), 0.3, 0.2)
    b.stitching(pitch=6)
    for ref in ('J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'J7', 'J8', 'JP1', 'JP2', 'SW1', 'SW2', 'SW3', 'BZ1', 'Q8') + tuple(f'D{k}' for k in range(11, 17)):
        b.by_ref[ref].silk = False      # named by the text below

    # 5 V path, 0.46 A at most: pours from the connector to the regulator
    b.zone('VSTBY', ['F.Cu'], poly=[(68.7, 13.8), (70.2, 13.8), (70.2, 18.6), (65.9, 18.6), (65.9, 21.4), (60.4, 21.4), (60.4, 27.9), (64.2, 27.9), (64.2, 30.8), (57.6, 30.8), (57.6, 18.6), (68.7, 18.6)],
           priority=6, solid=True)
    b.zone('+5V_CAB', ['F.Cu'], poly=[(67.9, 28.0), (73.2, 28.0), (73.2, 31.05), (74.5, 31.05), (74.5, 31.45), (70.6, 31.45), (70.6, 30.8), (67.9, 30.8)], priority=6, solid=True)
    b.zone('+5V', ['F.Cu'], poly=[(75.5, 30.5), (76.3, 30.5), (76.3, 28.7), (82.95, 28.7), (82.95, 32.0), (81.2, 32.0), (81.2, 31.0), (75.5, 31.0)], priority=6, solid=True)
    b.zone('+3V3', ['F.Cu'], poly=[(84.15, 31.4), (86.1, 31.4), (86.1, 34.0), (84.15, 34.0)], priority=6, solid=True)
    b.via_grid('+3V3', 84.6, 33.5, 85.7, 33.5, 0.55)
    b.track('+5V', [(74.26, 30.75), (75.74, 30.75)], 0.3)                                       # VOUT pins 2 and 7
    b.track('+5V_CAB', [(74.26, 31.25), (74.98, 31.25), (74.98, 31.75), (75.74, 31.75)], 0.2)   # MODE tied to VIN1

    # isolated supply: short, wide copper from the converter pins to the capacitors
    b.zone('VISO', ['F.Cu'], poly=[(15.8, 18.9), (19.75, 18.9), (19.75, 21.9), (20.55, 21.9), (20.55, 23.8), (20.85, 23.8), (20.85, 27.3), (18.75, 27.3), (18.75, 24.9), (17.1, 24.9), (17.1, 21.9), (15.8, 21.9)],
           priority=8, solid=True)
    b.zone('VISO_GND', ['F.Cu'], poly=[(20.1, 18.9), (22.1, 18.9), (22.1, 19.75), (23.3, 19.75), (23.3, 27.3), (21.2, 27.3), (21.2, 23.8), (20.85, 23.8), (20.85, 21.9), (20.1, 21.9)],
           priority=8, solid=True)

    # ================================================================ silkscreen
    def lab(t, x, y, size=0.8, rot=0, bold=False):
        """Text plus a no-part box so the placer leaves it readable."""
        w, h = len(t) * size * 0.95 / 2, size * 0.75
        w, h = (h, w) if rot else (w, h)
        b.text(t, x, y, size, rot=rot, bold=bold)
        b.no_parts([(x - w, y - h), (x + w, y + h)], side='top')

    lab('VisionSense RK-CAB rev A', 73, 40.6, 1.4, bold=True)
    lab('STOP LOOP IS NOT SAFETY RATED', 73, 42.7, 0.9)
    lab('IT DOES NOT CONTROL THE VEHICLE', 73, 44.1, 0.9)
    lab('J1 CONTROL (ROOF KIT)', 83.1, 14.4, 0.8)
    lab('J2 VEHICLE CAN', 23.3, 6.2, 0.75, rot=90)
    for t, x in (('H', 11.38), ('L', 15.19), ('GND', 18.6)):
        lab(t, x, 11.6, 0.8)
    lab('ISOLATION GAP', 27.1, 6.2, 0.9, rot=90)
    lab('GND', 35.3, 13.7, 0.8)
    lab('+12V', 40.4, 13.7, 0.8)
    lab('J5 IGNITION', 39.0, 14.95, 0.8)
    for i in range(4):
        lab(str(i + 1), 59.3 - 3.81 * i, 11.7, 0.8)
    lab('J3 STOP  NC1:1-2  NC2:3-4', 53.6, 13.0, 0.75)
    lab('J4 POWER SWITCH', 68.0, 11.7, 0.75)
    lab('J6 USB SERVICE', 5.6, 44.7, 0.7)
    lab('J7 SWD', 40.5, 53.0, 0.8)
    lab('J8 EXT MARKER', 56.4, 51.3, 0.75)
    lab('SW2 BOOT', 27.5, 52.9, 0.8)
    lab('JP1 CAN TX LINK', 14.2, 45.7, 0.75)
    lab('KEEP OPEN', 14.2, 46.9, 0.75)
    lab('JP2 120R', 5.9, 14.7, 0.7, rot=90)
    for i, t in enumerate(('PWR', 'READY', 'REC', 'FAULT', 'STOP', 'SYNC')):
        lab(t, 12 + 9 * i, 55.4, 0.9)
    lab('SW1 MARKER', 75.8, 62.6, 0.9)
    lab('SW3 MUTE', 85.4, 65.1, 0.8)
    lab('BZ1', 91.5, 61.6, 0.8)
    lab('LIGHT', 63.6, 64.6, 0.7)
    for t, x, y in (('PWR_EN', 93.2, 20.0), ('IGN', 94.0, 16.6), ('LOOP', 93.6, 13.2), ('VSTBY', 61.0, 18.8), ('5V_CAB', 77.6, 25.4), ('5V', 79.4, 37.4),
                    ('3V3', 87.6, 37.4), ('GND', 91.6, 37.4), ('MID', 54.6, 15.6), ('VISO', 16.5, 22.3)):
        lab(t, x, y, 0.65)
    return b
