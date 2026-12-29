"""RF-IO: fuses, 12 V for the radars and CAN junctions in the computer box of revision F.

The board lies behind the carrier board, beside the cable entry. y = 0 is the edge towards the entry, y = 44 the one towards the carrier.
The 12 V converter with its copper comes from RK-PWR (../rk-pwr/rk_pwr.py), moved by (+70, -8) mm. Values: DESIGN.md.
"""
from kigen import Board
from kigen.fpgeom import xform as xf

TI, MOLEX, JST, LF = 'Texas Instruments', 'Molex', 'JST', 'Littelfuse'
W, H = 130.0, 44.0
F, I2, B = 'F.Cu', 'In2.Cu', 'B.Cu'


def build():
    b = Board('rf-io', 'RF-IO supply and CAN junction', (W, H), rev='A', date='2026-12-29', layers=4, stackup='4L',
              desc='24 V in, fused outputs for carrier, lidar and fans, 12 V for four radars, three CAN buses',
              notes=['Description: DESIGN.md.', 'All parts on one side.'])
    b.zoom = 2.8
    b.rules.update(clearance=0.16, track=0.16, via=0.5, drill=0.25)
    b.rail('+24V', '+12V', '+24V_CAR')

    def micro(ref, n, at, rot, name, pins, desc):
        b.part(ref, f'Connector_Generic:Conn_01x0{n}', name, f'Connector_Molex:Molex_Micro-Fit_3.0_43650-0{n}15_1x0{n}_P3.00mm_Vertical',
               {str(i + 1): p for i, p in enumerate(pins)}, at=at, rot=rot, mpn=f'43650-0{n}15', mfr=MOLEX, desc=f'Micro-Fit 3.0 1x{n} vertical, {desc}')

    def ptc(ref, a, c, at, rot=0, big=False):
        if big:
            b.part(ref, 'Device:Polyfuse', '1.85 A hold 33 V', 'Fuse:Fuse_2920_7451Metric', {'1': a, '2': c}, at=at, rot=rot, mpn='2920L185DR', mfr=LF, desc='Resettable fuse, 1.07 A at 70 C')
        else:
            b.part(ref, 'Device:Polyfuse', '1.1 A hold 33 V', 'Fuse:Fuse_1812_4532Metric', {'1': a, '2': c}, at=at, rot=rot, mpn='1812L110/33MR', mfr=LF, desc='Resettable fuse, 0.63 A at 70 C')

    def tvs(ref, net, value, **kw):
        b.part(ref, 'Device:D_Zener', value, 'Diode_SMD:D_SMC', {'K': net, 'A': 'GND'}, mpn=value, mfr=LF, **kw)

    # ============================================================================================== 24 V
    b.sheet('24 V', 'J1 from the power box. Fuse for the carrier board, resettable fuses for lidar and fans.')
    b.block('Input and carrier board')
    b.part('J1', 'Connector_Generic:Conn_02x02_Top_Bottom', '24 V IN', 'Connector_Molex:Molex_Mini-Fit_Jr_5566-04A2_2x02_P4.20mm_Vertical',
           {'1': '+24V', '2': '+24V', '3': 'GND', '4': 'GND'}, at=(106.2, 13), rot=180, mpn='39-29-9046', mfr=MOLEX, desc='Mini-Fit Jr. 2x2 vertical, from the power box')
    b.part('F1', 'Device:Fuse', '15 A mini blade', 'Fuse:Fuseholder_Blade_Mini_Keystone_3568', {'1': '+24V', '2': '+24V_CAR'}, at=(104.0, 19.6), mpn='3568', mfr='Keystone',
           desc='Holder for a mini blade fuse. Fuse 0297015, 15 A')
    b.part('J3', 'Connector_Generic:Conn_01x02', 'CARRIER', 'Connector_Molex:Molex_Mini-Fit_Jr_5566-02A2_2x01_P4.20mm_Vertical', {'1': '+24V_CAR', '2': 'GND'},
           at=(113.9, 31.4), mpn='39-29-9026', mfr=MOLEX, desc='Mini-Fit Jr. 2x1 vertical, to the XT30 of the carrier board')
    tvs('D1', '+24V', 'SMCJ26A', at=(96.6, 31.3), rot=0)
    for x in (92.0, 95.4):
        b.C('10u 50V X7R', '+24V', size='1210', at=(x, 22.4), rot=90)
    b.TP('+24V', near=(100, 27))
    b.TP('GND', near=(103, 34))
    b.block('Lidar')
    ptc('F2', '+24V', 'LIDAR_24V', (46.0, 30.6), 0, True)
    micro('J8', 2, (49.1, 39.4), 180, 'LIDAR', ('LIDAR_24V', 'GND'), 'lidar')
    b.block('Fans')
    for i, x in ((1, 21.1), (2, 37.9)):
        ptc(f'F{i + 2}', '+24V', f'FAN{i}_24V', (x - 3.0, 31.4), 180)
        micro(f'J{i + 8}', 4, (x, 39.4), 180, f'FAN {i}', ('GND', f'FAN{i}_24V', f'FAN{i}_SPEED', 'FAN_CTL'), f'fan {i}')
    micro('J11', 4, (66.0, 39.4), 180, 'FAN SIGNALS', ('GND', 'SPEED1', 'SPEED2', 'CTL_IN'), 'fan plugs of the carrier board')
    for i in (1, 2):
        b.R('330', f'FAN{i}_SPEED', f'SPEED{i}', near=(56 + 3 * i, 32))
    b.part('Q1', 'Transistor_FET:BSS138', 'BSS138', pins={'G': 'CTL_G', 'S': 'CTL_IN', 'D': 'FAN_CTL'}, mpn='BSS138', mfr='onsemi', near=(66, 32))
    b.R('22k', '+12V', 'CTL_G', near=('Q1', 'G'))
    b.R('10k', 'CTL_G', 'GND', near=('Q1', 'G'))
    b.C('100n 16V X7R', 'CTL_G', near=('Q1', 'G'))

    # ============================================================================================== 12 V
    b.sheet('12 V for the radars', 'LMR51460-Q1, 400 kHz, starts above 17 V. One resettable fuse for each radar.')
    b.block('Converter')
    b.part('U1', 'ant:LMR51460SQDRRRQ1', 'LMR51460SQDRRRQ1', 'Package_SON:WSON-12-1EP_3x3mm_P0.5mm_EP1.5x2.5mm_ThermalVias',
           pins={'SW': 'SW_12', 'BOOT': 'BT_12', '6': 'RT_12', 'FB': 'FB_12', 'GND': 'GND', '13': 'GND', 'EN': 'EN_12', 'VIN': '+24V'}, nc=['PG'], at=(84.4, 23), rot=0,
           mpn='LMR51460SQDRRRQ1', mfr=TI)
    b.C('10u 50V X7R', '+24V', size='1210', at=(86.8, 17.5), rot=90)
    b.C('10u 50V X7R', '+24V', size='1210', at=(89.2, 28.85), rot=0)
    b.C('100n 50V X7R', '+24V', size='0603', at=(89.1, 25.6), rot=0)
    b.C('100n 50V X7R', 'BT_12', 'SW_12', size='0603', at=(83.6, 25.9), rot=180)
    b.part('L1', 'Device:L', '10u 17.5A', 'Inductor_SMD:L_Coilcraft_XAL1010-XXX', {'1': 'SW_12', '2': '+12V'}, at=(76.6, 22.5), rot=180, mpn='XAL1010-103MED', mfr='Coilcraft')
    for y in (18.6, 21.8, 25.0):
        b.C('22u 25V X7R', '+12V', size='1210', at=(67.6, y), rot=180)
    b.C('22u 25V X7R', '+12V', size='1210', at=(72.4, 13.9), rot=90)
    b.R('100k 1%', '+12V', 'FB_12', at=(83.53, 27.9), rot=90)
    b.R('7.15k 1%', 'FB_12', 'GND', at=(84.48, 27.9), rot=270)
    b.R('34.8k 1%', 'RT_12', 'GND', at=(82.58, 27.9), rot=270)
    b.R('100k 1%', '+24V', 'EN_12', at=(86.38, 27.9), rot=90)
    b.R('7.5k 1%', 'EN_12', 'GND', at=(85.43, 27.9), rot=270)
    b.TP('+12V', near=(62, 28))
    b.block('Radars')
    for i, (n, bus) in enumerate((('FRONT LEFT', 'A'), ('FRONT RIGHT', 'A'), ('REAR LEFT', 'B'), ('REAR RIGHT', 'B'))):
        x = 12.2 + 16.9 * i
        ptc(f'F{5 + i}', '+12V', f'RAD{i + 1}_12V', (x + 1.6, 12.6), 180)
        micro(f'J{4 + i}', 4, (x, 4.6), 0, 'RADAR ' + n, (f'RAD{i + 1}_12V', 'GND', f'CAN{bus}_H', f'CAN{bus}_L'), 'radar ' + n.lower())

    # ============================================================================================== CAN
    b.sheet('CAN', 'Three buses. Bus A and B end here with 60 ohm in the middle of short branches. Open the jumpers if a radar or the carrier board has its own resistor.')
    b.block('Plugs')
    micro('J2', 4, (79.9, 4.6), 0, 'CAN FROM RF-PWR', ('CANA_H', 'CANA_L', 'CAR_H', 'CAR_L'), 'CAN from RF-PWR')
    for ref, x, bus in (('J12', 75.0, 'CANA'), ('J13', 82.6, 'CANB'), ('J14', 90.2, 'CAR')):
        b.part(ref, 'Connector_Generic_MountingPin:Conn_01x02_MountingPin', {'CANA': 'CAN A', 'CANB': 'CAN B', 'CAR': 'CAR CAN'}[bus],
               'Connector_JST:JST_GH_SM02B-GHS-TB_1x02-1MP_P1.25mm_Horizontal', {'1': bus + '_H', '2': bus + '_L', 'MP': 'GND'}, at=(x, 39.9), rot=0,
               mpn='SM02B-GHS-TB(LF)(SN)', mfr=JST, desc='JST GH 1x2, to the carrier board')
    b.block('Ends and protection')
    for bus, at in (('CANA', (24, 22)), ('CANB', (50, 22))):
        for k in (1, 2):
            t = f'{bus}_T{k}'
            b.R('120 1%', bus + '_H', t, size='0805', near=at, mpn='CR0805-FX-1200ELF', mfr='Bourns')
            b.part('JP', 'Jumper:SolderJumper_2_Bridged', f'{bus} END {k}', 'Jumper:SolderJumper-2_P1.3mm_Bridged_RoundedPad1.0x1.5mm', {'1': t, '2': bus + '_L'}, near=at)
    for bus, near in (('CANA', ('J5', '3')), ('CANB', ('J7', '3')), ('CAR', ('J2', '3'))):
        b.part('D', 'Power_Protection:NUP2105L', 'NUP2105L', pins={'1': bus + '_H', '2': bus + '_L', '3': 'GND'}, near=near, mpn='NUP2105LT1G', mfr='onsemi')
    b.block('Lamps')
    for net, r in (('+24V', '15k'), ('+12V', '6.8k')):
        k = 'LED_' + net.strip('+')
        b.R(r, net, k, near=(120, 14))
        b.part('D', 'Device:LED', 'green ' + net, 'LED_SMD:LED_0603_1608Metric', {'A': k, 'K': 'GND'}, near=(120, 14), mpn='LTST-C191KGKT', mfr='Lite-On')
    layout(b)
    return b


def layout(b):
    for x, y in ((4, 4), (W - 4, 4), (4, H - 4), (W - 4, H - 4)):
        b.hole(x, y)
    b.fiducials([(4, 11), (W - 4, 11), (4, 33)])
    b.netclass('POWER', ['+24V', '+12V', '+24V_CAR', 'LIDAR_24V', 'FAN1_24V', 'FAN2_24V', 'RAD*_12V'], width=0.6, clearance=0.2, via=0.6, drill=0.3)
    b.netclass('SW', ['SW_12'], width=0.5, clearance=0.2, via=0.6, drill=0.3)
    b.netclass('GND', ['GND'], width=0.3, clearance=0.16, via=0.5, drill=0.25)
    b.zone('GND', 'In1.Cu')
    b.zone('+24V', I2)
    b.zone('GND', [F, B], priority=0)

    def pour(net, layers, poly, clearance=0.2, prio=3):
        b.zone(net, layers, poly, priority=prio, clearance=clearance, solid=True, min_width=0.25)

    boxes = [(xf(d.x, d.y, p.at, p.rot, p.side), (d.w if p.rot % 180 == 0 else d.h) / 2, (d.h if p.rot % 180 == 0 else d.w) / 2) for p in b.parts if p.at is not None for d in p.fp.pads]

    def vias(net, x0, y0, x1, y1, pitch=1.1, d=0.6, drill=0.3):
        nx, ny = round((x1 - x0) / pitch), round((y1 - y0) / pitch)
        for i in range(nx + 1):
            for j in range(ny + 1):
                x, y = x0 + (x1 - x0) * i / max(nx, 1), y0 + (y1 - y0) * j / max(ny, 1)
                if not any(abs(x - q[0]) < hw + d / 2 + 0.2 and abs(y - q[1]) < hh + d / 2 + 0.2 for q, hw, hh in boxes):
                    b.via(net, x, y, d, drill)

    # 24 V: plug, fuse, plug of the carrier board
    for lay in (F, B):
        pour('+24V', lay, [(99.8, 11.0), (109.2, 11.0), (109.2, 24.8), (102.2, 24.8), (102.2, 17.0), (99.8, 17.0)])
        pour('+24V_CAR', lay, [(111.6, 17.8), (117.4, 17.8), (117.4, 33.6), (111.6, 33.6)])
    pour('+24V', F, [(84.2, 19.6), (85.4, 19.6), (85.4, 18.4), (90.5, 18.4), (90.5, 22.5), (98.0, 22.5), (98.0, 25.4), (95.0, 25.4), (95.0, 32.6), (91.7, 32.6), (91.7, 27.0), (88.4, 27.0),
                     (88.4, 30.0), (87.2, 30.0), (87.2, 22.95), (85.3, 22.95), (85.3, 20.6), (84.2, 20.6)], prio=4)
    vias('+24V', 89.2, 19.4, 90.2, 23.2, 0.9)
    vias('+24V', 107.6, 17.6, 107.6, 24.0, 1.1)
    vias('+24V', 97.4, 22.9, 97.4, 24.9, 1.0)
    for x in (39.9, 21.6, 38.4):                             # inner layer to the fuses of lidar and fans
        y = 29.8 if x == 39.9 else 30.9
        pour('+24V', F, [(x - 1.4 if x != 39.9 else x - .5, y - .8), (x + .6 if x != 39.9 else 43.5, y - .8), (x + .6 if x != 39.9 else 43.5, y + 1.8), (x - 1.4 if x != 39.9 else x - .5, y + 1.8)])
        vias('+24V', x, y, x, y + 1, 1.0)
    # short ways to ground beside the 24 V area, feedback and start voltage
    for x, y, pad in ((90.75, 25.6, (89.88, 25.6)), (90.3, 30.75, (90.5, 29.6)), (91.0, 30.75, (90.8, 29.6)), (91.4, 19.1, (91.6, 20.6)), (92.5, 19.1, (92.4, 20.6)), (94.8, 19.1, (95.0, 20.6)), (95.9, 19.1, (95.8, 20.6))):
        b.via('GND', x, y, 0.5, 0.25)
        b.track('GND', [pad, (x, y)], 0.5)
    b.track('EN_12', [(85.84, 23.25), (86.75, 23.25), (86.75, 27.02), (86.38, 27.39), (85.43, 27.39)], 0.16)
    b.track('FB_12', [(85.84, 24.25), (85.84, 26.03), (84.48, 27.39), (83.53, 27.39)], 0.16)
    # switch node of the converter, 12 V behind the coil
    pour('SW_12', F, [(78.7, 17.9), (81.2, 17.9), (81.2, 21.35), (83.5, 21.35), (83.5, 23.0), (81.2, 23.0), (81.2, 25.4), (83.35, 25.4), (83.35, 26.4), (81.2, 26.4), (81.2, 27.1), (78.7, 27.1)], prio=4)
    pour('+12V', F, [(68.2, 17.0), (71.0, 17.0), (71.0, 14.9), (74.6, 14.9), (74.6, 27.4), (68.2, 27.4)])
    # 12 V along the four radar fuses
    pour('+12V', B, [(8.0, 14.6), (74.6, 14.6), (74.6, 19.0), (8.0, 19.0)])
    for i in range(4):
        x = 15.94 + 16.9 * i
        pour('+12V', F, [(x - .8, 11.0), (x + .8, 11.0), (x + .8, 16.4), (x - .8, 16.4)])
        vias('+12V', x, 14.9, x, 15.9, 1.0)
        b.no_parts([(x - 1.2, 14.4), (x + 1.2, 16.8)], 'top')
    vias('+12V', 70.6, 18.2, 73.4, 18.2, 0.95)
    vias('+12V', 70.4, 17.4, 73.4, 17.4, 1.0)
    for lay in (F, 'In1.Cu', B):
        pour('GND', lay, [(99.8, 1.4), (109.6, 1.4), (109.6, 9.8), (99.8, 9.8)], prio=1)
        pour('GND', lay, [(109.6, 34.6), (118.6, 34.6), (118.6, 42.6), (109.6, 42.6)], prio=1)
    vias('GND', 110.4, 41.4, 117.6, 41.4, 1.2)
    vias('GND', 100.4, 2.6, 100.4, 9.2, 1.1)
    b.stitching('GND', 5.0, 0.5, 0.25, clearance=0.2)
    b.no_parts([(78.5, 17.5), (90.8, 27.2)], 'top')

    T = b.text
    T('VisionSense RF-IO  REV A', 46, 25.2, 1.2, bold=True)
    for s, x, y in (('RADAR FL', 12.4, 9.5), ('RADAR FR', 29.3, 9.5), ('RADAR RL', 46.2, 9.5), ('RADAR RR', 63.1, 9.5), ('RF-PWR', 82.4, 9.4), ('FAN 1', 12.6, 34.6), ('FAN 2', 29.4, 34.6),
                    ('LIDAR', 53.4, 31.0), ('FAN SIG', 66, 34.6), ('CAN A', 75, 35.6), ('CAN B', 82.6, 35.6), ('CAR', 90.2, 35.6), ('24V IN', 117.2, 8.6), ('CARRIER', 122.6, 34), ('15 A', 109.0, 27.0)):
        T(s, x, y, 0.8)


if __name__ == '__main__':
    build().check()
