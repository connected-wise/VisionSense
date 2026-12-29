"""Order list of revision F, without prices.

    python order.py          order-list.csv and the tables in order.md
    python order.py check    compares the number of screws, inserts and own parts with the model, one minute

Two versions: base (T4000, 7 cameras, 4 radars) and full (T5000, the same sensors and the lidar).
"""
import csv
import re
import sys
from pathlib import Path

F = Path(__file__).resolve().parent
OK, ASK, ANY = 'chosen', 'ask first', 'any maker'
WIKI = 'https://wiki.seeedstudio.com/recomputer_jetson_robotics_j601_interfaces_usage/'
# group, what, type, base, full, state, note, link
BUY = [
    ('Computer', 'Jetson module', 'NVIDIA Jetson T4000', 1, 0, OK, '', 'https://www.arrow.com/en/products/900-13834-0000-001/nvidia.html'),
    ('Computer', 'Jetson module', 'NVIDIA Jetson T5000', 0, 1, OK, '', 'https://www.arrow.com/en/products/900-13834-0080-000/nvidia'),
    ('Computer', 'Carrier board', 'Seeed reComputer J601', 1, 1, ASK, 'Drawing with the mounting holes. Does the camera board below fit it', 'https://www.seeedstudio.com/reComputer-J601-Carrier-Board-for-Jetson-AGX-Thor-p-6937.html'),
    ('Computer', 'Camera board for 4 cameras, GMSL2', 'Seeed reComputer Robotics GMSL board', 2, 2, ASK, 'Fit to the J601', 'https://www.seeedstudio.com/reComputer-Robotics-GMSL-board-p-6511.html'),
    ('Computer', 'SSD M.2 2280, 1 TB, up to 85 °C', '', 1, 1, ANY, '', ''),
    ('Computer', 'Computer box, die-cast, 275 x 175 x 67 mm, IP66', 'Hammond 1550WJ', 1, 1, ASK, 'Thickness of the floor and whether it is flat inside', 'https://www.newark.com/hammond/1550wjbk/enclosure-instrument-alum-black/dp/05T6385'),
    ('Computer', 'Fan 80 x 80 x 25 mm, 24 V, IP68, speed signal and control', 'Sanyo Denki San Ace 9WPA0824P4G001', 2, 2, OK, 'Not the 9WPA0812: that is the 12 V type, the board gives 24 V', 'https://uk.rs-online.com/web/p/axial-fans/2176666'),
    ('Computer', 'Gel pad 1 mm, 100 x 90 mm, 5 W/mK or more', '', 1, 1, ANY, 'Between module and floor of the box', ''),
    ('Computer', 'Thermal paste, 10 g', '', 1, 1, ANY, 'Between box and heat sink', ''),
    ('Sensors', 'Camera, Sony ISX031, GMSL2, IP67, lens 100 x 78 degrees', 'Sensing SG3S-ISX031C', 2, 2, ASK, 'Drawing with the screw holes, order code of this lens, pair with the same settings', 'https://files.seeedstudio.com/Bazaar/product_pdf/101090101.pdf'),
    ('Sensors', 'The same camera, lens 118 x 92 degrees', 'Sensing SG3S-ISX031C', 5, 5, ASK, 'As above. One more for the option at the tailgate', 'https://files.seeedstudio.com/Bazaar/product_pdf/101090101.pdf'),
    ('Sensors', 'Corner radar, 77 GHz, CAN FD, 150 degrees', 'ZLY CTMRR-130Pro', 4, 4, ASK, 'Size, supply, four addresses, approval in your country, thickness of the cover', 'https://www.zlyradar.com/product/ctmrr-130pro-120m-77ghz-can-fd-adas-corner-radar-sensor/'),
    ('Sensors', 'Lidar with its cable', 'Ouster OS1, or RoboSense Fairy', 0, 1, ASK, 'Pattern of the holes below. Drill the lidar plate after it', 'https://cdn.shopify.com/s/files/1/0400/1752/6943/files/datasheet-rev7-v3p0-os1.pdf'),
    ('Sensors', 'GNSS receiver with two antennas', 'Holybro H-RTK UM982', 1, 1, OK, 'Reception below the dome has to be tested', 'https://docs.holybro.com/gps-and-rtk-system/h-rtk-unicore-um982/specification'),
    ('Sensors', 'Motion sensor with USB, 6 axes, 100 Hz or more', '', 1, 1, ANY, 'Has to fit beside the receiver in the nav box', ''),
    ('Sensors', 'Nav box, plastic, inside 88 x 60 x 30 mm, IP65', '', 1, 1, ASK, 'The model has 92 x 64 x 34 mm outside. Choose a real one, then move its four holes', ''),
    ('Power', 'Power box, die-cast, 153 x 83 x 50 mm, IP65', 'Hammond 1590WP1', 1, 1, OK, '', 'https://www.hammfg.com/part/1590WP1'),
    ('Power', 'Converter 12 to 24 V, 15 A, potted', '', 1, 1, ASK, 'Input 9 to 20 V. Distance of its holes, then drill the base plate', 'https://ampul.eu/en/voltage-converters/2373-voltage-converter-from-12v-to-24v-15a-360w-ip68'),
    ('Power', 'Our board RF-PWR, with parts', 'electronics/rf-pwr/fab', 1, 1, ASK, 'Smallest order is often 5 boards', '../electronics/rf-pwr/DESIGN.md'),
    ('Power', 'Our board RF-IO, with parts', 'electronics/rf-io/fab', 1, 1, ASK, 'Smallest order is often 5 boards', '../electronics/rf-io/DESIGN.md'),
    ('Power', 'Mini blade fuse 15 A for RF-IO', '', 2, 2, ANY, 'One as a spare', ''),
    ('Power', 'Gap pad 6 mm, 40 x 25 mm, 3 W/mK or more', '', 1, 1, ANY, 'Below the transistors of RF-PWR', ''),
    ('Cables', 'Fuse holder for the battery, with fuses', '30 A', 1, 0, ANY, '', ''),
    ('Cables', 'Fuse holder for the battery, with fuses', '40 A', 0, 1, ANY, '', ''),
    ('Cables', 'Car plug on the unit, 7 pins, IP68', 'Weipu SP2912/P7', 1, 1, ASK, 'Cut-out and that both parts fit together', 'https://www.digikey.de/en/products/detail/weipu-connector/SP2910-P7II-1N/26794309'),
    ('Cables', 'Car plug on the cable, 7 sockets', 'Weipu SP2910/S7', 1, 1, ASK, 'With cap', 'https://piekarz.pl/en/sp29-series-industrial-connectors/3'),
    ('Cables', 'Network socket M12, X-coded, for the panel, with cap, 0.4 m to RJ45', '', 1, 1, ANY, '', ''),
    ('Cables', 'Network cable, M12 X-coded to RJ45, 5 m', '', 1, 1, ANY, '', ''),
    ('Cables', 'Cable entry for the computer box, 24 places', 'icotek KEL-DPZ 24|32, 43730', 1, 1, OK, 'Cut-out 112 x 36 mm, IP66', 'https://www.icotek.com/Produkte/PDFs/de_AT/KEL-DPZ.pdf'),
    ('Cables', 'Camera cable, mini FAKRA with 4 plugs to FAKRA, 1 m', '', 2, 2, ASK, 'Plug of the camera', 'https://www.metabee.com/product-detail/metabee-mini-fakra-quad-z-coded-female-to-4-x-fakra-male-cable-hfm-high-speed-b-type-cable_24303'),
    ('Cables', 'Cable gland M12, IP68', '', 5, 5, ANY, 'Three at the power box, two at the nav box', ''),
    ('Cables', 'Automotive wire 4 mm², black and red', 'FLRY-B', 24, 24, ANY, 'Metres. Two for each pole, 5 m to the battery', ''),
    ('Cables', 'Automotive wire 2.5 mm²', 'FLRY-B', 6, 6, ANY, 'Metres', ''),
    ('Cables', 'Cable 4 x 0.35 mm², shielded', '', 5, 5, ANY, 'Metres. Radars and CAN', ''),
    ('Cables', 'Plugs and contacts', 'Molex Mini-Fit Jr., Micro-Fit 3.0, JST GH, XT30', 1, 1, OK, 'One set after the table in wiring.md', 'wiring.md'),
    ('Cables', 'USB cables, coax with SMA, cable ties, shrink tube', '', 1, 1, ANY, 'One set after the table in wiring.md', 'wiring.md'),
    ('Cables', 'Data drive, USB 3.2, 2 TB', '', 1, 1, ANY, '', ''),
    ('Mounting', 'Heat sink profile 300 x 40 mm, 250 mm long', 'Fischer SK 56', 1, 1, OK, 'For F-04. Sold in 200 mm or as a bar of 1 m, so order the bar and saw it', 'https://www.tme.eu/en/details/sk_56_1000_al/heatsinks/fischer-elektronik/sk-56-1000-al/'),
    ('Mounting', 'Aluminium tube 50 x 25 x 3 mm, 860 mm long', 'EN AW-6060', 2, 2, ANY, 'For F-22', ''),
    ('Mounting', 'End cap for the tube 50 x 25 mm', '', 4, 4, ANY, '', ''),
    ('Mounting', 'Clamp foot for the crossbar, with two T-bolts M8', '', 4, 4, ASK, 'For the slot of your crossbars', ''),
    ('Mounting', 'Crossbars for your car, 100 kg', '', 1, 1, ASK, 'One pair, 1.27 m, with a slot on top', ''),
    ('Mounting', 'Knob M8, 32 mm, steel thread', '', 2, 2, ANY, '', ''),
    ('Mounting', 'Rubber 2 mm, 40 x 380 mm, EPDM', '', 2, 2, ANY, 'Between rails and base plate', ''),
    ('Mounting', 'Foam tape, EPDM, 5 x 10 mm', '', 4, 4, ANY, 'Metres. Below the box, below the dome, at the cables', ''),
    ('Mounting', 'Acrylic foam tape 1 mm, 10 mm wide', '', 3, 3, ANY, 'Metres. Windows and radar covers', ''),
    ('Mounting', 'Sealant for plastic, black', '', 1, 1, ANY, 'Cartridge', ''),
    ('Print', 'ASA, white', 'F-01, F-02, F-24, F-25', 2, 2, OK, 'Kilograms. The parts take 1.4, the rest is for a second try', 'print/README.md'),
    ('Print', 'ASA, black', 'all other printed parts', 1, 1, OK, 'Kilograms. The parts take 0.4', 'print/README.md'),
    ('Print', 'Primer, white and grey paint for ASA', '', 1, 1, ANY, 'Set. Grey for radar covers and hatch, without metal pigment', 'print/README.md'),
    ('Print', 'Support material for ASA', '', 1, 1, OK, 'Spool', 'print/README.md'),
]
CSK, PAN, SET, CAP = 'countersunk, ISO 10642', 'round head, ISO 7380', 'headless, ISO 4026', 'ISO 7380'
# screws: type, groups in the model with the number of each
SCREW = [
    ('M6 x 80 countersunk, ISO 10642, 8.8, zinc flake', ('post_screws',), 1, 'Heat sink on the base plate, 8 Nm'),
    ('M5 x 12 countersunk, ISO 10642, A2', ('antenna_screws',), 1, 'Antenna posts'),
    ('M5 x 16 countersunk, ISO 10642, A2', ('lidar_plate_screws',), 1, 'Lidar plate. Only the full version'),
    ('M5 x 25 round head, ISO 7380, A2', ('hook_screws_.',), 2, 'Hooks on the rails'),
    ('Rivet nut M5, aluminium, flat head', ('hook_screws_.',), 2, 'In the rails'),
    ('M4 x 10 countersunk, ISO 10642, A2', ('skin_screws', 'radar_screws', 'drive_screws'), 1, 'Through the base plate from below'),
    ('M4 x 10 round head, ISO 7380, A2', ('dome_screws', 'case_screws', 'fan_screws'), 1, 'Dome, box on the heat sink with a sealing washer, fans'),
    ('M4 sealing washer', ('case_screws',), 1, 'Below the heads inside the box'),
    ('M4 x 8 round head, ISO 7380, A2', ('power_box_screws', 'nav_box_screws'), 1, 'Power box and nav box'),
    ('M4 x 6 round head, ISO 7380, A2', ('bracket_screws', 'fan_plate_screws', 'air_guide_screws', 'connector_screws'), 1, 'Into the threads of the base plate'),
    ('M4 nut, ISO 4032, A2', ('radar_.*_nuts',), 1, 'Radar brackets'),
    ('M3 x 10 round head, ISO 7380, A2', ('car_connector_screws', 'air_guide_top_screws'), 1, 'Car plug, air guide'),
    ('M3 nut, ISO 4032, A2', ('car_connector_screws',), 1, 'Car plug'),
    ('M3 x 8 round head, ISO 7380, A2', ('hatch_screws',), 1, 'Service hatch'),
    ('M3 x 6 round head, ISO 7380, A2', ('cover_screws', 'mesh_screws', 'camera_.*_screws'), 0, 'Cover sheet, intake mesh, cameras on their brackets'),
    ('M2.5 x 8 round head, A2', ('camera_.*_screws',), 3, 'Cameras in their holders. Length after the drawing of the camera'),
    ('Brass insert M4 x 8.1, hole 5.6 mm', ('skin_inserts', 'dome_inserts', 'drive_inserts'), 1, 'Melted into the prints'),
    ('Brass insert M3 x 5.7, hole 4.0 mm', ('hatch_inserts', 'air_guide_inserts'), 1, 'Melted into the prints'),
    ('Brass insert M3 x 4, hole 4.0 mm', ('camera_.*_screws',), 1, 'Melted into the camera holders'),
    ('Stud M8 x 60, A2', ('stud_.',), 1, 'Knobs at the rear'),
    ('Hexagon spacer M3, brass, 4 long and 12 short', ('carrier_posts', 'io_board_posts', 'power_board_posts'), 1, 'Below the boards. Lengths after the drawing of the carrier board'),
]


def pieces(groups, mode, count):
    """Number of pieces in the model. mode: bodies for each piece, 0 and 3: a camera group holds two M3, two M2.5 and two inserts."""
    n = 0
    for name, k in count.items():
        for g in groups:
            if re.fullmatch(g, name):
                n += k // 3 if g.startswith('camera_') else k // max(mode, 1)
    return n


def model():
    """Bodies of every group of small parts in the full model."""
    import checks
    ps = checks.model(True)
    return {p.name: len(p.shape.Solids()) for p in ps}, {p.name for p in ps}


def own():
    import unit as U
    return [(n, name, mat, how, U.QTY.get(name, 1)) for n, (name, mat, how, _) in U.OWN.items()]


NUMBER = {  # pieces, checked against the model
    'M6 x 80': 4, 'M5 x 12': 2, 'M5 x 16': 4, 'M5 x 25': 4, 'Rivet nut M5': 4, 'M4 x 10 countersunk': 20, 'M4 x 10 round': 24, 'M4 sealing': 8, 'M4 x 8 ': 8, 'M4 x 6': 23, 'M4 nut': 8, 'M3 x 10': 6, 'M3 nut': 4,
    'M3 x 8': 4, 'M3 x 6': 22, 'M2.5': 14, 'Brass insert M4': 20, 'Brass insert M3 x 5': 6, 'Brass insert M3 x 4': 14, 'Stud M8': 2, 'Hexagon': 12}
number = lambda t: next(v for k, v in NUMBER.items() if t.startswith(k))


def check():
    count, names = model()
    bad = 0
    for t, groups, mode, _ in SCREW:
        n, w = pieces(groups, mode, count), number(t)
        print('ok  ' if n == w else 'FAIL', t, 'list', w, 'model', n)
        bad += n != w
    sys.exit(bool(bad))


def tables():
    """order-list.csv and the tables of order.md."""
    rows = [(g, w, t, b, f, s, n, k) for g, w, t, b, f, s, n, k in BUY]
    for t, _, _, n in SCREW:
        q = number(t)
        rows.append(('Screws', t, '', 0 if 'Only the full' in n else q, q, ANY, n, ''))
    for n, name, mat, how, q in own():
        full = 0 if name == 'lidar_cap_blind' else q
        base = 0 if name in ('lidar_plate', 'lidar_post') else q
        rows.append(('Our parts', f"{n} {name.replace('_', ' ')}", mat, base, full, how, '', ''))
    with (F / 'order-list.csv').open('w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['group', 'item', 'type', 'base', 'full', 'state', 'note', 'link'])
        w.writerows(rows)
    out = []
    for g in dict.fromkeys(r[0] for r in rows):
        out.append(f"\n## {dict(Print='Material for the prints').get(g, g)}\n")
        own_ = g == 'Our parts'
        out.append('| Part | Material | Base | Full | How |\n|---|---|---:|---:|---|' if own_ else '| Item | Type | Base | Full | State | Note |\n|---|---|---:|---:|---|---|')
        for _, w, t, b, f, s, n, k in (r for r in rows if r[0] == g):
            t = f'[{t}]({k})' if k and t else t.replace('|', '\\|')
            w = f'[{w}]({k})' if k and not t else w
            t = t.replace('24|32', '24\\|32') if '\\|' not in t else t
            out.append(f'| {w} | {t} | {b or ""} | {f or ""} | {s} |' + ('' if own_ else f' {n} |'))
    p = F / 'order.md'
    s = p.read_text()
    a, b = s.index('<!-- tables -->'), s.index('<!-- end tables -->')
    p.write_text(s[:a] + '<!-- tables -->\n' + '\n'.join(out).strip() + '\n' + s[b:])
    print(len(rows), 'lines')


if __name__ == '__main__':
    check() if 'check' in sys.argv else tables()
