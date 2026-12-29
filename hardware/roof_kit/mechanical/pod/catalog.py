"""Part list: every made part with its number, material, process and finish, every bought part with maker and order code. Writes parts.csv.

basis of an order code: DS maker data that this project has on file, EX excerpt of a search result, ASM assumed type, OPEN not chosen yet.
"""
import csv
import re

from hardware import A2, A4, all_screws, kit_screws

AL, ALS = 'EN AW-6061-T6', 'EN AW-5052 H32 sheet'
ANO = 'hard anodised type III, 25 um, seal and earth faces masked'
ANN = 'anodised 10 to 15 um, black'
MADE = [  # number, name, pattern of the part names in the model, material, process, finish
    ('101', 'Housing', r'pod_body', AL, 'milled from a block 422 x 402 x 142 mm, 10 setups', ANO + ', light grey powder coat outside'),
    ('102', 'Lid with fins', r'pod_lid|pod_fins', 'EN AW-6063-T6', 'milled from a plate 400 x 330 x 75 mm, 2 setups', ANN + ', bare below the seal and at the screws'),
    ('103', 'Cover sheet with side sheets', r'pod_lid_cover|pod_lid_side_.*', ALS + ' 1 mm', 'laser cut and bent, side sheets riveted', ANN),
    ('104', 'Lidar post', r'lidar_post_\d', AL, 'turned, threads', ANN),
    ('105', 'Lidar plate with collar', r'lidar_plate', AL, 'turned and milled', 'hard anodised, white powder coat on the visible faces'),
    ('106', 'Antenna plate', r'gnss_plate_.*', ALS + ' 2 mm', 'laser cut', ANN),
    ('107', 'RK-NAV cup', r'rk_nav_housing', AL, 'milled', ANN),
    ('108', 'RK-NAV cover', r'rk_nav_cover', AL, 'milled', 'chromate, conductive'),
    ('109', 'Dome post', r'pod_dome_post_\d', AL, 'turned', ANN),
    ('110', 'Dome', r'pod_dome', 'ASA sheet 4 mm, 3 mm after forming, UV stable', 'vacuum formed over a male tool, trimmed on a 5 axis router', 'white, fine texture'),
    ('111', 'Intake mesh with frame', r'pod_seam_mesh', 'stainless 1.4404, mesh 1.6 mm wire spacing in the drawing, frame 1 mm', 'laser cut, bent, spot welded', 'black electrophoretic coat'),
    ('112', 'Spacer below the cover sheet', r'pod_lid_spacer_\d', AL, 'turned', ANN),
    ('113', 'Spacer below the antenna plate', r'gnss_post_\d', AL, 'turned', ANN),
    ('114', 'Cap for a dome screw', r'pod_dome_cap_\d', 'ASA', 'printed or moulded, three shapes, left and right mirrored, the tops follow the dome', 'white'),
    ('115', 'Seam strip', r'pod_seam', 'EPDM foam 0.8 mm, self adhesive', 'cut', 'black'),
    ('116', 'Camera holder 4 degrees', r'camera_c[04]_holder', AL, 'milled', ANN),
    ('117', 'Camera holder 0 degrees', r'camera_c[15]_holder', AL, 'milled', ANN),
    ('118', 'Camera holder 12 degrees', r'camera_c[23]_holder', AL, 'milled', ANN),
    ('119', 'Camera window', r'window(_print)?_c\d', 'chemically hardened glass 33.8 x 33.8 x 2 mm', 'cut and ground, black print on the inner face, three patterns: C0 C1, C2 C3, C4 C5', 'antireflective on both sides, 420 to 680 nm'),
    ('121', 'Cap of a front camera well with dome post', r'pod_lid_cap_c[01]', AL, 'milled', ANN),
    ('122', 'Cap of a rear camera well with dome post', r'pod_lid_cap_c[45]', AL, 'milled', ANN),
    ('123', 'Cap of a side camera well', r'pod_lid_cap_c[23]', AL, 'milled', ANN),
    ('124', 'Light baffle on the lens', r'camera_c\d_baffle', 'black polyurethane foam, open cells', 'cut', 'none'),
    ('126', 'Carrier of the front radar', r'radar_carrier_r0', ALS + ' 2 mm', 'laser cut, bent, two press nuts M4', ANN),
    ('127', 'Carrier of a corner radar', r'radar_carrier_r[1-4]', ALS + ' 2 mm', 'laser cut, bent, two press nuts M4', ANN),
    ('128', 'Fan shroud', r'fan_shroud', 'PA12', 'printed (MJF or SLS)', 'black'),
    ('129', 'Rear grille', r'rear_grille', 'PA12', 'printed (MJF or SLS), smoothed', 'dark grey, UV lacquer'),
    ('131', 'Camera shelf A', r'cam_shelf_a', ALS + ' 2 mm', 'laser cut, four press-in spacers M3 x 4', 'chromate, conductive'),
    ('132', 'Camera shelf B', r'cam_shelf_b', ALS + ' 2 mm', 'laser cut, four press-in spacers M3 x 4', 'chromate, conductive'),
    ('133', 'Spacer between RK-NET and RK-CAR', r'rk_net_spacer', 'brass', 'turned, M2.5 x 10 with stud M2.5 x 7', 'nickel'),
    ('134', 'Plug in the cover sheet', r'pod_lid_plugs', 'EPDM', 'moulded, stock size 9 mm hole', 'black'),
    ('135', 'Word mark, left', r'wordmark_left', 'print', 'pad print or laser', 'dark grey'),
    ('136', 'Word mark, right', r'wordmark_right', 'print', 'pad print or laser', 'dark grey'),
    ('137', 'Type plate', r'type_plate', 'aluminium foil 0.3 mm', 'laser marked, glued into the recess', 'black'),
    ('138', 'Laminate of the lever shoe', r'pod_shoe_pad_\d', 'glass fibre laminate G10 2 mm', 'cut', 'none'),
    ('139', 'Steel cap of the lever shoe', r'pod_shoe_\d', 'steel 1.2379, hardened, yield 1000 MPa or more', 'milled, ground', 'zinc flake'),
    ('140', 'Lid seal', r'pod_lid_seal', 'silicone cord 3 mm, 50 Shore A, 1.25 m', 'cut and joined', 'none'),
    ('141', 'Seal of a well cap', r'pod_lid_cap_seal_c\d', 'silicone cord 1.8 mm', 'cut and joined', 'none'),
    ('142', 'Glue bead of a window', r'window_glue_c\d', 'primerless polyurethane or silicone adhesive, black, 0.3 mm', 'dispensed', 'none'),
    ('143', 'Gap pads P1 to P14', r'pad_.*', 'silicone gap pad, modulus 0.06 MPa or less, thickness in README.md', 'cut', 'none'),
    ('144', 'Seal of the connector', r'connector_gasket', 'conductive elastomer 0.64 mm', 'bought', 'none'),
    ('145', 'Rubber pad below a radar', r'radar_pad_r\d', 'EPDM sponge 4 mm, pressed to 3 mm', 'cut, glued to the floor of the pocket', 'none'),
    ('146', 'Foam in the trough below the fan shroud, set of 2', r'fan_foam', 'EPDM sponge, closed cells', 'cut', 'none'),
    ('147', 'Tape below an antenna, set of 4', r'gnss_tape_.*', 'acrylic foam tape 1.0 mm, black', 'cut', 'none'),
    ('148', 'Clamp spring of a camera', r'camera_c\d_spring', 'stainless 1.4310, 0.4 mm', 'laser cut, bent', 'none'),
    ('201', 'Rail', r'rail_\d', AL + ', tube 40 x 40 x 3 mm', 'sawn, drilled', 'anodised 15 um, black'),
    ('202', 'Clamp over the rail', r'foot_\d', AL, 'milled, or sawn from an extruded section, drilled', 'anodised 15 um, black'),
    ('203L', 'Front hook, left', r'hook_0', AL, 'milled', ANN),
    ('203R', 'Front hook, right', r'hook_1', AL, 'milled', ANN),
    ('204', 'Liner of a hook, set of 4 pieces', r'hook_liner_\d', 'POM 1 mm, black', 'cut, glued', 'none'),
    ('205L', 'Rear stop, left', r'rear_stop_0', AL, 'milled', ANN),
    ('205R', 'Rear stop, right', r'rear_stop_1', AL, 'milled', ANN),
    ('206', 'Liner of a rear stop', r'stop_liner_\d', 'POM 1 mm, black', 'cut, glued', 'none'),
    ('207L', 'Lever base, left', r'clamp_0', 'steel S355 6 mm', 'laser cut, milled', 'zinc flake, black'),
    ('207R', 'Lever base, right', r'clamp_1', 'steel S355 6 mm', 'laser cut, milled', 'zinc flake, black'),
    ('208', 'Lever pin 10 mm', r'lever_pin_\d', 'steel 42CrMo4, class 10.9', 'turned', 'zinc flake'),
    ('209', 'Cam', r'cam_\d', 'steel 42CrMo4, nose hardened to 50 HRC', 'milled', 'zinc flake'),
    ('210L', 'Lever, left', r'lever_0', AL, 'milled', 'orange powder coat'),
    ('210R', 'Lever, right', r'lever_1', AL, 'milled', 'orange powder coat'),
    ('211L', 'Lever catch, left', r'lever_catch_0', 'stainless 1.4310 3 mm', 'laser cut, bent', 'red coat on the grip'),
    ('211R', 'Lever catch, right', r'lever_catch_1', 'stainless 1.4310 3 mm', 'laser cut, bent', 'red coat on the grip'),
    ('212', 'Stop pin 6 mm', r'stop_pin_\d', 'steel, hardened', 'dowel pin 6 x 35', 'zinc flake'),
    ('214', 'Rear tie', r'rear_tie', AL, 'milled from bar 35 x 15 mm', ANN),
    ('215', 'End plate of the tie', r'tie_plate_\d', AL, 'laser cut, countersunk', ANN),
    ('216', 'Insulation below the end plate', r'tie_plate_pad_\d', 'glass fibre laminate G10 1 mm, PA bushes', 'cut', 'none'),
    ('217', 'Rear catch hook', r'rear_catch', 'stainless 1.4542 H900', 'milled', 'passivated'),
    ('218', 'Release tab', r'rear_catch_tab', 'stainless 1.4301 3 mm', 'laser cut, bent, two M3 screws', 'orange powder coat'),
    ('219', 'Rubber pad', r'pads_\d', 'EPDM 2 mm, 70 Shore A, insulating', 'cut, glued', 'none'),
    ('220', 'Rail end cap', r'rail_caps_\d', 'PA6, black', 'stock part 40 x 40 x 3 mm', 'none'),
    ('221', 'Sleeve in the rail', r'rail_sleeves_\d', 'stainless 1.4301', 'tube 10 x 1.8 mm, sawn to 37 mm', 'none'),
    ('222', 'Cable clamp', r'cable_clamps', 'stainless 1.4301 1.5 mm with rubber lined clip 21 mm', 'bent', 'black'),
    ('225', 'Shim of a rear stop, 0.5 mm nominal', r'stop_shim_\d', 'stainless 1.4310', 'cut', 'none'),
    ('223', 'Spring and pin of the rear catch', r'rear_catch_spring', 'spring steel 1.2 mm, pin 6 mm', 'wound', 'zinc flake'),
    ('224', 'Setting gauge for the rails', r'gauge', ALS + ' 5 mm', 'laser cut', 'orange, anodised'),
    ('226', 'Carrying grip, plate', r'grip_\d', AL + ' 5 mm', 'laser cut, countersunk', ANN),
    ('227', 'Rubber below a grip, set of 2', r'grip_pad_\d', 'EPDM 1 mm', 'cut, glued', 'none'),
]
BOUGHT = [  # number, name, pattern, maker, order code, basis
    ('301', 'Lidar OS1', r'lidar_base|lidar_window|lidar_cap', 'Ouster', 'OS1-128, REV8 or REV7', 'DS'),
    ('302', 'Front radar', r'radar_r0(_housing)?', 'smartmicro', 'DRVEGRD 171', 'DS'),
    ('303', 'Corner radar', r'radar_r[1-4](_housing)?', 'smartmicro', 'DRVEGRD 169', 'DS'),
    ('304', 'Plug of a radar, angled type needed', r'radar_r\d_plug', '', '', 'OPEN'),
    ('305', 'Camera with lens', r'camera_c\d(_lens)?', 'module with Sony ISX031', 'maker open, housing 25 x 25 x 18.6 mm', 'OPEN'),
    ('306', 'Angled coax jack at the camera, FAKRA code Z', r'camera_c\d_plug', '', '', 'OPEN'),
    ('307', 'Antenna for satellite navigation', r'gnss_a\d', 'u-blox', 'ANN-MB2-00', 'DS'),
    ('308', 'Main fan 80 x 80 x 25 mm', r'fan_(left|right)(_rotor)?', 'Sanyo Denki', '9WPA0824P4G001', 'EX'),
    ('309', 'Inside fan 60 x 60 x 25 mm', r'fan_inside', 'Sanyo Denki', '9GT0612P4G001', 'EX'),
    ('310', 'Connector for the car', r'connector', 'Amphenol', 'TVP00QDT-25-17PA-LC', 'EX'),
    ('311', 'Plug of the car cable', r'cable_plug', 'Amphenol', 'TV06QDT-25-17SA', 'EX'),
    ('312', 'Car cable', r'cable', 'made to drawing', 'mechanical/cable', 'OPEN'),
    ('313', 'Cable gland M12 x 1.5 for 3 to 6.5 mm', r'pod_gland_r\d|rk_nav_gland_\d', '', '', 'OPEN'),
    ('314', 'Cable gland M16 x 1.5', r'pod_lid_gland_\d', '', '', 'OPEN'),
    ('315', 'Cable gland M16 x 1.5 with insert for two cables', r'pod_gland_fans', '', '', 'OPEN'),
    ('316', 'Pressure equalising membrane M12 x 1.5', r'pod_vent', 'Gore', 'PMF100585', 'EX'),
    ('317', 'Plug pair of a fan, sealed, M8, 4 ways', r'fan_plug_\d', '', '', 'OPEN'),
    ('318', 'Threaded insert M4 x 6 for plastic', r'fan_inserts', '', '', 'OPEN'),
    ('319', 'T-bolt M8 x 30 with 60 mm nut, washer, lock nut', r't_bolt_\d', '', '', 'OPEN'),
    ('320', 'Rivet nuts M6 and M5, stainless', r'rivet_nuts_\d', '', '', 'OPEN'),
    ('321', 'Sling 25 mm polyester, 20 kN, with snap hook and slide buckle', r'sling|sling_hook', '', '', 'OPEN'),
    ('322', 'Coax of a camera, 3.2 mm, both ends FAKRA', r'coax_c\d', 'made to length', 'mechanical/cable', 'OPEN'),
    ('323', 'Flat cable 50 ways, 0.5 mm, 50 mm, contacts on opposite sides', r'ffc_[ab]', 'Wuerth Elektronik', '687750050002', 'EX'),
    ('324', 'Lidar cable', r'lidar_cable', '', '', 'OPEN'),
    ('325', 'Cable of RK-NAV', r'rk_nav_cable', 'made to length', 'mechanical/cable', 'OPEN'),
    ('326', 'Antenna cable, part of the antenna', r'gnss_cable_a\d', '', '', 'OPEN'),
    ('327', 'Angled SMA plug, 13 mm high', r'nav_sma_plugs', '', '', 'OPEN'),
    ('328', 'Base for cable ties', r'tie_bases', '', '', 'OPEN'),
    ('329', 'Earth stud M5 x 20 with two nuts', r'ground_stud', '', '', 'OPEN'),
    ('330', 'Spacer M2.5, 8 mm, comes with the carrier', r'rk_car_spacers', '', '', 'DS'),
    ('333', 'Stud M2.5 x 12 in the spacer below the SFP cage', r'rk_car_pin', 'any', 'ISO 4026 M2.5 x 12', 'DS'),
    ('334', 'Hexagon spacer M3 x 20 with stud 6 mm, stainless, for the covered corner of RK-PWR', r'rk_pwr_post', '', '', 'OPEN'),
    ('335', 'Cable of a radar, sheath sealed and cut behind the gland, four single wires to the plug', r'radar_cable_r\d', 'made to length', 'mechanical/cable', 'OPEN'),
    ('336', 'Stud M2.5 x 10 in the covered floor boss of RK-NET', r'rk_net_pin', 'any', 'ISO 4026 M2.5 x 10', 'DS'),
    ('337', 'Plug screw M8 x 10 with seal in the threads of the grips, 5 Nm', r'lift_plugs', '', 'ISO 4026 M8 x 10', 'ASM'),
    ('338', 'Bow handle, 120 mm between the screws', r'grip_handle_\d', '', '', 'OPEN'),
    ('331', 'Heat gel, 7.5 W/mK or more', r'gel_module', '', '', 'OPEN'),
    ('332', 'Dowel pin 3 x 8 mm for a camera holder', r'camera_pins', '', 'ISO 8734', 'ASM'),
    ('401', 'RK-CAR with module', r'rk_car(_parts.*)?|jetson.*', '', 'electronics/rk-car', 'DS'),
    ('402', 'RK-NET', r'rk_net(_parts.*)?', '', 'electronics/rk-net', 'DS'),
    ('403', 'RK-PWR', r'rk_pwr(_parts.*)?', '', 'electronics/rk-pwr', 'DS'),
    ('404', 'RK-CAM4', r'rk_cam4_[ab](_parts.*)?', '', 'electronics/rk-cam4', 'DS'),
    ('405', 'RK-NAV', r'rk_nav(_parts.*)?', '', 'electronics/rk-nav', 'DS'),
]
SETS = {'301': 3, '302': 2, '303': 2, '305': 2, '308': 2, '102': 2, '103': 3, '321': 2, '119': 2}      # model parts that make one piece of the list
COUNT = {'114': 1, '134': None, '328': 10, '330': 5, '332': 6, '318': 8, '337': 4, '320': None, '221': 12, '220': 2, '222': 2}


EXTRA = [  # number, name, quantity, material, process, finish, kg each: small parts of the assembly that the model does not show
    ('149', 'Shim below the lever shoe, set of 0.05, 0.1, 0.1 and 0.2 mm', 2, 'stainless 1.4310', 'cut', 'none', .002),
    ('150', 'Shim plate 98 x 84 x 0.5 mm over the module, used when the gel gap is above 1.5 mm', 1, ALS, 'cut', 'none', .011),
    ('228', 'Shims for a rear stop, set of 0.1, 0.2 and 0.5 mm', 2, 'stainless 1.4310', 'cut', 'none', .008)]


def find(name):
    for r in MADE + BOUGHT:
        if re.fullmatch(r[2], name):
            return 'RK1-' + r[0]
    return ''


def rows(ps):
    """One row per part number: number, name, quantity, material, process, finish, mass of one, maker, order code, basis."""
    out, seen = [], set()
    screws = all_screws() + [s for s in kit_screws() if any(p.name == s.name for p in ps)]
    skip = {'crossbar_0', 'crossbar_1'} | {s.name for s in screws}
    for made, table in ((True, MADE), (False, BOUGHT)):
        for r in table:
            q = [p for p in ps if re.fullmatch(r[2], p.name) and p.name not in skip]
            seen |= {p.name for p in q}
            if not q:
                continue
            kg = sum(p.kg() for p in q)
            if r[0] in ('401', '402', '403', '404', '405'):
                n = 2 if r[0] == '404' else 1
            elif r[0] in ('114', '134', '221', '220', '222', '328', '330', '332', '318', '337'):
                n = sum(len(p.shape.Solids()) for p in q)
            elif r[0] == '204' or r[0] == '320':
                n = 2
            elif r[0] == '143':
                n = 1
            else:
                n = max(1, round(len(q) / SETS.get(r[0], 1)))
            base = [f'RK1-{r[0]}', r[1], n]
            out.append(base + ([r[3], r[4], r[5]] if made else ['', 'bought', '']) + [f'{kg / n:.4f}'] + (['', '', ''] if made else [r[3], r[4], r[5]]))
    out += [[f'RK1-{n}', name, q, m, how, fin, f'{kg:.4f}', '', '', ''] for n, name, q, m, how, fin, kg in EXTRA]
    miss = [p.name for p in ps if p.name not in seen and p.name not in skip]
    if miss:
        raise ValueError(f'parts without a number: {miss}')
    from hardware import solid
    for i, s in enumerate(screws):
        kg = next(p.kg() for p in ps if p.name == s.name) / len(s.at)
        note = f'{s.use}; {s.torque:g} Nm, {s.lock}' + (f'; washer {s.washer:g} mm' if s.washer else '') + ('; with washer and lock nut' if s.into == 'nut' else '')
        out.append([f'RK1-{501 + i}', f'Screw: {note}', len(s.at), s.mat, 'bought', '', f'{kg:.4f}', 'any', s.order, 'DS'])
    return out


def write(ps, path):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['part_number', 'name', 'quantity', 'material', 'process', 'finish', 'mass_each_kg', 'maker', 'order_code', 'basis'])
        w.writerows(rows(ps))
