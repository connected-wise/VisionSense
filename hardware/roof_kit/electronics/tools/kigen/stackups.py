"""Layer stackups. Thicknesses are nominal fab values; the fab adjusts trace widths to hit impedance."""
CU1, CU05, CU2 = 0.035, 0.0152, 0.070

# cu: copper of each layer, di: (kind, thickness, er) between them, z: False if the board has no line with a target impedance (job file)
STACKS = {
    '4L': dict(desc='4 layer, 1.6 mm, 1 oz outer, 0.5 oz inner, ENIG',
               cu=[0.035, 0.0152, 0.0152, 0.035], di=[('prepreg', 0.2104, 4.4), ('core', 1.065, 4.6), ('prepreg', 0.2104, 4.4)]),
    '4L-2oz': dict(desc='4 layer, 1.6 mm, 2 oz on all layers, ENIG', z=False,
                   cu=[0.070, 0.070, 0.070, 0.070], di=[('prepreg', 0.18, 4.4), ('core', 0.93, 4.6), ('prepreg', 0.18, 4.4)]),
    '6L': dict(desc='6 layer, 1.6 mm, 1 oz outer, 0.5 oz inner, controlled impedance, ENIG',
               cu=[0.035, 0.0152, 0.0152, 0.0152, 0.0152, 0.035],
               di=[('prepreg', 0.0994, 4.1), ('core', 0.55, 4.6), ('prepreg', 0.1088, 4.16), ('core', 0.55, 4.6), ('prepreg', 0.0994, 4.1)]),
    '6L-2oz': dict(desc='6 layer, 1.7 mm, 2 oz outer, 1 oz inner, ENIG',
                   cu=[0.070, 0.035, 0.035, 0.035, 0.035, 0.070],
                   di=[('prepreg', 0.15, 4.2), ('core', 0.45, 4.6), ('prepreg', 0.15, 4.2), ('core', 0.45, 4.6), ('prepreg', 0.15, 4.2)]),
}
NAMES = {4: ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], 6: ['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu'], 2: ['F.Cu', 'B.Cu']}


def board_text(board, plane_layers, mask='Green'):
    s = STACKS[board.stackup]
    names = NAMES[board.layers]
    ids = {'F.Cu': 0, 'B.Cu': 2, 'In1.Cu': 4, 'In2.Cu': 6, 'In3.Cu': 8, 'In4.Cu': 10}
    lay = ''.join(f'\t\t({ids[n]} "{n}" {"power" if n in plane_layers else "signal"})\n' for n in names)
    for i, (n, *u) in enumerate([('B.Adhes', 'B.Adhesive'), ('F.Adhes', 'F.Adhesive'), ('B.Paste',), ('F.Paste',), ('B.SilkS', 'B.Silkscreen'),
                                 ('F.SilkS', 'F.Silkscreen'), ('B.Mask',), ('F.Mask',), ('Dwgs.User', 'User.Drawings'), ('Cmts.User', 'User.Comments'),
                                 ('Eco1.User', 'User.Eco1'), ('Eco2.User', 'User.Eco2'), ('Edge.Cuts',), ('Margin',), ('B.CrtYd', 'B.Courtyard'),
                                 ('F.CrtYd', 'F.Courtyard'), ('B.Fab',), ('F.Fab',)]):
        num = {'B.Adhes': 11, 'F.Adhes': 9, 'B.Paste': 15, 'F.Paste': 13, 'B.SilkS': 7, 'F.SilkS': 5, 'B.Mask': 3, 'F.Mask': 1, 'Dwgs.User': 17,
               'Cmts.User': 19, 'Eco1.User': 21, 'Eco2.User': 23, 'Edge.Cuts': 25, 'Margin': 27, 'B.CrtYd': 29, 'F.CrtYd': 31, 'B.Fab': 33, 'F.Fab': 35}[n]
        lay += f'\t\t({num} "{n}" user' + (f' "{u[0]}"' if u else '') + ')\n'
    st = '\t\t\t(layer "F.SilkS" (type "Top Silk Screen") (color "White"))\n\t\t\t(layer "F.Paste" (type "Top Solder Paste"))\n'
    st += f'\t\t\t(layer "F.Mask" (type "Top Solder Mask") (color "{mask}") (thickness 0.01))\n'
    for i, n in enumerate(names):
        st += f'\t\t\t(layer "{n}" (type "copper") (thickness {s["cu"][i]}))\n'
        if i < len(names) - 1:
            k, t, er = s['di'][i]
            st += f'\t\t\t(layer "dielectric {i + 1}" (type "{k}") (thickness {t}) (material "FR4") (epsilon_r {er}) (loss_tangent 0.02))\n'
    st += f'\t\t\t(layer "B.Mask" (type "Bottom Solder Mask") (color "{mask}") (thickness 0.01))\n\t\t\t(layer "B.Paste" (type "Bottom Solder Paste"))\n'
    st += '\t\t\t(layer "B.SilkS" (type "Bottom Silk Screen") (color "White"))\n\t\t\t(copper_finish "ENIG")\n'
    st += f'\t\t\t(dielectric_constraints {"yes" if s.get("z", True) else "no"})\n'
    th = sum(s['cu']) + sum(d[1] for d in s['di']) + .02
    return (f'(kicad_pcb\n\t(version 20260206)\n\t(generator "pcbnew")\n\t(generator_version "10.0")\n\t(general (thickness {th:.4f}) (legacy_teardrops no))\n\t(paper "A3")\n'
            f'\t(title_block (title "{board.title}") (date "{board.date}") (rev "{board.rev}") (company "{board.company}") (comment 1 "Unprototyped engineering release"))\n'
            f'\t(layers\n{lay}\t)\n\t(setup\n\t\t(stackup\n{st}\t\t)\n\t\t(pad_to_mask_clearance 0)\n\t\t(allow_soldermask_bridges_in_footprints yes)\n\t\t(tenting front back)\n\t)\n\t(embedded_fonts no)\n)\n')
