"""Project file and library tables of RK-CAM4, from the upstream project file. Runs on the host.

usage: project.py <upstream .kicad_pro after upgrade> <output folder>

Design rules, net classes and net class patterns stay as Antmicro set them. What changes:
the bus alias CSI (KiCad 10 keeps it in the project file, the upgrade drops it), the library
nickname rk-cam4, and the severities listed in DRC and ERC below.
"""
import json
import sys

from ecn import NAME

CSI = ['CLK_N', 'CLK_P'] + [f'D{i}_{s}' for i in range(4) for s in 'NP']
# schematic parity is an error here, upstream has it as a warning
DRC = {'net_conflict': 'error', 'missing_footprint': 'error', 'extra_footprint': 'error', 'duplicate_footprints': 'error'}
ERC = {}

src, dst = sys.argv[1:3]
p = json.load(open(src, encoding='utf-8'))
p['meta']['filename'] = f'{NAME}.kicad_pro'
p['schematic']['bus_aliases'] = {'CSI': CSI}
ds = p['board']['design_settings']
ds['rule_severities'].update(DRC)
# upstream accepts five overlaps of its own LED legend; the sixth entry was about the two logos
ds['drc_exclusions'] = [x for x in ds['drc_exclusions'] if x[0].startswith('silk_overlap')]
p['erc']['rule_severities'].update(ERC)
if p['sheets']:
    p['sheets'][0][1] = 'Root'
with open(f'{dst}/{NAME}.kicad_pro', 'w', encoding='utf-8') as f:
    json.dump(p, f, indent=2)
    f.write('\n')
with open(f'{dst}/sym-lib-table', 'w', encoding='utf-8') as f:
    f.write(f'(sym_lib_table\n  (version 7)\n  (lib (name "{NAME}")(type "KiCad")(uri "${{KIPRJMOD}}/{NAME}.kicad_sym")(options "")(descr "Parts of this board"))\n)\n')
with open(f'{dst}/fp-lib-table', 'w', encoding='utf-8') as f:
    f.write(f'(fp_lib_table\n  (version 7)\n  (lib (name "{NAME}")(type "KiCad")(uri "${{KIPRJMOD}}/{NAME}.pretty")(options "")(descr "Footprints of this board"))\n)\n')
