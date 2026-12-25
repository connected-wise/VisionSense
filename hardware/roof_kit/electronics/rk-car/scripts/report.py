#!/usr/bin/env python3
"""Write build-report.json from the ERC and DRC reports.

usage: report.py <erc.json> <drc.json> <build-report.json>

KiCad marks a violation that the project file excludes. The exclusions come from the upstream project. They are counted
separately and listed, so nothing is hidden.
"""
import collections
import json
import os
import sys

import config as c

FOLDER = os.path.join(c.BOARD_DIR, '')


def count(vs):
    n = collections.Counter(f"{v['severity']}:{v['type']}" for v in vs if not v.get('excluded'))
    return dict(sorted(n.items()))


def excluded(vs):
    n = collections.Counter(f"{v['type']}: " + ' / '.join(sorted(i['description'] for i in v['items'])) if v['severity'] == 'error'
                            else f"{v['type']} (warning)" for v in vs if v.get('excluded'))
    return dict(sorted(n.items()))


def main(erc, drc, out):
    e = [v for s in json.load(open(erc))['sheets'] for v in s['violations']]
    d = json.load(open(drc))
    dv = d['violations'] + d['schematic_parity']
    rep = dict(board=c.NAME, title=c.TITLE, rev=c.REV, layers=10, size_mm=[180.1, 100.1],
               stackup='10 layers, 1.69 mm, ENIG, controlled impedance. In6 has 18 um copper like In5, upstream 35 um (ECO-18). Via holes 0.20 mm, filled and capped, upstream 0.10 mm (ECO-12)',
               upstream='Antmicro jetson-agx-thor-baseboard 1.1.3, Apache-2.0',
               pcb_bytes=os.path.getsize(os.path.join(c.BOARD_DIR, c.NAME + '.kicad_pcb')),
               erc=count(e), erc_excluded_by_upstream=excluded(e), unrouted=len(d['unconnected_items']),
               schematic_parity=len(d['schematic_parity']), drc=count(dv), drc_excluded_by_upstream=excluded(dv),
               notes=['lib_symbol_issues, footprint_link_issues and lib_footprint_issues: the Antmicro library tables are not copied into this '
                      'project, symbols and footprints are embedded in the files'])
    rep['ok'] = not rep['unrouted'] and not rep['schematic_parity'] and not any(k.startswith('error') for k in list(rep['erc']) + list(rep['drc']))
    json.dump(rep, open(out, 'w'), indent=1)
    print(json.dumps(rep, indent=1))
    if not rep['ok']:
        raise SystemExit('NOT CLEAN')


if __name__ == '__main__':
    main(*sys.argv[1:4])
