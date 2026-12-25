"""KiCad netlist (kicadsexpr) to the small JSON file that edit_pcb.py reads. Runs on the host."""
import json
import os
import sys

from ecn import BOARD

sys.path.insert(0, os.path.join(os.path.dirname(BOARD), 'tools'))
from kigen.sexp import kid, kids, loads                              # noqa: E402

t = loads(open(sys.argv[1], encoding='utf-8').read())
parts = {}
for c in kids(kid(t, 'components'), 'comp'):
    val = lambda n, k, d='': str(k[n]) if k and len(k) > n else d
    props = {str(kid(p, 'name')[1]): str((kid(p, 'value') or ['', ''])[1]) if len(kid(p, 'value') or []) > 1 else '' for p in kids(c, 'property')}
    fields = {str(kid(f, 'name')[1]): val(2, f) for f in kids(kid(c, 'fields') or [], 'field')}
    fields.setdefault('Datasheet', val(1, kid(c, 'datasheet')))
    fields.setdefault('Description', val(1, kid(c, 'description')))
    sp = kid(c, 'sheetpath')
    parts[str(kid(c, 'ref')[1])] = dict(
        value=val(1, kid(c, 'value')), footprint=val(1, kid(c, 'footprint')), fields=fields,
        path=str(kid(sp, 'tstamps')[1]) + str(kid(c, 'tstamps')[1]), sheet=props.get('Sheetname', ''), file=props.get('Sheetfile', ''),
        dnp='dnp' in props, no_bom='exclude_from_bom' in props)
nets = {}
for n in kids(kid(t, 'nets'), 'net'):
    for x in kids(n, 'node'):
        nets[f"{kid(x, 'ref')[1]}.{kid(x, 'pin')[1]}"] = str(kid(n, 'name')[1])
json.dump(dict(parts=parts, nets=nets), open(sys.argv[2], 'w'), indent=0)
print(f'netlist: {len(parts)} parts, {len(set(nets.values()))} nets')
