#!/usr/bin/env python3
"""BOM with the RK1 assembly variant.

usage: bom.py <rk-car.net> <upstream.net> <bom.csv>

"Fitted RK1" is the variant to build. "Fitted upstream" shows what the Antmicro 1.1.3 project fits.
"""
import collections
import csv
import os
import re
import sys

import config as c

sys.path.insert(0, os.path.join(c.BOARD_DIR, '..', 'tools'))
from kigen.sexp import kid, kids, loads

CHANGED = {'J1': 'ECO-01 order code', 'C405': 'ECO-02 added', 'C406': 'ECO-02 added', 'C407': 'ECO-02 added', 'R41': 'ECO-03 value',
           'R251': 'ECO-04 value', 'R288': 'ECO-09 value', 'R308': 'ECO-09 value, now fitted', 'C251': 'ECO-09 value', 'C226': 'ECO-09 value', **c.REASON, **c.FIT_REASON}


def parts(path):
    out = {}
    for x in kids(kid(loads(open(path, encoding='utf-8').read()), 'components'), 'comp'):
        f = {str(kid(y, 'name')[1]): (str(y[2]) if len(y) > 2 else '') for y in kids(kid(x, 'fields'), 'field')}
        flags = {str(kid(y, 'name')[1]) for y in kids(x, 'property')}
        out[str(kid(x, 'ref')[1])] = dict(value=str(kid(x, 'value')[1]), fp=str(kid(x, 'footprint')[1]) if kid(x, 'footprint') else '',
                                          mpn=f.get('MPN', ''), mfr=f.get('Manufacturer', ''), desc=f.get('Description', '') or f.get('description', ''),
                                          dnp='dnp' in flags, nobom='exclude_from_bom' in flags)
    return out


def key(r):
    m = re.match(r'([A-Z#]+)(\d+)', r)
    return (m.group(1), int(m.group(2))) if m else (r, 0)


def main(net, upnet, path):
    new, old = parts(net), parts(upnet)
    rows = collections.defaultdict(list)
    for r, p in new.items():
        if not p['mpn'] and r.startswith(('TP', 'H', 'FID', 'LOGO')) or r in c.CABLE_PADS:
            continue
        why = '. '.join(x for x in (CHANGED.get(r), (c.new_part(r, old[r]['mpn']) or [''] * 5)[4] if r in old else '') if x)
        was = 'part not in upstream' if r not in old else 'no' if old[r]['dnp'] else 'yes'
        rows[(p['value'], p['fp'], p['mpn'], p['mfr'], p['desc'], 'no' if p['dnp'] else 'yes', was, why)].append(r)
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['Item', 'Qty', 'References', 'Value', 'MPN', 'Manufacturer', 'Footprint', 'Description', 'Fitted RK1', 'Fitted upstream', 'RK-CAR change'])
        for i, (k, refs) in enumerate(sorted(rows.items(), key=lambda kv: key(min(kv[1], key=key))), 1):
            v, fp, mpn, mfr, desc, fit, was, why = k
            w.writerow([i, len(refs), ' '.join(sorted(refs, key=key)), v, mpn, mfr, fp, desc, fit, was, why])
    fit = [r for k, v in rows.items() if k[5] == 'yes' for r in v]
    nompn = sorted((r for k, v in rows.items() if k[5] == 'yes' and not k[2] for r in v), key=key)
    print(f'BOM: {len(rows)} lines, {len(fit)} parts fitted in RK1, {sum(map(len, rows.values())) - len(fit)} not fitted, fitted without MPN: {nompn}')
    lost = sorted(set(old) - set(new)), sorted(set(new) - set(old))
    print('parts removed and added against upstream:', *lost)
    assert all(new[r]['nobom'] for r in c.CABLE_PADS)
    placed = {r['Ref'] for r in csv.DictReader(open(os.path.join(os.path.dirname(path), 'rk-car-placement.csv'), encoding='utf-8'))}
    print(f'placement file: {len(placed)} lines, the same parts as the fitted parts of the BOM: {placed == set(fit)}')
    if placed != set(fit):
        raise SystemExit(sorted(placed ^ set(fit)))


if __name__ == '__main__':
    main(*sys.argv[1:4])
