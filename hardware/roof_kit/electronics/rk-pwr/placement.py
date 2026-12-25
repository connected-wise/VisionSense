"""Finishes the two assembly files after every build with --to out and compares them:

* fab/rk-pwr-placement.csv: written again without the parts that are marked "do not populate". The build lists all parts.
* fab/rk-pwr-bom.csv: must not hold net ties and solder jumpers. They are copper, not parts. The build leaves them out, a line that slips in is dropped.

    python placement.py
"""
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from kigen.build import inner, k10

pos = os.path.join(HERE, 'fab', 'rk-pwr-placement.csv')
k10('kicad-cli', 'pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm', '--side', 'both', '--exclude-dnp', '-o', inner(pos), inner(os.path.join(HERE, 'rk-pwr.kicad_pcb')))

path = os.path.join(HERE, 'fab', 'rk-pwr-bom.csv')
rows = list(csv.DictReader(open(path, encoding='utf-8')))
bom = [r for r in rows if not r['Footprint'].startswith(('NetTie', 'SolderJumper'))]
with open(path, 'w', newline='', encoding='utf-8') as f:
    w = csv.DictWriter(f, rows[0].keys(), lineterminator='\n')
    w.writeheader()
    for i, r in enumerate(bom, 1):
        w.writerow({**r, 'Item': i})

fit = {r for b in bom if b['Fitted'] == 'yes' for r in b['References'].split()}
off = {r for b in bom if b['Fitted'] != 'yes' for r in b['References'].split()}
got = {r['Ref'] for r in csv.DictReader(open(pos))}
print(f'BOM: {len(fit)} fitted, {len(off)} not fitted. Placement file: {len(got)} lines, not in the BOM: {sorted(got - fit - off)}')
print('fitted but not placed:', sorted(fit - got) or 'none', '| placed but not fitted:', sorted(got & off) or 'none')
sys.exit(bool((fit - got) or (got & off)))
