"""Writes fab/rk-net-placement.csv again without the parts that are marked "do not populate". Run it after every build with --to out,
because the build lists all parts.

    python placement.py
"""
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from kigen.build import inner, k10

pos = os.path.join(HERE, 'fab', 'rk-net-placement.csv')
k10('kicad-cli', 'pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm', '--side', 'both', '--exclude-dnp', '-o', inner(pos), inner(os.path.join(HERE, 'rk-net.kicad_pcb')))

bom = list(csv.DictReader(open(os.path.join(HERE, 'fab', 'rk-net-bom.csv'))))
fit = {r for b in bom if b['Fitted'] == 'yes' for r in b['References'].split()}
off = {r for b in bom if b['Fitted'] != 'yes' for r in b['References'].split()}
got = {r['Ref'] for r in csv.DictReader(open(pos))}
print(f'BOM: {len(fit)} fitted, {len(off)} not fitted. Placement file: {len(got)} lines, not in the BOM: {sorted(got - fit - off)}')
print('fitted but not placed:', sorted(fit - got) or 'none', '| placed but not fitted:', sorted(got & off) or 'none')
sys.exit(bool((fit - got) or (got & off)))
