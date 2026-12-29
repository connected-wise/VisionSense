"""Checks the order codes of all resistors and capacitors at their place on this board. Exit code 1 if something does not fit.

    python check_parts.py

1. Every fitted line of fab/rk-pwr-bom.csv has an order code and a maker, and the BOM holds the same parts as rk_pwr.py.
2. Size, voltage and dielectric of the code (electronics/tools/kigen/passives.csv) fit the footprint and the value text.
3. The voltage at the place stays below the rating: for capacitors with a factor of 1.5 in steady state, for all parts also in a load dump.
4. Resistors: steady loss at most 90 % of the rating that is left at 94 C, the hottest place of the board in the closed pod at 75 C air
   (mechanical/pod/board_temperatures.py). Short losses (load dump, jump start) at most 2.5 times the rating.

The voltages are from calc.py and DESIGN.md. The ratings are the ones of the table. Nothing here was measured.
"""
import csv
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
from kigen import build, passives  # noqa: E402

HOT = 94.0
# net -> steady and highest short voltage against ground. The first pattern that fits counts. All other nets belong to 3.3 V and 5 V circuits.
NETS = [(r'GND|AGND_[AB]|CSGF_[AB]|TVS_MID', 0, 0), (r'VBAT_RAW|IGN_J|PWR_EN_J|BYP_D', 16, 101), (r'IGN_M|V_BAT_M', 8, 51), (r'FE_VCC', 16, 67), (r'HGATE.*|HG_Q\d', 30, 50),
        (r'VPROT.*|VIN_PWR|VINF_[AB]|VISNS_[AB]|LED_VPROT|EN_N|VSBY_IN|VSRC|VSNS_.*', 16, 37.7), (r'BYP_[GS]', 16, 27), (r'BT1_[AB]|SW1_[AB]|HG1_[AB]|HD1_[AB]', 24, 46), (r'BT_5V|SW_5V', 21, 43),
        (r'\+23V5|VO_[AB]|VCAR.*|\+V_(LIDAR|RADAR|FAN)\d|IS[PN]_[AB]|V23_K|LED_23V5', 23.5, 25.3), (r'BT2_[AB]|SW2_[AB]|HG2_[AB]|HD2_[AB]|CAR_G|CAR_GD|BT_12|SW_12', 32, 38),
        (r'\+12V|\+V_CAM\d|LED_12V', 12, 12.6), (r'CS_[AB]', .15, .15), (r'VCC_[AB]', 7.5, 7.5)]
REST = 5.5, 5.5
# parts between two nets that move together: only the difference counts
PAIR = {**dict.fromkeys('C26 C27 C54 C55 C81 C93'.split(), 7.5), 'C36': .06, 'C63': .06, 'C69': 3.3, 'C86': 3.4}
# resistors in a gate or sense line, in series with a pin that takes no steady current
LINE = set('R1 R2 R10 R13 R14 R15 R16 R17 R18 R24 R25 R26 R27 R29 R30 R31 R32 R33 R34 R40 R41 R42 R43 R75'.split())
# the voltage at the resistor itself where a diode, a LED or a second resistor takes a part of it: steady, short
REAL = {'R3': (.5, 34), 'R153': (14, 24), 'R154': (21.5, 23.3), 'R155': (10, 10.6), 'R4': (12.5, 79), 'R8': (15, 36.5), 'R160': (11, 96), 'R163': (8, 51), 'R164': (8, 51)}
# parts whose code stands in rk_pwr.py and not in the table: rating, load at the place (calc.py, sections 3.1 and 3.2, DESIGN.md section 3.2)
OWN = {'EEHZC1J560P': ((63, 'V'), 37.7, (1.4, 'A rms'), .95), 'EEHZU1V471UP': ((35, 'V'), 25.3, (5.0, 'A rms'), 3.9), 'WSLP2512L7500FEA': ((3, 'W'), 33.6 ** 2 * .75e-3, None, 0),
       'WSLP25124L000FEA': ((3, 'W'), 16.3 ** 2 * 4e-3, None, 0), 'WSLP25126L000FEA': ((3, 'W'), 8.33 ** 2 * 6e-3, None, 0), 'WSLP25122L000FEA': ((3, 'W'), 11.0 ** 2 * 2e-3, None, 0)}

bad = []


def volt(net):
    return next(((a, b) for rx, a, b in NETS if re.fullmatch(rx, net)), REST)


b = build.load_board(f'{HERE}/rk_pwr.py')
parts = {p.ref: p for p in b.parts if p.ordered}
bom = list(csv.DictReader(open(f'{HERE}/fab/rk-pwr-bom.csv', encoding='utf-8')))
seen = {}
for r in bom:
    if r['Fitted'] == 'yes' and not (r['MPN'].strip() and r['Manufacturer'].strip()):
        bad.append(f'BOM line without an order code or a maker: {r["References"]} {r["Value"]}')
    for ref in r['References'].split():
        seen[ref] = r['Value'], r['MPN'], r['Footprint'], r['Fitted'] == 'yes'
for ref in sorted(set(seen) | set(parts)):
    p = parts.get(ref)
    if not p or seen.get(ref) != (p.value, p.mpn, p.fp.name, not p.dnp):
        bad.append(f'{ref}: BOM has {seen.get(ref)}, rk_pwr.py has {p and (p.value, p.mpn, p.fp.name, not p.dnp)}')

nC = nR = nO = 0
tight, high = [], []
for ref, p in sorted(parts.items(), key=lambda x: (x[0][0], int(re.sub(r'\D', '', x[0])))):
    if ref[0] not in 'CR' or not ref[1:].isdigit():
        continue
    if p.mpn in OWN:
        (lim, unit), load, more, amps = OWN[p.mpn]
        nO += 1
        if load > .75 * lim or more and amps > .85 * more[0]:
            bad.append(f'{ref} {p.mpn}: {load:.2f} {unit} at {lim} {unit}, {amps} A')
        continue
    r = passives.table().get(passives.key(p, p.grade))
    if not r or r['Order code'] != p.mpn:
        bad.append(f'{ref} {p.value} {p.mpn}: not the code of the table')
        continue
    n1, n2 = (volt(n) for n in list(p.nets.values())[:2])
    steady, short = (max(n1[i], n2[i]) for i in (0, 1))
    if r['Kind'] == 'C':
        nC += 1
        if ref in PAIR:
            steady = short = PAIR[ref]
        rated, text = float(r['Rating'].split()[0]), re.search(r'(\d+)V (X7[RST]|C0G)', p.value)
        d = passives.decode(p.mpn)
        if d and (d[0] != r['Size'] or d[3] != rated or d[4] != r['Dielectric']):
            bad.append(f'{ref} {p.mpn}: the code says {d}, the table says {r["Size"]}, {rated:g} V, {r["Dielectric"]}')
        if not text or rated < float(text[1]) or r['Dielectric'] != text[2]:
            bad.append(f'{ref} {p.value}: {p.mpn} is {rated:g} V {r["Dielectric"]}')
        if rated < 1.5 * steady or rated < 1.05 * short:
            bad.append(f'{ref} {p.value} {p.mpn}: {rated:g} V part at {steady} V, short {short} V')
        if short > 26:
            high.append(f'{ref} {rated:g} V at {short:g} V')
    elif p.value != '0':
        nR += 1
        watt, rated = (float(x.split()[0]) for x in r['Rating'].split(', '))
        left = watt * min(1, (float(r['Max C']) - HOT) / (float(r['Max C']) - 70))
        ohm = passives.number(p.value)
        if ref in LINE:
            continue
        steady, short = REAL.get(ref, (steady, short))
        w, ws = steady ** 2 / ohm, short ** 2 / ohm
        if (steady, short) != REST and w > .4 * left:
            tight.append(f'{ref} {w * 1e3:.0f} of {left * 1e3:.0f} mW')
        if (steady, short) != REST and (w > .9 * left or ws > 2.5 * watt or short > rated):
            bad.append(f'{ref} {p.value} {p.mpn}: {w * 1e3:.0f} mW steady, {ws * 1e3:.0f} mW short, {left * 1e3:.0f} mW left at {HOT:g} C, {short} V at a {rated:g} V part')
        if short > 26:
            high.append(f'{ref} {rated:g} V at {short:g} V')

fit = [r for r in bom if r['Fitted'] == 'yes']
print(f'BOM: {len(bom)} lines, {len(fit)} fitted lines, {sum(int(r["Qty"]) for r in fit)} fitted parts, every fitted line has an order code: {all(r["MPN"].strip() for r in fit)}')
print(f'{nC} capacitors and {nR} resistors of the table, {nO} hybrid capacitors and shunts compared with their place')
print('parts above 26 V, rating against the highest short voltage:', ', '.join(high))
print(f'resistors above 40 % of the rating that is left at {HOT:g} C:', ', '.join(tight) or 'none')
print('\n'.join('FAIL  ' + x for x in bad) or 'all parts fit')
sys.exit(bool(bad))
