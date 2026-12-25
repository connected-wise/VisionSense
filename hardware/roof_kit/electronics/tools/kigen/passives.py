"""Order codes for resistors, capacitors, beads and other parts that a board names only by value. The table is passives.csv.

    python kigen/passives.py      # decodes the order codes and compares them with the value texts
"""
import csv
import functools
import os
import re

TABLE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'passives.csv')
KIND = {'Device:R': 'R', 'Device:C': 'C', 'Device:L': 'L', 'Device:FerriteBead': 'FB'}


@functools.lru_cache(None)
def table():
    """(kind, value text, size, grade) -> row"""
    rows = {}
    with open(TABLE, encoding='utf-8', newline='') as f:
        for n, r in enumerate(csv.DictReader(f), 2):
            k = r['Kind'], r['Value'], r['Size'], r['Grade']
            if k in rows:
                raise ValueError(f'passives.csv line {n}: {k} is already in the table')
            if not (r['Order code'] and r['Maker']):
                raise ValueError(f'passives.csv line {n}: order code or maker missing')
            rows[k] = r
    return rows


def key(p, grade=''):
    """Parts that are not R, C, L or FB use the kind '-' and the footprint name as size."""
    kind = KIND.get(p.lib_id, '-')
    m = re.match(r'[A-Z]+_(\d{4})_\d{4}Metric', p.fp.name)
    return kind, p.value, m.group(1) if m and kind != '-' else p.fp.name, grade


def fill(p, grade=''):
    """Give a part without order code the code and the maker from the table. Board.check() stops on parts that stay without."""
    p.grade = grade
    r = table().get(key(p, grade))
    if r:
        p.mpn, p.mfr = r['Order code'], r['Maker']


# --- check of the table --------------------------------------------------------------------------------------------------
UNIT = {'p': 1e-12, 'n': 1e-9, 'u': 1e-6, 'R': 1, '': 1, 'k': 1e3, 'K': 1e3, 'M': 1e6}
VOLT = {'1A': 10, '1C': 16, '1E': 25, '1H': 50, '2A': 100, '2E': 250}
SAMSUNG = {'P': 10, 'O': 16, 'A': 25, 'B': 50, 'C': 100}
KEMET = {'8': 10, '4': 16, '3': 25, '5': 50, '1': 100}
TOL = {'B': '0.1 %', 'F': '1 %', 'J': '5 %', 'K': '10 %', 'M': '20 %'}
MURATA = {'15': '0402', '18': '0603', '21': '0805', '31': '1206', '32': '1210'}
TDK = {'1005': '0402', '1608': '0603', '2012': '0805', '3216': '1206', '3225': '1210'}
PANASONIC = {'2': '0402', '3': '0603'}


def number(s):
    """'4.7u', '2u2', '4K99' or '60.4' to a value in farad or ohm."""
    m = re.match(r'(\d+)(?:\.(\d+))?([pnukKMR]?)(\d*)', s)
    return float(f'{m[1]}.{m[2] or m[4] or 0}') * UNIT[m[3]]


def digits(s):
    """'104' -> 10e4, '49R9' -> 49.9"""
    return float(s.replace('R', '.')) if 'R' in s else int(s[:-1]) * 10 ** int(s[-1])


def decode(code):
    """Size, value, tolerance, voltage and dielectric in an order code, by the coding system of the maker. None if the maker is not known here."""
    m = re.match(r'GRM(15|18|21|31|32).(C8|R7|Z7|D7|C7|5C)(1A|1C|1E|1H|2A|2E)(\d{3})([JKM])', code)
    if m:
        return MURATA[m[1]], digits(m[4]) * 1e-12, TOL[m[5]], VOLT[m[3]], {'R7': 'X7R', 'Z7': 'X7R', 'C7': 'X7S', 'D7': 'X7T', '5C': 'C0G'}[m[2]]
    m = re.match(r'C(1005|1608|2012|3216|3225)(X7[RST]|C0G)(1A|1C|1E|1H|2A|2E)(\d{3})([JKM])', code)
    if m:
        return TDK[m[1]], digits(m[4]) * 1e-12, TOL[m[5]], VOLT[m[3]], m[2]
    m = re.match(r'CL(05|10|21|31|32)([BC])(\d{3})([JKM])([POABC])', code)
    if m:
        return {'05': '0402', '10': '0603', '21': '0805', '31': '1206', '32': '1210'}[m[1]], digits(m[3]) * 1e-12, TOL[m[4]], SAMSUNG[m[5]], {'B': 'X7R', 'C': 'C0G'}[m[2]]
    m = re.match(r'C(0402|0603|0805)C(\d{3})([JKM])([84351])([RG])AC', code)
    if m:
        return m[1], digits(m[2]) * 1e-12, TOL[m[3]], KEMET[m[4]], {'R': 'X7R', 'G': 'C0G'}[m[5]]
    m = re.match(r'CR[SM]?(0402|0603|0805|1206)-(F)X-(\d+R\d+|\d{4})[GE]LF$', code)
    if m:
        return m[1], digits(m[3]), TOL[m[2]], None, ''
    m = re.match(r'R[CT](0402|0603|0805|1206)([BF])R[-D]07(\d+[RKM]\d*)L$', code) or re.match(r'CRCW(0402|0603|1206|1210)()(\d+[RKM]\d*)FKE[AD]HP$', code)
    if m:
        return m[1], number(m[3]), TOL[m[2] or 'F'], None, ''
    m = re.match(r'ERJ-?PA([23])(F)(\d{4})[XV]$', code)
    if m:
        return PANASONIC[m[1]], digits(m[3]), TOL[m[2]], None, ''


def check():
    """List of the rows whose order code does not say what the row says, number of codes decoded, rows whose code has no decoder."""
    bad, n, skipped = [], 0, []
    for (kind, value, size, grade), r in table().items():
        want = number(value) if kind in 'RC' and value != '0' else None
        volt = re.search(r'(\d+) ?V', value)
        second = re.sub(r' \(.*\)$', '', r['Second source']).split(' ')[-1]
        for code, first in ((r['Order code'], True), (second, False)):
            if not code:
                continue
            d = decode(code)
            if not d or want is None:
                skipped += [code]
                continue
            n += 1
            say = []
            if d[0] != size:
                say.append(f'size {d[0]}')
            if abs(d[1] / want - 1) > 1e-6:
                say.append(f'value {d[1]:g}')
            if first and d[2] != r['Tolerance']:
                say.append(f'tolerance {d[2]}')
            if d[3] and first and f'{d[3]} V' != r['Rating']:
                say.append(f'rating {d[3]} V')
            if d[3] and volt and d[3] < int(volt[1]) and f'({d[3]} V)' not in r['Second source']:
                say.append(f'only {d[3]} V')
            if first and d[4] != r['Dielectric']:
                say.append(f'dielectric {d[4]}')
            if first and kind == 'C' and d[4] not in value and 'the text says' not in r['Note']:
                say.append(f'dielectric {d[4]} is not the one in the text')
            if say:
                bad.append(f'{value} {size} {grade}: {code} has ' + ', '.join(say))
    return bad, n, skipped


if __name__ == '__main__':
    bad, n, skipped = check()
    print(f'{len(table())} rows, {len({r["Order code"] for r in table().values()})} order codes. Decoded {n} first and second codes, {len(bad)} do not fit.')
    print('not decoded:', ' '.join(skipped))
    print('\n'.join(bad))
    raise SystemExit(bool(bad))
