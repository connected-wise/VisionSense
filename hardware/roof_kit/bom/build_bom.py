#!/usr/bin/env python3
"""Builds the parts list of one kit and the four order lists of the prototype.

Reads   electronics/<board>/fab/<board>-bom.csv   parts of the five boards
        spec/spec.yaml                            numbers of boards, sensors, fans, windows
        mechanical/cable/cable.json               wires of the harness and their cut length
        mechanical/pod/parts.csv                  parts of the housing. The script also runs without this file and says so
        bom/items.csv                             the one table kept by hand: everything else, and notes on single parts
Writes  bom/kit-bom.csv, bom/order-stage-a.csv to order-stage-d.csv

It stops with an error, and writes nothing, when a fitted part has no order code, when an item has no stage, when a part of the
housing has no line in items.csv, when two sources give different quantities, or when the stages together order less than one kit needs.

Use: python3 build_bom.py [--parts other_parts.csv] [--out other_folder]      Needs PyYAML.
README.md explains the columns and the rules in items.csv.
"""
import argparse
import csv
import json
import math
import re
from collections import OrderedDict, defaultdict
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
BOARDS = ['RK-NET', 'RK-CAR', 'RK-PWR', 'RK-CAM4', 'RK-NAV']                      # order of the build in stage B
STEPS = OrderedDict([
    ('A', 'bench, bought boards'), ('B1', 'own board RK-NET'), ('B2', 'own board RK-CAR'), ('B3', 'own board RK-PWR'),
    ('B4', 'own board RK-CAM4'), ('B5', 'own board RK-NAV'), ('C1', 'printed fit model'), ('C2', 'working pod'), ('D', 'first pod for the road')])
ASSEMBLY = ['Compute', 'Sensors', *BOARDS, 'Inside harness', 'Car cable', 'Cooling', 'Housing', 'Frame of C2', 'Seals and windows', 'Rails and holding', 'Screws',
            'Printing', 'Bench']
STATE = ['confirmed in an excerpt', 'from a drawing in this repository', 'not confirmed']
RELEASE = ['now', 'ask first', 'with the board', 'wait', 'option']
SOURCE = ['search excerpt', 'repository file', 'memory', 'estimate', 'not found', 'not looked up']
COLUMNS = ['id', 'kind', 'assembly', 'needs', 'item', 'maker', 'order_code', 'unit', 'kit_qty', 'order_rule', 'covers', 'used_for', 'how_to_buy',
           'lead_time', 'found_on', 'lead_source', 'state', 'alternative', 'before_order', 'release']
KIT_HEAD = ['assembly', 'id', 'item', 'maker', 'order_code', 'unit', 'qty', 'qty_from', 'used_for', 'state', 'first_stage']
ORDER_HEAD = ['step', 'release', 'id', 'item', 'maker', 'order_code', 'unit', 'qty_needed', 'qty_order', 'qty_from', 'used_for', 'how_to_buy', 'lead_time',
              'found_on', 'lead_source', 'state', 'alternative', 'before_order']
MONEY = re.compile(r'[$\u20ac\u00a3]|\b(USD|EUR|GBP)\b|\b(CAD|AUD|SGD|NZD|CHF|CNY) ?\d')
ALIAS = {'AT24CS02-STUM': 'AT24CS02-STUM-T'}                                     # two boards write the same part in two ways
WAIT = 'waits for mechanical/pod/parts.csv'
errors = []


def fail(text):
    errors.append(text)


def number(x):
    return '' if x is None else f'{x:.2f}'.rstrip('0').rstrip('.')


def read(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


# ---------------------------------------------------------------- quantities

class Data:
    """Quantities from the files of the project. A rule in items.csv is one of these. Two joined with | must agree, ' + ' adds:
    fixed:4            number kept by hand
    spec:a.b.c         value in spec.yaml, or the length of a list
    spec:a.b(k=v)      entries of a list where the text of k starts with v
    wires:2x W1a W1b   2 for each wire named. Every wire must be in cable.json
    metres:2x W1a W1b  metres of core, 2 cores in each wire named, cut length from cable.json
    parts              quantity of the covered part numbers in parts.csv, None when that file is not there
    """

    def __init__(self, parts_path):
        self.spec = yaml.safe_load((ROOT / 'spec/spec.yaml').read_text(encoding='utf-8'))
        self.wires = json.loads((ROOT / 'mechanical/cable/cable.json').read_text(encoding='utf-8'))['lengths_mm']
        self.parts = OrderedDict((r['part_number'], r) for r in read(parts_path)) if parts_path.exists() else None

    def rule(self, text, covers, who):
        found = {}
        for r in text.split('|'):
            try:
                v = [self.one(x.strip(), covers) for x in r.split(' + ')]
                v = None if None in v else sum(v)
            except (KeyError, ValueError, TypeError) as e:
                fail(f'{who}: quantity rule "{r.strip()}" does not work ({e!r})')
                return None, text
            if v is not None:
                found[r.strip()] = v
        if len(set(found.values())) > 1:
            fail(f'{who}: the sources give different quantities: {found}')
        names = {'parts': 'parts.csv', 'fixed': 'items.csv', 'spec': 'spec.yaml', 'wires': 'cable.json', 'metres': 'cable.json'}
        return next(iter(found.values()), None), ' and '.join(dict.fromkeys(names[k.split(':')[0]] for k in found)) or WAIT

    def one(self, r, covers):
        kind, _, arg = r.partition(':')
        if kind == 'fixed':
            return float(arg)
        if kind == 'spec':
            path, _, cond = arg.rstrip(')').partition('(')
            v = self.spec
            for k in path.split('.'):
                v = v[k]
            if cond:
                k, _, w = cond.partition('=')
                v = [u for u in v if str(u[k]).startswith(w)]
            return float(len(v) if isinstance(v, (list, dict)) else v)
        if kind in ('wires', 'metres'):
            n, *names = arg.split()
            n = int(n.rstrip('x'))
            cut = [self.wires[w][1] for w in names]
            return float(n * len(cut)) if kind == 'wires' else math.ceil(n * sum(cut) / 100) / 10
        if kind == 'parts':
            if self.parts is None:
                return None
            miss = [c for c in covers if c not in self.parts]
            if miss:
                raise KeyError(f'{miss} not in parts.csv')
            return float(self.parts[covers[0]]['quantity'])
        raise ValueError('unknown kind of rule')


# ---------------------------------------------------------------- boards

def board_parts(data):
    """All fitted parts of the boards: order code -> maker, text, references and quantity on each board."""
    out, places = OrderedDict(), {}
    for b in BOARDS:
        low, places[b] = b.lower(), 0
        for r in read(ROOT / f'electronics/{low}/fab/{low}-bom.csv'):
            if (r.get('Fitted RK1') or r['Fitted']).strip() != 'yes' or r['Value'].startswith('Fiducial'):
                continue
            code, refs, n = r['MPN'].strip(), r['References'].split(), int(r['Qty'])
            if not code:
                fail(f'{b}: {r["References"]} ({r["Value"]}) is fitted but has no order code')
                continue
            if n != len(refs):
                fail(f'{b}: {code}: quantity {n}, but {len(refs)} references')
            code = ALIAS.get(code, code)
            e = out.setdefault(code, dict(maker=r['Manufacturer'].strip(), text=text_of(r), refs=OrderedDict(), foot=r['Footprint']))
            e['refs'].setdefault(b, []).extend(refs)
            places[b] += n
    return out, places


def text_of(r):
    v, d = r['Value'].strip(), ' '.join(r['Description'].split())
    if not d or d == v:
        return v.replace('_', ' ')
    return d if v.lower() in d.lower() or '_' in v else f'{v}, {d}'


def attrition(e):
    """Default spare parts for the assembly machine, when items.csv gives no rule."""
    ref = re.match('[A-Z]+', next(iter(e['refs'].values()))[0]).group()
    if ref in ('R', 'C', 'FB', 'L') and re.search(r'0201|0402|0603|0805|1005Metric|1608Metric', e['foot']):
        return lambda n: max(10, math.ceil(n * .1))
    if ref in ('R', 'C', 'FB', 'D', 'Q', 'LED', 'DS'):
        return lambda n: max(3, math.ceil(n * .1))
    return lambda n: max(1, math.ceil(n * .05))


def order_qty(need, rule, who, default=None):
    """Quantity to order from the quantity needed. Rule: spare=2 or spare=50%, then min=10 (smallest order), then pack=5 (sold by 5)."""
    if need is None:
        return None
    if need == 0:
        return 0
    t = dict(x.split('=') for x in rule.replace(';', ' ').split())
    if set(t) - {'spare', 'min', 'pack'}:
        fail(f'{who}: unknown order rule "{rule}"')
    s = t.get('spare')
    q = need + (default(need) if s is None and default else math.ceil(need * float(s[:-1]) / 100) if s and s.endswith('%') else float(s or 0))
    q = max(q, float(t.get('min', 0)))
    p = float(t.get('pack', 0))
    return math.ceil(q / p - 1e-9) * p if p else q


# ---------------------------------------------------------------- hand table

def load_items(path):
    rows = read(path)
    seen = set()
    for r in rows:
        who = f'items.csv {r["id"]}'
        if set(r) != set(COLUMNS):
            fail(f'{who}: wrong columns')
            continue
        if r['id'] in seen:
            fail(f'{who}: twice in the table')
        seen.add(r['id'])
        for k, allowed in (('state', STATE), ('release', RELEASE), ('lead_source', SOURCE)):
            if r[k] not in allowed:
                fail(f'{who}: {k} "{r[k]}" is not one of {allowed}')
        if r['kind'] not in ('item', 'group', 'board'):
            fail(f'{who}: unknown kind "{r["kind"]}"')
        if r['kind'] != 'board':
            if not r['needs'].strip():
                fail(f'{who}: the item has no stage')
            if r['assembly'] not in ASSEMBLY:
                fail(f'{who}: unknown assembly "{r["assembly"]}"')
            if not r['item']:
                fail(f'{who}: no name')
        if r['kind'] == 'item' and not r['order_code'] and r['state'] == STATE[0]:
            fail(f'{who}: no order code, so it cannot be confirmed')
        if r['found_on'] and not re.fullmatch(r'\d{4}-\d\d-\d\d', r['found_on']):
            fail(f'{who}: found_on must be a date like 2026-12-25')
        if MONEY.search(' '.join(r.values())):
            fail(f'{who}: money does not belong into this folder')
    return rows


def needs_of(r):
    """'A=2; C2=rest' -> [('A', '2'), ('C2', 'rest')]"""
    out = []
    for x in filter(None, (t.strip() for t in r['needs'].split(';'))):
        step, _, n = x.partition('=')
        if step not in STEPS or not re.fullmatch(r'\d+(\.\d+)?|kit|rest', n):
            fail(f'items.csv {r["id"]}: "{x}" is no valid stage. Known: {", ".join(STEPS)}')
        else:
            out.append((step, n))
    return out


def expand(rows, data):
    """A group row stands for all part numbers that fit its pattern. With parts.csv it becomes one row for each number."""
    out = []
    for r in rows:
        if r['kind'] != 'group':
            out.append(r)
            continue
        hits = [k for k in data.parts or [] if re.fullmatch(r['covers'], k)]
        if data.parts is None:
            out.append({**r, 'covers': '', 'kit_qty': 'parts'})
        elif not hits:
            fail(f'items.csv {r["id"]}: no part number fits "{r["covers"]}"')
        for k in hits:
            p = data.parts[k]
            made = ', '.join(x for x in (p['material'], p['process'] if p['process'] != 'bought' else '', p['finish']) if x and x != 'none')
            out.append({**r, 'id': k, 'covers': k, 'kit_qty': 'parts', 'item': p['name'] + (f'. {made}' if made else ''),
                        'maker': p['maker'] or r['maker'], 'order_code': p['order_code'] or r['order_code'] or k})
    return out


def check_cover(rows, data):
    """Every part number of the housing list needs a line here, and the quantities must agree. ~ in front of a number: covered, other unit."""
    if data.parts is None:
        return
    total = defaultdict(float)
    known = set()
    for r in rows:
        for c in r['covers'].split():
            known.add(c.lstrip('~'))
            if not c.startswith('~') and r['kit'] is not None:
                total[c] += r['kit']
    for c in known - set(data.parts):
        fail(f'items.csv: {c} is not in parts.csv any more')
    for c, p in data.parts.items():
        if c not in known:
            fail(f'parts.csv: {c} ({p["name"]}) has no line in items.csv, so it has no stage')
        elif c in total and total[c] != float(p['quantity']):
            fail(f'{c} ({p["name"]}): parts.csv says {p["quantity"]}, the lines in items.csv give {number(total[c])}')


# ---------------------------------------------------------------- lists

def build(parts_path, items_path):
    data = Data(parts_path)
    parts, places = board_parts(data)
    table = load_items(items_path)
    notes = {r['id']: r for r in table if r['kind'] == 'board'}
    for c in set(notes) - set(parts):
        fail(f'items.csv {c}: note on a board part that is on no board')
    rows = expand([r for r in table if r['kind'] != 'board'], data)
    kit, stage = [], defaultdict(list)
    built = {}                                                                   # board -> (step, number of assembled boards)

    for r in rows:
        covers = [c.lstrip('~') for c in r['covers'].split()]
        who = f'items.csv {r["id"]}'
        r['kit'], r['from'] = (None, WAIT) if r['kit_qty'] == 'parts' and data.parts is None else data.rule(r['kit_qty'], covers, who)
        left, first, orders = r['kit'], None, []
        for step, n in needs_of(r):
            q = r['kit'] if n == 'kit' else left if n == 'rest' else float(n)
            left = None if left is None or q is None else max(0, left - q)
            orders.append((step, q, r['from'] if n in ('kit', 'rest') else 'plan in items.csv'))
            first = first or step
        if left and r['kit']:
            fail(f'{who}: all stages together order {number(left)} less than one kit needs')
        if r['id'].endswith('-ASSEMBLED'):
            built[r['id'][:-10]] = (orders[0][0], int(orders[0][1]))
        if r['kit'] is None or r['kit'] > 0:
            kit.append([r['assembly'], r['id'], r['item'], r['maker'], r['order_code'], r['unit'], number(r['kit']), r['from'], r['used_for'], r['state'],
                        first or ''])
        for step, q, src in orders:
            stage[step].append([step, r['release'], r['id'], r['item'], r['maker'], r['order_code'], r['unit'], number(q), number(order_qty(q, r['order_rule'], who)),
                                src, r['used_for'], r['how_to_buy'], r['lead_time'], r['found_on'], r['lead_source'], r['state'], r['alternative'],
                                r['before_order']])
    check_cover(rows, data)

    for b in BOARDS:
        if b not in built:
            fail(f'items.csv has no line {b}-ASSEMBLED, so nobody knows how many of this board are built')
    if errors:
        return None
    total = 0
    for code, e in parts.items():
        n = notes.get(code, {})
        kits = {b: len(refs) * int(data.spec['boards'][b]['qty']) for b, refs in e['refs'].items()}
        need = {b: len(refs) * built[b][1] for b, refs in e['refs'].items()}
        step = min((built[b][0] for b in need), key=list(STEPS).index)
        tool, skip = n.get('needs') == 'tool', n.get('needs') == 'skip'
        where = '; '.join(f'{b} {" ".join(v[:12])}{f" and {len(v) - 12} more" if len(v) > 12 else ""}' for b, v in e['refs'].items())
        plan = ' + '.join(f'{built[b][1]} {b} x {len(e["refs"][b])}' for b in need)
        q = 1 if tool else sum(need.values())
        o = 0 if skip else q if tool else order_qty(q, n.get('order_rule', ''), code, attrition(e))
        if n.get('needs') not in (None, '', 'tool', 'skip'):
            fail(f'items.csv {code}: needs of a board part is empty, tool or skip')
        state, text = n.get('state', STATE[2]), n.get('item') or e['text']
        if not tool:
            for b, k in kits.items():
                total += k
                kit.append([b, code, text, e['maker'], code, 'piece', k, f'BOM of {b}', where if len(kits) == 1 else f'{b} {" ".join(e["refs"][b][:12])}', state, built[b][0]])
        stage[step].append([step, n.get('release', 'with the board'), code, text, e['maker'], code, 'piece', number(q), number(o),
                            'items.csv' if tool else 'board BOMs: ' + plan, where, n.get('how_to_buy') or 'distributor, or by the assembler', n.get('lead_time') or 'not looked up',
                            n.get('found_on', ''), n.get('lead_source', 'not looked up'), state, n.get('alternative', ''),
                            n.get('before_order') or 'Check code, life cycle and stock with the list tool of a distributor on the day of the order'])
    boards = data.spec['boards']
    want = sum(places[b] * int(boards[b]['qty']) for b in BOARDS) - sum(len(v) for c in notes if notes[c]['needs'] == 'tool' for v in parts[c]['refs'].values())
    if total != want:
        fail(f'the kit list has {total} board parts, the board BOMs give {want}')
    order = {x: i for i, x in enumerate(ASSEMBLY)}
    rank = {x: i for i, x in enumerate(RELEASE)}
    kit.sort(key=lambda r: order[r[0]])
    lists = {}
    for s in 'ABCD':
        lists[s] = [r for step in STEPS if step[0] == s for r in sorted(stage[step], key=lambda r: rank[r[1]])]
    return data, kit, lists, dict(parts=len(parts), places=total, built=built)


def write(path, head, rows):
    text = []
    for r in [head, *rows]:
        text.append(','.join('"' + str(x).replace('"', '""') + '"' if re.search(r'[",\n]', str(x)) else str(x) for x in r))
    new = '\n'.join(text) + '\n'
    if MONEY.search(new):
        fail(f'{path.name}: money does not belong into this folder')
        return ''
    old = path.read_text(encoding='utf-8') if path.exists() else None
    if new != old:
        path.write_text(new, encoding='utf-8')
    return 'no change' if new == old else 'written'


def main():
    a = argparse.ArgumentParser(description='Builds the kit list and the order lists.')
    a.add_argument('--parts', type=Path, default=ROOT / 'mechanical/pod/parts.csv', help='housing list')
    a.add_argument('--items', type=Path, default=HERE / 'items.csv', help='hand table')
    a.add_argument('--out', type=Path, default=HERE, help='folder for the lists')
    a = a.parse_args()
    got = build(a.parts, a.items)
    for p in sorted(HERE.glob('*.md')):
        errors.extend(f'{p.name} line {n}: money does not belong into this folder' for n, t in enumerate(p.read_text(encoding='utf-8').splitlines(), 1) if MONEY.search(t))
    if not errors:
        data, kit, lists, info = got
        a.out.mkdir(parents=True, exist_ok=True)
        files = [('kit-bom.csv', KIT_HEAD, kit)] + [(f'order-stage-{s.lower()}.csv', ORDER_HEAD, lists[s]) for s in 'ABCD']
        done = [(n, len(r), write(a.out / n, h, r)) for n, h, r in files]
    if errors:
        print(f'{len(errors)} error(s). Nothing is complete until they are solved:')
        for e in errors:
            print(' -', e)
        raise SystemExit(1)
    if data.parts is None:
        print(f'NOTE: {a.parts} is not there. Lines that need it have no quantity yet and say "{WAIT}".')
    else:
        print(f'Housing list: {len(data.parts)} part numbers, all of them have a stage.')
    print(f'Boards: {info["parts"]} order codes, {info["places"]} parts in one kit. Built: ' + ', '.join(f'{n} {b}' for b, (_, n) in info['built'].items()) + '.')
    for n, k, w in done:
        print(f'{n}: {k} lines, {w}')
    for s in 'ABCD':
        print(f'Stage {s}: ' + ', '.join(f'{sum(r[1] == x for r in lists[s])} {x}' for x in RELEASE))


if __name__ == '__main__':
    main()
