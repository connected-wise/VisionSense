#!/usr/bin/env python3
"""Checks the wiring between the boards of the RK1 pod.

Reads the copper netlists from the KiCad board files, joins them through connections.yaml and tests the joined net.
Usage:
  python3 system_netlist.py                   all checks, about 5 s, exit code 1 on a FAIL
  python3 system_netlist.py --selftest        put fourteen faults into the netlist in memory and show that each one is found
  python3 system_netlist.py --sch             also export the schematics with kicad-cli and compare them with the boards
  python3 system_netlist.py --root DIR        read the board folders from DIR (for example a copy with a changed pin)
  python3 system_netlist.py --connections F   use another connection table
  python3 system_netlist.py --json F          write the result to F
Needs Python 3 and PyYAML. No board file is written."""
import argparse, json, math, os, re, shutil, subprocess, sys, tempfile, time
from collections import defaultdict
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
TOK = re.compile(r'"((?:[^"\\]|\\.)*)"|([()])|([^\s()"]+)')
QP = re.compile(r'"(?:[^"\\]|\\.)*"|[()]')


# ---------------------------------------------------------------- reading
def parse(text):
    st = [[]]
    for m in TOK.finditer(text):
        if m.group(2) == '(':
            st.append([])
        elif m.group(2) == ')':
            x = st.pop(); st[-1].append(x)
        else:
            st[-1].append(m.group(1).replace('\\"', '"') if m.group(1) is not None else m.group(3))
    return st[0][0]


def kids(n, k): return [c for c in n if isinstance(c, list) and c and c[0] == k]


def one(n, k, d=''):
    c = kids(n, k)
    return c[0][1] if c and len(c[0]) > 1 else d


def pin_name(s): return re.sub(r'^([A-Z])0(\d)$', r'\1\2', str(s))


def clean(net): return '' if net.startswith('unconnected-') else net


class Board:
    """Parts, pads and nets of one .kicad_pcb file."""

    def __init__(self, path):
        self.path, self.parts, self.nets = path, {}, defaultdict(list)
        text = open(path, encoding='utf-8').read()
        for m in re.finditer(r'\n\s*\(footprint ', text):
            depth = 0
            for k in QP.finditer(text, m.start()):
                depth += {'(': 1, ')': -1}.get(k.group(0), 0)
                if depth == 0:
                    self.add(parse(text[m.start():k.end()])); break
        xs, ys = [], []
        for m in re.finditer(r'\(gr_(?:line|arc|rect|circle|poly)', text):
            blk = text[m.start():m.start() + 700]
            blk = blk[:blk.find('(uuid')] if '(uuid' in blk else blk
            if '"Edge.Cuts"' in blk:
                for p in re.finditer(r'\((?:start|mid|end|xy) (-?[\d.]+) (-?[\d.]+)\)', blk):
                    xs.append(float(p.group(1))); ys.append(float(p.group(2)))
        self.box = (min(xs), min(ys), max(xs), max(ys)) if xs else None

    def add(self, f):
        prop = {k[1]: k[2] for k in kids(f, 'property')}
        ref = prop.get('Reference', '?')
        at = [float(v) for v in kids(f, 'at')[0][1:]] + [0.0]
        a = math.radians(at[2])
        attr = kids(f, 'attr')
        pads = []
        for p in kids(f, 'pad'):
            px, py = [float(v) for v in kids(p, 'at')[0][1:3]]
            pads.append({'pin': pin_name(p[1]), 'net': one(p, 'net'), 'fn': one(p, 'pinfunction'),
                         'x': at[0] + px * math.cos(a) + py * math.sin(a), 'y': at[1] - px * math.sin(a) + py * math.cos(a), 'hole': p[2] == 'np_thru_hole'})
        part = {'ref': ref, 'value': prop.get('Value', ''), 'mpn': prop.get('MPN', '').strip(), 'fp': f[1], 'side': one(f, 'layer')[0],
                'dnp': bool(attr) and 'dnp' in attr[0], 'pads': pads, 'pin': {}}
        for p in pads:
            if p['pin']:
                part['pin'].setdefault(p['pin'], p)
        self.parts[ref] = part
        seen = set()
        for p in pads:
            if p['pin'] and clean(p['net']) and p['pin'] not in seen:
                seen.add(p['pin']); self.nets[p['net']].append((ref, p['pin']))


def sch_netlist(path, tmp):
    """Netlist of the schematic: {(ref, pin): net}. Works on a copy, so that no file is written into the board folder."""
    src = os.path.dirname(path); name = os.path.basename(path)
    d = tempfile.mkdtemp(dir=tmp)
    for f in os.listdir(src):
        if f.endswith(('.kicad_sch', '.kicad_pro', '.kicad_sym')) or f.endswith('lib-table'):
            shutil.copy(os.path.join(src, f), d)
    cmd = os.environ.get('KICAD_CLI', '').split() or ([shutil.which('kicad-cli')] if shutil.which('kicad-cli') else None)
    if not cmd:
        raise RuntimeError('kicad-cli not found. Set KICAD_CLI, for example KICAD_CLI="k10 kicad-cli"')
    swap = os.environ.get('KICAD_PATH_MAP', '')       # "host path=path inside the container"
    conv = (lambda p: p.replace(*swap.split('=', 1))) if swap else (lambda p: p)
    out = os.path.join(d, 'out.net')
    r = subprocess.run(cmd + ['sch', 'export', 'netlist', '--format', 'kicadsexpr', '-o', conv(out), conv(os.path.join(d, name))], capture_output=True, text=True)
    if not os.path.exists(out):
        raise RuntimeError(r.stderr[-300:] or r.stdout[-300:])
    res = {}
    for n in kids(kids(parse(open(out, encoding='utf-8').read()), 'nets')[0], 'net'):
        for d_ in kids(n, 'node'):
            res[(one(d_, 'ref'), pin_name(one(d_, 'pin')))] = one(n, 'name')
    return res


# ---------------------------------------------------------------- values and nets
def ohms(v):
    m = re.match(r'(?:R_)?(\d+(?:\.\d+)?)\s*([RkKmM]?)(\d*)', v)
    if not m: return None
    if m.group(2) in ('m',) and not v.startswith('R_'): return float(m.group(1)) / 1000
    x = float(m.group(1) + ('.' + m.group(3) if m.group(2) and m.group(3) else ''))
    return x * {'k': 1e3, 'K': 1e3, 'M': 1e6}.get(m.group(2), 1)


GROUNDS = {'GND'}
ALWAYS = 'standby'        # this supply is up as long as the battery is connected
RAIL = re.compile(r'^(\+|V_ADJ$|VCC|VSTBY$|VCAR$|VBAT|GND$|CHASSIS$|SYS_VIN)')


class Net:
    """The joined net of all boards. A node is (board, net)."""

    def __init__(self, data, root, boards=None):
        self.d, self.b = data, dict(boards or {})
        cache = {}
        for n, v in data['boards'].items() if not boards else ():
            p = os.path.join(root, v['pcb'])
            cache.setdefault(p, None)
            cache[p] = cache[p] or Board(p)
            self.b[n] = cache[p]
        self.cable = defaultdict(list)          # node -> [(node, connection id)]
        self.opposite = defaultdict(set)        # node -> nodes of the other half of its pair
        pairs = defaultdict(lambda: defaultdict(set))
        for c in data['connections']:
            for p in c['pins']:
                ends = [(c[e]['board'], self.net(c[e]['board'], c[e]['ref'], p[e])) for e in 'ab' if 'board' in c[e]]
                if p['kind'] == 'diff':
                    pairs[(c['id'], p['pair'])][p['signal'][-1]].update(ends)
                if len(ends) == 2 and p['kind'] in ('single', 'od', 'diff', 'contact') and all(clean(e[1]) for e in ends):
                    self.cable[ends[0]].append((ends[1], c['id'])); self.cable[ends[1]].append((ends[0], c['id']))
        for v in pairs.values():
            for x, y in (('P', 'N'), ('N', 'P')):
                for n in v[x]: self.opposite[n] |= v[y]

    def net(self, board, ref, pin):
        q = self.b[board].parts.get(ref, {}).get('pin', {}).get(pin_name(pin))
        return q['net'] if q else ''

    def rail(self, node):
        r = (self.d['rails'].get(node[0]) or {}).get(node[1])
        if r: return r
        return {} if RAIL.match(node[1]) else None

    def through_zero(self, node):
        """The supply net behind 0 ohm links, or the node itself."""
        todo, seen = [node], {node}
        while todo:
            n = todo.pop()
            if n[1] in GROUNDS or self.rail(n) is not None: return n
            for ref, pin in self.b[n[0]].nets.get(n[1], []):
                part = self.b[n[0]].parts[ref]
                if part['dnp'] or ref[0] not in 'RF' or len(part['pin']) != 2: continue
                if ref[0] == 'R' and (ohms(part['value']) or 0) > 1: continue
                o = (n[0], next(p['net'] for p in part['pin'].values() if p['pin'] != pin))
                if o not in seen: seen.add(o); todo.append(o)
        return node

    def walk(self, start):
        """Follow copper, cables and series parts. Gives chip pins, pull resistors and the nodes on the way."""
        todo, seen, pins, pulls = [start], {start}, set(), []
        stop = set(self.opposite.get(start, ()))
        while todo:
            node = todo.pop(); bd, nt = node
            stop |= self.opposite.get(node, set())
            nxt = [n for n, _ in self.cable.get(node, [])]
            for ref, pin in self.b[bd].nets.get(nt, []):
                part = self.b[bd].parts[ref]
                if part['dnp']: continue
                pre = re.match(r'[A-Z]+', ref).group(0)
                two = [p for p in part['pin'].values()]
                if pre in ('R', 'FB', 'F', 'C', 'JP', 'L', 'NT') and len(two) == 2:
                    other = next(p for p in two if p['pin'] != pin); on = (bd, other['net'])
                    if pre == 'R':
                        val = ohms(part['value'])
                        if val is not None and val > 1000: on = self.through_zero(on)
                        if self.rail(on) is not None or on[1] in GROUNDS:
                            pulls.append((bd, ref, val, on)); continue
                        if val is None or val > 1000: continue
                    if pre == 'C' and node not in self.opposite and not any(node in v for v in self.opposite.values()): continue
                    if pre == 'JP' and 'Bridged' not in part['fp']: continue
                    if self.rail(on) is None and clean(on[1]): nxt.append(on)
                elif pre == 'L' and len(two) == 4:          # common mode choke, 1-4 and 2-3
                    o = {'1': '4', '4': '1', '2': '3', '3': '2'}[pin]
                    nxt.append((bd, part['pin'][o]['net']))
                else:
                    pins.add((bd, ref, pin))
            for n in nxt:
                if n not in seen and n not in stop:
                    seen.add(n); todo.append(n)
        return pins, pulls, seen

    def chip(self, board, ref): return (self.d['chips'].get(board) or {}).get(ref)

    def role(self, p):
        c = self.chip(p[0], p[1])
        if not c: return None
        return {pin_name(k): v for k, v in c['pins'].items()}.get(p[2])


# ---------------------------------------------------------------- checks
class Result:
    def __init__(self): self.rows, self.sec = [], None

    def section(self, name): self.sec = name; self.rows.append(['SECTION', name, name])

    def add(self, ok, text): self.rows.append(['ok' if ok else 'FAIL', self.sec, text]); return ok

    def warn(self, text): self.rows.append(['WARN', self.sec, text])

    def count(self, k, sec=None): return sum(1 for r in self.rows if r[0] == k and (sec is None or r[1] == sec))


def ends(c): return [e for e in 'ab' if 'board' in c[e]]


COLOUR, PLATING = {'1': 'black', '2': 'natural'}, {'1': 'tin', '2': 'gold'}


def nano_fit(code):
    """What the order code of a Nano-Fit header says: one or two rows, colour, plating, contacts, and the key and plug that follow from them."""
    m = re.match(r'^(105313|105309|105430|105314|105310)-([12])([12])(\d\d)$', code or '')
    if not m: return None
    n = int(m.group(4)); rows = 2 if m.group(1) in ('105314', '105310') else 1; c = COLOUR[m.group(2)]
    return dict(family='Nano-Fit', gender='pins', way=n, rated_a=3.0, plating=PLATING[m.group(3)], key=f'NF-{rows}x{n // rows}-{c}', takes=[f"{'105308' if rows == 2 else '105307'}-{m.group(2)}2{n:02d}"])


def part_type(D, code):
    """The entry of the table. A Nano-Fit header that is not in the table gets what its order code says, so that the later checks still see it."""
    return D['connector_parts'].get(code) or nano_fit(code)


def check_parts(N, R):
    R.section('1 Connectors: part, contacts, plug, use')
    used = defaultdict(set); D = N.d
    for c in D['connections']:
        for e in ends(c):
            bd, ref = c[e]['board'], c[e]['ref']; used[bd].add(ref)
            p = N.b[bd].parts.get(ref)
            if not R.add(p is not None, f"{c['id']}: {bd} {ref} exists"): continue
            R.add(not p['dnp'], f"{c['id']}: {bd} {ref} is fitted")
            k = part_type(D, p['mpn']); c[e].pop('type', None)
            R.add(p['mpn'] in D['connector_parts'], f"{c['id']}: {bd} {ref} part {p['mpn'] or '(no order code)'} is in connector_parts")
            if k is None: continue
            c[e]['type'] = k; nf = nano_fit(p['mpn'])
            if nf:
                bad = [f'{x} {k[x]}, the code says {nf[x]}' for x in ('way', 'plating', 'key', 'takes') if k[x] != nf[x]]
                R.add(not bad, f"{c['id']}: {bd} {ref} {p['mpn']}, order code and table agree on contacts, plating, colour and plug" + (f'. Not so: {"; ".join(bad)}' if bad else ''))
            n = len([q for q in p['pin'] if q[:2] not in ('MP', 'SH')])
            if k['way'] > 1: R.add(k['way'] == n, f"{c['id']}: {bd} {ref} has {k['way']} contacts, the file has {n}")
            plug = c.get('harness_plug_' + e)
            if plug: R.add(plug in k['takes'], f"{c['id']}: plug {plug} fits {bd} {ref} ({p['mpn']})")
        if len(ends(c)) == 2 and not c.get('harness_plug_a'):
            a, b = (N.b[c[e]['board']].parts[c[e]['ref']]['mpn'] for e in 'ab')
            if a not in D['connector_parts'] or b not in D['connector_parts']: continue
            R.add(b in D['connector_parts'][a]['takes'] and a in D['connector_parts'][b]['takes'], f"{c['id']}: {a} mates with {b}")
            ga, gb = D['connector_parts'][a]['gender'], D['connector_parts'][b]['gender']
            R.add({ga, gb} == {'pins', 'socket'}, f"{c['id']}: {a} has {ga}, {b} has {gb}")
        if len(ends(c)) == 2 and all('type' in c[e] for e in 'ab'):
            pa, pb = c['a']['type']['plating'], c['b']['type']['plating']
            if pa != pb: R.warn(f"{c['id']}: plating {pa} on {c['a']['board']} {c['a']['ref']}, {pb} on {c['b']['board']} {c['b']['ref']}. The cable needs a different terminal at each end")
    for bd, b in N.b.items():
        free = D['not_connected'].get(bd) or {}
        for ref, p in sorted(b.parts.items()):
            if not re.match(r'^J\d+$', ref): continue
            if not R.add(ref in used[bd] or ref in free, f"{bd} {ref} is in the table"): continue
            if 'not fitted' in str(free.get(ref, '')): R.add(p['dnp'], f"{bd} {ref} is not fitted, as written")


def check_names(N, R):
    R.section('2 Every contact: net name as in the table, nothing forgotten')
    for c in N.d['connections']:
        for e in ends(c):
            bd, ref = c[e]['board'], c[e]['ref']; listed = set()
            for p in c['pins']:
                got = N.net(bd, ref, p[e]); listed.add(pin_name(p[e]))
                R.add(got == p.get('net_' + e, ''), f"{c['id']}: {bd} {ref}.{p[e]} {p['signal']} is on {got or 'nothing'}" + ('' if got == p.get('net_' + e, '') else f", the table says {p.get('net_' + e, 'nothing')}"))
            other = 'b' if e == 'a' else 'a'
            for q, pad in N.b[bd].parts[ref]['pin'].items():
                if q in listed or pad['net'] in ('GND', 'CHASSIS') or not clean(pad['net']): continue
                if 'rest' in c and 'board' in c[other]:
                    o = N.net(c[other]['board'], c[other]['ref'], q)
                    if not clean(o): continue
                    R.add(False, f"{c['id']}: {bd} {ref}.{q} {pad['net']} meets {o} and is not in the table"); continue
                if c['wiring'] == 'table' and c['id'] in ('W4', 'W15.0', 'W15.1', 'W15.2', 'W15.3', 'W15.4', 'W15.5') and pad['net'] in [x.get('net_' + e) for x in c['pins']]: continue
                R.add(False, f"{c['id']}: {bd} {ref}.{q} {pad['net']} is not in the table") if not (c['id'] == 'W4' and 'CC' in pad['net']) else None


def check_supply(N, R):
    R.section('3 Supply meets supply of the same voltage, ground meets ground')
    for c in N.d['connections']:
        for p in c['pins']:
            es = ends(c)
            if p['kind'] == 'gnd':
                for e in es:
                    n = N.net(c[e]['board'], c[e]['ref'], p[e])
                    good = n == 'GND' or p['signal'] == 'CARD_PRESENT'
                    R.add(good, f"{c['id']}: {p['signal']} pin {p[e]} on {c[e]['board']} is {n}")
                if p['signal'] == 'CARD_PRESENT': R.add('GND' in [N.net(c[e]['board'], c[e]['ref'], p[e]) for e in es], f"{c['id']}: {p['a']} pulls the presence line to ground")
            elif p['kind'] == 'power':
                v = {}
                for e in es:
                    nd = (c[e]['board'], N.net(c[e]['board'], c[e]['ref'], p[e])); r = N.rail(nd)
                    if R.add(bool(r), f"{c['id']}: {nd[0]} {c[e]['ref']}.{p[e]} {nd[1]} is a known supply net"): v[e] = r['v']
                for e, x in v.items(): R.add(x == p['v'], f"{c['id']}: {p['signal']} {p['v']} V, {c[e]['board']} side {x} V")
            else:
                for e in es:
                    n = N.net(c[e]['board'], c[e]['ref'], p[e])
                    if p['kind'] in ('single', 'od', 'diff', 'contact'):
                        R.add(n not in ('GND', 'CHASSIS') and N.rail((c[e]['board'], n)) is None, f"{c['id']}: signal {p['signal']} on {c[e]['board']} is not on a supply or ground ({n})")


def check_signals(N, R):
    R.section('4 One driver, at least one receiver, right polarity')
    for c in N.d['connections']:
        for p in c['pins']:
            if p['kind'] not in ('single', 'od', 'diff'): continue
            es = ends(c); e0 = es[0]
            pins, pulls, seen = N.walk((c[e0]['board'], N.net(c[e0]['board'], c[e0]['ref'], p[e0])))
            roles = {q: N.role(q) for q in pins}
            roles = {q: r for q, r in roles.items() if r}
            t = f"{c['id']}: {p['signal']}"
            txt = ', '.join(f"{q[0]} {q[1]}.{q[2]} {r}" for q, r in sorted(roles.items()))
            if p['kind'] == 'diff':
                want = '+' if p['signal'].endswith('_P') else '-'
                if len(es) == 2 or roles: R.add(all(r[-1] == want for r in roles.values()), f"{t}: polarity {want} at each chip ({txt or 'no chip, transformer'})")
            if len(es) < 2: continue
            out = [q for q, r in roles.items() if r.startswith('out')]
            rec = [q for q, r in roles.items() if r.startswith('in')]
            od = [q for q, r in roles.items() if r == 'od']
            if p['kind'] == 'od':
                R.add(not out, f"{t}: no push-pull driver ({txt})")
                if p['signal'] == 'PCIE_CLKREQ': R.add(any(x[3][1] == 'GND' for x in pulls), f"{t}: held low by {[x[1] for x in pulls]}"); continue
                up = [x for x in pulls if x[3][1] != 'GND']
                R.add(len(od) + len(rec) >= 2 and bool(up), f"{t}: {len(od)} open drain pins and pull-up {', '.join(x[1] for x in up) or 'missing'}")
                continue
            R.add(len(out) == 1, f"{t}: one driver ({txt or 'no chip found'})")
            R.add(len(rec) >= 1, f"{t}: {len(rec)} receiver")
            if len(out) == 1 and p['dir'] in ('a>b', 'b>a'):
                src = c[p['dir'][0]]['board']
                R.add(out[0][0] == src, f"{t}: the driver sits on {out[0][0]}, the table says {src}")
            hi = [x for x in pulls if x[3][1] != 'GND' and N.rail(x[3]).get('v') and x[2] and x[2] >= 1000]
            if p['kind'] == 'single' and hi:
                vs = {N.rail(x[3])['v'] for x in hi}
                R.add(len(vs) == 1 and vs == {p['v']}, f"{t}: pull-ups go to {sorted(vs)} V, the signal has {p['v']} V")


def check_straps(N, R):
    R.section('5 Direction pins and names of the chip pins')
    for bd, cs in N.d['chips'].items():
        for ref, k in (cs or {}).items():
            part = N.b[bd].parts.get(ref)
            if not R.add(part is not None and not part['dnp'], f'{bd} {ref} {k["part"]} is on the board'): continue
            for pin, rail in (k.get('strap') or {}).items():
                R.add(N.net(bd, ref, pin) == rail, f'{bd} {ref}.{pin} is tied to {rail}')
            for pin, t in (k.get('fn') or {}).items():
                R.add(t in part['pin'].get(pin_name(pin), {'fn': ''})['fn'], f'{bd} {ref}.{pin} is {t}')


def check_pullups(N, R):
    R.section('6 Pull-ups of one line hang on one supply')
    done = set()
    for c in N.d['connections']:
        for p in c['pins']:
            if p['kind'] != 'od' or len(ends(c)) < 1: continue
            pins, pulls, seen = N.walk((c[ends(c)[0]]['board'], N.net(c[ends(c)[0]]['board'], c[ends(c)[0]]['ref'], p[ends(c)[0]])))
            key = frozenset(seen)
            if key in done: continue
            done.add(key)
            up = [(x, N.rail(x[3])) for x in pulls if x[3][1] != 'GND']
            t = f"{c['id']}: {p['signal']}"
            if not up:
                if p.get('note'): continue
                R.warn(f'{t}: no pull-up on the boards'); continue
            R.add(len({r.get('v') for _, r in up}) == 1, f"{t}: " + ', '.join(f"{x[1]} {x[2]:.0f} ohm to {x[3][1]} ({r.get('v')} V)" for x, r in up))
            gr = {r.get('group') for _, r in up}
            for q in pins:
                k = N.chip(q[0], q[1])
                if k and k.get('group') not in gr | {None, ALWAYS} and not k.get('off_safe'):
                    R.warn(f"{t}: pull-up is on with '{', '.join(sorted(map(str, gr)))}', {q[0]} {q[1]} {k['part']} is on with '{k['group']}'. The pull-up feeds the chip when only the first is on")


def check_current(N, R):
    R.section('7 Current of each contact')
    worst = []
    for c in N.d['connections']:
        for p in c['pins']:
            if not p.get('max_a'): continue
            for e in ends(c):
                k = c[e].get('type')
                if k:
                    worst.append((p['max_a'] / k['rated_a'], c['id'], p['signal'], p['max_a'], k['rated_a']))
                    R.add(p['max_a'] <= k['rated_a'], f"{c['id']}: {p['signal']} {p['max_a']} A, contact {k['rated_a']} A at {c[e]['board']}")
    for w in sorted(worst, reverse=True)[:1]: R.rows.append(['info', R.sec, f'highest load: {w[1]} {w[2]} {w[3]} A of {w[4]} A'])


def rot(x, y, deg):                 # clockwise on the page, y points down
    a = math.radians(deg); return x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)


def check_geometry(N, R, spec):
    R.section('8 Pin 1, cable twist and board stack from the pad positions')
    for c in N.d['connections']:
        if c['wiring'] == 'straight' and len(ends(c)) == 2:
            R.add(all(p['a'] == p['b'] for p in c['pins']), f"{c['id']}: contact N goes to contact N")
        for tp in c.get('twisted_pairs', []):
            by = {int(p['a']): p for p in c['pins']}
            R.add(by[tp[0]].get('pair') and by[tp[0]]['pair'] == by[tp[1]].get('pair'), f"{c['id']}: contacts {tp} are one pair, {by[tp[0]].get('pair')}")
    # the same housing must see the same pin pattern on every board: hand of the pads seen from the mating side
    hand = defaultdict(dict)
    for c in N.d['connections']:
        for e in ends(c):
            p = N.b[c[e]['board']].parts[c[e]['ref']]; k = c[e].get('type')
            if not k or k['family'] not in ('Nano-Fit', 'Micro-Fit 3.0', 'Mini-Fit Jr') or k['way'] < 4: continue
            q = p['pin']; h = k['way'] // 2 + 1; u = (q['2']['x'] - q['1']['x'], q['2']['y'] - q['1']['y']); v = (q[str(h)]['x'] - q['1']['x'], q[str(h)]['y'] - q['1']['y'])
            s = (u[0] * v[1] - u[1] * v[0] > 0) != (p['side'] == 'B')
            hand[(k['key'], 'Vertical' in p['fp'])][f"{c[e]['board']} {c[e]['ref']}"] = s
    for (key, vert), v in hand.items():
        R.add(len(set(v.values())) == 1, f"{key} {'upright' if vert else 'angled'}: pin rows have the same hand on {', '.join(sorted(v))}")
    lay = spec['board_layout_in_carrier_coords']
    for c in N.d['connections']:
        g = c.get('geometry')
        if not g: continue
        A, B = (N.b[c[e]['board']].parts[c[e]['ref']] for e in 'ab')
        if g['type'] == 'stack':
            R.add(A['side'] == 'F' and B['side'] == 'B', f"{c['id']}: {c['a']['ref']} is on the top of the lower board, {c['b']['ref']} on the underside of the upper board")
            q = [k for k in A['pin'] if k in B['pin']]; best = None
            for deg in (0, 90, 180, 270):
                pts = [(rot(A['pin'][k]['x'], A['pin'][k]['y'], deg), (B['pin'][k]['x'], B['pin'][k]['y'])) for k in q]
                dx = sum(b[0] - a[0] for a, b in pts) / len(pts); dy = sum(b[1] - a[1] for a, b in pts) / len(pts)
                err = max(math.hypot(a[0] + dx - b[0], a[1] + dy - b[1]) for a, b in pts)
                if best is None or err < best[0]: best = (err, deg)
            R.add(best[0] < 0.1, f"{c['id']}: {len(q)} pads lie on the pad of the same name, largest error {best[0]:.3f} mm with the lower board turned by {best[1]} degrees")
        if g['type'] == 'ffc':
            L = lay[c['a']['board']]; box = N.b[c['a']['board']].box; turn = L['turned_deg']
            cs = [rot(x, y, turn) for x in (box[0], box[2]) for y in (box[1], box[3])]
            ox, oy = L['x'][0] - min(x for x, _ in cs), L['y'][0] - min(y for _, y in cs)
            def place(P, k, moved):
                x, y = P['pin'][k]['x'], P['pin'][k]['y']
                if moved: x, y = rot(x, y, turn); x += ox; y += oy
                return x, y
            def frame(P, moved):
                p1, p50 = place(P, '1', moved), place(P, '50', moved); m1, m2 = place(P, 'MP1', moved), place(P, 'MP2', moved)
                mid = ((p1[0] + p50[0]) / 2, (p1[1] + p50[1]) / 2); mm = ((m1[0] + m2[0]) / 2, (m1[1] + m2[1]) / 2)
                d = math.hypot(mm[0] - mid[0], mm[1] - mid[1]); return p1, p50, mid, ((mm[0] - mid[0]) / d, (mm[1] - mid[1]) / d)
            a1, a50, am, ad = frame(A, True); b1, b50, bm, bd = frame(B, False)
            R.add(ad[0] * bd[0] + ad[1] * bd[1] < -0.99, f"{c['id']}: the two cable slots look at each other")
            gap = (bm[0] - am[0]) * ad[0] + (bm[1] - am[1]) * ad[1]; side = -(bm[0] - am[0]) * ad[1] + (bm[1] - am[1]) * ad[0]
            R.add(gap > 0, f"{c['id']}: pad rows are {gap:.1f} mm apart along the cable, shifted by {side:.1f} mm across it")
            if abs(side) > 1: R.warn(f"{c['id']}: the flat cable must bend sideways by {abs(side):.1f} mm")
            if gap > g['length_mm']: R.add(False, f"{c['id']}: the cable is only {g['length_mm']} mm long")
            same = (a1[0] - a50[0]) * (b1[0] - b50[0]) + (a1[1] - a50[1]) * (b1[1] - b50[1]) > 0
            R.add(same, f"{c['id']}: pin 1 is on the same edge of the cable at both ends")
            need = 'opposite' if A['side'] != B['side'] else 'same'
            R.add(need == g['contacts'], f"{c['id']}: {A['side']} side to {B['side']} side with the same connector part needs contacts on {need} sides")


def step_ok(N, a, b):
    if a[:2] == b[:2]:
        k = N.chip(*a[:2]); th = [{pin_name(x) for x in t} for t in (k or {}).get('through', [])]
        return {a[2], b[2]} in th
    pins, _, _ = N.walk((a[0], N.net(*a)))
    return b in pins


def check_paths(N, R):
    R.section('9 Paths from chip to chip')
    for p in N.d['paths']:
        st = [tuple(s.split('.')) for s in p['steps']]; bad = None
        for a, b in zip(st, st[1:]):
            if not step_ok(N, a, b): bad = f"{'.'.join(a)} does not reach {'.'.join(b)}"; break
        R.add(bad is None, f"{p['name']}: " + (bad or f"{st[0][0]} {st[0][1]} to {st[-1][0]} {st[-1][1]}, {len(st)} steps"))


def check_radar(N, R, spec):
    R.section('10 Chip selects and interrupts against spec.yaml')
    rs = N.d['radar_spi']; mod = N.b['RK-CAR'].parts['J1']['pin']
    def find(txt): return next((k for k, v in mod.items() if v['fn'].startswith(txt)), None)
    for row in spec['interfaces']['radar_spi']:
        i = int(row['radar'][1:]); bus, cs = row['chip_select'].split(); u = None
        for what, name, pin in (('chip select', f'{bus}_{cs}_N_', rs['cs_pin']), ('interrupt', row['interrupt'] + '_', rs['int_pin'])):
            m = find(name)
            if not R.add(m is not None, f"{row['radar']}: module pin {name[:-1]} found"): continue
            pins, _, _ = N.walk(('RK-CAR', N.net('RK-CAR', 'J1', m)))
            far = set()
            for q in pins:
                if q[0] != rs['board'] or not N.chip(*q[:2]): continue
                for t in N.chip(*q[:2]).get('through', []):
                    t = [pin_name(x) for x in t]
                    if q[2] in t:
                        o = t[1 - t.index(q[2])]; far |= {x for x in N.walk((q[0], N.net(q[0], q[1], o)))[0] if x[1] in rs['controllers']}
            hit = {x[1] for x in far if x[2] == str(pin)}
            R.add(hit == {rs['controllers'][i]}, f"{row['radar']}: {what} {row['chip_select'] if what[0] == 'c' else row['interrupt']} ends at {', '.join(sorted(hit)) or 'nothing'} pin {pin}")
        u = rs['controllers'][i]
        for pin, contact in ((rs['canh_pin'], i + 1), (rs['canl_pin'], i + 6)):
            pins, _, _ = N.walk((rs['board'], N.net(rs['board'], u, pin)))
            R.add((rs['board'], rs['plug'], str(contact)) in pins, f"{row['radar']}: {u}.{pin} reaches {rs['plug']}.{contact}")
        R.add(N.net(rs['supply_board'], rs['supply_plug'], i + 1) == f'+V_RADAR{i}', f"{row['radar']}: supply on {rs['supply_board']} {rs['supply_plug']}.{i + 1}")


def check_i2c(N, R):
    R.section('11 I2C addresses')
    for b in N.d['i2c']:
        got = defaultdict(list)
        for c in b['chips']:
            for a in c['addr']: got[a].append(c['at'])
            m = c['at'].split('.')
            if len(m) != 3: continue
            for pin, rail in (c.get('strap') or {}).items():
                n = N.net(m[0], m[1], pin); _, pulls, seen = N.walk((m[0], n))
                R.add(n == rail or any(x[3][1] == rail for x in pulls), f"{b['name']}: {m[0]} {m[1]} address pin {pin} is at {rail}")
        dup = {hex(a): v for a, v in got.items() if len(v) > 1}
        R.add(not dup, f"{b['name']}, {b['segment']}: {len(got)} addresses, " + (f'clash {dup}' if dup else 'no clash'))


def swap_result(P, Q):
    """Two connectors that take the same plug, contact by contact. Gives the worst case: (level, text). Level 2 = a supply above 5 V meets something else,
    1 = a supply of 5 V or less does, 0 = no supply meets anything but the same voltage or an open contact."""
    level, txt, off = 0, '', []
    for k in sorted(set(P) & set(Q), key=lambda q: (len(q), q)):
        x, y = P[k], Q[k]
        for g, h in ((x, y), (y, x)):
            if g['kind'] != 'power' or h['kind'] == 'nc' or h['kind'] == 'power' and h['v'] == g['v']: continue
            v = max(g['v'], h['v']) if h['kind'] == 'power' else g['v']; n = 2 if v > 5 else 1
            if n > level: level, txt = n, f"contact {k}: {g['v']} V of {g['signal']} meets {h['signal']}" + (f" for {h['v']} V" if h['kind'] == 'power' else '') + (f". {g['limited_by']} limits the current" if g.get('limited_by') else '')
        if x['kind'] != y['kind'] and 'power' not in (x['kind'], y['kind']): off.append(k)
    if not level: txt = 'no supply meets anything but the same voltage or an open contact' + (f", signals differ on contact {', '.join(off)}" if off else '')
    return level, txt


def check_swap(N, R):
    R.section('12 Plugs that also fit another connector')
    by, single, D = defaultdict(list), defaultdict(list), N.d
    for c in D['connections']:
        for e in ends(c):
            if c[e].get('type'): (by if len(c['pins']) > 1 else single)[c[e]['type']['key']].append((c['id'], c[e]['board'], c[e]['ref'], {p[e]: p for p in c['pins']}))
    for f in D.get('free_but_fitted') or []:
        p = N.b[f['board']].parts.get(f['ref'])
        if not R.add(p is not None and not p['dnp'], f"{f['board']} {f['ref']} is fitted and free"): continue
        k = part_type(D, p['mpn'])
        if not R.add(k is not None, f"{f['board']} {f['ref']} part {p['mpn']} is in connector_parts"): continue
        for q in f['pins']: R.add(N.net(f['board'], f['ref'], q['a']) == q['net_a'], f"{f['board']} {f['ref']}.{q['a']} {q['signal']} is on {N.net(f['board'], f['ref'], q['a']) or 'nothing'}")
        by[k['key']].append(('free', f['board'], f['ref'], {q['a']: q for q in f['pins']}))
    why = D.get('same_plug') or {}
    for key, v in sorted(by.items()):
        name = ', '.join(f'{b} {r}' for _, b, r, _ in v)
        if len(v) == 1: R.add(True, f"{key}: only {name}. " + why.get(key, 'The plug fits nowhere else in the kit')); continue
        R.add(True, f'{key}: {name}' + (f'. {why[key]}' if key in why else '')); free = defaultdict(list)
        for i in range(len(v)):
            for j in range(i + 1, len(v)):
                (c, b1, r1, P), (d, b2, r2, Q) = v[i], v[j]
                if c == d: continue                             # the two ends of one cable
                level, txt = swap_result(P, Q); text = f'{key}: {b1} {r1} ({c}) and {b2} {r2} ({d}) take the same plug. {txt}'
                if level == 1 and 'free' in (c, d): free[f'{b2} {r2}' if d == 'free' else f'{b1} {r1}'].append((c if d == 'free' else d, txt))
                else: R.add(level == 0, text)
        for f, w in free.items(): R.warn(f"{key}: {f} stays free but takes the plugs of {', '.join(dict.fromkeys(x for x, _ in w))}. Worst case, {w[0][1]}. Close it with a cap or tape")
    for key, v in sorted(single.items()):
        if len(v) > 1: R.add(key in why, f"{key}: {', '.join(f'{b} {r}' for _, b, r, _ in v)}. " + why.get(key, 'No word in same_plug on what a swap does'))


def check_feed(N, R):
    R.section('13 Signals into a chip without supply')
    seen = set()
    for c in N.d['connections']:
        for p in c['pins']:
            if p['kind'] not in ('single', 'diff') or len(ends(c)) < 2: continue
            pins, _, _ = N.walk((c['a']['board'], N.net(c['a']['board'], c['a']['ref'], p['a'])))
            ro = [(q, N.role(q), N.chip(*q[:2])) for q in pins if N.role(q)]
            for q, r, k in ro:
                if not r.startswith('out'): continue
                for q2, r2, k2 in ro:
                    if r2.startswith('in') and k['group'] != k2['group'] and k2['group'] != ALWAYS and not k2['off_safe']:
                        key = (c['id'], q[0], q[1], q2[0], q2[1])
                        if key in seen: continue
                        seen.add(key)
                        R.warn(f"{c['id']}: {q[0]} {q[1]} {k['part']} is on with '{k['group']}' and drives {q2[0]} {q2[1]} {k2['part']}, on with '{k2['group']}'. The driver must be off first")
    R.add(True, 'all other drivers share the supply group of the receiver, or the receiver allows it')


def check_harness(N, R, path):
    """The plugs in the cable list of mechanical/cable/cable.py against the plugs of the table. A difference is a WARN, because the table follows the boards."""
    R.section('14 Plugs in the cable list')
    if not os.path.exists(path): R.warn(f'{os.path.basename(path)} not found, not compared'); return
    text = open(path, encoding='utf-8').read()
    for c in N.d['connections']:
        m = re.search(rf"'{re.escape(c['id'])}': \('([^']*)', '([^']*)', '[^']*', [\d.]+, '([^']*)', '([^']*)'", text)
        for e in 'ab':
            want = c.get('harness_plug_' + e) or ''
            i = next((i for i in (1, 2) if m and 'board' in c[e] and re.search(rf"{c[e]['board']} {c[e]['ref']}\b", m.group(i))), 0)
            if not i or not re.match(r'^\d+-\d+(-\d+)?$', want): continue
            got = m.group(2 + i); text_ = f"{c['id']}: plug on {c[e]['board']} {c[e]['ref']} is {want}"
            if want in got: R.add(True, text_)
            else: R.warn(f"{text_}, {os.path.basename(path)} says {got}")


def check_sch(N, R, root):
    R.section('15 Schematic against copper')
    tmp = tempfile.mkdtemp(dir=os.environ.get('SYSTEM_NETLIST_TMP'))
    done = {}
    for n, v in N.d['boards'].items():
        if v['sch'] in done: continue
        done[v['sch']] = 1
        try: s = sch_netlist(os.path.join(root, v['sch']), tmp)
        except Exception as x: R.add(False, f'{n}: no netlist from the schematic. {x}'); continue
        bad = [(k, a, N.net(n, *k)) for k, a in s.items() if k[0] in N.b[n].parts and clean(a) != clean(N.net(n, *k))]
        R.add(not bad, f'{n}: {len(s)} pins compared, {len(bad)} different' + (f', first {bad[0]}' if bad else ''))
    shutil.rmtree(tmp, ignore_errors=True)


FAULTS = [      # what is changed, then the pins whose nets are exchanged
    ('RS-422 plus and minus of the PPS exchanged on RK-NET', 'RK-NET', 'J7', '7', '8'),
    ('transmit and receive of the service UART exchanged on RK-PWR', 'RK-PWR', 'J12', '2', '3'),
    ('supply and ground exchanged at the carrier plug', 'RK-CAR', 'J2', '3', '4'),
    ('12 V on the data pin of the RK-NAV plug', 'RK-NAV', 'J1', '1', '3'),
    ('two chip selects exchanged at the board stack', 'RK-NET', 'J1', 'G18', 'G19'),
    ('two interrupts exchanged inside RK-NET', 'RK-NET', 'U24', '12', '13'),
    ('CAN high of radar 1 and 2 exchanged', 'RK-NET', 'J6', '2', '3'),
    ('plus and minus of a CSI lane exchanged', 'RK-CAM4-A', 'J6', '7', '8'),
    ('data and clock of the camera I2C exchanged', 'RK-CAR', 'J10', '39', '40'),
    ('address pin of an expander exchanged with ground', 'RK-PWR', 'U29', '21', '12'),
]


PART_FAULTS = [     # a connector goes back to another order code: what, board, part, order code
    ('natural header of the RK-NAV cable replaced by the black one of the radar CAN', 'RK-NET', 'J7', '105310-1110'),
    ('radar supply header back to 2x5', 'RK-PWR', 'J8', '105314-1110'),
    ('lidar header back to the 1x2 type of the camera boards', 'RK-PWR', 'J5', '105313-1102'),
    ('gold contacts back on the 12 V input of a camera board', 'RK-CAM4-A', 'J1', '105430-1202'),
]


def swap(N, bd, ref, a, b):
    B = N.b[bd]; pa, pb = B.parts[ref]['pin'][a], B.parts[ref]['pin'][b]
    for p, q in ((pa, pb), (pb, pa)):
        if (ref, p['pin']) in B.nets.get(p['net'], []): B.nets[p['net']].remove((ref, p['pin']))
    pa['net'], pb['net'] = pb['net'], pa['net']
    for p in (pa, pb):
        if clean(p['net']): B.nets[p['net']].append((ref, p['pin']))


def run(N, spec):
    R = Result()
    for f in (check_parts, check_names, check_supply, check_signals, check_straps, check_pullups, check_current): f(N, R)
    check_geometry(N, R, spec); check_paths(N, R); check_radar(N, R, spec); check_i2c(N, R); check_swap(N, R); check_feed(N, R)
    return R


def self_test(N, spec):
    """Put one fault at a time into the netlist in memory. Each one must give a FAIL beside the plain name check of section 2."""
    base = {x for k, s, x in run(N, spec).rows if k == 'FAIL'}; missed = 0
    for text, bd, ref, a, b in FAULTS:
        swap(N, bd, ref, a, b); M = Net(N.d, None, N.b)
        new = [(s, x) for k, s, x in run(M, spec).rows if k == 'FAIL' and x not in base]
        swap(N, bd, ref, a, b)
        real = [x for s, x in new if not s.startswith('2 ')]; missed += not real
        print(f"{'found ' if real else 'MISSED'} {text} ({bd} {ref}.{a}/{b}): {len(new)} FAIL" + (f', for example "{real[0]}"' if real else ''))
    for text, bd, ref, code in PART_FAULTS:
        p = N.b[bd].parts[ref]; old = p['mpn']; p['mpn'] = code; fresh = lambda: {(k, s, x) for k, s, x in run(Net(N.d, None, N.b), spec).rows if k in ('FAIL', 'WARN')}
        new = fresh(); p['mpn'] = old; new -= fresh()
        want = '1 ' if '1202' in code else '12 '; real = sorted(x for k, s, x in new if s.startswith(want)); missed += not real      # the plug swap must be found by section 12 itself
        print(f"{'found ' if real else 'MISSED'} {text} ({bd} {ref} = {code}): {len(new)} FAIL or WARN" + (f', for example "{next((x for x in real if "contact" in x or "plating" in x), real[0])}"' if real else ''))
    print(f'{len(FAULTS) + len(PART_FAULTS)} faults, {missed} missed'); return missed


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--root', default=os.path.dirname(HERE)); ap.add_argument('--connections', default=os.path.join(HERE, 'connections.yaml'))
    ap.add_argument('--spec', default=os.path.join(HERE, '..', '..', 'spec', 'spec.yaml')); ap.add_argument('--sch', action='store_true'); ap.add_argument('--selftest', action='store_true')
    ap.add_argument('--json'); ap.add_argument('-v', '--verbose', action='store_true')
    o = ap.parse_args(); t = time.time()
    data = yaml.safe_load(open(o.connections, encoding='utf-8')); spec = yaml.safe_load(open(o.spec, encoding='utf-8'))
    for c in data['connections']:
        for p in c['pins']: p['a'], p['b'] = str(p['a']), str(p['b'])
    N = Net(data, o.root)
    if o.selftest: return 1 if self_test(N, spec) else 0
    R = run(N, spec); check_harness(N, R, os.path.join(HERE, '..', '..', 'mechanical', 'cable', 'cable.py'))
    if o.sch: check_sch(N, R, o.root)
    for k, s, x in R.rows:
        if k == 'SECTION': print(f"\n{x}: {R.count('ok', s)} ok, {R.count('FAIL', s)} FAIL, {R.count('WARN', s)} WARN")
        elif k != 'ok' or o.verbose: print(f'  {k:4} {x}')
    f, w = R.count('FAIL'), R.count('WARN')
    print(f"\n{len(data['connections'])} connections, {sum(len(c['pins']) for c in data['connections'])} contacts listed. {R.count('ok')} ok, {f} FAIL, {w} WARN, {time.time() - t:.1f} s")
    if o.json: json.dump([dict(result=k, section=s, text=x) for k, s, x in R.rows if k != 'SECTION'], open(o.json, 'w'), indent=1)
    return 1 if f else 0


if __name__ == '__main__':
    sys.exit(main())
