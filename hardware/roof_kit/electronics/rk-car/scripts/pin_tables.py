#!/usr/bin/env python3
"""Fill the pin and length tables of DESIGN.md from the netlist and from verification/lengths.json.

usage: pin_tables.py <rk-car.net>          the netlist is an S-expression export of kicad-cli
Every table sits between "<!-- begin NAME -->" and "<!-- end NAME -->". Text outside the marks is not touched.
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f'{HERE}/../tools')
from kigen.sexp import kid, kids, loads                                              # noqa: E402

RAILS = {'GND', '+3V3', '+5V', '+1V8', '+12V', '+3V3_AON', '+5V_AON', 'VCC', 'SYS_VIN_HV'}
SERIES = re.compile(r'(R_0R|R_10R|R_22R|R_27R|R_33R|R_100R|C_100n|C_220n)_')


class Netlist:
    def __init__(self, path):
        tree = loads(open(path).read())
        self.value, self.dnp, self.pin, self.fn, self.net = {}, set(), {}, {}, {}
        for c in kids(kid(tree, 'components'), 'comp'):
            ref = str(kid(c, 'ref')[1])
            self.value[ref] = str(kid(c, 'value')[1])
            if any(str(kid(p, 'name')[1]) == 'dnp' for p in kids(c, 'property')):
                self.dnp.add(ref)
        for n in kids(kid(tree, 'nets'), 'net'):
            name = str(kid(n, 'name')[1])
            self.net[name] = []
            for x in kids(n, 'node'):
                k = (str(kid(x, 'ref')[1]), str(kid(x, 'pin')[1]))
                f = kid(x, 'pinfunction')
                self.net[name].append(k)
                self.pin[k] = name
                self.fn[k] = re.sub(rf'_{re.escape(k[1])}$', '', str(f[1])) if f else ''

    def module(self, name, seen=()):
        """Module pins that a net reaches, also through fitted series resistors and capacitors."""
        if name in RAILS:
            return []
        out = [f'{p} {self.fn[(r, p)]}' for r, p in self.net[name] if r == 'J1']
        if out or len(seen) > 2:
            return [(o, seen) for o in out]
        for r, p in self.net[name]:
            if r in self.dnp or r in seen or not SERIES.match(self.value[r]):
                continue
            for k in [k for k in self.pin if k[0] == r and k[1] != p]:
                out += self.module(self.pin[k], seen + (r,))
        return out

    def near(self, name):
        """Name and part of the first named net behind a fitted 0 ohm link, for nets without a name of their own."""
        for r, p in self.net[name]:
            if r not in self.dnp and SERIES.match(self.value[r]):
                for k in [k for k in self.pin if k[0] == r and k[1] != p]:
                    if clean(self.pin[k]):
                        return clean(self.pin[k]), r
        return '', ''

    def parts(self, name):
        if name in RAILS:
            return []
        return sorted({r for r, _ in self.net[name] if r[0] in 'UQY' and r not in self.dnp and 'TPD4E' not in self.value[r]})


def clean(name):
    name = name.replace('{slash}', '/').replace('~{', '/').replace('{', '').replace('}', '')
    if name.startswith('Net-('):
        return ''
    if '/' not in name:
        return name
    m = re.match(r'/[^/]*/(.*)', name)
    return m[1] if m else name


def key(p):
    m = re.match(r'([A-Z]*)(\d+)$', p)
    return (m[1], int(m[2])) if m else (p, 0)


def groups(pins):
    """1, 2, 3, 5 -> '1 to 3, 5'"""
    out, run = [], []
    for p in sorted(pins, key=key) + [None]:
        if run and (p is None or key(p) != (key(run[-1])[0], key(run[-1])[1] + 1)):
            out.append(run[0] if len(run) == 1 else (f'{run[0]}, {run[-1]}' if len(run) == 2 else f'{run[0]} to {run[-1]}'))
            run = []
        if p:
            run.append(p)
    return ', '.join(out)


def pins(n, ref, only=None, extra=None):
    rows, gnd, nc = [], [], []
    for r, p in sorted((k for k in n.pin if k[0] == ref), key=lambda k: key(k[1])):
        name = n.pin[(r, p)]
        if only and p not in only:
            continue
        if name == 'GND' and not only:
            gnd.append(p)
            continue
        if name.startswith('unconnected'):
            nc.append(p)
            continue
        mod = n.module(name)
        via = ' '.join(mod[0][1]) if mod else ' '.join(n.parts(name))
        label = clean(name) or n.fn[(r, p)].replace('{', '').replace('}', '')
        if not label:
            label, part = n.near(name)
            via = via or ' '.join([part] + n.parts(next(k for k in n.net if clean(k) == label)) if label else [])
        row = [p, label, ', '.join(m for m, _ in mod), via]
        rows.append(row + ([extra.get(p, '')] if extra else []))
    head = ['Pin', 'Net', 'Module pin', 'Series parts or connected chip'] + (['Net on RK-NET'] if extra else [])
    if gnd:
        rows.append([groups(gnd), 'GND', '', ''])
    if nc:
        rows.append([groups(nc), 'not connected', '', ''])
    return table(head, rows)


def table(head, rows):
    return '\n'.join(['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)] + ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows])


def lengths(select):
    d = json.load(open(f'{HERE}/verification/lengths.json'))['pairs']
    rows = []
    for p in d:
        name = clean(p['pair'])
        if select(p, name):
            layers = ', '.join(f'{l.replace(".Cu", "")} {mm:.0f}' for l, mm in sorted(p['layers'].items(), key=lambda x: -x[1]) if mm >= 0.5)
            rows.append([name, f"{p['p_mm']:.2f}", f"{p['n_mm']:.2f}", f"{p['skew_mm']:.3f}", max(p['vias']), layers])
    return table(['Pair', 'Plus, mm', 'Minus, mm', 'Skew, mm', 'Vias per line', 'Length per layer, mm'], rows)


def main():
    n = Netlist(sys.argv[1])
    used = {}
    path = f'{HERE}/../rk-net/j1_signals.py'
    if os.path.exists(path):
        scope = {}
        exec(open(path).read(), scope)
        used = {p: net for net, ps, _ in scope['SIGNALS'] for p in ps}
    t = {r: pins(n, r) for r in ('J2', 'J10', 'J11', 'J12', 'J13', 'J3', 'J7')}
    if used:
        t['J18'] = pins(n, 'J18', set(used), used)
    t['CSI lengths'] = lengths(lambda p, s: 'CSI' in p['cls'])
    t['PCIe and SFI lengths'] = lengths(lambda p, s: ('PCIE' in p['cls'] or 'SFI' in p['cls']) and p['p_mm'] > 1)
    t['USB lengths'] = lengths(lambda p, s: 'USB' in p['cls'] and p['p_mm'] > 40)
    f = f'{HERE}/DESIGN.md'
    s = open(f).read()
    for name, body in t.items():
        s, c = re.subn(rf'(<!-- begin {name} -->\n).*?(<!-- end {name} -->)', lambda m: m[1] + body + '\n' + m[2], s, flags=re.S)
        print(f'{name}: {body.count(chr(10)) - 1} rows, {"written" if c else "NO MARK IN DESIGN.md"}')
    open(f, 'w').write(s)


if __name__ == '__main__':
    main()
