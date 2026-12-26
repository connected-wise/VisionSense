#!/usr/bin/env python3
"""Every wire of the inside harness against the boards: contact, net, voltage and direction at both ends, plug, plating, wire size.

    python3 check_wires.py            table and result, exit code 1 with an error
    python3 check_wires.py --test     puts known mistakes into the wire table and shows that each one is found

The wires come from PINS and W in cable.py. The nets are read here from the .kicad_pcb files of the boards, the order codes of the headers from the parts lists in fab/.
electronics/tests/connections.yaml is not used, so this is a second check of the same cables. Only file contents are compared. No cable was made or measured.
"""
import copy
import csv
import re
import sys
from pathlib import Path

import cable as C

HERE = Path(__file__).resolve().parent
KIT = HERE.parents[1]
BOARDS = {'RK-CAR': 'rk-car', 'RK-NET': 'rk-net', 'RK-PWR': 'rk-pwr', 'RK-NAV': 'rk-nav', 'RK-CAM4-A': 'rk-cam4', 'RK-CAM4-B': 'rk-cam4'}

# what a net at a plug is, seen from its board: pattern, signal, volts, role. Written from the DESIGN.md files of the boards.
# out: the board feeds the wire. in: the wire feeds the board. io: both ways
NETS = [
    ('*', r'GND|CHASSIS', 'ground', 0, 'gnd'),
    ('*', r'unconnected-.*', 'open', None, 'open'),
    ('RK-PWR', r'VBAT_RAW', 'battery +', 12, 'in'),
    ('RK-PWR', r'VCAR', '23.5 V bus', 23.5, 'out'), ('RK-CAR', r'VCC_IN', '23.5 V bus', 23.5, 'in'),
    ('RK-PWR', r'\+V_CAM0', '12 V cameras A', 12, 'out'), ('RK-PWR', r'\+V_CAM1', '12 V cameras B', 12, 'out'),
    ('RK-CAM4-A', r'.*DC_UNFUSED', '12 V cameras A', 12, 'in'), ('RK-CAM4-B', r'.*DC_UNFUSED', '12 V cameras B', 12, 'in'),
    ('RK-PWR', r'\+V_LIDAR0', 'lidar supply', 23.5, 'out'),
    *[('RK-PWR', rf'\+V_RADAR{i}', f'supply R{i}', 23.5, 'out') for i in range(5)],
    ('RK-PWR', r'\+V_FAN[01]', 'fan supply', 23.5, 'out'), ('RK-PWR', r'TACH[01]_J', 'tacho', 5, 'in'), ('RK-PWR', r'PWM[01]_J', 'PWM', 5, 'out'),
    ('RK-CAR', r'.*FAN_VDD', 'fan supply', 12, 'out'), ('RK-CAR', r'.*FAN_TACH_5V', 'tacho', 5, 'in'), ('RK-CAR', r'.*FAN_PWM_5V', 'PWM', 5, 'out'),
    ('RK-PWR', r'VSTBY', 'VSTBY', 5, 'out'), ('RK-PWR', r'SVC_CAN_H', 'SVC_CAN_H', 5, 'io'), ('RK-PWR', r'SVC_CAN_L', 'SVC_CAN_L', 5, 'io'),
    ('RK-PWR', r'ESTOP_OUT', 'ESTOP_OUT', 5, 'out'), ('RK-PWR', r'ESTOP_RET', 'ESTOP_RET', 5, 'in'), ('RK-PWR', r'PWR_EN_J', 'PWR_EN', 5, 'in'), ('RK-PWR', r'IGN_J', 'IGN_SENSE', 12, 'in'),
    ('RK-PWR', r'MOTION_A', 'motion permitted A', 60, 'io'), ('RK-PWR', r'MOTION_B', 'motion permitted B', 60, 'io'),
    ('RK-PWR', r'UART_3V3', '3.3 V reference', 3.3, 'out'), ('RK-NET', r'SVC_3V3', '3.3 V reference', 3.3, 'open'),
    ('RK-PWR', r'UART_TX_J', 'SUP_TX', 3.3, 'out'), ('RK-NET', r'SUP_TX_3V3', 'SUP_TX', 3.3, 'in'), ('RK-PWR', r'UART_RX_J', 'SUP_RX', 3.3, 'in'), ('RK-NET', r'SUP_RX_3V3', 'SUP_RX', 3.3, 'out'),
    *[('RK-NET', rf'RADAR{i}_CAN{x}', f'R{i} CAN_{x}', 5, 'io') for i in range(5) for x in 'HL'],
    *[('RK-NET', rf'L2{x}_{p}', f'D{x}{"+" if p == "P" else "-"}', 0, 'io') for x in 'ABCD' for p in 'PN'],
    ('RK-NET', r'\+12V_NAV', '12 V RK-NAV', 12, 'out'), ('RK-NAV', r'\+12V', '12 V RK-NAV', 12, 'in'),
    *[('RK-NET', rf'NAV_{x}_{p}', f'{x}_{p}', 5, 'out' if x == 'RX' else 'in') for x in ('TX', 'RX', 'PPS', 'FSYNC') for p in 'PN'],
    *[('RK-NAV', rf'{x}_{p}', f'{x}_{p}', 5, 'in' if x == 'RX' else 'out') for x in ('TX', 'RX', 'PPS', 'FSYNC') for p in 'PN'],
    ('RK-NET', r'FSYNC_[AB]', 'FSYNC', 3.3, 'out'), ('RK-CAM4-.', r'.*FSYNC_IN', 'FSYNC', 3.3, 'in'),
    ('RK-CAM4-.', r'.*PoC[A-D]', 'video and camera supply', 12, 'out'),
    ('RK-NAV', r'RF_(MAIN|HEAD)', 'GNSS and antenna supply', 3.3, 'out'),
    ('RK-CAR', r'.*USBC0_VBUS', 'USB VBUS', 5, 'in'), ('RK-CAR', r'.*USBC0_D_P', 'USB D+', 3.3, 'io'), ('RK-CAR', r'.*USBC0_D_N', 'USB D-', 3.3, 'io'),
]
PAIR = {'>': ('out', 'in'), '<': ('in', 'out'), '=': ('gnd', 'gnd'), 'x': ('io', 'io')}

# header on the board -> housing of the plug, plating of the header. Codes and plating: search excerpts and memory, as marked in the DESIGN.md files
HEADER = {
    '39-30-1060': ('39-01-2060', 'tin'), '50362462': ('39-01-2060', 'tin'), '105313-1102': ('105307-1202', 'tin'), '105430-1102': ('105307-1202', 'tin'),
    '105314-1104': ('105308-1204', 'tin'), '105314-1112': ('105308-1212', 'tin'), '105310-1110': ('105308-1210', 'tin'), '105310-2210': ('105308-2210', 'gold'),
    '43045-0800': ('43025-0800', 'tin'), '43045-0200': ('43025-0200', 'tin'), 'SM04B-SRSS-TB(LF)(SN)': ('SHR-04V-S', 'tin'), 'BM04B-SRSS-TB(LF)(SN)': ('SHR-04V-S', 'tin'),
    '0533980471': ('51021-0400', 'tin'), '09452812561': ('09451812580XL', 'gold'),
}
WAYS = {'39-01-2060': 6, '105307-1202': 2, '105308-1204': 4, '105308-1212': 12, '105308-1210': 10, '105308-2210': 10, '43025-0800': 8, '43025-0200': 2, 'SHR-04V-S': 4, '51021-0400': 4, '09451812580XL': 10}
CONTACT = {  # contact -> housings, thinnest and thickest wire (AWG), plating. EX: search excerpts of dealer listings
    '45750-3111': ('39-01-2060', 16, 16, 'tin'), '105300-2100': ('1053', 22, 20, 'tin'), '105300-1100': ('1053', 26, 24, 'tin'), '105300-1200': ('1053', 26, 24, 'gold'), '105300-2200': ('1053', 22, 20, 'gold'),
    '43030-0007': ('43025', 24, 20, 'tin'), 'SSH-003T-P0.2-H': ('SHR', 32, 28, 'tin'), '50079-8000': ('51021', 28, 26, 'tin'), '50058-8000': ('51021', 32, 28, 'tin'),
}
SPEC = {  # line of spec.yaml -> plugs, first and last net of its "pins" text
    'bus_carrier': 'W5', 'cam_power': 'W6a', 'lidar_power': 'W7', 'radar_power': 'W9p', 'fans': 'W10a', 'control': 'W3a', 'service_uart': 'W13', 'nav': 'W11', 'fsync': 'W12a',
}


# ------------------------------------------------------------------ boards
def parse(text):
    """KiCad file to nested lists."""
    stack, cur = [], []
    for m in re.finditer(r'"((?:[^"\\]|\\.)*)"|([()])|([^\s()"]+)', text):
        q, p, w = m.groups()
        if p == '(':
            stack.append(cur); cur = []
        elif p == ')':
            done, cur = cur, stack.pop(); cur.append(done)
        else:
            cur.append(q if q is not None else w)
    return cur[0]


def footprints(name):
    """ref -> {pad number: set of nets}. Only the plugs, the rest of the file is not needed."""
    text = (KIT / 'electronics' / name / f'{name}.kicad_pcb').read_text(encoding='utf-8')
    out = {}
    for m in re.finditer(r'^[ \t]{0,2}\(footprint ', text, re.M):
        i, depth, k, quoted = m.end(), 1, m.end(), False
        while depth:
            c = text[k]
            if c == '"' and text[k - 1] != '\\':
                quoted = not quoted
            elif not quoted:
                depth += (c == '(') - (c == ')')
            k += 1
        t = text[i:k]
        ref = re.search(r'\(property "Reference" "([^"]+)"', t)
        if ref and re.fullmatch(r'J\d+', ref[1]):
            pads = {}
            for x in parse('(' + t):
                if isinstance(x, list) and x and x[0] == 'pad' and x[1]:
                    net = next((y[-1] for y in x if isinstance(y, list) and y[0] == 'net'), 'unconnected-none')
                    pads.setdefault(x[1], set()).add(net)
            out[ref[1]] = pads
    return out


def codes(name):
    with open(KIT / 'electronics' / name / 'fab' / f'{name}-bom.csv', newline='', encoding='utf-8-sig') as f:
        return {r: x['MPN'].strip() for x in csv.DictReader(f) for r in x['References'].split()}


def load():
    b = {}
    for n in set(BOARDS.values()):
        b[n] = footprints(n), codes(n)
    return {n: b[d] for n, d in BOARDS.items()}


def end(text):
    """Board and plug in a text of the wire table."""
    m = re.search(r'\b(RK-(?:CAR|NET|PWR|NAV|CAM4-[AB])) (J\d+)\b', text)
    return (m[1], m[2]) if m else None


def meaning(board, net):
    for b, p, *rest in NETS:
        if re.fullmatch(b if b != '*' else '.*', board) and re.fullmatch(p, net):
            return rest
    return None


# ------------------------------------------------------------------ checks
def check(W, PINS, B):
    """List of lines (wire, contacts, nets, volts, direction, error)."""
    out = []
    plugs = {}
    for n, w in W.items():
        ends = end(w[0]), end(w[1])
        if n not in PINS:
            out.append((n, '', '', '', C.NO_PINS.get(n, ''), '' if n in C.NO_PINS else 'no list of contacts'))
            continue
        used = {0: set(), 1: set()}
        for p, q, sig, v, d in PINS[n]:
            err, nets = [], []
            for i, (e, c) in enumerate(zip(ends, (p, q))):
                if not e:
                    nets.append('')
                    continue
                pads = B[e[0]][0][e[1]]
                if 'not connected' in c:
                    used[i].update(re.findall(r'^\d+', c))
                    nets.append('(no wire here)')
                    continue
                name = {'centre': '1', 'screen': '2', 'shell': 'SH'}.get(c, c)
                for k in name.split():
                    used[i].add(k)
                    net = '/'.join(sorted(pads.get(k, {'no such contact'})))
                    m = meaning(e[0], net)
                    if net == 'no such contact':
                        err.append(f'{e[0]} {e[1]} has no contact {k}')
                    elif m is None:
                        err.append(f'{e[0]} {e[1]}.{k}: net {net} is not in the list of this script')
                    elif sig == '-':                                     # no wire: nothing to compare
                        pass
                    else:
                        want = 'ground' if sig == 'screen' else sig
                        if m[0] != want:
                            err.append(f'{e[0]} {e[1]}.{k} is {m[0]}, the wire is {want}')
                        if m[1] != v:
                            err.append(f'{e[0]} {e[1]}.{k} has {m[1]} V, the wire {v} V')
                        if m[2] != PAIR[d][i]:
                            err.append(f'{e[0]} {e[1]}.{k} is "{m[2]}", the wire needs "{PAIR[d][i]}"')
                nets.append(net)
            out.append((n, f'{p} to {q}', ' to '.join(x or 'outside the boards' for x in nets) if sig != '-' else 'no wire', v if sig != '-' else '', {'>': '->', '<': '<-', '=': 'return', 'x': '<->'}.get(d, ''), '; '.join(err)))
        for i, e in enumerate(ends):
            if not e:
                continue
            pads, mpn = B[e[0]][0][e[1]], B[e[0]][1].get(e[1], '')
            code, err = w[4 + i], []
            plugs.setdefault(e, []).append(n)
            if mpn in HEADER:
                house, plate = HEADER[mpn]
                if house not in code:
                    err.append(f'{mpn} on the board takes {house}, the table says {code}')
                left = {k for k in pads if k.isdigit()} - used[i]
                if left:
                    err.append(f'contacts not in the table: {", ".join(sorted(left, key=int))}')
                if len({k for k in pads if k.isdigit()}) != WAYS[house]:
                    err.append(f'{house} has {WAYS[house]} contacts, the board {len(pads)}')
                m = re.search(r' with (\S+?)(,|$)', code)
                if m:
                    c = CONTACT.get(m[1])
                    if not c:
                        err.append(f'contact {m[1]} is not in the list of this script')
                    else:
                        if not house.startswith(c[0]):
                            err.append(f'{m[1]} does not fit {house}')
                        if c[3] != plate:
                            err.append(f'{m[1]} is {c[3]}, the header {mpn} is {plate}')
                        g = re.search(r'(\d+)(?: to (\d+))? AWG', w[2])
                        for a in {int(x) for x in g.groups() if x}:
                            if not c[2] <= a <= c[1]:
                                err.append(f'{m[1]} is for {c[2]} to {c[1]} AWG, the wire has {a}')
                elif 'XL' not in code:
                    err.append('no contact named')
                text = f'header {mpn}, plug {code}'
            else:
                text = f'{mpn or "no order code"}, plug {code}: not a crimp plug of this list'
            out.append((n, f'{e[0]} {e[1]}', text, '', '', '; '.join(err)))
    for e, v in plugs.items():
        if len(v) > 1:
            out.append((' '.join(v), f'{e[0]} {e[1]}', 'two cables on one plug', '', '', 'two cables on one plug'))
    return out


def outside():
    """README, section 4, and spec.yaml against the same wires."""
    out = []
    text = (HERE / 'README.md').read_text(encoding='utf-8')
    want = {p: q for p, q, *_ in C.PINS['W3a']}
    for s, pin in re.findall(r'^\| (S\d+) \| 22D \|[^|]*\| J11 pin (\d) \|', text, re.M):
        ok = any(s in p.replace(' and ', ' ').split() and q == pin for p, q in want.items())
        out.append(('W3a', f'README, {s}', f'J11 pin {pin}', '', '', '' if ok else 'README and wire table differ'))
    try:
        import yaml
    except ImportError:
        return out + [('spec', '', 'not compared, no yaml module', '', '', '')]
    spec = yaml.safe_load((KIT / 'spec' / 'spec.yaml').read_text(encoding='utf-8'))
    same = {'23V5': '23.5 V bus', '12V': '12 V', 'V_LIDAR': 'lidar supply', 'V_FAN': 'fan supply', 'TACH': 'tacho', 'GND': 'ground', 'FSYNC': 'FSYNC'}
    for key, n in SPEC.items():
        line, rows, bad = spec['interfaces'][key], {}, []
        for part in line['pins'].split(', '):
            m = re.match(r'(\d+)(?:-(\d+))? \+?(\S+)', part)
            for k in range(int(m[1]), int(m[2] or m[1]) + 1):
                rows[str(k)] = m[3].split('.')[0]
        i = 0
        for p in C.PINS[n]:
            c = p[1] if n == 'W3a' else p[0]
            got, sig = rows.get(c, 'missing'), p[2]
            if got in ('open', 'not') or sig == '-':
                ok = sig == '-' or got not in ('open', 'not')
            else:
                w = same.get(got, got)
                ok = w in sig or (sig == 'screen' and w == 'ground') or (got.startswith('V_RADAR') and sig.startswith('supply R'))
            i += 1
            if not ok:
                bad.append(f'{c}: spec {got}, wire {sig}')
        house = re.search(r'plug (\S+?)\)', line['connector'])
        if house and not any(house[1] in x for x in C.W[n][4:6]):
            bad.append(f'plug {house[1]} is not in the wire table')
        out.append((n, f'spec.yaml {key}', line['pins'][:60], '', '', '; '.join(bad)))
    w = spec['power']['battery_wiring']
    ok = (w.get('max_length_m'), w.get('max_loop_uh'), spec['power']['battery_fuse_a']) == (C.LIMIT, C.L_LIMIT, dict(T4000=40, T5000=50)) and all('two 8 AWG' in w[k] for k in ('inside_kit', 'to_battery'))
    out.append(('W1a W1b', 'spec.yaml battery_wiring', f'{C.LIMIT:g} m, {C.L_LIMIT:g} uH, 40 A and 50 A', '', '', '' if ok else 'spec and cable.py differ'))
    return out


# ------------------------------------------------------------------ known mistakes
def mistakes(B):
    """Every line: name, change, wire that must show an error."""
    def swap(n, a, b):
        def f(W, P):
            r = P[n]
            i, j = [next(k for k, x in enumerate(r) if x[0] == c) for c in (a, b)]
            r[i], r[j] = (r[i][0], *r[j][1:]), (r[j][0], *r[i][1:])
        return f

    def text(n, k, new):
        def f(W, P):
            W[n] = tuple(new if i == k else x for i, x in enumerate(W[n]))
        return f
    todo = [
        ('W7 with plus on contact 1 (as in the older lists)', swap('W7', '1', '2'), 'W7'),
        ('W7 with the plug 105307-1202 of the cameras', text('W7', 4, '105307-1202 with 105300-2100'), 'W7'),
        ('W9p with the 2 x 5 plug', text('W9p', 4, '105308-1210 with 105300-2100'), 'W9p'),
        ('W9p, supply and ground of R4 exchanged', swap('W9p', '5', '10'), 'W9p'),
        ('W11 with the black tin plug', text('W11', 4, '105308-1210 with 105300-1100'), 'W11'),
        ('W11 with tin contacts in the natural plug', text('W11', 5, '105308-2210 with 105300-1100'), 'W11'),
        ('W11, TX and RX exchanged at one end', swap('W11', '3', '5'), 'W11'),
        ('W5, plus and ground exchanged', swap('W5', '1', '4'), 'W5'),
        ('W6a, plus and ground exchanged', swap('W6a', '1', '2'), 'W6a'),
        ('W10a, plus and ground exchanged', swap('W10a', '1', '2'), 'W10a'),
        ('W17 with contact 50058-8000 on 26 AWG', text('W17', 4, '51021-0400 with 50058-8000'), 'W17'),
        ('W17, plus and ground exchanged', swap('W17', '1', '2'), 'W17'),
        ('W13, SUP_TX and SUP_RX exchanged', swap('W13', '2', '3'), 'W13'),
        ('W8 with contact 2 and 4 exchanged', swap('W8', '2', '4'), 'W8'),
        ('W1a on the ground terminal', text('W1a', 1, 'RK-PWR J101 (battery +)'), 'W1a'),
    ]
    bad = 0
    for name, f, wire in todo:
        W, P = dict(C.W), copy.deepcopy(C.PINS)
        f(W, P)
        e = [r for r in check(W, P, B) if r[5] and wire in r[0].split()]
        bad += not e
        print(f'{"found    " if e else "NOT FOUND"} {name}: {e[0][5] if e else ""}')
    print(f'{len(todo) - bad} of {len(todo)} mistakes found')
    return bad


def main():
    B = load()
    if '--test' in sys.argv:
        return mistakes(B)
    rows = check(C.W, C.PINS, B) + outside()
    for n, a, b, v, d, e in rows:
        print(f'{"ERROR" if e else "ok   "} {n:8s} {a:34s} {b:58s} {(str(v) + " V") if v != "" else "":7s} {d}' + (f'  <-- {e}' if e else ''))
    bad = sum(bool(r[5]) for r in rows)
    print(f'{len(rows) - bad} lines right, {bad} wrong')
    return bad


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
