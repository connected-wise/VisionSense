"""Check that RK-NET J1 mates with the carrier connector J18, pad by pad.

  python check_mating.py            compare the finished rk-net.kicad_pcb with the carrier board file and the expected signal list
  python check_mating.py --dump     read J18 from the carrier board file and write j18_carrier.json (used by rk_net.py)

Both boards are read as KiCad S-expressions with a small parser, so no KiCad installation is needed.
The carrier file is the Antmicro Jetson AGX Thor baseboard. Set CARRIER_PCB if it lives somewhere else, or to check against RK-CAR:
  CARRIER_PCB=../rk-car/rk-car.kicad_pcb python check_mating.py
Exit code 0 means every check passed.
"""
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CARRIER = os.environ.get('CARRIER_PCB', '/home/user/antmicro/jetson-agx-thor-baseboard/jetson-agx-thor-baseboard.kicad_pcb')
RKNET = os.path.join(HERE, 'rk-net.kicad_pcb')
TABLE = os.path.join(HERE, 'j18_carrier.json')
OFFSET = (46.0, 72.0)            # RK-NET corner in carrier coordinates, spec.yaml board_layout_in_carrier_coords
SHEET = (100.0, 60.0)            # kigen draws the board corner at this sheet position
TOL = 0.05                       # mm


def tokens(text):
    for m in re.finditer(r'"((?:[^"\\]|\\.)*)"|([()])|([^\s()"]+)', text):
        if m.group(2):
            yield m.group(2)
        else:
            yield ('s', m.group(1) if m.group(1) is not None else m.group(3))


def blocks(text, head):
    """Top level (head ...) forms of a KiCad file as nested lists."""
    i = 0
    while True:
        m = re.compile(r'\n\s*(?=\(' + head + r'\s)').search(text, i)       # KiCad may or may not indent the file
        if not m:
            return
        i = m.end() - 2
        j, depth, q = i + 2, 0, False
        while True:
            c = text[j]
            if q:
                if c == '\\':
                    j += 1
                elif c == '"':
                    q = False
            elif c == '"':
                q = True
            elif c == '(':
                depth += 1
            elif c == ')':
                depth -= 1
                if depth == 0:
                    break
            j += 1
        stack = [[]]
        for t in tokens(text[i + 2:j + 1]):
            if t == '(':
                stack.append([])
            elif t == ')':
                f = stack.pop(); stack[-1].append(f)
            else:
                stack[-1].append(t[1])
        yield stack[0][0]
        i = j


def kid(f, name):
    return next((x for x in f if isinstance(x, list) and x and x[0] == name), None)


def connector(path, ref):
    """{pad: (x, y, net)} plus footprint name and layer."""
    text = open(path, encoding='utf-8').read()
    for f in blocks(text, 'footprint'):
        if not any(isinstance(p, list) and p[:3] == ['property', 'Reference', ref] for p in f):
            continue
        at = [float(v) for v in kid(f, 'at')[1:4]] + [0.0]
        a = math.radians(at[2])
        pads = {}
        for p in f:
            if isinstance(p, list) and p[0] == 'pad' and p[1]:
                x, y = float(kid(p, 'at')[1]), float(kid(p, 'at')[2])
                n = kid(p, 'net')
                pads[p[1]] = (at[0] + x * math.cos(a) + y * math.sin(a), at[1] - x * math.sin(a) + y * math.cos(a), n[-1] if n else '')
        return pads, f[1], kid(f, 'layer')[1]
    raise SystemExit(f'{path}: no footprint {ref}')


def short(net):
    return net.rsplit('/', 1)[-1]


def main():
    if '--dump' in sys.argv:
        pads, fp, layer = connector(CARRIER, 'J18')
        json.dump(dict(source='jetson-agx-thor-baseboard.kicad_pcb, footprint J18 (Antmicro, Apache-2.0)', footprint=fp, layer=layer,
                       pads={k: [round(v[0], 4), round(v[1], 4), v[2]] for k, v in sorted(pads.items())}), open(TABLE, 'w'), indent=0)
        print(f'{len(pads)} pads of J18 ({fp}, {layer}) written to {TABLE}')
        return 0
    if os.path.exists(CARRIER):
        car, cfp, clayer = connector(CARRIER, 'J18'); src = CARRIER
    else:
        t = json.load(open(TABLE)); car, cfp, clayer, src = t['pads'], t['footprint'], t['layer'], TABLE
    net, nfp, nlayer = connector(RKNET, 'J1')
    bad = []
    print(f'carrier J18: {cfp} on {clayer}, {len(car)} pads, from {src}')
    print(f'RK-NET J1:   {nfp} on {nlayer}, {len(net)} pads')
    if clayer != 'B.Cu' or nlayer != 'F.Cu':
        bad.append('the connectors must sit on the carrier underside and on the RK-NET top side')
    if set(car) != set(net):
        bad.append(f'pad names differ: {sorted(set(car) ^ set(net))[:10]}')
    worst = 0.0
    for k in sorted(set(car) & set(net)):
        e = math.hypot(net[k][0] - SHEET[0] + OFFSET[0] - car[k][0], net[k][1] - SHEET[1] + OFFSET[1] - car[k][1])
        worst = max(worst, e)
        if e > TOL:
            bad.append(f'pad {k}: {e:.3f} mm apart')
    print(f'largest pad offset: {worst * 1000:.2f} um (limit {TOL * 1000:.0f} um)')
    sys.path.insert(0, HERE)
    from j1_signals import SIGNALS
    want = {pin: (n, cn) for n, pins, cn in SIGNALS for pin in pins}
    used = {k: v[2] for k, v in net.items() if v[2] and not v[2].startswith('unconnected-')}
    ng = 0
    for pin, n in sorted(used.items()):
        c = car[pin][2]
        if n == 'GND' and pin not in want:
            ng += 1
            if short(c) != 'GND':
                bad.append(f'{pin}: RK-NET GND meets carrier net {c}')
        elif pin not in want:
            bad.append(f'{pin}: RK-NET net {n} is not in the signal list')
        elif want[pin][0] != n or short(c) != want[pin][1]:
            bad.append(f'{pin}: RK-NET {n} meets carrier {c}, expected {want[pin]}')
    for pin in want:
        if pin not in used:
            bad.append(f'{pin}: expected {want[pin][0]}, not connected on RK-NET')
    for pin, v in car.items():
        if short(v[2]) == 'GND' and used.get(pin) != 'GND':
            bad.append(f'{pin}: carrier GND is not GND on RK-NET')
    print(f'signal and power pins checked: {len(want)}, ground pins checked: {ng}, pins left open on RK-NET: {len(net) - len(used)}')
    if '-v' in sys.argv:
        for n, pins, cn in SIGNALS:
            print(f'  {",".join(pins):24s} {n:18s} {car[pins[0]][2]}')
    for x in bad:
        print('  FAIL ' + x)
    print('PASS' if not bad else f'{len(bad)} problems')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
