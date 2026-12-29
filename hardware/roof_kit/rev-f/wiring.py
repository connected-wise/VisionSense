"""Loads, wires and plugs of revision F. Checks the wires and writes the tables of wiring.md.   python wiring.py [--write]

Exit code 1 when a wire, contact, fuse or the converter is loaded too much. ASSUMED: no value of the maker was found.
"""
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RHO = .0175 * 1.16                      # ohm mm2/m, copper at 60 C
LIMIT = {.22: 3, .35: 5, .5: 7, .75: 10, 1.0: 13, 1.5: 17, 2.5: 24, 4.0: 32}      # A, one wire in a bundle at 60 C, thin wall automotive wire
CONVERTER = dict(watt=360, eff=.93, low=9.0, high=20.0)          # bought, 12 to 24 V, 15 A. Efficiency ASSUMED
BATTERY = (10.5, 13.5)                  # V at the battery: lowest with full load, normal
CAR = dict(length=5.0, mm2=4.0, wires=2)         # car cable, each pole. Contacts of the car plug take 25 A
CONTACT = 25.0

# W at the 24 V bus. normal, worst case
LOADS = {
    'T4000': [('Jetson T4000', 90, 90), ('Carrier board, memory, network', 20, 28), ('Cameras, 7 or 8', 11, 16), ('Data drive, receiver, motion sensor', 7, 10),
              ('Radars, 4, over the 12 V converter', 11, 18), ('Fans, 2', 5, 17)],
    'T5000': [('Jetson T5000', 130, 130), ('Carrier board, memory, network', 24, 32), ('Cameras, 7 or 8', 11, 16), ('Data drive, receiver, motion sensor', 7, 10),
              ('Radars, 4, over the 12 V converter', 11, 18), ('Fans, 2', 8, 17), ('Lidar', 18, 28)],
}
FUSE = {'T4000': 30, 'T5000': 40}        # A, at the battery

# no, from, to, what, mm2 or type, current of the worst case in A (None: signal), length in m, diameter in mm
CABLES = [
    ('W1', 'Battery', 'X1 on the unit', 'plus 2 x, minus 2 x', 4.0, 'car', 5.0, 14),
    ('W1', 'Fuse box of the car', 'X1', 'ignition', .5, .05, 5.0, None),
    ('W1', 'Car', 'X1', 'CAN of the car, twisted, open end', .35, None, 5.0, None),
    ('W2', 'X1', 'RF-PWR J1, J2, J3', 'plus 2 x, minus 2 x, ignition, CAN of the car', 4.0, 'car', .3, 9),
    ('W3', 'RF-PWR J4, J5', 'Converter', '12 V, plus 2 x, minus 2 x', 2.5, 'car', .45, 9),
    ('W3', 'Converter', 'RF-PWR J6', '24 V, plus and minus', 2.5, '24', .45, None),
    ('W4', 'RF-PWR J7', 'RF-IO J1', '24 V, plus and minus', 2.5, '24', .35, 8),
    ('W4', 'RF-PWR J8', 'RF-IO J2', 'CAN A and CAN of the car, two twisted pairs', .35, None, .35, None),
    ('W5', 'RF-IO J3', 'Carrier board, XT30', '24 V, plus and minus', 1.5, 'jetson', .25, None),
    ('W6 to W9', 'RF-IO J4 to J7', 'Radar front left, front right, rear left, rear right', '12 V and CAN, twisted', .35, .5, .5, 5),
    ('W10', 'RF-IO J8 and carrier board, RJ45', 'Lidar', '24 V and Ethernet, cable of the maker', .5, 1.2, .6, 5),
    ('W11, W12', 'RF-IO J9, J10', 'Fans', '24 V, speed, control', .22, .36, .2, 3),
    ('W13', 'Carrier board, USB', 'Nav box', 'USB', 'USB 2.0', None, .6, 5),
    ('W14 to W20', 'Camera board', 'Cameras', 'coax, picture and supply in one', 'coax 50 ohm', None, .6, 4),
    ('W21, W22', 'Nav box', 'Antennas', 'coax', 'coax 50 ohm', None, .5, 3),
    ('W23', 'Carrier board, RJ45', 'X2, M12', 'Ethernet into the car', 'Cat 6A', None, .4, 6),
    ('W24', 'Front panel, USB', 'Data drive', 'USB', 'USB 3.2', None, .1, 4),
    ('W25', 'Carrier board, fan plugs', 'RF-IO J11', 'control and speed of the fans', .22, None, .25, None),
    ('W26 to W28', 'RF-IO J12, J13, J14', 'Carrier board, CAN plugs', 'CAN A, CAN B, CAN of the car, twisted', .22, None, .25, None),
]

PLUGS = {
    'X1, car plug, 7 contacts of 25 A': [('1, 2', '+12 V battery, over the fuse at the battery'), ('3, 4', 'battery minus'), ('5', 'ignition'), ('6', 'CAN of the car, high'), ('7', 'CAN of the car, low')],
    'X2, M12 X-coded': [('1 to 8', 'Ethernet, 10GBASE-T, order of the standard')],
    'RF-PWR J1, J2, J4, J5, bolts M5': [('J1', '+12 V from X1'), ('J2', 'minus from X1'), ('J4', '+12 V to the converter, switched'), ('J5', 'minus to the converter')],
    'RF-PWR J3, 3 contacts': [('1', 'ignition'), ('2', 'CAN of the car, high'), ('3', 'CAN of the car, low')],
    'RF-PWR J6 and J7, 4 contacts': [('1, 2', '+24 V. J6 from the converter, J7 to the computer box'), ('3, 4', 'minus')],
    'RF-PWR J8 and RF-IO J2, 4 contacts': [('1', 'CAN A, high'), ('2', 'CAN A, low'), ('3', 'CAN of the car, high'), ('4', 'CAN of the car, low')],
    'RF-IO J1, 4 contacts': [('1, 2', '+24 V'), ('3, 4', 'minus')],
    'RF-IO J3, 2 contacts': [('1', '+24 V to the carrier board'), ('2', 'minus')],
    'RF-IO J4 to J7, radars, 4 contacts': [('1', '+12 V'), ('2', 'minus'), ('3', 'CAN high'), ('4', 'CAN low')],
    'RF-IO J8, lidar, 2 contacts': [('1', '+24 V'), ('2', 'minus')],
    'RF-IO J9, J10, fans, 4 contacts': [('1', 'minus'), ('2', '+24 V'), ('3', 'speed'), ('4', 'control')],
    'RF-IO J11, 4 contacts': [('1', 'minus'), ('2', 'speed of fan 1'), ('3', 'speed of fan 2'), ('4', 'control')],
    'RF-IO J12, J13, J14, to the CAN plugs of the carrier board, 2 contacts': [('1', 'CAN high. J12: CAN A, J13: CAN B, J14: CAN of the car'), ('2', 'CAN low')],
}
bad = []


def ok(cond, text):
    print(('ok   ' if cond else 'FAIL ') + text)
    bad.extend([] if cond else [text])


def battery(m, v):
    """Current from the battery and voltage at the unit for the worst case, converter as a load of constant power."""
    p = sum(w for *_, w in LOADS[m]) / CONVERTER['eff'] + 2          # 2 W for the switch, the shunt and the board
    r = 2 * CAR['length'] * RHO / CAR['mm2'] / CAR['wires'] + .003    # .003: fuse, plugs
    i = p / v
    for _ in range(30):
        i = p / (v - r * i)
    return i, v - r * i


def current(kind):
    return {'car': battery('T5000', BATTERY[0])[0] / 2 * 1.2, '24': sum(w for *_, w in LOADS['T5000']) / 24, 'jetson': sum(w for *_, w in LOADS['T5000'][:4]) / 24}.get(kind, kind)


def check():
    for m, rows in LOADS.items():
        p = sum(w for *_, w in rows)
        i, u = battery(m, BATTERY[0])
        ok(p < .8 * CONVERTER['watt'], f"{m}: {p} W at 24 V in the worst case, {100 * p / CONVERTER['watt']:.0f} % of the converter")
        ok(i < .8 * FUSE[m], f'{m}: {i:.1f} A from the battery at {BATTERY[0]} V, fuse {FUSE[m]} A. Normal: {battery(m, BATTERY[1])[0]:.1f} A at most')
        ok(u - .2 > CONVERTER['low'], f'{m}: {u:.2f} V at the unit with the battery at {BATTERY[0]} V')
    ok(FUSE['T5000'] < 1.3 * LIMIT[CAR['mm2']], 'one wire of the car cable alone carries the current that the fuse lets through')
    i = battery('T5000', BATTERY[0])[0]
    ok(.6 * i < .8 * CONTACT, f'worst contact of the car plug with 60 % of the current: {.6 * i:.1f} A of {CONTACT:.0f} A')
    for n, a, b, what, mm2, c, l, _ in CABLES:
        c = current(c)
        if c is not None:
            ok(c < .8 * LIMIT[mm2], f'{n}, {what}: {c:.1f} A in {mm2} mm2, {200 * c * l * RHO / mm2 / (12 if mm2 == 4.0 else 24):.1f} % drop')


def table(head, rows):
    return '\n'.join(['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)] + ['| ' + ' | '.join(str(v) for v in r) + ' |' for r in rows])


def tables():
    names = [r[0] for r in LOADS['T5000']]
    get = lambda m, n, k: next((str(r[k]) for r in LOADS[m] if r[0] == n or (n.startswith('Jetson') and r[0].startswith('Jetson'))), '')
    load = [[n.replace(' T5000', ''), get('T4000', n, 1), get('T4000', n, 2), get('T5000', n, 1), get('T5000', n, 2)] for n in names]
    s = [str(sum(r[k] for r in LOADS[m])) for m in ('T4000', 'T5000') for k in (1, 2)]
    load.append(['**Sum at 24 V**'] + [f'**{v}**' for v in s])
    load.append(['Current from the battery at 13.5 V, worst case', '', f"{battery('T4000', 13.5)[0]:.0f} A", '', f"{battery('T5000', 13.5)[0]:.0f} A"])
    load.append(['Current at 10.5 V, worst case', '', f"{battery('T4000', 10.5)[0]:.0f} A", '', f"{battery('T5000', 10.5)[0]:.0f} A"])
    load.append(['Fuse at the battery', '', f"{FUSE['T4000']} A", '', f"{FUSE['T5000']} A"])
    cab = [[n, a, b, w, f'{m} mm²' if not isinstance(m, str) else m, '' if c is None else f'{current(c):.1f} A' if current(c) >= .1 else 'below 0.1 A', f'{l:g} m'] for n, a, b, w, m, c, l, _ in CABLES]
    plug = '\n\n'.join(f'**{k}**\n\n' + table(['Contact', 'Signal'], v) for k, v in PLUGS.items())
    return {'loads': table(['Load in W', 'T4000 normal', 'T4000 worst', 'T5000 and lidar normal', 'T5000 and lidar worst'], load),
            'cables': table(['No.', 'From', 'To', 'What', 'Wire', 'Worst current in one wire', 'Length'], cab), 'plugs': plug}


if __name__ == '__main__':
    check()
    if '--write' in sys.argv:
        f = HERE / 'wiring.md'
        s = f.read_text()
        for k, t in tables().items():
            s, n = re.subn(rf'(<!-- {k} -->\n).*?(<!-- end {k} -->)', lambda m: m[1] + t + '\n' + m[2], s, flags=re.S)
            assert n == 1, k
        f.write_text(s)
    print('FAILED' if bad else 'all wires and fuses fit')
    sys.exit(bool(bad))
