"""Extra checks for RK-NAV beyond ERC, DRC and the netlist comparison.

    cd hardware/roof_kit/electronics/tools
    PYTHONPATH=. /opt/avkit/venv/bin/python ../rk-nav/check_rk_nav.py

Reads spec.yaml, the board source and the generated .kicad_pcb. Prints one line per check and exits with 1 on a failure.
"""
import math
import os
import re
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from kigen import libs  # noqa: E402

libs.LOCAL = os.path.join(HERE, 'src')
import rk_nav  # noqa: E402

b = rk_nav.build()
spec = yaml.safe_load(open(os.path.join(HERE, '../../spec/spec.yaml'), encoding='utf-8'))
part = {p.ref: p for p in b.parts}
bad = 0


def check(name, ok, detail=''):
    global bad
    bad += not ok
    print(f'{"PASS" if ok else "FAIL"}  {name}{": " + str(detail) if detail != "" else ""}')


# connector J1 against spec.yaml
want = dict(re.match(r'(\d+) (\S+)', x.strip()).groups() for x in spec['interfaces']['nav']['pins'].split(','))
check('J1 pinout equals spec interfaces.nav', dict(part['J1'].nets) == want, want)
check('board size equals spec', list(b.size) == spec['boards']['RK-NAV']['size'] if 'boards' in spec else list(b.size) == [60, 60], b.size)
holes = sorted((p.at[0], p.at[1]) for p in b.parts if p.ref.startswith('H'))
check('four holes on a 50 x 50 mm square around the centre', holes == [(5, 5), (5, 55), (55, 5), (55, 55)], holes)

# receiver footprint and pins against the hardware manual rules
fp = part['U4'].fp
nums = [p.num for p in fp.pads]
check('receiver has pads 1 to 54 once and 40 ground pads', all(nums.count(str(n)) == 1 for n in range(1, 55)) and nums.count('G') == 40)
u4 = part['U4'].nets
gnd = {'1', '3', '4', '6', '11', '17', '21', '27', '34', '41', '46', '49', 'G'}
check('receiver ground pads', {k for k, v in u4.items() if v == 'GND'} == gnd)
check('internal oscillator links 47-48 and 50-51', u4['47'] == u4['48'] and u4['50'] == u4['51'])
reserved = {str(n) for n in (8, 15, 16, 18, 19, 20, 22, 23, 24, 30, 31, 32, 33, 35, 36, 37, 38)}
check('reserved receiver pads are open', not any(u4.get(n) for n in reserved))

# voltages with worst case tolerances (1 % reference, 1 % resistors)
def span(r1, r2, ref=0.8, tol=0.01):
    return ref * (1 - tol) * (1 + r1 * .99 / (r2 * 1.01)), ref * (1 + tol) * (1 + r1 * 1.01 / (r2 * .99))


lo, hi = span(11.5, 3.65)
check('+3V3A inside the receiver supply range 3.135 to 3.465 V', 3.135 < lo and hi < 3.465, f'{lo:.3f} to {hi:.3f} V')
vlo, vhi = span(40.2, 10)
check('regulator headroom above 0.4 V', vlo - hi > 0.4, f'VPRE {vlo:.3f} to {vhi:.3f} V, worst headroom {vlo - hi:.2f} V')
check('crystal critical transconductance below the 1.5 mA/V limit', rk_nav.CALC['xtal_gmcrit_ma_v'] < 1.5, f"{rk_nav.CALC['xtal_gmcrit_ma_v']:.2f} mA/V")
check('supply sense input stays below 3.3 V at the 24.4 V clamp', 24.4 / rk_nav.CALC['vin_sense_ratio'] < 3.3, f"{24.4 / rk_nav.CALC['vin_sense_ratio']:.2f} V")
check('antenna track impedance 45 to 55 ohm (calculated)', 45 < rk_nav.CALC['rf_line_ohm'] < 55, f"{rk_nav.CALC['rf_line_ohm']:.1f} ohm")

# current budget in mA on the 3.3 V rails, see DESIGN.md for the sources
A = dict(receiver=(238, 500), antennas=(30, 50), imu=(1, 2), leds=(3, 3))
D = dict(mcu=(45, 60), line_drivers=(78, 90), temp_and_leds=(5, 6), logic=(1, 2))
for i, name, limit in ((0, 'typical', 0.3), (1, 'peak', 0.3)):
    ia, idg = sum(v[i] for v in A.values()), sum(v[i] for v in D.values())
    p = (ia + idg) * 4.016e-3 / 0.85
    iin = p / 11.6
    check(f'input current {name} below 0.3 A', iin < limit, f'+3V3A {ia} mA, +3V3D {idg} mA, input {iin:.3f} A at 12 V, {iin * 12:.2f} W')

# copper in the generated board
s = open(os.path.join(HERE, 'rk-nav.kicad_pcb'), encoding='utf-8').read()
seg = re.findall(r'\(segment\s+\(start ([\d.-]+) ([\d.-]+)\)\s+\(end ([\d.-]+) ([\d.-]+)\)\s+\(width ([\d.]+)\)(?:\s+\(locked yes\))?\s+\(layer "([^"]+)"\)\s+\(net "?([^")]+)"?\)', s)
names = dict(re.findall(r'^\t\(net (\d+) "([^"]*)"\)', s, re.M))
L, W = {}, {}
for x0, y0, x1, y1, w, lay, net in seg:
    net = names.get(net, net).lstrip('/')
    L[net] = L.get(net, 0) + math.dist((float(x0), float(y0)), (float(x1), float(y1)))
    W[net] = min(W.get(net, 9), float(w))
check('board file has tracks', len(seg) > 100, len(seg))
for net, amp in (('+12V', 0.3), ('VIN_F', 0.3), ('VIN', 0.3), ('VIN_FLT', 0.3), ('VPRE', 0.7), ('+3V3A', 0.56), ('VANT', 0.05), ('+3V3D', 0.16), ('RF_MAIN', 0.03)):
    if net in W:
        check(f'{net} narrowest track carries {amp} A at 20 C rise', W[net] >= rk_nav.ipc2221(amp), f'{W[net]} mm, needs {rk_nav.ipc2221(amp):.2f} mm')
check('antenna tracks equal length within 1 mm', abs(L.get('RF_MAIN', 0) - L.get('RF_HEAD', 9)) < 1, f"{L.get('RF_MAIN', 0):.2f} and {L.get('RF_HEAD', 0):.2f} mm")
print('track lengths mm:', {k: round(v, 1) for k, v in L.items() if k.startswith(('TX_', 'RX_', 'PPS_', 'FSYNC', 'GNSS_PPS', 'HSE', 'RF'))})
print('calculated values:', {k: round(v, 3) for k, v in rk_nav.CALC.items()})
sys.exit(1 if bad else 0)
