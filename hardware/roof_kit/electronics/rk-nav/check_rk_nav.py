"""Extra checks for RK-NAV beyond ERC, DRC and the netlist comparison.

    cd hardware/roof_kit/electronics/tools
    PYTHONPATH=. /opt/avkit/venv/bin/python ../rk-nav/check_rk_nav.py

Reads spec.yaml, the board source, the generated .kicad_pcb, the RK-NET BOM and the pod model. Prints one line per check and exits with 1 on a failure.
"""
import csv
import math
import os
import re
import sys

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sla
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


def line_ohm(w, gap, h, er, t=0.035, mask=0.015, erm=3.5, d=0.005):
    """Impedance of a track with ground at both sides and below, with copper thickness and solder mask. Finite differences on half
    the cross section. Mask thickness and er are assumed. Z = 1 / (c * sqrt(C * C0))."""
    def cap(er, erm):
        n = int(round(1.6 / d))
        ih, it, im, iw, ig = (int(round(v / d)) for v in (h, t, mask, w / 2, w / 2 + gap))
        eps = np.ones((n, n))
        eps[:ih] = er
        eps[ih:ih + im] = erm
        eps[ih:ih + it + im, :iw + im] = eps[ih:ih + it + im, ig - im:] = erm
        fixed, volt = np.zeros((n + 1, n + 1), bool), np.zeros((n + 1, n + 1))
        fixed[0] = fixed[-1] = True
        fixed[:, -1] = True
        fixed[ih:ih + it + 1, :iw + 1] = fixed[ih:ih + it + 1, ig:] = True
        volt[ih:ih + it + 1, :iw + 1] = 1
        p = np.pad(eps, 1, mode='edge')
        p[:, 0] = 0                                      # the symmetry line carries half a cell
        ix = np.arange((n + 1) ** 2).reshape(n + 1, n + 1)
        A = sp.csr_matrix(((n + 1) ** 2,) * 2)
        for i, j, g in ((ix[:, :-1], ix[:, 1:], p[:-1, 1:-1] + p[1:, 1:-1]), (ix[:-1], ix[1:], p[1:-1, :-1] + p[1:-1, 1:])):
            i, j, g = i.ravel(), j.ravel(), g.ravel() / 2
            A = A + sp.csr_matrix((np.concatenate([-g, -g, g, g]), (np.concatenate([i, j, i, j]), np.concatenate([j, i, i, j]))), shape=A.shape)
        v, free = volt.ravel(), ~fixed.ravel()
        v[free] = sla.spsolve(A[free][:, free].tocsc(), -A[free][:, ~free] @ v[~free])
        return 2 * 8.8541878e-12 * float(v @ (A @ v))    # C from the energy at 1 V
    return 1 / (2.99792458e8 * math.sqrt(cap(er, erm) * cap(1, 1)))


# connector J1 against spec.yaml
want = dict(re.match(r'(\d+) (\S+)', x.strip()).groups() for x in spec['interfaces']['nav']['pins'].split(','))
check('J1 pinout equals spec interfaces.nav', dict(part['J1'].nets) == want, want)
check('board size equals spec', list(b.size) == spec['boards']['RK-NAV']['size'] if 'boards' in spec else list(b.size) == [60, 60], b.size)
holes = sorted((p.at[0], p.at[1]) for p in b.parts if p.ref.startswith('H') and p.value != 'COVER LAND')
check('four holes on a 50 x 50 mm square around the centre', holes == [(5, 5), (5, 55), (55, 5), (55, 55)], holes)

# both ends of the RK-NET cable: same header, same plating, termination
net = {ref: row for row in csv.DictReader(open(os.path.join(HERE, '../rk-net/fab/rk-net-bom.csv'), encoding='utf-8')) for ref in re.split(r'[ ,]+', row['References'])}
check('J1 has the same order code as RK-NET J7', part['J1'].mpn == net['J7']['MPN'], f"{part['J1'].mpn} and {net['J7']['MPN']}")
term = [net[r]['Value'] for r in ('R105', 'R108', 'R111')]
load = 1 / (1 / 120 + 1 / (2 * 680))
check('RK-NET terminates TX, PPS and FSYNC with 120 ohm', all(re.match(r'120(R|\b)', v) for v in term), f'{term}, {load:.0f} ohm with the two 680 ohm bias resistors, {2.4 / load * 1e3:.1f} mA at 2.4 V')

# fit in the neck of the pod: cable connectors on the underside, inside the outline, cover on top
from kigen.fpgeom import xform  # noqa: E402
neck_z = spec['pod']['lidar_support']['plate_top_z']
top_z = spec['boards']['RK-NAV']['top_z']
fin_z = spec['pod']['lid_z'][1] + spec['thermal']['heatsink']['fin_height']
ant_x = abs(spec['sensors']['gnss_antennas'][0]['pos'][0])
above, below = neck_z - 6 - top_z, top_z - 1.6 - fin_z
for ref in ('J1', 'J2', 'J3'):
    p = part[ref]
    x0, y0, x1, y1 = p.fp.box
    c = [xform(x, y, p.at, p.rot, p.side) for x in (x0, x1) for y in (y0, y1)]
    m = min(min(x, y, 60 - x, 60 - y) for x, y in c)
    check(f'{ref} is on the underside and inside the board outline', p.side == 'bottom' and m > 0, f'{m:.2f} mm to the edge')
print(f'room in the neck (pod.py): {above:.1f} mm above the board, {below:.1f} mm between the board and the fins')
check('cover 10 mm high fits above the board', above > 10 + 3, f'{above - 10:.1f} mm left for screw heads and air')
check('J1 with plug (21.3 mm, excerpt) leaves 20 mm for the wires', below - 21.3 > 20, f'{below - 21.3:.1f} mm')
check('SMA jack 9.6 mm, straight plug 20 mm (assumed) and 15 mm cable bend fit below', below > 9.6 + 20 + 15, f'{below - 44.6:.1f} mm left')
strips = [p for p in b.parts if p.value == 'COVER LAND']
check('four bare ground strips for the cover', len(strips) == 4 and all(p.nets['1'] == 'GND' for p in strips), len(strips))
print(f'heading noise at a baseline of {2 * ant_x:.0f} mm: {0.15 / (2 * ant_x / 1000):.2f} degrees RMS (0.15 degrees at 1 m from the receiver documents, scaled)')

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
z = {w: line_ohm(w, 0.25 + (0.38 - w) / 2, 0.2104, 4.4) for w in (0.38, 0.32)}
check('antenna track impedance within 10 % of 50 ohm (field solution with solder mask)', abs(z[0.38] / 50 - 1) < 0.1,
      f"{z[0.38]:.1f} ohm at 0.38 mm, return loss {-20 * math.log10(abs(z[0.38] - 50) / (z[0.38] + 50)):.0f} dB, {z[0.32]:.1f} ohm at 0.32 mm. Thin copper without mask: {rk_nav.CALC['rf_line_thin_ohm']:.1f} ohm")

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
check('SMA pin return loss at 1.6 GHz above 20 dB (calculated)', rk_nav.CALC['sma_pin_return_loss_db'] > 20, f"{rk_nav.CALC['sma_pin_return_loss_db']:.1f} dB")
check('antenna tracks equal length within 1 mm', abs(L.get('RF_MAIN', 0) - L.get('RF_HEAD', 9)) < 1, f"{L.get('RF_MAIN', 0):.2f} and {L.get('RF_HEAD', 0):.2f} mm")
under = {}
for x0, y0, x1, y1, w, lay, net in seg:
    if lay == 'B.Cu':
        under[net.lstrip('/')] = under.get(net.lstrip('/'), 0) + math.dist((float(x0), float(y0)), (float(x1), float(y1)))
check('converter, crystal and antenna nets have no track on the underside', not {'SW', 'BUCK_BST', 'BUCK_FB', 'HSE_IN', 'HSE_OUT', 'VPRE', 'RF_MAIN', 'RF_HEAD'} & set(under))
print('fast nets on the underside, mm:', {k: round(v, 1) for k, v in under.items() if k.startswith(('IMU_SCK', 'IMU_MO', 'IMU_MI', 'SPI_', 'FSYNC', 'PPS'))})
print('track lengths mm:', {k: round(v, 1) for k, v in L.items() if k.startswith(('TX_', 'RX_', 'PPS_', 'FSYNC', 'GNSS_PPS', 'HSE', 'RF'))})
print('calculated values:', {k: round(v, 3) for k, v in rk_nav.CALC.items()})
sys.exit(1 if bad else 0)
