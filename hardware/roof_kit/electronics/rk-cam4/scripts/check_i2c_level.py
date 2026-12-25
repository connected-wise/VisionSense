"""Low level of the camera I2C bus at the Jetson module, solved as a resistor network. Runs on the host.

usage: check_i2c_level.py <rk-cam4 netlist.json> <result.json>

The resistors of this board come from its netlist, a part that is not fitted counts as open.
The RK-CAR side is typed in below. It was read from the RK-CAR rev A netlist: U43 between the two
0 ohm links R181 and R162, with a 2.2 kohm pull-up to 3.3 V on each mux channel.
"""
import json
import sys

import numpy as np

OPEN, WIRE = 1e9, 1e-3
VIL = .36            # V, module input low limit in I2C mode: 0.2 x 1.8 V (datasheet excerpt, DS-11945-001)
VIL_CHIP = .54       # V, 0.3 x 1.8 V at the MAX96724 (assumed, the usual I2C limit)
CAR_PULL, MOD_PULL = 2200., 1000.     # RK-CAR per channel (netlist), module I2C4 (excerpt, not certain)
U8_PULL, U7_PULL = 10e3, 40e3         # inside NTS0102 on each side, inside MAX96724 (excerpts)
#           chip that pulls low, pass gate of U8, switch U43
CASES = {
    'typical': (30., 25., 20.),       # assumed, assumed, 1.8 V row of the sister part PI4MSD5V9544A (excerpt)
    'limit': (100., 50., 70.),        # 0.4 V at 4 mA (excerpt), assumed, highest value of the same row
}
SDA = dict(chip='R66', ch0='R11', ch1='R12', pull='R58', pull_b='R63')
SCL = dict(chip='R67', ch0='R13', ch1='R14', pull='R59', pull_b='R61')
NODES = ('U7', 'U8A', 'SDA_CAM', 'mux', 'module', 'ch1')


def ohm(part):
    if part['dnp']:
        return OPEN
    v = part['fields'].get('Val') or part['value']
    for unit, f in (('k', 1e3), ('R', 1.)):
        if unit in v:
            a, b = v.split(unit)
            return max(float(f'{a or 0}.{b or 0}') * f, WIRE)
    raise SystemExit(f'cannot read the value {v}')


def solve(low, r, case, module=True):
    chip, u8, mux = case
    n = len(NODES)
    g, i = np.zeros((n, n)), np.zeros(n)

    def res(a, b, v):
        a, b, y = NODES.index(a), NODES.index(b), 1 / v
        g[a, a] += y
        g[b, b] += y
        g[a, b] -= y
        g[b, a] -= y

    def feed(a, v, volt):
        a = NODES.index(a)
        g[a, a] += 1 / v
        i[a] += volt / v
    feed(low, chip, 0.)
    res('U7', 'U8A', r['chip'])
    res('U8A', 'SDA_CAM', u8)
    res('SDA_CAM', 'mux', r['ch0'])
    res('mux', 'module', mux)
    res('SDA_CAM', 'ch1', r['ch1'])
    feed('U7', U7_PULL, 1.8)
    feed('U8A', U8_PULL, 1.8)
    feed('U8A', r['pull'], 1.8)
    feed('SDA_CAM', U8_PULL, 3.3)
    feed('SDA_CAM', r['pull_b'], 3.3)
    feed('mux', CAR_PULL, 3.3)
    feed('ch1', CAR_PULL, 3.3)
    if module:
        feed('module', MOD_PULL, 1.8)
    v = dict(zip(NODES, np.linalg.solve(g, i)))
    v['mA'] = v[low] / chip * 1e3
    return v


def table(line):
    r = {k: line[k] if isinstance(line[k], float) else ohm(parts[line[k]]) for k in line}
    out = {}
    for name, case in CASES.items():
        a, b, c = (solve(x, r, case) for x in ('U7', 'SDA_CAM', 'module'))
        out[name] = dict(u7_low_at_module=a['module'], u7_low_at_module_without_module_pull_up=solve('U7', r, case, False)['module'],
                         u7_low_at_u7=a['U7'], u7_sink_mA=a['mA'], u9_low_at_module=b['module'], module_low_at_u7=c['U7'])
    return {n: {k: round(float(v), 2) for k, v in d.items()} for n, d in out.items()}


parts = json.load(open(sys.argv[1]))['parts']
res = dict(limit_at_module_V=VIL, SDA=table(SDA), SCL=table(SCL),
           upstream_values=table(dict(chip=100., ch0=100., ch1=100., pull=2200., pull_b=OPEN)))
t = [res[x]['typical'] for x in ('SDA', 'SCL')]
res['ok'] = all(max(d['u7_low_at_module'], d['u9_low_at_module']) < VIL and d['module_low_at_u7'] < VIL_CHIP for d in t)
json.dump(res, open(sys.argv[2], 'w'), indent=1)
u, w = res['upstream_values']['typical'], res['SDA']['limit']
print(f"I2C low level at the module: U7 {t[0]['u7_low_at_module']} V, U9 {t[0]['u9_low_at_module']} V typical, limit {VIL} V, SCL the same: {res['SDA'] == res['SCL']}; "
      f"all parts at their limits {w['u7_low_at_module']} V; upstream values {u['u7_low_at_module']} V typical")
if not res['ok']:
    raise SystemExit('I2C low level too high')
