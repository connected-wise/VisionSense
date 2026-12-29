"""Power budget, battery current, cable drop, limits of the outputs and standby drain of the RK1 pod."""
import numpy as np

import common as c
from common import plt

spec = c.load_spec()
P = spec['power']
INSIDE_FAN = dict(run=0.72, full=6.72)      # W, inside fan on J15 of RK-CAR: at the 50 % that it always runs at (mechanical/pod/cooling.json), at full speed (search excerpt). The budget of the spec has no line for it
B, eff = {'inside_fan': INSIDE_FAN['full'], **P['budget_w']}, P['efficiency']
S, C = spec['sensors'], spec['compute']
VARS, MODES, VB = ('T4000', 'T5000'), ('idle', 'typical', 'worst'), (9.5, 12.0, 13.8)

# ---------------------------------------------------------------- assumptions
EFF_STBY = 0.85            # standby converter from the battery
AUTO_SHARE = 0.80          # continuous share of a fuse rating
BATT_AH, BATT_SHARE = 60, 0.20
CAR_OWN_MA = 30            # drain of the parked car itself
# Cable, same values as mechanical/cable/cable.py: ohm per metre at 60 C, contact pair, all lugs in the loop, fuse in V at its rating.
K60 = 1 + 0.00393 * 40
R8, R_CONTACT, R_JOINTS, FUSE_V = 2.06e-3 * K60, 26e-3 / 46, 0.5e-3, 65e-3
CABLES = {'battery in the trunk, 4.5 m': 4.5, 'longest cable allowed, 6.0 m': float(P['battery_wiring']['max_length_m'])}     # one way, two 8 AWG wires for each pole
T5000_NOW_W = 100          # W, limit of the T5000 until converter U11 on RK-CAR has been measured (mechanical/pod/cooling.md)
L0W = S['lidar']['units'][0]['power_w']
LOAD = {
    'idle': {'module': {'T4000': 25, 'T5000': 35}, 'carrier_other': 4, 'nvme': 1, 'sfp_10gbase_t': 2.5, 'rk_net': 5, 'rk_nav': 2.5,
             'lidar': L0W['typ'], 'radar': 10, 'cameras': 3, 'camera_boards': 2, 'fans': 3, 'supervisor_and_cabin': 1.5, 'inside_fan': INSIDE_FAN['run']},
    'typical': {'module': {v: C[v]['power_default_w'] for v in VARS}, 'carrier_other': 5, 'nvme': 4, 'sfp_10gbase_t': 2.5, 'rk_net': 6, 'rk_nav': 3,
                'lidar': L0W['typ'], 'radar': B['radar'], 'cameras': B['cameras'], 'camera_boards': B['camera_boards'], 'fans': 10, 'supervisor_and_cabin': 1.5, 'inside_fan': INSIDE_FAN['run']},
    'worst': B,
}
BOARDS = ('carrier_other', 'nvme', 'sfp_10gbase_t', 'rk_net', 'rk_nav', 'inside_fan')       # fed through the rails of the carrier


def get(mode, key, var):
    v = LOAD[mode][key]
    return float(v[var] if isinstance(v, dict) else v)


def budget(var, mode, heaters_w=0.0, module_w=None):
    g = lambda k: float(module_w) if k == 'module' and module_w else get(mode, k, var)
    carrier = g('module') / eff['module_buck'] + sum(g(k) for k in BOARDS) / eff['carrier_rails']
    cam12 = g('cameras') + g('camera_boards') + heaters_w
    bus = carrier + cam12 / eff['camera_buck'] + g('lidar') + g('radar') + g('fans')
    stby = g('supervisor_and_cabin')
    batt = bus / eff['main_converter'] + stby / EFF_STBY
    load = sum(g(k) for k in B) + heaters_w
    return dict(load_w=load, carrier_input_w=carrier, module_rail_w=g('module'), module_rail_a=g('module') / P['module_rail']['v'], camera_bus_w=cam12, camera_bus_a=cam12 / P['camera_bus']['v'],
                lidar_w=g('lidar'), radar_w=g('radar'), fans_w=g('fans'), main_bus_w=bus, main_bus_a=bus / P['main_bus']['v'], standby_w=stby, standby_a=stby / P['standby']['v'],
                battery_w=batt, losses_w=batt - load, heat_in_box_w=batt - g('lidar') - g('radar') - g('cameras') - g('fans') - heaters_w)


def solve(p, vb, m, fuse):
    """Current and voltage at the pod for a constant-power load behind the cable, vb at the battery posts."""
    r = m * R8 + R_CONTACT + R_JOINTS + FUSE_V / fuse
    v = (vb + np.sqrt(vb * vb - 4 * r * p)) / 2
    return dict(current_a=p / v, pod_v=v, drop_v=vb - v, cable_loss_w=(vb - v) * p / v)


res = {v: {m: budget(v, m) for m in MODES} for v in VARS}
fuse = P['battery_fuse_a']
current = {v: {m: {f'{vb}': dict(at_pod_terminals_a=res[v][m]['battery_w'] / vb, **{k: solve(res[v][m]['battery_w'], vb, L, fuse[v]) for k, L in CABLES.items()}) for vb in VB} for m in MODES} for v in VARS}
now = budget('T5000', 'worst', module_w=T5000_NOW_W)
now['current_9v5_a'] = now['battery_w'] / P['battery']['full_power_from_v']
need = {v: {k: next(x for x in np.arange(9.5, 12, .01) if solve(res[v]['worst']['battery_w'], x, L, fuse[v])['pod_v'] >= P['battery']['full_power_from_v']) for k, L in CABLES.items()} for v in VARS}
fuse_chk = {}
for v in VARS:
    i = res[v]['worst']['battery_w'] / P['battery']['full_power_from_v']
    fuse_chk[v] = dict(fuse_a=fuse[v], current_a=i, share_of_rating_pct=100 * i / fuse[v], below_80pct=bool(i <= AUTO_SHARE * fuse[v]))

# ---------------------------------------------------------------- limits of the outputs
sw, HEAT_W = P['switched_outputs'], P['options_w']['window_heater_each'] * spec['pod']['windows']['qty']
vm = P['main_bus']['v']
cam_out = max(sum(u['board'] == b for u in S['camera']['units']) for b in 'AB') * S['camera']['common']['power_w'] + B['camera_boards'] / 2
rails, heaters = {}, {}
for v in VARS:
    r, h = res[v]['worst'], budget(v, 'worst', HEAT_W)
    heaters[v] = dict(total_w=HEAT_W, main_bus_w=h['main_bus_w'], battery_w=h['battery_w'], camera_bus_a=h['camera_bus_a'])
    rails[v] = {
        'Main bus': dict(value=r['main_bus_w'], limit=P['main_bus']['max_w'], unit='W'),
        'Main bus with window heaters': dict(value=h['main_bus_w'], limit=P['main_bus']['max_w'], unit='W'),
        'Output to the carrier': dict(value=r['carrier_input_w'] / vm, limit=sw['carrier']['limit_a'], unit='A'),
        'Module rail, 15.9 V': dict(value=r['module_rail_a'], limit=P['module_rail']['continuous_a'], unit='A'),
        'Camera bus, 12 V': dict(value=r['camera_bus_a'], limit=P['camera_bus']['max_a'], unit='A'),
        'Camera output, board A': dict(value=cam_out / P['camera_bus']['v'], limit=sw['cameras']['limit_a'], unit='A'),
        'Lidar output': dict(value=L0W['supply_design'] / vm, limit=sw['lidar']['limit_a'], unit='A'),
        'Radar output, R0': dict(value=S['radar']['units'][0]['power_w_max'] / vm, limit=sw['radar']['limit_a'], unit='A'),
        'Fan output, each': dict(value=B['fans'] / 2 / vm, limit=sw['fans']['limit_a'], unit='A'),
        'Standby, 5 V': dict(value=r['standby_a'], limit=P['standby']['max_a'], unit='A'),
    }
    for x in rails[v].values():
        x['share_pct'] = 100 * x['value'] / x['limit']

peak = {}
for v in VARS:
    pk = C[v]['peak_1ms_w']
    carrier = pk / eff['module_buck'] + sum(B[k] for k in BOARDS) / eff['carrier_rails']
    peak[v] = dict(module_w=pk, carrier_input_a=carrier / vm, main_bus_w=res[v]['worst']['main_bus_w'] - res[v]['worst']['carrier_input_w'] + carrier)

# ---------------------------------------------------------------- standby
ah = BATT_AH * BATT_SHARE
MA = {'pod off, calculated': P['standby']['battery_calc_ma'], 'pod off, limit in the spec': P['standby']['battery_max_ma'], f'car alone, {CAR_OWN_MA} mA assumed': CAR_OWN_MA,
      'pod at its limit and car': P['standby']['battery_max_ma'] + CAR_OWN_MA, 'supervisor left awake, 2 W': 1e3 * B['supervisor_and_cabin'] / EFF_STBY / 12}
stby = {k: dict(ma=v, days=ah / (v / 1000) / 24) for k, v in MA.items()}
engine_off = {v: {m: ah / (res[v][m]['battery_w'] / 12.0) * 60 for m in MODES} for v in VARS}

# ---------------------------------------------------------------- figures
fig, ax = plt.subplots(figsize=(10.4, 4.1))
parts = [('Module', c.BLUE, ('module',)), ('Carrier, drive, SFP+', c.ORANGE, ('carrier_other', 'nvme', 'sfp_10gbase_t')), ('Other boards', c.AQUA, ('rk_net', 'rk_nav', 'camera_boards', 'supervisor_and_cabin')),
         ('Sensors', c.YELLOW, ('lidar', 'radar', 'cameras')), ('Fans', c.PINK, ('fans', 'inside_fan')), ('Conversion loss', c.GREEN, None)]
ys, names, y = [], [], 0
for v in VARS:
    for m in MODES:
        x = 0
        for n, col, ks in parts:
            w = sum(get(m, k, v) for k in ks) if ks else res[v][m]['losses_w']
            ax.barh(y, w, left=x, height=.56, color=col, edgecolor='white', linewidth=1.6, label=n if y == 0 else None)
            x += w
        ax.text(x + 4, y, f"{x:.0f} W", va='center', fontsize=9.5)
        ys.append(y)
        names.append(f'{v}, {m}')
        y += 1
    y += .5
ax.set_yticks(ys, names)
ax.invert_yaxis()
ax.set_xlim(0, 300)
ax.set_xlabel('Power drawn at the pod connector (W)')
ax.grid(axis='y', visible=False)
fig.legend(*ax.get_legend_handles_labels(), loc='outside upper left', ncols=6, columnspacing=1.3, handlelength=1.0, handletextpad=.5)
c.save(fig, 'power_budget')

out = dict(budget=res, t5000_at_100_w=now, inside_fan_w=INSIDE_FAN, current=current, battery_v_for_full_power=need, fuse=fuse_chk, rails_worst=rails, window_heaters=heaters, module_peak=peak, standby=stby, engine_off_minutes=engine_off,
           cable_loop_mohm={v: {k: 1e3 * (L * R8 + R_CONTACT + R_JOINTS + FUSE_V / fuse[v]) for k, L in CABLES.items()} for v in VARS}, modes=LOAD,
           assumptions=dict(standby_efficiency=EFF_STBY, copper_c=60, fuse_continuous_share=AUTO_SHARE, car_own_drain_ma=CAR_OWN_MA, battery_ah=BATT_AH, battery_share=BATT_SHARE))
c.write_results('power', out)
if __name__ == '__main__':
    print('power: worst case ' + ', '.join(f"{v} {res[v]['worst']['main_bus_w']:.0f} W on the main bus, {fuse_chk[v]['current_a']:.1f} A at 9.5 V, heat in the boards {res[v]['worst']['heat_in_box_w']:.0f} W" for v in VARS))
