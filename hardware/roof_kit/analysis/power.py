"""Power budget, battery current, cable drop, fuse and standby drain of the RK1 kit."""
import numpy as np

import common as c
from common import plt

spec = c.load_spec()
P = spec['power']
B = P['budget_w']
eff = P['efficiency']
S = spec['sensors']
C = spec['compute']
VARS = ('T4000', 'T5000')
MODES = ('idle', 'typical', 'worst')
VB = [9.5, 12.0, 13.8]

# ---------------------------------------------------------------- assumptions
EFF_AUX = 0.90             # carrier bucks for 12 V, 5 V, 3.3 V; the spec gives no value
EFF_STBY = 0.85            # standby converter from the battery
CABLE_M = 5.0              # one way
CU = {'8 AWG': 8.37, '6 AWG': 13.30, '2 x 10 AWG': 2 * 5.26}      # copper area per pole, mm2
RHO20, ALPHA, T_CU = 0.01724, 0.00393, 60.0                       # ohm mm2/m at 20 C, 1/K, cable temperature in summer
R_FIXED = 0.004            # ohm, fuse, holder, lugs and two connector contacts in parallel, both poles
AUTO_SHARE = 0.80          # continuous share of a fuse rating
BATT_AH, BATT_SHARE = 60, 0.20
CAR_OWN_MA = 30            # drain of the parked car itself
L0W = S['lidar']['units'][0]['power_w']
LOAD = {
    'idle': {'module': {'T4000': 25, 'T5000': 35}, 'carrier_other': 10, 'nvme': 1, 'sfp_10gbase_t': 2.5, 'rk_net': 5, 'rk_nav': 1.5,
             'lidar': L0W['typ'], 'radar': 10, 'cameras': 3, 'fans': 3, 'supervisor_and_cabin': 1.5},
    'typical': {'module': {v: C[v]['power_default_w'] for v in VARS}, 'carrier_other': 12, 'nvme': 4, 'sfp_10gbase_t': 2.5, 'rk_net': 6,
                'rk_nav': 1.5, 'lidar': L0W['typ'], 'radar': B['radar'], 'cameras': B['cameras'], 'fans': 10, 'supervisor_and_cabin': 1.5},
    'worst': B,
}


def get(mode, key, var):
    v = LOAD[mode][key]
    return float(v[var] if isinstance(v, dict) else v)


def budget(var, mode, extra_bus_w=0.0):
    g = lambda k: get(mode, k, var)
    aux = g('carrier_other') + g('nvme') + g('sfp_10gbase_t') + g('rk_net') + g('rk_nav')
    rail_module = g('module')
    carrier = rail_module / eff['module_buck'] + aux / EFF_AUX
    cam = g('cameras') / eff['camera_buck']
    bus = carrier + cam + g('lidar') + g('radar') + g('fans') + extra_bus_w
    stby = g('supervisor_and_cabin')
    batt = bus / eff['main_converter'] + stby / EFF_STBY
    load = sum(get(mode, k, var) for k in B) + extra_bus_w
    return dict(load_w=load, carrier_input_w=carrier, module_rail_w=rail_module, module_rail_a=rail_module / P['module_rail']['v'],
                camera_bus_w=g('cameras'), camera_bus_a=g('cameras') / P['camera_bus']['v'], lidar_w=g('lidar'), radar_w=g('radar'), fans_w=g('fans'),
                main_bus_w=bus, main_bus_a=bus / P['main_bus']['v'], standby_w=stby, standby_a=stby / P['standby']['v'],
                battery_w=batt, losses_w=batt - load, heat_in_box_w=batt - g('lidar') - g('radar') - g('cameras') - g('fans') - g('supervisor_and_cabin') / 2)


def r_loop(cable, temp=T_CU):
    return 2 * CABLE_M * RHO20 * (1 + ALPHA * (temp - 20)) / CU[cable]


def solve(p, vb, cable):
    """Current and voltage at the kit for a constant-power load behind the cable."""
    r = r_loop(cable) + R_FIXED
    d = vb * vb - 4 * r * p
    if d < 0:
        return None
    v = (vb + np.sqrt(d)) / 2
    return dict(current_a=p / v, kit_v=v, drop_v=vb - v, cable_loss_w=(vb - v) * p / v)


res = {v: {m: budget(v, m) for m in MODES} for v in VARS}
current = {v: {m: {f'{vb}': dict(at_kit_terminals_a=res[v][m]['battery_w'] / vb, **{k: solve(res[v][m]['battery_w'], vb, k) for k in CU}) for vb in VB} for m in MODES}
           for v in VARS}

# ---------------------------------------------------------------- limits
fuse = P['battery_fuse_a']
fuse_chk = {}
for v in VARS:
    for k in CU:
        i = current[v]['worst']['9.5'][k]['current_a']
        fuse_chk[f'{v}, {k}'] = dict(current_a=i, share_of_rating_pct=100 * i / fuse, below_80pct=bool(i <= AUTO_SHARE * fuse),
                                     next_fuse_a=next(f for f in (30, 40, 50, 60, 70) if i <= AUTO_SHARE * f))
sw = P['switched_outputs']
near_pair_w = 2 * 22.0       # two OS0-32, 22 W each at start in the cold
R0W = S['radar']['units'][0]['power_w_max']
rails = {}
for v in VARS:
    r = res[v]['worst']
    rails[v] = {
        'main bus, 300 W': dict(value=r['main_bus_w'], limit=P['main_bus']['max_w'], unit='W'),
        'main bus with two OS0-32 added': dict(value=r['main_bus_w'] + near_pair_w, limit=P['main_bus']['max_w'], unit='W'),
        'carrier output': dict(value=r['carrier_input_w'] / P['main_bus']['v'], limit=sw['carrier']['limit_a'], unit='A'),
        'module rail, 15.9 V': dict(value=r['module_rail_a'], limit=P['module_rail']['continuous_a'], unit='A'),
        'camera bus, 12 V': dict(value=r['camera_bus_a'], limit=P['camera_bus']['max_a'], unit='A'),
        'lidar output, each': dict(value=L0W['supply_design'] / P['main_bus']['v'], limit=sw['lidar']['limit_a'], unit='A'),
        'radar output, R0': dict(value=R0W / P['main_bus']['v'], limit=sw['radar']['limit_a'], unit='A'),
        'fan output, each': dict(value=B['fans'] / 2 / P['main_bus']['v'], limit=sw['fans']['limit_a'], unit='A'),
        'standby, 5 V': dict(value=r['standby_a'], limit=P['standby']['max_a'], unit='A'),
    }
    for x in rails[v].values():
        x['share_pct'] = 100 * x['value'] / x['limit']

# ---------------------------------------------------------------- 1 ms module peaks
peak = {}
for v in VARS:
    pk = C[v]['peak_1ms_w']
    vr, ir = P['module_rail']['v'], P['module_rail']['continuous_a']
    e = max(0.0, pk - vr * ir) * 1e-3
    i_lim = {'T4000': 11.5, 'T5000': 22.0}[v]           # module input current limit from the datasheet excerpt
    others = res[v]['worst']['main_bus_w'] - B['module'][v] / eff['module_buck']
    bus_pk = pk / eff['module_buck'] + others
    e_bus = max(0.0, bus_pk - P['main_bus']['max_w']) * 1e-3
    peak[v] = dict(peak_w=pk, rail_continuous_w=vr * ir, rail_current_needed_a=pk / vr, module_input_limit_a=i_lim,
                   lowest_rail_v_for_peak=pk / i_lim, energy_from_capacitors_j=e,
                   capacitance_mf={f'{vm:g} V': 2e3 * e / (vr ** 2 - vm ** 2) for vm in (15.0, 14.0, 12.0)},
                   carrier_input_a=(pk / eff['module_buck'] + (B['carrier_other'] + B['nvme'] + B['sfp_10gbase_t'] + B['rk_net'] + B['rk_nav']) / EFF_AUX) / P['main_bus']['v'],
                   main_bus_peak_w=bus_pk, bus_capacitance_mf_for_21v=2e3 * e_bus / (23.5 ** 2 - 21.0 ** 2))

# ---------------------------------------------------------------- standby
ah = BATT_AH * BATT_SHARE
stby = {
    'kit at 5 mA': ah / 0.005 / 24,
    f'kit at 5 mA and car at {CAR_OWN_MA} mA': ah / (0.005 + CAR_OWN_MA / 1000) / 24,
    f'car at {CAR_OWN_MA} mA alone': ah / (CAR_OWN_MA / 1000) / 24,
    'supervisor and cabin left on at 2 W': ah / (B['supervisor_and_cabin'] / EFF_STBY / 12.0) / 24,
}
engine_off = {v: {m: ah / (res[v][m]['battery_w'] / 12.0) * 60 for m in MODES} for v in VARS}
heaters = {'per_window_w': 3.0, 'windows': 7, 'total_w': 21.0, 'main_bus_w': {v: res[v]['worst']['main_bus_w'] + 21.0 / eff['camera_buck'] for v in VARS}}

# ---------------------------------------------------------------- figures
fig, ax = plt.subplots(figsize=(10.4, 4.1))
parts = [('Module', c.BLUE, lambda v, m: get(m, 'module', v)),
         ('Carrier, drive, SFP+', c.ORANGE, lambda v, m: sum(get(m, k, v) for k in ('carrier_other', 'nvme', 'sfp_10gbase_t'))),
         ('Network, navigation, supervisor', c.AQUA, lambda v, m: sum(get(m, k, v) for k in ('rk_net', 'rk_nav', 'supervisor_and_cabin'))),
         ('Sensors', c.YELLOW, lambda v, m: sum(get(m, k, v) for k in ('lidar', 'radar', 'cameras'))),
         ('Fans', c.PINK, lambda v, m: get(m, 'fans', v)),
         ('Conversion loss', c.GREEN, lambda v, m: res[v][m]['losses_w'])]
ys, names = [], []
y = 0
for v in VARS:
    for m in MODES:
        x = 0
        for n, col, f in parts:
            w = f(v, m)
            ax.barh(y, w, left=x, height=.56, color=col, edgecolor='white', linewidth=1.6, label=n if y == 0 else None)
            x += w
        ax.text(x + 4, y, f"{x:.0f} W", va='center', fontsize=9.5)
        ys.append(y)
        names.append(f'{v}, {m}')
        y += 1
    y += .5
ax.set_yticks(ys, names)
ax.invert_yaxis()
ax.set_xlim(0, 330)
ax.set_xlabel('Power drawn from the battery (W)')
ax.grid(axis='y', visible=False)
fig.legend(*ax.get_legend_handles_labels(), loc='outside upper left', ncols=6, columnspacing=1.3, handlelength=1.0, handletextpad=.5)
c.save(fig, 'power_budget')

fig, axs = plt.subplots(1, 2, figsize=(11, 4.4))
ax = axs[0]
bw = .3
for i, (v, col) in enumerate(zip(VARS, (c.BLUE, c.ORANGE))):
    val = [current[v]['worst'][f'{vb}']['8 AWG']['current_a'] for vb in VB]
    x = np.arange(3) + (i - .5) * (bw + .03)
    ax.bar(x, val, width=bw, color=col, label=v)
    for a, b in zip(x, val):
        ax.text(a, b + .7, f'{b:.1f}', ha='center', fontsize=9.5)
c.refline(ax, fuse, f'{fuse} A fuse in the spec', where=.99, ha='right')
c.refline(ax, AUTO_SHARE * fuse, f'{AUTO_SHARE * fuse:.0f} A, 80 % of the fuse rating', where=.99, ha='right')
ax.set_xticks(range(3), [f'{v:g} V' for v in VB])
ax.set_xlabel('Voltage at the battery')
ax.set_ylabel('Battery current, worst case (A)')
ax.set_ylim(0, 47)
ax.set_title('Current with 8 AWG, 5 m')
ax.legend(loc='upper left', bbox_to_anchor=(0, 1.0), ncols=2)
ax.grid(axis='x', visible=False)
ax = axs[1]
vb = np.linspace(9.0, 14.5, 80)
for k, col in zip(CU, (c.BLUE, c.AQUA, c.ORANGE)):
    d = [solve(res['T5000']['worst']['battery_w'], x, k)['drop_v'] for x in vb]
    ax.plot(vb, d, color=col, label=k)
    d95 = solve(res['T5000']['worst']['battery_w'], 9.5, k)['drop_v']
    ax.plot(9.5, d95, 'o', color=col, ms=8, mec='white', mew=1.6, zorder=4)
    ax.annotate(f'{d95:.2f} V', (9.5, d95), xytext=(9, 7), textcoords='offset points', fontsize=9.5)
ax.set_ylim(0, 1.45)
ax.set_xlim(9, 14.5)
ax.set_xlabel('Voltage at the battery (V)')
ax.set_ylabel('Drop in cable, fuse and connector (V)')
ax.set_title('Voltage drop, T5000 worst case, 60 °C copper')
ax.legend(loc='upper right')
c.save(fig, 'power_cable')

fig, ax = plt.subplots(figsize=(7.4, 4.1))
i = np.logspace(0, np.log10(300), 200)
ax.plot(i, ah / (i / 1000) / 24, color=c.BLUE)
for ma, t, dx, dy, ha in ((5, 'kit alone, 5 mA target', 8, 8, 'left'), (5 + CAR_OWN_MA, f'kit and car, {5 + CAR_OWN_MA} mA', 8, 8, 'left'),
                          (1000 * B['supervisor_and_cabin'] / EFF_STBY / 12, 'supervisor left on', -8, -8, 'right')):
    d = ah / (ma / 1000) / 24
    ax.plot(ma, d, 'o', color=c.BLUE, ms=8, mec='white', mew=1.6, zorder=4)
    ax.annotate(f'{t}: {d:.0f} days' if d > 5 else f'{t}: {d:.1f} days', (ma, d), xytext=(dx, dy), textcoords='offset points', fontsize=9.5, ha=ha)
ax.set_xscale('log')
ax.set_yscale('log')
ax.set_xticks([1, 3, 10, 30, 100, 300], ['1', '3', '10', '30', '100', '300'])
ax.set_yticks([1, 3, 10, 30, 100, 300], ['1', '3', '10', '30', '100', '300'])
ax.minorticks_off()
ax.set_xlim(1, 420)
ax.set_xlabel('Current from the parked car battery (mA)')
ax.set_ylabel(f'Days until {BATT_AH} Ah loses {BATT_SHARE * 100:.0f} %')
c.save(fig, 'power_standby')

out = dict(budget=res, current=current, fuse=fuse_chk, rails_worst=rails, module_peak=peak, standby_days=stby, engine_off_minutes=engine_off, window_heaters=heaters,
           cable_loop_mohm={k: {'20C': 1e3 * r_loop(k, 20), '60C': 1e3 * r_loop(k)} for k in CU}, modes=LOAD,
           assumptions=dict(aux_efficiency=EFF_AUX, standby_efficiency=EFF_STBY, cable_one_way_m=CABLE_M, copper_c=T_CU, fixed_mohm=R_FIXED * 1e3,
                            fuse_continuous_share=AUTO_SHARE, car_own_drain_ma=CAR_OWN_MA))
c.write_results('power', out)
if __name__ == '__main__':
    print('power: battery worst case', ', '.join(f"{v} {res[v]['worst']['battery_w']:.0f} W, {current[v]['worst']['9.5']['8 AWG']['current_a']:.1f} A at 9.5 V" for v in VARS))
