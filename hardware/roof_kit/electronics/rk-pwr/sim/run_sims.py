"""Runs the RK-PWR ngspice simulations, checks the results against the part limits and draws the plots.

    python run_sims.py [work folder]      needs ngspice, numpy and matplotlib

Netlists: load_dump.cir (front end), converter_step.cir (averaged two phase converter) and module_peak.cir (1 ms peak of the module
with the current limits, the hiccup counter, the undervoltage lockout and the overvoltage cut; the same netlist with other cable inductances
gives the limit for the battery cable). Each case replaces the first .param line.
The models are behavioural. They check the design equations and the interaction of the blocks, not the silicon.
"""
import json
import math
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
WORK = Path(sys.argv[1] if len(sys.argv) > 1 else tempfile.mkdtemp())
WORK.mkdir(parents=True, exist_ok=True)
BLUE, ORANGE, AQUA, INK, MUTED, GRID = '#257de0', '#f47230', '#00b894', '#1f2328', '#5b6470', '#e4e7eb'
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': '#b8bec6', 'axes.labelcolor': INK, 'text.color': INK, 'xtick.color': MUTED, 'ytick.color': MUTED,
                     'axes.grid': True, 'grid.color': GRID, 'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 1.6,
                     'axes.titlesize': 10, 'axes.titleweight': 'bold', 'axes.titlelocation': 'left', 'legend.frameon': False})
out, bad = {}, []


def run(cir, names, tag, **par):
    s = (HERE / cir).read_text()
    first = re.search(r'^\.param .*$', s, re.M).group(0)
    vals = dict(re.findall(r'(\w+)=(\S+)', first))
    vals.update({k: str(v) for k, v in par.items()})
    dat = WORK / f'{tag}.dat'
    s = s.replace(first, '.param ' + ' '.join(f'{k}={v}' for k, v in vals.items()), 1).replace('OUTFILE', str(dat)).replace('TENDVAL', vals.get('TEND', ''))
    f = WORK / f'{tag}.cir'
    f.write_text(s)
    dat.unlink(missing_ok=True)
    r = subprocess.run(['ngspice', '-b', str(f)], capture_output=True, text=True, timeout=600)
    if not dat.exists():
        raise SystemExit(f'{tag}: ngspice failed\n{r.stdout[-2000:]}{r.stderr[-2000:]}')
    d = np.loadtxt(dat)
    return d[:, 0] * 1e3, {n: d[:, i + 1] for i, n in enumerate(names)}


def chk(tag, ok, text):
    print(f"  {'ok  ' if ok else 'FAIL'} {text}")
    if not ok:
        bad.append(f'{tag}: {text}')


# ------------------------------------------------------------------------------------------------ front end
N = 'raw vprot vsby vds iq pq tmr on ss vcc pby vin mid'.split()
CASES = [('test_a_101v_5ms', 'Test A, 101 V, 0.5 ohm, 5 ms rise, 400 ms', dict(VPK=101, TR='5m', TD='400m', RI=0.5)),
         ('test_a_101v_10ms', 'Test A, 101 V, 0.5 ohm, 10 ms rise, 400 ms', dict(VPK=101, TR='10m', TD='400m', RI=0.5)),
         ('test_a_79v_4ohm', 'Test A, 79 V, 4 ohm, 10 ms rise, 40 ms, kit at 60 W', dict(VPK=79, TR='10m', TD='40m', RI=4, PLOAD=60)),
         ('test_a_no_cut', 'Test A, 101 V, 5 ms, with the U36 cut disabled (single fault)', dict(VPK=101, TR='5m', TD='400m', RI=0.5, CUT=0)),
         ('test_b_35v', 'Test B, 35 V clamped at the terminal, 5 ms rise, 400 ms', dict(VPK=35, TR='5m', TD='400m', RI=0.05, FLAT=1)),
         ('jump_26v', 'Jump start, 26 V (first 0.5 s of 60 s)', dict(VPK=26, TR='10m', TD='600m', RI=0.05, FLAT=1))]
runs = {}
for tag, title, par in CASES:
    t, d = run('load_dump.cir', N, tag, **par)
    runs[tag] = (t, d)
    w = t > 5
    lin = d['pq'] > 20                                                    # FET in its linear region
    e = float(np.trapezoid(np.clip(d['pq'], 0, None)[w & (t < 100)], t[w & (t < 100)] * 1e-3))
    hot = d['pq'][w].max()
    ton = float(np.trapezoid(lin[w & (t < 100)].astype(float), t[w & (t < 100)]))
    soa = 10.8 * 56 * math.sqrt(10 / max(ton, 0.1)) * 0.5                  # 10.8 A at 56 V, 10 ms, 25 C; half at 100 C case
    ride = d['on'][w].min() > 0.5 and d['ss'][w].min() > 0.95
    down = t[w][d['ss'][w] < 0.95]
    r = dict(title=title, battery_max=float(d['raw'][w].max()), vprot_max=float(d['vprot'][w].max()), standby_min=float(d['vsby'][w].min()),
             standby_max=float(d['vsby'][w].max()), fet_vds_max=float(d['vds'][w].max()), fet_peak_w=float(hot), fet_energy_j=e, fet_linear_ms=ton, fet_soa_w=soa,
             vcc_max=float(d['vcc'][w].max()), bypass_peak_w=float(d['pby'][w].max()), main_bus_rides_through=bool(ride),
             converters_off_ms=float(down.max() - down.min()) if len(down) else 0.0, input_a_max=float(d['iq'][w].max()))
    out[tag] = r
    print(f"\n{title}\n  battery {r['battery_max']:.1f} V, VPROT {r['vprot_max']:.1f} V, standby input {r['standby_min']:.1f} to {r['standby_max']:.1f} V, "
          f"FET {r['fet_vds_max']:.0f} V, {hot:.0f} W, {e * 1e3:.0f} mJ, main bus {'rides through' if ride else 'shuts off, converters off for %.0f ms' % r['converters_off_ms']}")
    chk(tag, r['vprot_max'] < 40, 'VPROT stays below 40 V (50 V parts, LM5176 rated 55 V)')
    chk(tag, r['fet_vds_max'] < 120, 'Q1 and Q2 VDS below 80 % of 150 V')
    chk(tag, hot < soa, f'Q1 or Q2 alone: {hot:.0f} W for {ton:.1f} ms against {soa:.0f} W allowed at 100 C case')
    chk(tag, 6.0 < r['standby_min'] and r['standby_max'] < 60, 'standby buck input stays between 6 V and 60 V, so 5 V and 3.3 V ride through')
    chk(tag, r['vcc_max'] < 80, 'LTC4364 VCC below 80 V')
    chk(tag, ride == (tag in ('test_b_35v', 'jump_26v')), 'main bus behaviour as designed')

fig, ax = plt.subplots(3, 2, figsize=(10, 7.6), sharex='col', gridspec_kw=dict(hspace=0.28, wspace=0.18))
t, d = runs['test_a_101v_5ms']
for c, (lo, hi) in enumerate(((15, 45), (0, 600))):
    a = ax[0, c]
    a.plot(t, d['raw'], color=BLUE, label='battery terminal')
    a.plot(t, d['vprot'], color=ORANGE, label='VPROT (after Q3)')
    a.plot(t, d['vsby'], color=AQUA, label='standby buck input')
    a.set_xlim(lo, hi), a.set_ylim(0, 110), a.set_ylabel('V')
    a.set_title('ISO 16750-2 Test A, 101 V, 0.5 ohm, 5 ms rise' if c == 0 else 'the whole event')
    b = ax[1, c]
    b.plot(t, np.clip(d['pq'], 0, None), color=BLUE)
    b.set_ylim(0, 120), b.set_ylabel('W'), b.set_title('Q1 + Q2 dissipation')
    e = ax[2, c]
    e.plot(t, d['iq'], color=BLUE)
    e.set_ylim(-2, 32), e.set_ylabel('A'), e.set_xlabel('ms'), e.set_title('battery current into the converters')
ax[0, 0].legend(loc='center right', fontsize=8)
fig.savefig(HERE / 'load_dump.png', dpi=130, bbox_inches='tight')
plt.close(fig)

fig, ax = plt.subplots(1, 2, figsize=(10, 3.2), sharey=True, gridspec_kw=dict(wspace=0.08))
for a, tag, ttl in ((ax[0], 'test_b_35v', 'Test B, 35 V: main bus rides through'), (ax[1], 'jump_26v', 'Jump start, 26 V: main bus rides through')):
    t, d = runs[tag]
    a.plot(t, d['raw'], color=BLUE, label='battery terminal')
    a.plot(t, d['vprot'], color=ORANGE, label='VPROT (after Q3)')
    a.set_xlim(0, 600), a.set_ylim(0, 45), a.set_xlabel('ms'), a.set_title(ttl)
ax[0].set_ylabel('V'), ax[0].legend(loc='upper right', fontsize=8)
fig.savefig(HERE / 'ride_through.png', dpi=130, bbox_inches='tight')
plt.close(fig)

# ------------------------------------------------------------------------------------------------ converter
M = 'bus voa vob share ia ib compa compb'.split()
steps = {}
for tag, title, par in (('step_9v5', '9.5 V in, matched within 1 %', dict(VIN=9.5)), ('step_13v5', '13.5 V in', dict(VIN=13.5)), ('step_26v', '26 V in', dict(VIN=26)),
                        ('step_9v5_worst', '9.5 V in, references at opposite limits (0.788 and 0.812 V)', dict(VIN=9.5, VRA=0.788, VRB=0.812))):
    t, d = run('converter_step.cir', M, tag, **par)
    steps[tag] = (t, d)
    pre = d['bus'][(t > 78) & (t < 80)].mean()
    st, rel = (t > 80) & (t < 100), t > 100
    r = dict(title=title, before=float(pre), dip=float(pre - d['bus'][st].min()), after=float(d['bus'][(t > 98) & (t < 100)].mean()), peak_after_release=float(d['bus'][rel].max()),
             startup_max=float(d['bus'][t < 40].max()), share_error_a=float(np.abs((d['ia'] - d['ib'])[(t > 98) & (t < 100)]).max()),
             share_error_step_a=float(np.abs((d['ia'] - d['ib'])[st]).max()))
    settled = np.abs(d['bus'][st] - r['after']) < 0.01 * 23.5
    r['settle_1pct_us'] = float((t[st][~settled].max() - 80) * 1e3) if (~settled).any() else 0.0
    out[tag] = r
    print(f"\nLoad step 4.7 to 11 A, {title}\n  bus {pre:.3f} V, dip {r['dip'] * 1e3:.0f} mV, then {r['after']:.3f} V, highest {max(r['peak_after_release'], r['startup_max']):.3f} V, "
          f"phase current difference {r['share_error_a'] * 1e3:.0f} mA settled, {r['share_error_step_a'] * 1e3:.0f} mA during the step")
    chk(tag, 23.5 * 0.96 < d['bus'][st].min(), 'bus stays above -4 % during the step')
    chk(tag, max(r['peak_after_release'], r['startup_max']) < 24.08, 'below the lowest overvoltage trip (24.08 V)')
    chk(tag, r['share_error_a'] < 0.3, 'phases share within 0.3 A')
fig, ax = plt.subplots(1, 2, figsize=(10, 3.4), gridspec_kw=dict(wspace=0.2))
t, d = steps['step_9v5']
ax[0].plot(t - 80, d['bus'], color=BLUE)
ax[0].set_xlim(-1, 5), ax[0].set_ylim(23.2, 23.6), ax[0].set_ylabel('V'), ax[0].set_xlabel('ms after the step'), ax[0].set_title('23.5 V bus, 4.7 A to 11 A at 9.5 V in')
ax[1].plot(t, d['ia'], color=BLUE, label='phase A')
ax[1].plot(t, d['ib'], color=ORANGE, label='phase B', lw=1.0)
ax[1].set_xlim(0, 120), ax[1].set_ylabel('A'), ax[1].set_xlabel('ms'), ax[1].set_title('Phase output currents: start, 4.7 A, step, release')
ax[1].legend(loc='upper left', fontsize=8)
fig.savefig(HERE / 'converter_step.png', dpi=130, bbox_inches='tight')
plt.close(fig)

# ------------------------------------------------------------------------------------------------ 1 ms module peak
K = 'bus car vin raw ila ilb ss run cnt comp en limb vprot'.split()
T5, T4 = dict(P0=172, P1=383), dict(P0=130, P1=246)                       # W behind J2: module / 0.95 + 35 W carrier loads, steady and peak
OLD = dict(R1S='1m', RU1='84.5k', RU2='13.7k', CEN='10n', CCZ='10n', HIC=1, VOV=24.92)
LOWCS, HIEN = dict(VCSA='100m', VCSB='100m'), dict(VEN=1.29, ISB='2u', IHY='4.3u')
GRID = (9.5, 10, 10.5, 11, 12, 13.5)
PEAKS = [('t5_typical', 'T5000, typical', T5), ('t5_cs_low', 'T5000, LM5176 peak limit 100 mV', {**T5, **LOWCS}),
         ('t5_cs_low_caps', 'T5000, peak limit 100 mV, bus capacitors -20 %', {**T5, **LOWCS, 'KC': 0.8}),
         ('t5_cs_low_ovp', 'T5000, peak limit 100 mV, overvoltage trip 24.08 V', {**T5, **LOWCS, 'VOV': 24.08}),
         ('t5_u1_low', 'T5000, U1 limit 45 mV', {**T5, 'U1L': '45m'}),
         ('t5_u1_low_cs_high', 'T5000, U1 limit 45 mV, peak limit 140 mV', {**T5, 'U1L': '45m', 'VCSA': '140m', 'VCSB': '140m'}),
         ('t5_en_high', 'T5000, EN threshold 1.29 V, EN currents low', {**T5, **HIEN}),
         ('t5_slope', 'T5000, slope ramp lowers the peak limit', {**T5, 'SLP': 1}),
         ('t5_slope_cs_low', 'T5000, slope ramp lowers a 100 mV limit', {**T5, **LOWCS, 'SLP': 1}),
         ('t5_slope_cs_low_ovp', 'T5000, slope ramp lowers a 100 mV limit, overvoltage trip 24.08 V', {**T5, **LOWCS, 'SLP': 1, 'VOV': 24.08}),
         ('t4_typical', 'T4000, typical', T4), ('t4_low', 'T4000, slope ramp lowers a 100 mV limit, capacitors -20 %', {**T4, **LOWCS, 'SLP': 1, 'KC': 0.8}),
         ('t4_en_high', 'T4000, EN threshold 1.29 V, U1 limit 45 mV', {**T4, **HIEN, 'U1L': '45m'}),
         ('old_typical', 'T5000, values before the review (hiccup on, R201 1 mOhm)', {**T5, **OLD}),
         ('old_no_hiccup', 'T5000, values before the review, only the hiccup off', {**T5, **OLD, 'HIC': 0})]


def one(job):
    tag, vb, par = job
    t, d = run('module_peak.cir', K, f'peak_{tag}_{vb}', VB=vb, **par)
    a = t > 59.9
    lo, car = float(d['bus'][a].min()), float(d['car'][a].min())
    return t, d, dict(battery_v=vb, bus_min=lo, bus_max=float(d['bus'][a].max()), carrier_min=car, vin_min=float(d['vin'][a].min()), inductor_a=float(d['ila'][a].max()),
                      limit_cycles=float(min(128, 128 * d['cnt'][a].max())), rides_through=bool(min(lo, car) > 17.8 and d['run'][a].min() > .5))


print('\n1 ms module peak: lowest battery voltage of the grid from which the bus rides through')
with ThreadPoolExecutor(2) as ex:
    res = list(ex.map(one, [(tag, vb, par) for tag, _, par in PEAKS for vb in GRID]))
pk = {}
for i, (tag, title, _) in enumerate(PEAKS):
    rows = [r for _, _, r in res[i * len(GRID):(i + 1) * len(GRID)]]
    pk[tag] = {r['battery_v']: res[i * len(GRID) + j][:2] for j, r in enumerate(rows)}
    good = None
    for r in reversed(rows):
        if not r['rides_through']:
            break
        good = r
    out['peak_' + tag] = dict(title=title, rides_from_v=good and good['battery_v'], rows=rows)
    print(f"  {title}: " + (f"from {good['battery_v']} V, bus {good['bus_min']:.1f} to {good['bus_max']:.2f} V, converter input {good['vin_min']:.1f} V, "
                            f"{'128 or more' if good['limit_cycles'] > 127.9 else '%.0f' % good['limit_cycles']} cycles in current limit" if good else 'fails at every voltage'))
for tag in ('t5_typical', 't4_typical', 't4_low', 't4_en_high'):
    v = out['peak_' + tag]['rides_from_v']
    chk(tag, v is not None and v <= 9.5, 'rides through from 9.5 V')
worst5 = [out['peak_' + t]['rides_from_v'] for t, _, _ in PEAKS if t.startswith('t5')]
chk('t5', None not in worst5 and max(worst5) <= 12, f'every T5000 corner rides through from {max(v or 99 for v in worst5)} V')
fig, ax = plt.subplots(1, 2, figsize=(10, 3.2), sharey=True, gridspec_kw=dict(wspace=0.08))
for a, vb in ((ax[0], 9.5), (ax[1], 12)):
    for tag, c, lb in (('t5_typical', BLUE, 'values fitted now'), ('t5_cs_low', AQUA, 'fitted now, 100 mV peak limit'), ('old_typical', ORANGE, 'values before the review')):
        t, d = pk[tag][vb]
        a.plot(t - 60, d['bus'], color=c, label=lb)
    a.set_xlim(-1, 6), a.set_ylim(0, 27), a.set_xlabel('ms after the start of the peak'), a.set_title(f'23.5 V bus, T5000 peak, {vb} V battery')
ax[0].set_ylabel('V'), ax[0].legend(loc='center right', bbox_to_anchor=(1, 0.62), fontsize=8)
fig.savefig(HERE / 'module_peak.png', dpi=130, bbox_inches='tight')

# ------------------------------------------------------------------------------------------------ inductance of the battery cable
# A converter with a steady output power is a negative resistance at its input. With too much inductance in the cable, the input
# filter starts to swing. Steady load, a push of 20 W for 1 ms at 60 ms, then the swing of VIN_PWR is measured
def cable(job):
    lb, rb, vb, p, tpk = job
    par = dict(VB=vb, RB=f'{rb}m', LB=f'{lb}u', P0=round(p - 89.3, 1), P1=round(p - 89.3 + 20, 1), TEND='90m') if tpk is None else dict(VB=vb, RB=f'{rb}m', LB=f'{lb}u', **tpk)
    t, d = run('module_peak.cir', K, f'cable_{lb}_{rb}_{vb}_{p}', **par)
    if tpk is not None:
        a = t > 59.9
        return t, d, dict(cable_uh=lb, cable_mohm=rb, battery_v=vb, bus_min=float(d['bus'][a].min()), vin_min=float(d['vin'][a].min()), vin_max=float(d['vin'][a].max()),
                          rides_through=bool(min(d['bus'][a].min(), d['car'][a].min()) > 17.8 and d['run'][a].min() > .5))
    pp = lambda lo, hi: float(np.ptp(d['vin'][(t >= lo) & (t < hi)]))
    first, last = pp(62, 66), pp(86, 90)
    return t, d, dict(cable_uh=lb, cable_mohm=rb, battery_v=vb, load_w=p, swing_after_push_v=first, swing_at_end_v=last, vin_min=float(d['vin'][t > 60].min()),
                      vin_max=float(d['vin'][t > 60].max()), stable=bool(last < .05))


UH = (3, 4, 4.5, 5, 5.5, 6, 6.5, 7, 8)
SETS = [('300 W, 9.5 V, 20 mOhm', 20, 9.5, 300), ('263 W, 9.5 V, 20 mOhm', 20, 9.5, 263), ('300 W, 9.5 V, 35 mOhm', 35, 9.5, 300), ('300 W, 13.5 V, 20 mOhm', 20, 13.5, 300)]
print('\nInductance of the battery cable loop, both ways together')
with ThreadPoolExecutor(2) as ex:
    res = list(ex.map(cable, [(u_, rb, vb, p, None) for _, rb, vb, p in SETS for u_ in UH]))
    peak4 = list(ex.map(cable, [(4, 20, vb, 'peak_' + n, q) for n, q in (('t5', T5), ('t4', T4)) for vb in (9.5, 10.5, 12)]))
keep = {}
for i, (title, rb, vb, p) in enumerate(SETS):
    part = res[i * len(UH):(i + 1) * len(UH)]
    rows = [r for _, _, r in part]
    good = [r['cable_uh'] for r in rows if r['stable']]
    first_bad = next((r['cable_uh'] for r in rows if not r['stable']), None)
    out[f'cable_{p}w_{vb}v_{rb}mohm'] = dict(title=title, stable_up_to_uh=max((u_ for u_ in good if first_bad is None or u_ < first_bad), default=None), swings_from_uh=first_bad, rows=rows)
    keep[title] = {r['cable_uh']: q[:2] for r, q in zip(rows, part)}
    print(f"  {title}: stable at " + ', '.join(f'{u_:g}' for u_ in good) + ' uH; ' + (f'swings from {first_bad:g} uH, input {rows[UH.index(first_bad)]["vin_min"]:.1f} to {rows[UH.index(first_bad)]["vin_max"]:.1f} V' if first_bad else 'no swing in this range'))
    chk('cable', all(r['stable'] for r in rows if r['cable_uh'] <= 4), f'{title}: a loop of 4 uH is stable')
out['cable_peak_4uh'] = dict(title='1 ms module peak with a cable loop of 4 uH and 20 mOhm', rows=[dict(module=m, **r) for m, (_, _, r) in zip(['T5000'] * 3 + ['T4000'] * 3, peak4)])
for m, (_, _, r) in zip(['T5000'] * 3 + ['T4000'] * 3, peak4):
    print(f"  {m} peak, {r['battery_v']} V, 4 uH: bus at least {r['bus_min']:.1f} V, converter input {r['vin_min']:.1f} to {r['vin_max']:.1f} V, {'rides through' if r['rides_through'] else 'FAILS'}")
chk('cable peak', all(r['rides_through'] for _, _, r in peak4[3:]), 'T4000 peak rides through from 9.5 V with a loop of 4 uH')
fig, ax = plt.subplots(1, 2, figsize=(10, 3.2), sharey=True, gridspec_kw=dict(wspace=0.08))
for a, title in ((ax[0], SETS[0][0]), (ax[1], SETS[1][0])):
    for u_, c in ((5.5, ORANGE), (4, BLUE)):
        t, d = keep[title][u_]
        a.plot(t - 60, d['vin'], color=c, label=f'{u_:g} uH', lw=1.0)
    a.set_xlim(-2, 30), a.set_ylim(0, 18), a.set_xlabel('ms after a push of 20 W'), a.set_title(f'VIN_PWR, {title}')
ax[0].set_ylabel('V'), ax[0].legend(loc='upper left', fontsize=8, ncol=2)
fig.savefig(HERE / 'cable_inductance.png', dpi=130, bbox_inches='tight')
plt.close(fig)
json.dump(out, open(HERE / 'results.json', 'w'), indent=1)
print()
if bad:
    raise SystemExit('FAILED\n' + '\n'.join(bad))
print('all simulation checks pass')
