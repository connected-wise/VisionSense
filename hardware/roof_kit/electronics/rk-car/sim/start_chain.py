#!/usr/bin/env python3
"""ngspice simulation of the automatic start of RK-CAR after a loss of the 23.5 V input.

usage: start_chain.py <work folder>        writes start-chain.png and start-chain.json next to this file

U72 (TPS3840) keeps Q22 off for a delay after +5V_AON and +3V3_AON return. Then Q22 pulls PWR_BTN low through C251.
U70 (MAX16150A) takes this as a press of the power button if PWR_BTN stays low for longer than its debounce time.
C251 must be empty before that. The script finds how long the press lasts after an off time of 0 to 30 s.

Inputs and where they come from (EX: web search excerpt of the datasheet, MEM: general knowledge, not looked up):
  U70 input: low below 1.5 V, high above 3.5 V at 5 V, pull-up 1.2 / 1.4 / 2.0 Mohm to VCC          EX, MAX16150
  U70 debounce 50 ms +/-20 %, switch-off after 6 s or 8 s (the sources disagree), -20 %             EX, MAX16150
  U72 delay = -ln(k) x RCT x C226, k = 0.36 / 0.29 / 0.26, RCT = 350 / 500 / 650 kohm               EX, TPS3840
  Capacitors: 1 uF +/-10 %, 4.7 uF +/-20 %. Low end times 0.70 for temperature and bias            tolerance UP, 0.70 assumed
  D54 breaks down at 6.7 V typical, no maximum found. Every case also runs without D54             EX, TPD1E0B04
  Q22 body diode 1e-12 A, on-resistance 0.5 ohm                                                     assumed
  +5V_AON falls and rises in 10 ms, 0 V in between                                                  assumed
Off time 0 stands for a short dip that resets U72 but does not empty C251. That is the worst case for C251.
The delay capacitor C226 is taken as empty. TI warns that the delay gets shorter if it is not (EX). A dip of a few
milliseconds is therefore outside of this model, see DESIGN.md 5.3.
"""
import json
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
VON, VLOW, VHIGH = 4.99, 1.5, 3.5
DEBOUNCE_MAX = 60.0                     # ms
SHUTDOWN_MIN = 6000 * 0.8               # ms
OFF = (0, 0.1, 0.2, 0.39, 0.55, 1.5, 5, 30)
U72 = {'low': (0.36, 350e3), 'typical': (0.29, 500e3), 'high': (0.26, 650e3)}
SETS = {  # R288, C251 low / typical / high, C226 low / typical / high, R308
    'first issue': dict(text='R288 470k, C251 1 uF, C226 1 uF, R308 open', r288=470e3, c251=(0.63e-6, 1e-6, 1.1e-6), c226=(0.63e-6, 1e-6, 1.1e-6), r308=None),
    'released': dict(text='R288 100k, C251 4.7 uF, C226 4.7 uF, R308 10k to +5V_AON', r288=100e3, c251=(2.63e-6, 4.7e-6, 5.64e-6), c226=(2.63e-6, 4.7e-6, 5.64e-6), r308=10e3)}

CIR = '''* RK-CAR start chain, {title}
Vaon aon 0 PWL(0 {von} 1 {von} {pwl} 1000 {von})
R288 pb aon {r288}
Rint pb aon {rint}
C251 pb d {c251} IC={von}
{r308}
* D54, breakdown minus 0.6 V of the diode model
Vz z 0 {clamp}
Dz pb z dcl
* Q22 is on before the loss and again after the delay of U72
Vg g 0 PWL(0 5 1 5 1.001 0 {t0} 0 {t1} 5 1000 5)
S1 d 0 g 0 sw
Db 0 d dbody
Cpb pb 0 100p IC={von}
Cd d 0 100p IC=0
Cg g 0 1p
.model sw SW(Ron=0.5 Roff=1e9 Vt=2 Vh=0.1)
.model dbody D(IS=1e-12 N=1)
.model dcl D(IS=1e-12 N=1)
.options method=gear reltol=1e-3
.control
tran {step} {stop} 0 {step} uic
set wr_singlescale
wrdata {out} v(pb) v(d) v(aon)
quit
.endc
.end
'''


def delay(part, c):
    k, r = U72[part]
    return -math.log(k) * r * c


def run(work, s, toff, c251, rint, tdel, clamp, name):
    back = 1 + toff + (0.02 if toff else 0)
    pwl = f'1.01 0 {1.01 + toff} 0 {1.02 + toff} {VON}' if toff else f'1.02 {VON}'
    t0 = back + tdel
    stop = t0 + 6
    out = f'{work}/{name}.txt'
    cir = CIR.format(title=name, von=VON, pwl=pwl, r288=s['r288'], rint=rint, c251=c251, clamp=clamp - 0.6, t0=t0, t1=t0 + 1e-4, stop=stop, step=5e-4, out=out,
                     r308=f"R308 d aon {s['r308']}" if s['r308'] else '* R308 open')
    p = f'{work}/{name}.cir'
    open(p, 'w').write(cir)
    r = subprocess.run(['ngspice', '-b', p], capture_output=True, text=True, timeout=300)
    if not os.path.exists(out):
        raise SystemExit(r.stdout + r.stderr)
    d = np.loadtxt(out, skiprows=0)
    os.remove(out)
    t, v = d[:, 0] - t0, d[:, 1]
    a = t > 3e-4
    ta, va = t[a], v[a]
    first = float(va[0])
    hi = np.argmax(va > VHIGH)
    lo = np.argmax(va > VLOW)
    return dict(start_v=round(first, 2), low_ms=round(float(ta[lo]) * 1e3) if first < VLOW else 0, released_ms=round(float(ta[hi]) * 1e3),
                peak_v=round(float(v.max()), 2)), (t, v, d[:, 3])


def main(work):
    os.makedirs(work, exist_ok=True)
    rows, waves = [], {}
    for name, s in SETS.items():
        for toff in OFF:
            one = []
            for ci, c in enumerate(s['c251']):
                for rint in (1.2e6, 2.0e6):
                    for part, ct in (('low', s['c226'][0]), ('typical', s['c226'][1])):
                        for clamp in (6.7, 99):
                            m, w = run(work, s, toff, c, rint, delay(part, ct), clamp, 'start')
                            one.append(dict(c251_uf=c * 1e6, pull_up_mohm=rint / 1e6, u72=part, d54=clamp, **m))
                            if toff == 0.39 and ci == 1 and rint == 1.2e6 and part == 'typical' and clamp == 6.7:
                                waves[name] = w
            typ = [r for r in one if r['u72'] == 'typical' and r['c251_uf'] == s['c251'][1] * 1e6 and r['d54'] == 6.7]
            worst = min(one, key=lambda r: r['low_ms'])
            rows.append(dict(parts=name, off_s=toff, press_low_ms=worst['low_ms'], worst_case=worst, press_typical_ms=min(r['low_ms'] for r in typ), press_high_ms=max(r['low_ms'] for r in one),
                             longest_until_released_ms=max(r['released_ms'] for r in one), highest_pwr_btn_v=max(r['peak_v'] for r in one),
                             start_guaranteed=min(r['low_ms'] for r in one) > DEBOUNCE_MAX, never_switches_off=max(r['released_ms'] for r in one) < SHUTDOWN_MIN))
            print(rows[-1])
    dly = {n: {p: round(delay(p, s['c226'][i]), 2) for i, p in enumerate(U72)} for n, s in SETS.items()}
    # rails that Q8 (220 ohm) and Q37 (470 ohm) empty while U72 waits. VIN_PWR_ON adds at least 55 ms (upstream note).
    # The start values are the full rail voltages, as if the module took nothing after the cut
    rails = []
    for n, s in SETS.items():
        for p, tol in (('low', 1.2), ('typical', 1.0)):
            t = dly[n][p] + 0.055
            hv, mv = 220 * (3 * 1000e-6 + 75e-6) * tol, 470 * (7 * 22e-6 + 8 * 10e-6 + 0.2e-6) * tol
            rails.append(dict(parts=n, delay=p, time_s=round(t, 2), sys_vin_hv_from_15v9=round(15.9 * math.exp(-t / hv), 2), som_5v_from_5v_mv=round(5e3 * math.exp(-t / mv), 1)))
    for r in rails:
        print(r)
    print(dly)
    json.dump(dict(model='ngspice, switch and diode model of Q22', debounce_max_ms=DEBOUNCE_MAX, shutdown_min_ms=SHUTDOWN_MIN, sets={k: v['text'] for k, v in SETS.items()},
                   u72_delay_s=dly, press=rows, rails_when_the_start_begins=rails), open(f'{HERE}/start-chain.json', 'w'), indent=1)
    plot(waves, dly)


def plot(waves, dly):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    ink, mute = '#222222', '#777777'
    fig, a = plt.subplots(figsize=(8, 3.9))
    for (n, w), c, lab in zip(waves.items(), ('#c4541a', '#1f6fb4'), ('first issue: 470k, 1 µF, R308 open', 'released: 100k, 4.7 µF, R308 10k to +5V_AON')):
        t, v, _ = w
        m = (t > -0.1) & (t < 0.7)
        a.plot(t[m] * 1e3, v[m], color=c, lw=1.8, label=lab)
    a.axhline(VLOW, color=mute, lw=1, ls=':')
    a.text(695, VLOW + 0.08, 'low below 1.5 V', ha='right', va='bottom', fontsize=8, color=mute)
    a.axvspan(0, DEBOUNCE_MAX, color='#eeeeee', lw=0)
    a.text(64, 5.9, 'longest debounce time, 60 ms', fontsize=8, color=mute, va='center')
    a.set_xlim(-100, 700), a.set_ylim(-0.3, 6.4)
    a.set_xlabel('time after U72 switches Q22 on, ms'), a.set_ylabel('PWR_BTN, V')
    a.set_title('Simulated button press after a 0.39 s gap of the 23.5 V, typical parts', loc='left', fontsize=10, color=ink)
    a.legend(fontsize=8, frameon=False, loc='lower right', bbox_to_anchor=(1, 0.3))
    a.grid(alpha=0.25)
    for s in ('top', 'right'):
        a.spines[s].set_visible(False)
    fig.tight_layout()
    fig.savefig(f'{HERE}/start-chain.png', dpi=130)


if __name__ == '__main__':
    main(os.path.abspath(sys.argv[1]))
