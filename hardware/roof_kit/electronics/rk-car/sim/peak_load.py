#!/usr/bin/env python3
"""ngspice simulation of the module peak load on SYS_VIN_HV, with and without the added capacitors.

usage: peak_load.py <work folder>        writes peak-load.png, soft-start.png, peak-load.json and peak-load.cir next to this file

Averaged model of U11 (SiC437A buck, 23.5 V to 15.9 V). The inductor current follows a current command that the voltage
loop sets and that is clamped at the average current limit. Switching ripple is not modelled, only its effect on the limit.

Inputs and where they come from:
  15.9 V, 3.3 uH, 1 mOhm sense, 17 x 22 uF 25 V 0805   upstream schematic, sheet DCDC. X6S instead of X5R since ECO-16
  20 % of nominal left on these capacitors at 16 V     assumed, typical for 0805, the same for X5R and X6S
  valley current limit 14 A (R41 = 200k, upstream) and 18 A (R41 = 499k, ECO-03), +/-20 %   SiC437 datasheet Rev B as seen in search
      excerpts, not read in the original
  half of the 3.1 A ripple added to the valley limit   calculated for 500 kHz (assumed)
  EEHZU1E102UP: 1000 uF +/-20 %, 8 mOhm                Panasonic and distributor pages, search excerpts
  200 W (T4000) and 330 W (T5000) for 1 ms             spec.yaml
  90 W and 130 W before and after the peak             highest module power mode, spec.yaml
  PGOOD falls at 90 % of the output = 14.31 V          SiC43x user manual, search excerpt
  loop gains: 60 A/V proportional, 0.5 uA/V into 1 uF (0.5e6 A/V/s) integral, 0.05 for the anti-windup, 4 us inductor
      current response, 84 % largest duty              ASSUMED. Chosen by hand, not from the SiC437. The key "gain_check"
      in peak-load.json repeats the important cases with half and double gain

The model can show how much charge is missing. It cannot show if the real converter is stable with 3 mF.
"""
import json
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
VSET, PG, VMOD = 15.9, 0.9 * 15.9, 7.0
CER = 17 * 22e-6 * 0.20
RIPPLE = 3.1
LIM = {'upstream R41, 14 A valley': 14.0, 'ECO-03 R41, 18 A valley': 18.0}

CIR = '''* RK-CAR SYS_VIN_HV, {title}
.param L=3.3u ILIM={ilim} VREF={vref}
Vcc vcc 0 {vcc}
* voltage loop: proportional and integral, integrator held back at the limit
Btgt tgt 0 V = VREF*min(1, max(0, (time-{t0})/{tss}))
Berr err 0 V = V(tgt)-V(out)
Bint 0 xi I = {ki}*V(err) - 0.05*(V(raw)-V(cmd))
Cint xi 0 1u IC=0
Braw raw 0 V = {kp}*V(err)+V(xi)
Bcmd cmd 0 V = max(0, min(ILIM, V(raw)))
* power stage: inductor current follows the command within the voltage that the duty limit allows
Bsw sw 0 V = max(0, min(0.84*V(vcc), V(out)+L/4u*(V(cmd)-I(VL))))
VL sw sl 0
L1 sl out {{L}} IC=0
Rs out hv 1m
Ccer out 0 {cer} IC={ic}
{bulk}
* module: constant power, resistor below 5 V
Bload hv 0 I = V(hv) > 5 ? ({pw})/V(hv) : V(hv)*({pw})/25
.options method=gear reltol=1e-4
.control
tran {step} {stop} 0 {step} uic
set wr_singlescale
set wr_vecnames
wrdata {out} v(hv) i(VL) v(tgt)
quit
.endc
.end
'''


def run(work, name, title, ilim, ncap, tol, pw, stop=8e-3, t0=-1.0, tss=1e-3, step=1e-6, ic=VSET, vcc=23.5, gain=1.0):
    bulk = '' if not ncap else f'Rb hv nb {8e-3 / ncap}\nCb nb 0 {ncap * 1000e-6 * tol} IC={ic}'
    cir = CIR.format(title=title, ilim=ilim, vref=VSET, vcc=vcc, cer=CER, ic=ic, bulk=bulk, pw=pw, stop=stop, step=step, t0=t0, tss=tss, out=f'{work}/{name}.txt',
                     kp=60 * gain, ki=0.5 * gain)
    p = f'{work}/{name}.cir'
    open(p, 'w').write(cir)
    r = subprocess.run(['ngspice', '-b', p], capture_output=True, text=True, timeout=300)
    f = f'{work}/{name}.txt'
    if not os.path.exists(f):
        raise SystemExit(r.stdout + r.stderr)
    return np.loadtxt(f, skiprows=1), cir


def main(work):
    os.makedirs(work, exist_ok=True)
    for f in os.listdir(work):
        os.remove(os.path.join(work, f))
    res, waves = [], {}
    T = 5e-3                                # the start-up of the model has settled by then
    for mod, base, peak in (('T4000', 90, 200), ('T5000', 130, 330)):
        for lim, valley in LIM.items():
            for ltol in (1.0, 0.8):
                for ncap, ctol in ((0, 1.0), (3, 1.0), (3, 0.8)):
                    ilim = valley * ltol + RIPPLE / 2
                    k = f'{mod}_{int(valley)}_{int(ltol * 100)}_{ncap}_{int(ctol * 100)}'
                    pw = f'time < {T} ? {base} : time < {T + 1e-3} ? {peak} : {base}'
                    d, cir = run(work, k, k, ilim, ncap, ctol, pw, stop=T + 5e-3)
                    t, v, i = d[:, 0], d[:, 1], d[:, 2]
                    a = t >= T - 1e-4
                    ok = v[a] >= PG
                    below = float(np.sum(np.diff(t[a]) * (v[a][1:] < PG)))
                    res.append(dict(module=mod, base_w=base, peak_w=peak, r41=lim, limit_tolerance=ltol, average_limit_a=round(ilim, 2), added_capacitors=ncap,
                                    capacitance_tolerance=ctol, min_v=round(float(v[a].min()), 2), time_below_pgood_us=round(below * 1e6), power_good_holds=bool(ok.all()),
                                    module_range_holds=bool(v[a].min() >= VMOD), peak_inductor_a=round(float(i[a].max()), 1)))
                    waves[k] = (t, v, i)
    open(f'{HERE}/peak-load.cir', 'w').write(cir.replace(f'{work}/', ''))
    # how many capacitors a T5000 would need with every tolerance at the low end
    need = []
    for n in range(3, 9):
        d, _ = run(work, f'need_{n}', 'capacitor count', 18 * 0.8 + RIPPLE / 2, n, 0.8, f'time < {T} ? 130 : time < {T + 1e-3} ? 330 : 130', stop=T + 3e-3)
        need.append(dict(capacitors=n, min_v=round(float(d[d[:, 0] > T - 1e-4, 1].min()), 2)))
    # lowest average current limit that keeps power good on a T5000 with the three fitted capacitors
    lowest = []
    for ctol in (1.0, 0.8):
        lo, hi = 14.0, 20.0
        while hi - lo > 0.05:
            m = (lo + hi) / 2
            d, _ = run(work, 'limit', 'current limit', m, 3, ctol, f'time < {T} ? 130 : time < {T + 1e-3} ? 330 : 130', stop=T + 3e-3)
            lo, hi = (lo, m) if d[d[:, 0] > T - 1e-4, 1].min() >= PG else (m, hi)
        lowest.append(dict(capacitance_tolerance=ctol, average_limit_a=round(hi, 1), valley_limit_a=round(hi - RIPPLE / 2, 1), share_of_nominal=round((hi - RIPPLE / 2) / 18, 2)))
    # the loop gains are assumed: how much do they matter?
    gains = []
    for mod, base, peak in (('T4000', 90, 200), ('T5000', 130, 330)):
        for ltol, ctol in ((1.0, 1.0), (0.8, 0.8)):
            for g in (0.5, 1.0, 2.0):
                d, _ = run(work, 'gain', 'gain check', 18 * ltol + RIPPLE / 2, 3, ctol, f'time < {T} ? {base} : time < {T + 1e-3} ? {peak} : {base}', stop=T + 3e-3, gain=g)
                gains.append(dict(module=mod, limit_tolerance=ltol, capacitance_tolerance=ctol, gain_factor=g, min_v=round(float(d[d[:, 0] > T - 1e-4, 1].min()), 2)))
    # ripple test for constant on-time control (CALC): time constant of the output against half of the on-time
    f, z = 500e3, lambda w: 1 / (1j * w * CER + 1 / (8e-3 / 3 + 1 / (1j * w * 3e-3)))
    zz = z(2 * np.pi * f)
    ripple = dict(note='output impedance without inductance and copper, 500 kHz assumed', esr_time_constant_us=round(8e-3 / 3 * 3e-3 * 1e6, 1), half_on_time_us=round(VSET / 23.5 / f / 2 * 1e6, 2),
                  impedance_mohm=round(abs(zz) * 1e3, 2), phase_deg=round(float(np.degrees(np.angle(zz)))), ripple_mv_pp=round(RIPPLE * abs(zz) * 1e3, 1))
    # soft start into the capacitors, module off (5 W)
    ss = []
    for tss, name in ((3e-3, '3 ms, upstream R41'), (6e-3, '6 ms, ECO-03'), (3.6e-3, '3.6 ms, shortest for ECO-03')):
        valley = 14 if 'upstream' in name else 18
        for ncap in (0, 3):
            d, _ = run(work, f'ss_{tss}_{ncap}', name, valley + RIPPLE / 2, ncap, 1.2 if ncap else 1, '5', stop=12e-3, t0=1e-3, tss=tss, ic=0)
            ss.append(dict(soft_start=name, added_capacitors=ncap, capacitance_tolerance=1.2 if ncap else 1, peak_inductor_a=round(float(d[:, 2].max()), 1),
                           average_limit_a=valley + RIPPLE / 2, largest_lag_behind_target_v=round(float((d[:, 3] - d[:, 1])[d[:, 0] > 1e-3].max()), 2)))
            waves[f'ss_{tss}_{ncap}'] = (d[:, 0], d[:, 1], d[:, 2])
    json.dump(dict(model='averaged converter, ngspice', pgood_v=round(PG, 2), effective_ceramic_uf=round(CER * 1e6), peak_load=res, t5000_low_end=need, t5000_lowest_limit=lowest, gain_check=gains, ripple=ripple, soft_start=ss), open(f'{HERE}/peak-load.json', 'w'), indent=1)
    for r in res:
        print(f"{r['module']} {r['peak_w']} W  limit {r['average_limit_a']:5.2f} A  caps {r['added_capacitors']} x{r['capacitance_tolerance']}  min {r['min_v']:5.2f} V  "
              f"below PGOOD {r['time_below_pgood_us']:4d} us  {'holds' if r['power_good_holds'] else 'POWER BAD'}{'' if r['module_range_holds'] else ', BELOW 7 V'}")
    for r in need + lowest + gains + [ripple] + ss:
        print(r)
    plot(waves, T)


def plot(waves, T):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    ink, mute = '#222222', '#777777'
    ser = [('14_100_0_100', 'as upstream: no added capacitors, 15.6 A', '#c4541a', '-'), ('14_100_3_100', '3 x 1 mF, 15.6 A', '#8a63b8', '-'),
           ('18_100_3_100', '3 x 1 mF and ECO-03, 19.6 A', '#1f6fb4', '-'), ('18_80_3_80', 'same, all tolerances at the low end, 16.0 A', '#1f6fb4', '--')]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.4), sharey=True)
    for a, (mod, p) in zip(ax, (('T4000', 200), ('T5000', 330))):
        a.axvspan(0, 1, color='#eeeeee', lw=0)
        for k, lab, c, ls in ser:
            t, v, _ = waves[f'{mod}_{k}']
            m = (t > T - 5e-4) & (t < T + 4e-3)
            a.plot((t[m] - T) * 1e3, v[m], color=c, ls=ls, lw=1.8, label=lab)
        a.axhline(PG, color=mute, lw=1, ls=':')
        a.text(3.95, PG - 0.12, 'power good falls, 14.31 V', ha='right', va='top', color=mute, fontsize=8)
        a.axhline(VMOD, color=mute, lw=1, ls=':')
        a.text(3.95, VMOD + 0.12, 'module minimum, 7 V', ha='right', va='bottom', color=mute, fontsize=8)
        a.set_title(f'{mod}: {p} W for 1 ms (grey)', loc='left', fontsize=10, color=ink)
        a.set_xlabel('time, ms')
        a.set_xlim(-0.5, 4), a.set_ylim(4, 17)
        a.grid(alpha=0.25)
        for s in ('top', 'right'):
            a.spines[s].set_visible(False)
    ax[0].set_ylabel('SYS_VIN_HV at the module, V')
    ax[0].legend(fontsize=8, frameon=False, loc='lower left', bbox_to_anchor=(0, 0.28))
    fig.tight_layout()
    fig.savefig(f'{HERE}/peak-load.png', dpi=130)
    fig, a = plt.subplots(figsize=(7, 3.8))
    for k, lab, c in (('ss_0.003_0', '3 ms, upstream capacitors', mute), ('ss_0.003_3', '3 ms, 3 x 1 mF +20 %', '#c4541a'), ('ss_0.006_3', '6 ms (ECO-03), 3 x 1 mF +20 %', '#1f6fb4')):
        t, v, i = waves[k]
        a.plot(t * 1e3, i, color=c, lw=1.8, label=lab)
    a.set_xlabel('time, ms'), a.set_ylabel('U11 inductor current, A'), a.grid(alpha=0.25), a.legend(fontsize=8, frameon=False)
    a.set_title('Soft start into the SYS_VIN_HV capacitors', loc='left', fontsize=10)
    for s in ('top', 'right'):
        a.spines[s].set_visible(False)
    fig.tight_layout()
    fig.savefig(f'{HERE}/soft-start.png', dpi=130)


if __name__ == '__main__':
    main(os.path.abspath(sys.argv[1]))
