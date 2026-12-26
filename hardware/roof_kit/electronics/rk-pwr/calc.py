"""RK-PWR design calculations. Every component value on the schematic that needs a number is derived or checked here.

    python calc.py            prints the tables that DESIGN.md quotes and stops with an error if a check fails
    python calc.py --json F   also writes the results to F

Datasheet constants carry a comment with their origin. "[s]" means the value was read in a search excerpt of the vendor
datasheet, not in the opened file; "[m]" means general device knowledge that must be checked before boards are ordered.
"""
import json
import math
import sys

pi = math.pi
R = {}          # results
bad = []


def chk(name, ok, text):
    if not ok:
        bad.append(name)
    print(f"  {'ok  ' if ok else 'FAIL'} {name}: {text}")


def head(t):
    print(f'\n== {t}')


# ------------------------------------------------------------------------------------------------ requirements (spec.yaml)
VBUS, TOL, PBUS, VBAT_FULL = 23.5, 0.02, 300.0, 9.5
OVP_SPEC, CARRIER_OPEN = 25.0, 25.4
V_DUMP, T_DUMP = 101.0, 0.4

# ================================================================================================ surge stopper, LTC4364-2
head('Surge stopper U1 (LTC4364-2)')
VREF_FE = 1.25                                  # UV, OV and FB thresholds [s: OV 1.22 1.25 1.28]
RT4 = 187 + 44.2 + 2.1 + 7.87
uv = VREF_FE * RT4 / (44.2 + 2.1 + 7.87)
ov = VREF_FE * RT4 / (2.1 + 7.87)
vcut = 1.24 * RT4 / 7.87
R['vcut'] = vcut
clamp = VREF_FE * (140 + 4.99) / 4.99
print(f'  under-voltage turn-on {uv:.2f} V, retry blocked above {ov:.1f} V, output clamp {clamp:.1f} V ({clamp * 1.22 / 1.25 * .985:.1f} to {clamp * 1.28 / 1.25 * 1.015:.1f} V)')
vr_lo, vr_hi = 1.224 - .009, 1.259 + .009       # LMV431B reference over -40 to 85 C [s], LMV331 offset over temperature 9 mV [m]
vc_lo, vc_hi = vr_lo * (1 + (RT4 / 7.87 - 1) * .98), vr_hi * (1 + (RT4 / 7.87 - 1) * 1.02)
print(f'  U36 stops the converters above {vcut:.1f} V at the battery ({vc_lo:.1f} to {vc_hi:.1f} V over temperature)')
chk('Test B rides through', 35 < min(vc_lo, clamp * 1.22 / 1.25 * .985 + 1), 'a 35 V suppressed load dump stays below the cut')
chk('jump start passes', 26 < clamp * 1.22 / 1.25 * .985, '26 V stays below the lowest clamp level, so nothing trips')
chk('clamp vs converter', clamp * 1.28 / 1.25 * 1.02 < 50, 'highest clamp level is below the 50 V ceramic and the 55 V LM5176 operating limit')
RS1 = 0.75e-3
ilim = [v / RS1 for v in (45e-3, 50e-3, 55e-3)]  # [s]
i_in = PBUS / 0.94 / VBAT_FULL
print(f'  current limit {ilim[0]:.0f}/{ilim[1]:.0f}/{ilim[2]:.0f} A, full-load input current at 9.5 V {i_in:.1f} A')
def t_oc(vds):                                   # overcurrent timer, 10 uA + 3.36 uA/V x (VCC - OUT - 0.5 V) [s]
    return C_TMR0 * 1.35 / (10e-6 + 3.36e-6 * max(0, vds - .5))


C_TMR0 = 22e-9
for txt, vds, i in (('overload, output at 3 V', 11, ilim[2]), ('dead short, foldback to 25 mV (30 mV assumed at most)', 14, 30e-3 / RS1)):
    t_, p_ = t_oc(vds), vds * i
    ps = 10.8 * 56 * math.sqrt(10 / (t_ * 1e3)) * .5
    chk(txt, p_ < ps, f'{i:.0f} A x {vds} V = {p_:.0f} W for {t_ * 1e3:.2f} ms in ONE FET against {ps:.0f} W at 100 C case')
chk('U1 timer during the module peak', t_oc(2.0) > 1.1e-3, f'with 2 V across the FETs U1 may limit for {t_oc(2.0) * 1e3:.1f} ms, the peak lasts 1 ms')
chk('input current margin', ilim[0] > 1.2 * i_in, f'{ilim[0]:.0f} A > 1.2 x {i_in:.1f} A')

C_TMR = 22e-9
VCC_CL = 67.0                                   # SMAJ58A conducts from 64.4 V (min) at 1 mA, about 67 V at 15 mA [m]


def dump(slew, i_load, c_tmr=C_TMR, vpk=V_DUMP, dt=1e-6):
    """FET stress from the moment the output clamps until HGATE is pulled low. slew in V/s. The battery is a ramp, then flat."""
    v, t, q, e, pk = clamp, 0.0, 0.0, 0.0, 0.0
    warn = False
    vtmr = 0.0
    while True:
        v = min(vpk, clamp + slew * t)
        vds = v - clamp
        d = max(0.0, min(v, VCC_CL) - clamp)    # the timer looks at the clamped VCC pin
        itmr = 5e-6 if warn else 2e-6 + 0.644e-6 * max(0, d - 0.5)     # [s] OV timer law, 5 uA after the 1.25 V warning
        vtmr += itmr / c_tmr * dt
        warn = warn or vtmr >= 1.25
        p = vds * i_load
        e += p * dt
        pk = max(pk, p)
        t += dt
        if vtmr >= 1.35:
            return dict(t_ms=t * 1e3, vds=vds, p_pk=pk, e_j=e)


i_clamp = PBUS / 0.95 / clamp
R['dump'] = {}
for name, slew in (('10 ms rise', 0.8 * (V_DUMP - 14) / 10e-3), ('5 ms rise', 0.8 * (V_DUMP - 14) / 5e-3)):
    d = dump(slew, i_clamp)
    R['dump'][name] = d
    # SOA: 10.8 A at 56 V for 10 ms at 25 C case [s, Infineon product brief]; time scaling with sqrt(t) as for a thermal limit,
    # linear derating to the 100 C case temperature with Tj max 175 C [m]
    p_soa = 10.8 * 56 * math.sqrt(10 / d['t_ms']) * (175 - 100) / (175 - 25)
    d['p_soa_100c'] = p_soa
    print(f"  U36 failed, {name}: on time in regulation {d['t_ms']:.2f} ms, end VDS {d['vds']:.0f} V, peak {d['p_pk']:.0f} W, {d['e_j'] * 1e3:.0f} mJ; "
          f"one FET may take {p_soa:.0f} W for that time at 100 C case")
    chk(f'SOA without U36, {name}', d['p_pk'] < p_soa, f"peak power {d['p_pk']:.0f} W in ONE FET (no sharing assumed) < {p_soa:.0f} W")
t_slow = dump(200.0, i_clamp)
print(f"  slow over-voltage, 200 V/s: {t_slow['t_ms']:.1f} ms, peak {t_slow['p_pk']:.0f} W")
c_in = 3 * 10e-6 + 4 * 56e-6 + 8 * 4.7e-6
sl = 20e-6 / 6.8e-9                              # HGATE 20 uA [m], 6.8 nF is the datasheet compensation value [s]
print(f'  inrush: gate slew {sl:.0f} V/s, {c_in * sl:.2f} A into {c_in * 1e6:.0f} uF')
p_r = (V_DUMP - VCC_CL) ** 2 / 2200
chk('VCC resistor', p_r < 1.0, f'{p_r:.2f} W for {T_DUMP * 1e3:.0f} ms in a 0.5 W 1210 part, {(V_DUMP - VCC_CL) / 2200 * 1e3:.0f} mA into D103')
vcc6 = 6 - 750e-6 * 2200
chk('VCC during a 6 V crank', vcc6 > 4 and uv < 5.8, f'worst drop leaves {vcc6:.2f} V at the VCC pin (4 V needed), U1 stays on down to {uv:.2f} V')
vsb6 = 6 - .05 - .4
print(f'  crank to 6 V: main bus off, standby buck input {vsb6:.2f} V, 5 V rail about {vsb6 - .35:.1f} V in dropout, 3.3 V rail in regulation')
print('  battery TVS: SMCJ120A stand-off 120 V, breakdown 133 to 147 V; SMCJ18A stand-off 18 V in the negative direction')
chk('TVS silent in load dump', 120 > V_DUMP, '120 V stand-off > 101 V')
chk('TVS silent in reverse', 18 > 14, '18 V stand-off > 14 V')
hot = 1.6                                        # RDS(on) at 100 C against 25 C [m]
p_q12, p_q3, p_rs = i_in ** 2 * 4.8e-3 / 2 * hot, i_in ** 2 * 2.0e-3 * hot, i_in ** 2 * RS1
R['front_loss'] = p_q12 + p_q3 + p_rs
print(f'  conduction loss at 9.5 V full load: Q1+Q2 {p_q12:.1f} W, Q3 {p_q3:.1f} W, R201 {p_rs:.1f} W; at 13.5 V {(9.5 / 13.5) ** 2 * R["front_loss"]:.1f} W in total')

# ================================================================================================ main converter, 2 x LM5176
head('Main converter, two LM5176 phases')
FB = 0.8                                         # 0.788 0.800 0.812 V [s]
RT_, RB_ = 102e3, 3.6e3
vout = FB * (1 + RT_ / RB_)
lo, hi = 0.788 * (1 + RT_ / RB_ * .998), 0.812 * (1 + RT_ / RB_ * 1.002)
R['vout'] = vout
print(f'  output {vout:.2f} V, {lo:.2f} to {hi:.2f} V over reference and divider tolerance')
drop = 6e-3 * PBUS / VBUS / 2
chk('bus tolerance', lo - drop > VBUS * (1 - TOL) and hi < VBUS * (1 + TOL), f'{lo - drop:.2f} V (full load, after the 6 mOhm shunt) to {hi:.2f} V, limits {VBUS * (1 - TOL):.2f} to {VBUS * (1 + TOL):.2f} V')
# RT: electrical table gives 200 kHz at 40 k and 390 kHz at 20 k [s]; straight line in period through both points
k = (1 / 200e3 - 1 / 390e3) / 20e3
t0 = 1 / 390e3 - 20e3 * k
fsw = 1 / (t0 + 32.4e3 * k)
R['fsw'] = fsw
print(f'  switching frequency with RT = 32.4 k: {fsw / 1e3:.0f} kHz, the supervisor synchronises both phases at 260 kHz and 180 degrees')
L, RS, ACS, GMS = 4.7e-6, 4e-3, 5, 2e-6          # slope amplifier 2 uS [s], current sense gain 5 [m]
print(f'  slope capacitor {GMS * L / (RS * ACS) * 1e12:.0f} pF calculated, 470 pF fitted')
IPH = PBUS / VBUS / 2
rows = []
RDS = 2.2e-3 * 1.12 * 1.5                        # 2.2 mOhm max at 10 V [s], +12 % for 7.35 V gate drive, x1.5 for 110 C [m]
QG, QOSS, QRR, TSW = 32e-9, 83e-9, 100e-9, 22e-9  # Qg at 7.35 V scaled from 41 nC at 10 V [s]; Qoss [s]; Qrr and edge time [m]
for vin in (8.6, 9.5, 12.0, 13.5, 16.0, 26.0):
    io = IPH
    if vin < vout:
        D = 1 - vin * .97 / vout
        il = io / (1 - D)
        dil = vin * D / (L * fsw)
        ich = io * math.sqrt(D / (1 - D))
        p_ls, p_hs = il ** 2 * D * RDS, il ** 2 * (1 - D) * RDS
        p_pass = il ** 2 * RDS                   # input high-side FET is on all the time
        vsw = vout
        irs = il * math.sqrt(D)
    else:
        D = vout / vin
        il = io
        dil = vout * (1 - D) / (L * fsw)
        ich = io * math.sqrt(D * (1 - D))
        p_hs, p_ls = il ** 2 * D * RDS, il ** 2 * (1 - D) * RDS
        p_pass = il ** 2 * RDS                   # output high-side FET is on all the time
        vsw = vin
        irs = il * math.sqrt(1 - D)
    p_sw = 0.5 * vsw * il * 2 * TSW * fsw + vsw * (QOSS + QRR) * fsw
    p_dt = il * 0.8 * 2 * 40e-9 * fsw
    p_g = 2 * QG * 12 * fsw
    p_l = il ** 2 * 3.8e-3 * 1.25 + 0.7          # DCR max [s] at 85 C, core loss 0.7 W [m]
    p_rsn = irs ** 2 * RS + io ** 2 * 6e-3
    p_cap = (ich / 2) ** 2 * 11e-3 * 2
    tot = p_ls + p_hs + p_pass + p_sw + p_dt + p_g + p_l + p_rsn + p_cap
    eff = io * VBUS / (io * VBUS + tot)
    pk = il + dil / 2
    rows.append(dict(vin=vin, D=D, il=il, ripple=dil, peak=pk, vcs_mv=pk * RS * 1e3, cap_rms=ich, loss=tot, eff=eff, hot_fet=max(p_ls + p_sw, p_hs, p_pass)))
R['converter'] = rows
print('   Vin   duty  IL avg  ripple  IL peak  CS peak  Icap rms  loss/phase  worst FET  efficiency')
for r in rows:
    print(f"  {r['vin']:5.1f}  {r['D']:5.2f}  {r['il']:5.1f} A {r['ripple']:5.1f} A  {r['peak']:5.1f} A  {r['vcs_mv']:4.0f} mV  {r['cap_rms']:5.1f} A   {r['loss']:5.1f} W    {r['hot_fet']:4.1f} W     {r['eff'] * 100:4.1f} %")
w = rows[1]
chk('inductor', w['peak'] < 0.6 * 39 and w['il'] < 21, f"{w['peak']:.1f} A peak against Isat 39 A, {w['il']:.1f} A against Irms 21 A at 20 C rise [s]")
CS_BOOST = 120e-3                                # boost peak threshold in the design equation [s]
chk('peak current limit', CS_BOOST * .8 / RS > w['peak'], f"{CS_BOOST / RS:.0f} A nominal, {CS_BOOST * .8 / RS:.0f} A with -20 % [m] > {w['peak']:.1f} A")
chk('300 W at 8.6 V', CS_BOOST * .8 / RS > rows[0]['peak'] and ilim[0] > PBUS / .94 / 8.6, f"{rows[0]['peak']:.1f} A peak and {PBUS / .94 / 8.6:.1f} A battery current stay inside both limits")
CS_LO, CS_HI = 100e-3, 140e-3                    # tolerance of the boost peak threshold [s]
chk('peak current limit, 140 mV', CS_HI / RS < 39, f'{CS_LO / RS:.0f} to {CS_HI / RS:.0f} A over tolerance, Isat 39 A')
chk('MODE resistor', 17e-6 * 200e3 > 2.6 and 23e-6 * 200e3 < 7.0, f'200 k x 17 to 23 uA = {17e-6 * 200e3:.1f} to {23e-6 * 200e3:.1f} V: above 2.6 V means CCM without hiccup [s]')
chk('current limit below saturation', CS_BOOST / RS < 39, f'{CS_BOOST / RS:.0f} A < 39 A')
ial = 50e-3 / 6e-3
R['phase_limit'] = ial
chk('average current limit', ial * .86 > IPH, f'{ial:.2f} A per phase, {2 * ial * VBUS:.0f} W for the pair, load needs {IPH:.2f} A per phase')
# output capacitor current share at the switching frequency
z_mlcc = 1 / (2 * pi * fsw * 4 * 4.5e-6)         # 10 uF 50 V 1210 keeps about 4.5 uF at 23.5 V [m]
z_hyb = 11e-3 / 2                                # EEHZU1V471UP 11 mOhm, 5 A at 125 C, 3.5 A at 135 C [s]
i_hyb = w['cap_rms'] * z_mlcc / math.hypot(z_mlcc, z_hyb) / 2
i_mlcc = w['cap_rms'] * z_hyb / math.hypot(z_mlcc, z_hyb) / 4
chk('output hybrids', i_hyb < 5.0, f'{i_hyb:.1f} A rms each at 9.5 V, rated 5 A at 125 C')
chk('output ceramics', i_mlcc < 3.0, f'{i_mlcc:.2f} A rms each')
b26 = rows[-1]
chk('input hybrids', b26['cap_rms'] / 2 < 1.4, f"{b26['cap_rms'] / 2:.2f} A rms each at 26 V without help from the ceramics, rated 1.4 A at 125 C [s]")
print(f"  hold-up of the bus capacitors: {0.5 * 4 * 470e-6 * (VBUS ** 2 - 20 ** 2) / PBUS * 1e3:.2f} ms from 23.5 V to 20 V at 300 W")
# UVLO, both EN pins in parallel. Threshold 1.17 1.22 1.29 V, standby source current 1 2 3 uA, hysteresis current 2.15 3.15 4.25 uA per controller [s]
RU1, RU2 = 71.5e3, 11.8e3
R['uvlo'] = {}
for name, ven, isb_, ihy_ in (('typical', 1.22, 2e-6, 3.15e-6), ('low', 1.17, 3e-6, 4.25e-6), ('high', 1.29, 1e-6, 2.15e-6)):
    rp, k_ = RU1 * RU2 / (RU1 + RU2), RU2 / (RU1 + RU2)
    von, voff = (ven - 2 * isb_ * rp) / k_, (ven - 2 * (isb_ + ihy_) * rp) / k_
    R['uvlo'][name] = (von, voff)
    print(f'  UVLO {name}: on at {von:.2f} V, off at {voff:.2f} V on VIN_PWR')
u = R['uvlo']
chk('UVLO', u['high'][0] < 9.0 and u['high'][1] < 9.5 - .5, f"starts below 9 V, and {u['high'][1]:.2f} V is the highest turn-off point")
chk('UVLO before the U1 limit', PBUS / .94 / u['low'][1] < ilim[0], f"300 W at {u['low'][1]:.2f} V takes {PBUS / .94 / u['low'][1]:.0f} A, lowest U1 limit {ilim[0]:.0f} A")
# EN_UVLO at the clamp level. The open outputs of the LMV331 on this net stand 5.5 V [m], 5 % margin gives 5.22 V
v_hi = clamp * 1.28 / 1.25 * 1.015
ven = lambda v, tol, ien: (v / (RU1 * (1 - tol)) + 2 * ien) / (1 / (RU1 * (1 - tol)) + 1 / (RU2 * (1 + tol)))
ven_nom, ven_hi = ven(v_hi, 0, 5.15e-6), ven(v_hi, .01, 7.25e-6)
VD_D114 = 0.9                                    # BAS416 forward voltage at 1 mA, highest value [m]
v3hi = 3.3 * 1.02
i_d114 = lambda v: v / (RU1 * .99) - (v3hi + .4) / (RU2 * 1.01) + 2 * 7.25e-6      # current that is left for D114 when it conducts
R['en_uvlo'] = (ven_nom, ven_hi, v3hi + VD_D114, i_d114(v_hi))
print(f'  EN_UVLO with VIN_PWR at {v_hi:.1f} V: {ven_nom:.2f} V nominal, {ven_hi:.2f} V with 1 % resistors and the highest EN currents if D114 were missing: {(1 - ven_hi / 5.5) * 100:+.1f} % margin to 5.5 V')
chk('EN_UVLO at the clamp level', v3hi + VD_D114 < 5.5 * .95 and i_d114(v_hi) < 1e-3, f'D114 to +3V3S holds it below {v3hi + VD_D114:.2f} V, it carries {i_d114(v_hi) * 1e3:.2f} mA, {i_d114(49.1) * 1e3:.2f} mA with VIN_PWR at 49.1 V')
i_3v3s = (3.3 - 1.24) / 2.2e3                    # R55 between +3V3S and the reference U8 (1.24 V) is a load that never stops
chk('D114 cannot lift +3V3S', i_d114(49.1) < i_3v3s, f'R55 alone takes {i_3v3s * 1e3:.1f} mA from +3V3S')
dv_leak = 5e-9 * RU1                             # BAS416 reverse current 5 nA at most at 75 V, 25 C [s]
chk('D114 leakage', dv_leak * 100 < .05, f'5 nA moves the UVLO points by {dv_leak * 1e3:.1f} mV at VIN_PWR, 100 times that when hot is still {dv_leak * 1e5:.0f} mV')
print('  D113 on VIN_PWR: SMCJ40A, stand-off 40 V, breakdown 44.4 to 49.1 V at 1 mA, 64.5 V at 23.3 A [s]')
chk('D113 silent at the clamp level', v_hi * 1.05 < 40, f'{v_hi:.1f} V highest clamp level, 40 V stand-off')
r_tvs = (64.5 - 49.1) / 23.3
R['tvs'] = {i: 49.1 + i * r_tvs for i in (1, 2, 4)}
print('  highest voltage over D113 (straight line through the two points): ' + ', '.join(f'{v:.0f} V at {i} A' for i, v in R['tvs'].items()))
chk('D113 below the ratings on VIN_PWR', R['tvs'][4] < 55, 'at 4 A (2 A per phase flowing back) below the 55 V operating limit of the LM5176 [m]; the FETs stand 60 V, the hybrids 63 V, the ceramics 100 V')
tss = 220e-9 * 0.8 / (2 * 5e-6)
print(f'  soft start: {tss * 1e3:.0f} ms (220 nF, two 5 uA sources [s]), {4 * 470e-6 * VBUS / tss:.1f} A into the bus capacitors')
ig = 4 * QG * fsw
chk('gate drive supply', ig < 0.065, f'{ig * 1e3:.0f} mA with all four FETs switching, VCC limit 65 mA [s]')
# compensation
gm, beta, Rc, Cc, Ch = 1.31e-3, FB / vout, 27e3, 100e-9, 180e-12       # gm 1.31 mS [s]
Cph = 2 * 470e-6 + 4 * 4.5e-6 + 15e-6
R['loop'] = []


def loop(f, vin, r):
    s = 2j * pi * f
    dp = min(1.0, vin / vout)
    fz = r * dp ** 2 / (2 * pi * L)
    plant = r * dp / (2 * RS * ACS) * (1 + s * 5.5e-3 * 940e-6) / (1 + s * r * Cph / (2 if dp < 1 else 1))
    if dp < 1:
        plant *= (1 - s / (2 * pi * fz))
    else:
        plant *= 2
    zc = 1 / (1 / (20e6) + 1 / (Rc + 1 / (s * Cc)) + s * Ch)
    return gm * beta * plant * zc / (1 + s / (2 * pi * fsw / pi) * .5), fz


for vin in (9.5, 13.5, 16.0, 26.0):
    r_ = VBUS / IPH
    f = 100.0
    while abs(loop(f, vin, r_)[0]) > 1:
        f *= 1.002
    g, fz = loop(f, vin, r_)
    import cmath
    pm = 180 + math.degrees(cmath.phase(g))
    pm = pm - 360 if pm > 180 else pm
    R['loop'].append(dict(vin=vin, fc=f, pm=pm, rhpz=fz if vin < vout else None))
    print(f"  loop at {vin:4.1f} V full load: crossover {f / 1e3:.1f} kHz, phase margin {pm:.0f} degrees" + (f', RHP zero {fz / 1e3:.0f} kHz' if vin < vout else ''))
    chk(f'stability {vin}', pm > 50 and (vin >= vout or f < fz / 3), 'margin above 50 degrees and crossover below a third of the RHP zero')
dv = 6.3 / 2 / (2 * pi * R['loop'][0]['fc'] * Cph) + 6.3 / 2 * 5.5e-3 + 6.3 / 2 * 6e-3
print(f'  load step 4.7 to 11 A: about {dv * 1e3:.0f} mV first dip at 9.5 V')
# current sharing trim of phase B
RTR, RCN = 169e3, 150e3
vsh0 = FB * (1 + RTR / RCN)
tr = [-(v - vsh0) * RT_ / RTR for v in (0.0, 3.3)]
print(f'  sharing trim: neutral at SHARE = {vsh0:.2f} V, phase B target moves {tr[1]:+.2f} to {tr[0]:+.2f} V over 3.3 to 0 V')
gsh = RT_ / RTR / 6e-3 * 6e-3 * 50
print(f'  sharing loop crossover {gsh / (100e3 * 100e-9) / 2 / pi:.0f} Hz, a tenth of the voltage loop')
trim_hi = FB * 1.015 * (1 + RT_ * (1 / RB_ + 1 / RCN + 1 / RTR))
R['trim_hi'] = (vout + tr[0], trim_hi)
print(f'  SHARE stuck at 0 V moves phase B to {vout + tr[0]:.2f} V, {trim_hi:.2f} V with the reference at 0.812 V. That is inside the cut window below: a dead sharing amplifier can trip the cut')

# ================================================================================================ overvoltage
head('Overvoltage cut')
ro = 189e3 / 10e3
vov = 1.24 * (1 + ro)
ib_ = 0.25e-6 * 189e3 * 10e3 / 199e3             # LMV331 input bias current 0.25 uA [m] in the divider
ov_lo, ov_hi = (vr_lo - ib_) * (1 + ro * .998), (vr_hi + ib_) * (1 + ro * 1.002)
R['ovp'] = (ov_lo, vov, ov_hi)
print(f'  U9 trips at {vov:.2f} V, {ov_lo:.2f} to {ov_hi:.2f} V over temperature')
chk('cut window', ov_lo > hi and ov_hi < CARRIER_OPEN, f'above the highest regulation point {hi:.2f} V, below the carrier limit {CARRIER_OPEN} V')
o2 = 2.5 * (47 + 5.23) / 5.23
print(f'  second cut in U14 (OVLO): {o2 * .98:.2f} / {o2:.2f} / {o2 * 1.02:.2f} V, releases {47e3 * 21e-6:.2f} V lower')

# ================================================================================================ carrier hot swap
head('Carrier output U14 (LM5069-2)')
RSC = 2e-3
print(f'  current limit {48.5e-3 / RSC:.1f} / {55e-3 / RSC:.2f} / {61.5e-3 / RSC:.1f} A')
chk('carrier 11 A', 48.5e-3 / RSC > 11, 'lowest limit is above 11 A')
plim = 26.1e3 / (1.3e5 * RSC)                    # datasheet equation [m]
tf = 220e-9 * 4 / 85e-6
psoa = 10.8 * 56 * math.sqrt(10 / (tf * 1e3)) * 0.5
print(f'  FET power limit {plim:.0f} W, fault timer {tf * 1e3:.1f} ms, insertion delay {220e-9 * 4 / 5.5e-6 * 1e3:.0f} ms')
chk('hot swap SOA', plim * 1.4 < psoa, f'{plim * 1.4:.0f} W worst case < {psoa:.0f} W at 100 C case')
cmax = 2 * plim * tf * .7 / VBUS ** 2
print(f'  largest load capacitance that starts within the timer: {cmax * 1e6:.0f} uF')
R['carrier_cap_max'] = cmax
# 1 ms peak of the module: 330 W for a T5000, 200 W for a T4000. The carrier feeds 35 W more (other parts, SSD, SFP+, RK-NET, RK-NAV)
P_OTHER = 22 + 23 + 17 / .93 + 26                # lidar, radar, cameras, fans of the spec.yaml budget
i_pk = (330 / .95 + 35) / VBUS
chk('T5000 peak through U14', i_pk < 48.5e-3 / RSC, f'{i_pk:.1f} A for 1 ms, lowest limit {48.5e-3 / RSC:.1f} A')
R['peak_power'] = []
print('  1 ms peak: power that two phases can give in peak current limit, against the load. The bus capacitors bridge the rest. The U1 limit is not in')
print('  this estimate. sim/run_sims.py has the time domain result with U1, UVLO and the overvoltage cut')
for mod, pm in (('T4000', 200), ('T5000', 330)):
    need = pm / .95 + 35 + P_OTHER
    for vb in (9.5, 10.5, 12.0):
        v = vb - .3 - .012 * need / .94 / vb     # drop in Q1 to Q3, R201, L1, battery cable during the peak
        give = [2 * (c / RS - v * (1 - v * .97 / VBUS) / (2 * L * 260e3)) * v * .97 for c in (CS_LO, CS_BOOST)]
        e_c = .5 * 4 * 470e-6 * VBUS ** 2
        dip = [math.sqrt(max(0, (e_c - max(0, need - g) * 1e-3) / e_c)) * VBUS for g in give]
        R['peak_power'].append(dict(module=mod, vb=vb, need=need, give=give, dip=dip))
        print(f'    {mod} at {vb:4.1f} V: load {need:.0f} W, converters {give[0]:.0f} W at 100 mV, {give[1]:.0f} W at 120 mV. Bus after 1 ms at least {dip[0]:.1f} V and {dip[1]:.1f} V')
chk('bus capacitors bridge the peak', min(d_ for c in R['peak_power'] for d_ in c['dip']) > 17.8, 'above every under-voltage threshold on the bus (17.8 V), without the hiccup')
print(f'  hiccup would stop both phases after 128 cycles, {128 / 260:.2f} ms: it is off (R19, R35 = 200 k)')
uvc = 2.5 * (95.3 + 16.5) / 16.5
print(f'  UVLO on at {uvc + 21e-6 * 95.3e3:.1f} V, off at {uvc:.1f} V')

# ================================================================================================ eFuses
head('Switched outputs')
for n, ch, ri, rm, k, g, need in (('lidar', 3, 5.62, 15.0, 12, 78.28e-6, 2.0), ('radar', 5, 11.0, 30.1, 12, 78.28e-6, 1.0), ('fan', 2, 11.0, 30.1, 12, 78.28e-6, 1.0),
                                  ('cabin 5 V', 1, 24.0, 30.1, 12, 78.28e-6, 0.45), ('camera', 2, 6.81, 33.2, 18, 27.9e-6, 2.5)):
    i = k / ri
    print(f'  {n:9s} {ch} x {i:.2f} A limit, monitor {g * rm * 1e3:.3f} V/A, {i * g * rm * 1e3:.2f} V at the limit')
    chk(f'{n} limit', need <= i < 1.15 * need + .03, f'spec {need} A')
print(f'  turn-on: 23.5 V channels at {1.19 * 15:.1f} V, cameras at {1.19 * 8.32:.1f} V')

# ================================================================================================ 12 V camera bus
head('Camera bus U13 (LMR51460-Q1)')
v12 = 0.8 * (100 + 7.15) / 7.15
f12 = (18576 / 34.8) ** (1 / 1.048)              # RT(k) = 18576 f^-1.048 [s]
rip = v12 * (1 - v12 / VBUS) / (10e-6 * f12 * 1e3)
print(f'  {v12:.2f} V, {f12:.0f} kHz, ripple {rip:.2f} A, peak {5 + rip / 2:.1f} A, starts at {1.23 * 107.5 / 7.5:.1f} V bus')
chk('12 V', abs(v12 - 12) < .1, 'nominal')

# ================================================================================================ standby
head('Standby supply')
v5 = 1.0 * (100 + 24.9) / 24.9
print(f'  U10 {v5:.2f} V')
i_sb = 0.35 * 5 / 0.8 / 24
p_by = (V_DUMP - 24) * i_sb
print(f'  load dump bypass Q15: gate 27 V, about 23.5 V out, {p_by:.0f} W for 0.4 s at 0.35 A standby load')
chk('bypass FET', p_by * 3.0 < 90, f'at most {p_by * 3.0:.0f} C rise even at the steady-state 3 C/W junction to case [m]')
off = dict(ltc4364=370, fe_dividers=12 / 241.2e3 * 1e6 + 12 / 145e3 * 1e6, battery_sense=12 / 310e3 * 1e6, vprot_sense=12 / 160e3 * 1e6, uvlo_pulldown=12 / 71.5e3 * 1e6, en_pullup=12 / 470e3 * 1e6,
           bypass_gate=2, lm5176_shutdown=2 * 2.7, lmr36510=26, tlv755=2 * 25 * 5 / 12 / .8, efuse_u12=300 * 5 / 12 / .8, expanders=10, can_standby=20 * 5 / 12 / .8, mcu_stop=100 * 5 / 12 / .8)
io = sum(off.values()) / 1000
R['off_ma'] = io
R['off_detail'] = off
print('  kit off, cabin unit asleep, microcontroller in Stop mode, uA from 12 V: ' + ', '.join(f'{a} {b:.0f}' for a, b in off.items()))
chk('off-state current', io < 5, f'{io:.2f} mA without the cabin unit; the cabin unit may use {(5 - io) * 12 * .8 / 5:.1f} mA at 5 V before the 5 mA target is broken')
print(f'  microcontroller running at 16 MHz adds about {4 * 5 / 12 / .8:.1f} mA, at 170 MHz about {30 * 5 / 12 / .8:.0f} mA')

# order at switch-off: EN_HOLD (1 uF, 1 M) releases Q13 and Q17. Q13 stops the converters, Q17 lets the gate of Q16 rise through 1 M with 2.2 uF
head('Switch-off order')
VT = (0.8, 1.5)                                  # BSS138 threshold [m]
late = 1e6 * 1.05 * 1.1e-6 * math.log(VT[1] / VT[0])
c_eff = 2.2e-6 * .5                              # tolerance, 3.3 V bias and temperature of an 0402 X7S [m]
v0_ = 3.3 * 1000 / 1001
stay = [1e6 * .99 * c * math.log(v0_ / v) for c, v in ((c_eff, 1.4), (2.2e-6 * 1.1, .5))]   # Q16 still conducts at 1.4 V, is off for certain at 0.5 V [m]
R['hold'] = (late, *stay)
print(f'  Q13 may switch {late:.2f} s after Q17 in the worst threshold pair. +3V3S stays up {stay[0]:.2f} to {stay[1]:.1f} s after Q17')
chk('supply of the cuts outlasts the converters', stay[0] > late + .1, f'{stay[0] - late:.2f} s margin with every tolerance against it, {1e6 * 1.5e-6 * math.log(v0_ / 1.2):.1f} s typical')
t_up = 1e3 * 2.2e-6 * -math.log(1 - 1.4 / v0_)
print(f'  switch-on: +3V3S {t_up * 1e3:.1f} ms after EN_HOLD, the bus is then below {VBUS * t_up / 17.6e-3:.1f} V')

# ================================================================================================ sense dividers
head('Measurement ranges at 3.3 V full scale')
for n, t, bt, vm in (('V_BAT', 300, 10, 101), ('V_PROT', 150, 10, 37.7), ('V_23', 100, 10, 26), ('V_12', 47, 10, 13)):
    v = vm * bt / (t + bt)
    print(f'  {n}: ratio 1/{(t + bt) / bt:.1f}, {vm} V gives {v:.2f} V')
    chk(n, v <= 3.3, 'inside the ADC range')
print(f'  IMON_BAT {RS1 * 50 * 1e3:.1f} mV/A, IMON_A and IMON_B {6e-3 * 50:.2f} V/A, IMON_CAR {RSC * 50:.2f} V/A')
ig1 = 12 * 0.2 * 100 / 400
print(f'  IGN_SENSE: RK-CAB sends 0.2 V per volt, 12 V ignition reads {ig1:.2f} V; a direct 12 V feed reads {12 * 100 / 400:.1f} V; 101 V pushes {(101 - 3.6) / 300e3 * 1e3:.2f} mA into the clamp')
# PWR_EN: R160 15k in series, R161 1M to ground, R162 47k to +3V3 through JP4. PB9 limits: low below 0.99 V, high above 2.31 V (0.3 and 0.7 VDD)
par = lambda a, c: a * c / (a + c)
RSER, RGND, RPU = 15.0, 1000.0, 47.0
pe_auto = 3.3 * RGND / (RGND + RPU)
pe_off = [3.3 * p / (p + q) for p, q in ((par(RSER, RGND), RPU), (par(RSER * 1.01, RGND * 1.01), RPU * .99))]
pe_cab = 4.5 * RGND / (RGND + RSER + .47)
leak = lambda vdd, tol: (vdd - .7 * vdd) / (RPU * (1 + tol)) * 1e3 - .7 * vdd / (RGND * (1 - tol)) * 1e3       # uA that may leak out of PB9
R['pwr_en'] = dict(open=pe_auto, off=pe_off, cab=pe_cab, leak=(leak(3.3, 0), leak(3.3 * .98, .01)))
print(f'  PWR_EN with JP4 closed: pin 7 open {pe_auto:.2f} V, pin 7 to ground {pe_off[0]:.2f} V ({pe_off[1]:.2f} V with 1 % resistors). JP4 open: pin 7 open 0 V, RK-CAB (4.5 V behind 470 ohm) {pe_cab:.2f} V')
chk('PWR_EN levels', pe_auto > 2.31 + .1 and pe_off[1] < 0.99 - .1 and pe_cab < 5.1, 'open means run, ground means off, and the 5.1 V clamp stays quiet at the RK-CAB level')
chk('PWR_EN leakage', leak(3.3 * .98, .01) > 15, f'{leak(3.3, 0):.1f} uA may leak from the net before "open" falls below 2.31 V, {leak(3.3 * .98, .01):.1f} uA with tolerances (100 k gave {(.99 / 100 - 2.31 / 1000) * 1e3:.1f} uA)')
print(f'  PWR_EN pin 7 to ground, JP4 closed: {3.3 / (RPU + par(RSER, RGND)) * 1e3:.0f} uA from +3V3 while the kit is off, {3.3 / (RPU + par(RSER, RGND)) * 1e3 * 5 / 12 / .8:.0f} uA at the battery')
p_dump, i_dump = (V_DUMP - 5.1) ** 2 / (RSER * 1e3), (V_DUMP - 5.1) / (RSER * 1e3)
R['pwr_en']['dump'] = (i_dump, p_dump)
print(f'  PWR_EN pin 7 at 12 V: {(12 - 5.1) / RSER:.2f} mA into the clamp; at 101 V: {i_dump * 1e3:.1f} mA, {p_dump:.2f} W in the 1206 resistor for {T_DUMP} s, {i_dump * 5.1 * 1e3:.0f} mW in the clamp')
chk('R160 in a load dump', p_dump < 6.25 * .25 and V_DUMP < 200, f'{p_dump:.2f} W for {T_DUMP} s; the short time overload test of a 0.25 W 1206 resistor is {6.25 * .25:.2f} W for 5 s [m]')
p_153 = (26 - 2.0) ** 2 / 10e3                    # LED on VPROT, 0402 type of 0.2 W, full power to 70 C, none at 155 C [s]
chk('R153 at the 26 V jump start', p_153 < .2 * (155 - 82) / (155 - 70), f'{p_153 * 1e3:.0f} mW, a 0.2 W part may take {200 * (155 - 82) / (155 - 70):.0f} mW at 82 C board temperature, a 0.063 W part (125 C type) only {63 * (125 - 82) / (125 - 70):.0f} mW')
# stop loop with 470 ohm in RK-CAB
il_ = (5 - 0.05 - 0.4 - 1.2) / (150 + 470 + 470)
vret = 1.2 + il_ * 470 + .02
print(f'  stop loop: {il_ * 1e3:.1f} mA, ESTOP_RET {vret:.2f} V with permission given, {4.5 * 0.99:.2f} V without, 0 V open')
i_l5 = (5 - 0.05 - 0.4 - 1.2) / (150 + 470)
v_l5 = 1.2 + i_l5 * 470 + .02
print(f'  stop loop closed by JP5 or by a plain switch without RK-CAB: {i_l5 * 1e3:.1f} mA, ESTOP_RET {v_l5:.2f} V, STOP_STATE {v_l5 * 22 / 122:.2f} V against {vret * 22 / 122:.2f} V through RK-CAB')
chk('loop comparator', vret * 100 / 122 > 1.8, f'Q27 gate {vret * 100 / 122:.2f} V, BSS138 threshold 1.5 V at most [m]')
chk('PhotoMOS drive', il_ > 2e-3, f'{il_ * 1e3:.1f} mA into the CPC1017N LED, 1 mA needed [m]')

# ================================================================================================ load and fuse
head('Input current and battery fuse')
other = 14 + 8 + 3 + 8 + 2 + 22 + 23 + 17 / 0.93 + 26 + 2          # everything but the module at the 23.5 V bus, W. Budget of the first, larger roof unit, kept as the worse case
spec_ = 5 + 8 + 3 + 7.6 + 3.48 + 22 + 23 + (14.4 + 3.4) / 0.93 + 17.3 + 2      # the same from power.budget_w of spec.yaml, compact pod
for name, wm, fuse in (('T4000', 90, 40), ('T5000', 130, 50)):
    pb = wm / 0.95 + other
    ib = pb / 0.94 / VBAT_FULL
    R[f'load_{name}'] = dict(bus_w=pb, input_a=ib, fuse_a=fuse)
    print(f'  {name}: {pb:.0f} W on the bus, {ib:.1f} A from the battery at 9.5 V, {pb / 0.96 / 13.5:.1f} A at 13.5 V, {ib / fuse * 100:.0f} % of the {fuse} A fuse')
    chk(f'{name} budget', pb < PBUS and ib < 0.75 * fuse, 'inside 300 W and below 75 % of the fuse')
print(f'  budget of the compact pod in spec.yaml: T4000 {90 / .95 + spec_:.0f} W, T5000 {130 / .95 + spec_:.0f} W on the bus')
print(f'  board limit 300 W: {i_in:.1f} A at 9.5 V, {i_in / 50 * 100:.0f} % of a 50 A fuse, {i_in / 40 * 100:.0f} % of a 40 A fuse')
awg8 = 2.06e-3
print(f'  kit wiring, two 8 AWG per pole: {awg8 * 1e3:.2f} mOhm per metre of cable (out and back), {i_in * awg8:.2f} V per metre at {i_in:.1f} A')
print(f'  loop inductance: about 0.36 uH per metre with the four wires in one bundle, {6 * .36:.1f} uH at 6 m; about 1.5 uH per metre with the poles 100 mm apart, 4 uH after {4 / 1.5:.1f} m')

# ================================================================================================ copper
head('Copper, IPC-2221, 2 oz (70 um) on every layer')


def ipc(width_mm, dt=20, outer=True, t_mm=0.070):
    a = width_mm / 0.0254 * t_mm / 0.0254
    return (0.048 if outer else 0.024) * dt ** 0.44 * a ** 0.725


paths = [('Battery in, J1 to Q1/Q2', 'VBAT_RAW', i_in, [(10, True), (10, True)]), ('Q1/Q2 to Q3', 'VSRC', i_in, [(9, True), (9, True)]),
         ('R201 to L1', 'VPROT', i_in, [(15.0, True)]), ('L1 to phase A or B', 'VIN_PWR', i_in / 2 + 1, [(24.8, False)]),
         ('Battery return', 'GND', i_in, [(40, False), (30, True)]), ('Switch nodes', 'SW1, SW2', w['il'], [(4.65, True)]), ('Phase output', 'VO', IPH, [(7, True)]),
         ('Bus to carrier shunt', '+23V5', PBUS / VBUS, [(30, False)]), ('Carrier output', 'VCAR', 11, [(4.2, True), (4.2, True)]), ('Lidar output', '+V_LIDAR', 2.14, [(0.5, True)]),
         ('Radar output', '+V_RADAR', 1.09, [(0.5, False)]), ('Camera output', '+V_CAM', 2.64, [(1.7, True)]), ('Camera bus', '+12V', 5, [(4.3, True)])]
R['copper'] = []
for n, net, i, ly in paths:
    cap = sum(ipc(wd, outer=o) for wd, o in ly)
    dt = 20 * (i / cap) ** (1 / 0.44)
    R['copper'].append(dict(path=n, net=net, amps=i, cap=cap, rise=dt, width=' + '.join(f'{wd} mm {"outer" if o else "inner"}' for wd, o in ly)))
    print(f'  {n:26s} {i:5.1f} A  carries {cap:5.1f} A at 20 C rise, {dt:4.1f} C at its load')
via = ipc(pi * 0.325, t_mm=0.025, outer=False) * 1.0
print(f'  one 0.3 mm via, 25 um plating: {via:.2f} A at 20 C rise')
R['via_a'] = via

if '--json' in sys.argv:
    json.dump(R, open(sys.argv[sys.argv.index('--json') + 1], 'w'), indent=1, default=float)
print()
if bad:
    raise SystemExit('FAILED: ' + ', '.join(bad))
print('all checks pass')
