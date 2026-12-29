"""Values and limits of RF-PWR. Exit code 1 if a check fails.   python calc.py

[s] value read in a search excerpt of the maker's datasheet, [m] from general knowledge. Both have to be checked in the datasheet
before boards are ordered. The laws of the LTC4364 are the ones used and simulated for RK-PWR (../rk-pwr/calc.py, ../rk-pwr/sim).
"""
import math
import sys

bad = []


def chk(ok, text):
    print(('ok   ' if ok else 'FAIL ') + text)
    bad.extend([] if ok else [text])


I_MAX, V_LOW, P_IN = 28.0, 10.5, 272.0                    # wiring.py of revision F, T5000 with lidar, worst case
V_DUMP, T_DUMP = 101.0, .4                               # load dump, ISO 16750-2 Test A
R1, R2, R3 = 187e3, 22e3, 15e3                           # UV, OV divider
RF1, RF2 = 71.5e3, 4.99e3                                # output clamp
C_TMR, RS, VCC_CL = 10e-9, 1e-3, 67.0                    # timer, shunt, SMAJ58A at 15 mA [m]
LO, HI = 1.22 / 1.25 * .985, 1.28 / 1.25 * 1.015         # threshold 1.22 to 1.28 V [s] and 1 % resistors

rt = R1 + R2 + R3
uv, ov, clamp = 1.25 * rt / (R2 + R3), 1.25 * rt / R3, 1.25 * (RF1 + RF2) / RF2
print(f'     switches on from {uv:.1f} V, never above {ov:.1f} V ({ov * LO:.1f} to {ov * HI:.1f}), output held below {clamp:.1f} V ({clamp * LO:.1f} to {clamp * HI:.1f})')
chk(clamp * HI < 20, 'output never above the 20 V that the converter takes')
chk(clamp * LO > 16, 'a charging voltage of 16 V passes')
chk(ov * LO > 16 and ov < clamp, 'a restart is only blocked by a real overvoltage')
lim = [v / RS for v in (45e-3, 50e-3, 55e-3)]
chk(lim[0] > 1.4 * I_MAX, f'current limit {lim[0]:.0f} to {lim[2]:.0f} A, load {I_MAX:.0f} A at most')


def soa(t_ms, amb=100):                                  # 10.8 A at 56 V for 10 ms and 25 C case [s], sqrt(t) law, 175 C at most [m]
    return 10.8 * 56 * math.sqrt(10 / t_ms) * (175 - amb) / 150


def dump(rise, i, dt=1e-6):
    """Time in the linear range and peak power until the timer cuts the gate. The battery rises in a straight line, then stays."""
    v = t = tmr = pk = 0.0
    warn = False
    while tmr < 1.35:
        v = min(V_DUMP, clamp + rise * t)
        d = max(0, min(v, VCC_CL) - clamp)
        tmr += (5e-6 if warn else 2e-6 + .644e-6 * max(0, d - .5)) / C_TMR * dt
        warn = warn or tmr >= 1.25
        pk, t = max(pk, (v - clamp) * i), t + dt
    return t * 1e3, pk


ic = P_IN / clamp
for name, rise in (('5 ms rise', .8 * (V_DUMP - 14) / 5e-3), ('10 ms rise', .8 * (V_DUMP - 14) / 10e-3), ('at once', 1e9)):
    t, p = dump(rise, ic)
    chk(p < soa(t), f'load dump {name}: cut after {t:.2f} ms, {p:.0f} W at most, one FET alone may take {soa(t):.0f} W at 100 C case')
t, p = dump(.0001, ic * 1)
for txt, vds, i in (('overload, output at 3 V', 11, lim[2]), ('dead short', 14, 40)):
    t = C_TMR * 1.35 / (10e-6 + 3.36e-6 * max(0, vds - .5)) * 1e3
    chk(vds * i < soa(t), f'{txt}: {vds * i:.0f} W for {t:.2f} ms, one FET alone may take {soa(t):.0f} W')
sl = 20e-6 / 6.8e-9                                      # V/s at the gate [m]
for c in (2e-3, 5e-3):
    i, tr = c * sl, 13.5 / sl * 1e3
    chk(.5 * 13.5 * i < soa(tr), f'start into {c * 1e3:.0f} mF at the converter: {i:.0f} A for {tr:.1f} ms, {.5 * 13.5 * i:.0f} W on average, one FET alone may take {soa(tr):.0f} W')
hot = 1.6                                                # RDS(on) at 100 C against 25 C [m]
loss = lambda i: (i * i * 4.8e-3 / 2 * hot, i * i * 2e-3 * hot, i * i * RS)
for v, i in ((V_LOW, I_MAX), (13.5, 21.1)):
    a, c, r = loss(i)
    print(f'     loss at {v} V, {i:.0f} A: FET pair {a:.1f} W, third FET {c:.1f} W, shunt {r:.1f} W, together {a + c + r:.1f} W')
pad = .006 / (3.0 * .035 * .025)                         # 6 mm pad of 3 W/mK under 35 x 25 mm
rise = sum(loss(I_MAX)) * (pad + 1.5)                    # 1.5 K/W from the parts through the board to the pad [m]
chk(70 + rise < 110, f'FET area {rise:.0f} K above the floor of the box, {70 + rise:.0f} C with the floor at 70 C')

pr = (V_DUMP - VCC_CL) ** 2 / 2200
chk(pr < 1.0, f'supply resistor of the controller {pr:.2f} W for {T_DUMP * 1e3:.0f} ms, part 0.5 W')
chk(18 > 14 and 120 > V_DUMP, 'battery clamp silent at -14 V and at 101 V')

i33 = .035 + .035                                        # controller at 170 MHz without a pause, CAN half the time dominant [m]
chk(i33 < .1 * .8, f'3.3 V: {i33 * 1e3:.0f} mA of 100 mA')
amb, rja = 70, 62                                        # SOT-223 on a ground plane [m]
p = (15 - 3.3) * i33
chk(amb + p * rja < 125, f'regulator {p:.2f} W at 15 V, {amb + p * rja:.0f} C')
vs = 27 - 3
p = (vs - 3.3) * i33
chk(p < 1.5, f'regulator during a load dump: {vs} V in, {p:.1f} W for less than a second')
vq = lambda v: v - .7 - 3.0 - .4                         # battery over D5, follower and D8 while the output is off [m]
chk(vq(9.0) - 3.3 > .3, f'3.3 V hold down to a battery of 9 V with the output off, regulator sees {vq(9.0):.1f} V')
iq = dict(divider=13.5 / rt, sense=2 * 13.5 / 310e3, ltc4364=12e-6, regulator=30e-6, controller=60e-6, can=15e-6, monitor=600e-6, pulls=3.3 / 100e3 * 3 + 3.3 / 20e3)
chk(sum(iq.values()) < 2e-3, f'battery current with everything off {sum(iq.values()) * 1e3:.2f} mA, most of it is the current monitor')

for n, top, vm in (('battery', 300e3, V_DUMP), ('output', 150e3, clamp * HI), ('24 V', 150e3, 28)):
    print(f'     {n}: {10 / (10 + top / 1e3):.4f} V per volt, full scale {3.3 * (top + 10e3) / 10e3:.0f} V, {3.3 * (top + 10e3) / 10e3 / 4096 * 1e3:.0f} mV per step')
chk(3.3 / 50 / RS > lim[2], f'current monitor reads up to {3.3 / 50 / RS:.0f} A, limit {lim[2]:.0f} A')
print('FAILED' if bad else 'all values fit')
sys.exit(bool(bad))
