"""Hand calculations behind RK-NET: rail voltages, power budget, copper width, SPI timing, coupling to the switch, CAN stub, board mode.

Run: python calc.py          (standard library only). DESIGN.md quotes this output.
Load currents marked EX come from datasheet excerpts found by web search, ASSUMED values are engineering guesses.
"""
import math

# ---------------------------------------------------------------- rails
VFB, FSW, L = 0.8, 1.25e6, 2.2e-6                       # TPS62130 reference, switching frequency with FSW high, XFL4020-222


def rail(rt, rb, tol=0.01, vtol=0.018):
    k = rt / rb
    return VFB * (1 + k), VFB * (1 - vtol) * (1 + k * (1 - tol) / (1 + tol)), VFB * (1 + vtol) * (1 + k * (1 + tol) / (1 - tol))


V33, V50, V12 = rail(316, 100), rail(523, 100), rail(49.9, 100)
REN = 1 / (1 / 75 + 1 / 400)
VSTART = 0.9 * (470 + REN) / REN
TSS = 3.3e-9 * 1.25 / 2.5e-6
VRST = 0.405 * 27.4 / 10
TRST = 10 / 175 + 0.0005

# ---------------------------------------------------------------- loads, worst case with all five switch ports at 1 Gbit/s
# name: (rail, amps, origin)
LOADS = {
    'KSZ9567S DVDDL': ('1V2', 0.90, 'EX, Microchip design checklist'),
    'KSZ9567S AVDDL and VDDLS': ('1V2', 0.50, 'EX, Microchip design checklist'),
    'KSZ9567S AVDDH and VDDHS': ('2V5', 0.40, 'EX, Microchip design checklist'),
    'KSZ9567S VDDIO': ('3V3', 0.045, 'EX, KSZ9897S datasheet'),
    'I210-IT': ('3V3', 0.25, 'EX, 0.81 W active for I210-AT'),
    '5 x MCP251863 controller': ('3V3', 0.10, 'ASSUMED, 20 mA each'),
    '5 x MCP251863 transceiver': ('5V', 0.35, 'ASSUMED, 70 mA each, all buses dominant'),
    'Clock, buffers, translators, flash': ('3V3', 0.10, 'ASSUMED'),
    'RS-422 driver, receivers, bias': ('3V3', 0.075, 'CALC, 1.5 V / 60 ohm plus supply current'),
    'Lights and pull-ups': ('3V3', 0.03, 'CALC'),
}
EFF = {'3V3': 0.90, '5V': 0.92, '1V2': 0.82}            # ASSUMED from typical buck curves at 12 V in
NAV_W = 2.0                                             # spec.yaml rk_nav


def budget():
    a = {'1V2': 0.0, '2V5': 0.0, '3V3': 0.0, '5V': 0.0}
    for r, i, _ in LOADS.values():
        a[r] += i
    a['3V3'] += a['2V5']                                # linear regulator
    p = {r: a[r] * v for r, v in (('3V3', V33[0]), ('5V', V50[0]), ('1V2', V12[0]))}
    pin = {r: p[r] / EFF[r] for r in p}
    return a, p, pin


# ---------------------------------------------------------------- copper
def width(i, t, dt=20, outer=True):
    """IPC-2221 width in mm for current i, copper t in mm, rise dt."""
    return (i / ((0.048 if outer else 0.024) * dt ** .44)) ** (1 / .725) * 0.0254 ** 2 / t


def main():
    print('Rails (nominal, lowest, highest with 1 % resistors and 1.8 % reference)')
    for n, v in (('+3V3', V33), ('+5V', V50), ('+1V2', V12)):
        print(f'  {n:5s} {v[0]:.3f} V  {v[1]:.3f}  {v[2]:.3f}')
    print(f'  12 V start threshold, highest: {VSTART:.2f} V   soft start {TSS * 1e3:.2f} ms')
    print(f'  switch reset releases {TRST * 1e3:.0f} ms after +1V2 passes {VRST:.3f} V')
    for n, v in (('+3V3', V33), ('+5V', V50), ('+1V2', V12)):
        print(f'  {n:5s} inductor ripple at 12 V: {(12 - v[0]) * v[0] / (12 * L * FSW):.2f} A peak to peak')
    a, p, pin = budget()
    print('Power, worst case')
    for n, (r, i, o) in LOADS.items():
        print(f'  {n:36s} {r:4s} {i * 1000:5.0f} mA  {o}')
    for r in ('1V2', '5V', '3V3'):
        print(f'  +{r}: {a[r]:.2f} A, {p[r]:.2f} W at the load, {pin[r]:.2f} W from 12 V')
    tot = sum(pin.values())
    print(f'  linear regulator loss {a["2V5"] * (V33[0] - 2.5):.2f} W')
    print(f'  board {tot:.1f} W, with RK-NAV {tot + NAV_W:.1f} W = {(tot + NAV_W) / 12:.2f} A at 12 V (carrier link limit 2 A)')
    act = 2 / 5
    one = tot - (0.4 * act_saving(act) * V33[0]) / EFF['3V3'] - ((0.5 * act_saving(act) + 0.40 * act_saving(act)) * V12[0]) / EFF['1V2']
    print(f'  compact pod, only LIDAR-A and the I210 port active: about {one:.1f} W (analog supplies and 0.40 A of the core scaled to 2 of 5 ports)')
    print('Copper width for 20 K rise, IPC-2221')
    for n, i in (('+12V_FMC', (tot + NAV_W) / 12), ('+12V_FMC at 2 A', 2.0), ('+3V3', a['3V3']), ('+1V2', a['1V2']), ('+1V2A', .5), ('+2V5', a['2V5']), ('+5V', a['5V']), ('+12V_NAV', .5)):
        print(f'  {n:16s} {i:.2f} A: {width(i, .035):.2f} mm outer, {width(i, .0152, outer=False):.2f} mm inner')
    print('SPI read timing, one level translator each way')
    t = dict(translator_out=15, device=20, translator_back=15, controller_setup=3)
    s = sum(t.values())
    print(f'  {t} ns, sum {s} ns, half a clock period at most: {1000 / (2 * s):.1f} MHz without a delayed sample point')
    print('Coupling between I210 and switch port 1')
    print(f'  T5, 350 uH, 100 ohm on both sides: corner {50 / (2 * math.pi * 350e-6) / 1e3:.1f} kHz')
    print('Current from RK-PWR into the switched off 3.3 V rail through J12, pin 2, upper limit')
    print(f'  R119 with 100k: {3.3 / 100e3 * 1e6:.0f} uA. Pin 1 is open, R120 is not fitted')
    print('RS-422 idle bias')
    print(f'  2 x 680 ohm over 120 ohm at 3.3 V: {3.3 * 120 / 1480 * 1000:.0f} mV (receiver needs 200 mV)')
    print('Bending mode of the bare board as a beam, no help from J1 and H5')
    d, m = 22e9 * 0.0016 ** 3 / 12, 0.110 / (0.064 * 0.150)
    for span, n in ((0.1435, 'end screws only'), (0.0836, 'longest span with the H5 standoff')):
        print(f'  {n}: {math.pi / 2 / span ** 2 * math.sqrt(d / m):.0f} Hz')


def act_saving(act):
    return 1 - act


if __name__ == '__main__':
    main()
