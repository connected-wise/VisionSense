"""Heat of the pod: Jetson module on the lid, air from the front through the fins, two fans at the rear.   python heat.py

Steady calculation for the standing car in the sun, no test. Values marked ASSUMED need the data sheet of the bought part.
"""
import math

import numpy as np

K_AL = 160.0            # W/m K, 6061 or 6082 plate
SINK = dict(w=.210, l=.209, base=.010, fin_h=.034, fin_t=.0015, pitch=.005, n=42)
SHUT = .16              # share of the fins behind the seat of the lidar and the antenna: no air, no heat
FAN = dict(free=.0253, stop=357.0)          # m3/s and Pa of one 60 x 60 x 25 mm fan at full speed: San Ace 9WPA0612P4G001, IP68
SPEED = {2: .5, 1: 1.0}                     # both fans run at half speed. When one fails, the other goes to full speed
GRILLE = (.0053 * .62, .0072 * .60)         # open area in front and at the rear, m2
LOSS = 1.8              # each grille, in velocity heads. ASSUMED
BENDS = 3.0             # in and out of the fins, in velocity heads between them. ASSUMED
SPREAD = dict(a=.087, b=.100)               # plate of the module
PAD = dict(t=.001, k=6.0)                   # between module and lid
SUN = 1000 * .30 * .314 * .314 * .35        # white cover: absorbed part, area, share that reaches the air in the fins. ASSUMED
RHO, MU, K, CP, PR = 1.08, 1.98e-5, .0285, 1007, .71
OTHER = {'T4000': 30, 'T5000': 34}          # W, other electronics inside, losses of the converters
MODULE = {'T4000': (90, 75), 'T5000': (130, 80)}      # W, highest plate temperature


def sink(fans=2):
    """Lid to outside air: resistance in K/W, air flow in m3/s, speed between the fins."""
    s, gap = SINK, SINK['pitch'] - SINK['fin_t']
    n = (s['n'] - 1) * (1 - SHUT)
    area = n * gap * s['fin_h']
    dh = 2 * gap * s['fin_h'] / (gap + s['fin_h'])
    speed = SPEED[fans]
    free, stop = fans * FAN['free'] * speed, FAN['stop'] * speed ** 2
    lo, hi = 1e-6, free
    for _ in range(60):
        q = (lo + hi) / 2
        v = q / area
        re = RHO * v * dh / MU
        dp = (24 * 4 / re * s['l'] / dh + BENDS) * RHO * v * v / 2 + sum(LOSS * RHO * (q / a) ** 2 / 2 for a in GRILLE)
        lo, hi = (q, hi) if stop * (1 - q / free) > dp else (lo, q)
    x = s['l'] / (dh * re * PR)
    h = (7.54 + .03 / x / (1 + .016 * (1 / x) ** (2 / 3))) * K / dh
    m = math.sqrt(2 * h / (K_AL * s['fin_t'])) * s['fin_h']
    a = 2 * n * s['fin_h'] * s['l'] * math.tanh(m) / m + n * gap * s['l']
    c = q * RHO * CP
    return 1 / (c * (1 - math.exp(-h * a / c))), q, v


def spreading(r):
    """From the area of the module to the whole lid (Lee, Song, Au, Moran 1995)."""
    a, b = math.sqrt(SPREAD['a'] * SPREAD['b'] / math.pi), math.sqrt(SINK['w'] * SINK['l'] / math.pi)
    e, t = a / b, SINK['base'] / b
    lam = math.pi + 1 / (math.sqrt(math.pi) * e)
    bi = b / (K_AL * r * math.pi * b * b)
    phi = (math.tanh(lam * t) + lam / bi) / (1 + lam / bi * math.tanh(lam * t))
    return (e * t / math.sqrt(math.pi) + (1 - e) * phi / math.sqrt(math.pi)) / (K_AL * a * math.sqrt(math.pi))


def plate(module_w, other_w, amb, fans=2):
    """Temperature of the module plate."""
    r = sink(fans)[0]
    return amb + r * (module_w + other_w + SUN) + module_w * (spreading(r) + PAD['t'] / PAD['k'] / (SPREAD['a'] * SPREAD['b']))


def allowed(m, amb, fans=2):
    return next(x for x in range(MODULE[m][0], 0, -1) if plate(x, OTHER[m], amb, fans) <= MODULE[m][1])


if __name__ == '__main__':
    r, q, v = sink()
    print(f'heat sink {r:.3f} K/W, spreading {spreading(r):.3f} K/W, air {q * 3600:.0f} m3/h, {v:.1f} m/s between the fins, sun {SUN:.0f} W')
    for m, (w, lim) in MODULE.items():
        for fans in (2, 1):
            line = ', '.join(f'{amb} C: {plate(w, OTHER[m], amb, fans):.0f}' for amb in (25, 35, 45))
            print(f'{m} {w} W, limit {lim} C, {fans} fan(s): plate at outside {line}. Module power allowed at 45 C: {allowed(m, 45, fans)} W')
