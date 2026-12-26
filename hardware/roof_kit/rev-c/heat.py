"""Heat of revision C: module, spreader, heat sink, two flat fans above the fins.   python heat.py

Simple steady calculation for the standing car in the sun. Values marked ASSUMED need the data sheet of the bought part.
"""
import math

K_AL = 200.0            # W/m K, extruded 6063
SINK = dict(w=.300, l=.300, base=.010, fin_h=.030, fin_t=.0022, pitch=.010, n=30)
FAN = dict(n=2, free=.0205, stop=60.0)      # m3/s and Pa for one 80 x 80 x 25 mm fan. ASSUMED, typical for 24 V at about 3000 rpm
LOSS = 6.0              # grille, turn below the fan, vents of the cover, in velocity heads. ASSUMED
SPREAD = dict(a=.087, b=.100, t=.0034)      # aluminium plate between module and heat sink
PAD = dict(t=.001, k=6.0)                   # between module and plate
GLUE = dict(t=.0002, k=1.5)                 # between plate and heat sink
SUN = 1000 * .30 * .355 * .325 * .35        # white cover: absorbed part, area, share that reaches the heat sink instead of the air. ASSUMED


def sink(fans):
    """Heat sink to air: resistance in K/W and air flow in m3/s."""
    s, gap = SINK, SINK['pitch'] - SINK['fin_t']
    area = 2 * (s['n'] - 1) * gap * s['fin_h']                 # air enters in the middle and leaves at both ends
    dh = 2 * gap * s['fin_h'] / (gap + s['fin_h'])
    rho, mu, k, cp, pr = 1.08, 1.98e-5, .0285, 1007, .71
    lo, hi = 1e-5, fans * FAN['free']
    for _ in range(60):
        q = (lo + hi) / 2
        v = q / area
        re = rho * v * dh / mu
        dp = (24 * 4 / re * (s['l'] / 2) / dh + LOSS) * rho * v * v / 2
        lo, hi = (q, hi) if FAN['stop'] * (1 - q / (fans * FAN['free'])) > dp else (lo, q)
    x = (s['l'] / 2) / (dh * re * pr)
    nu = 7.54 + .03 / x / (1 + .016 * (1 / x) ** (2 / 3))
    h = nu * k / dh
    m = math.sqrt(2 * h / (K_AL * s['fin_t'])) * s['fin_h']
    a = 2 * (s['n'] - 1) * s['fin_h'] * s['l'] * math.tanh(m) / m + (s['n'] - 1) * gap * s['l']
    c = q * rho * cp
    return 1 / (c * (1 - math.exp(-h * a / c))), q, v, h


def spreading(r_sink):
    """Module area to the whole base plate (Lee, Song, Au, Moran 1995)."""
    a, b = math.sqrt(SPREAD['a'] * SPREAD['b'] / math.pi), math.sqrt(SINK['w'] * SINK['l'] / math.pi)
    e, t = a / b, SINK['base'] / b
    lam = math.pi + 1 / (math.sqrt(math.pi) * e)
    bi = b / (K_AL * r_sink * math.pi * b * b)
    phi = (math.tanh(lam * t) + lam / bi) / (1 + lam / bi * math.tanh(lam * t))
    return (e * t / math.sqrt(math.pi) + (1 - e) * phi / math.sqrt(math.pi)) / (K_AL * a * math.sqrt(math.pi))


def plate(module_w, other_w, amb, fans=2):
    r, q, v, h = sink(fans)
    f = SPREAD['a'] * SPREAD['b']
    joint = (PAD['t'] / PAD['k'] + SPREAD['t'] / K_AL + GLUE['t'] / GLUE['k']) / f
    return amb + r * (module_w + other_w + SUN) + module_w * (spreading(r) + joint)


OTHER = {'T4000': 30, 'T5000': 34}          # other electronics inside, losses of the converters
MODULE = {'T4000': (90, 75), 'T5000': (130, 80)}      # W, highest plate temperature

if __name__ == '__main__':
    r, q, v, h = sink(2)
    print(f'heat sink {r:.3f} K/W, spreading {spreading(r):.3f} K/W, air {q * 3600:.0f} m3/h, {v:.1f} m/s between the fins, sun {SUN:.0f} W')
    for m, (w, lim) in MODULE.items():
        for fans in (2, 1):
            line = ', '.join(f'{amb} C: {plate(w, OTHER[m], amb, fans):.0f}' for amb in (25, 35, 45))
            p = next(x for x in range(w, 0, -1) if plate(x, OTHER[m], 45, fans) <= lim)
            print(f'{m} {w} W, limit {lim} C, {fans} fan(s): plate at outside {line}. Module power allowed at 45 C: {p} W')
