"""Heat of the unit: Jetson module in the closed box, heat sink on the box, two fans on top of the fins.   python heat.py

Fresh air comes in through the gap below the lid. Each fan blows it down into its half of the fins, it leaves at the
end of the fins and through the openings in the base plate. The turbulence of the fans is not counted.
Steady calculation for the standing car in the sun, no test. Values marked ASSUMED need the drawing or data sheet of the bought part.
"""
import math

K_AL = 190.0            # W/m K, extruded heat sink
K_LID = 100.0           # W/m K, die-cast box
SINK = dict(w=.200, l=.250, base=.010, fin_h=.030, fin_t=.0032, n=20)      # shop data: 200 x 40 mm, base 10 mm, 10.6 kg/m. ASSUMED: number of fins
HALF = .125             # half the length of the fins, one fan for each
FAN = dict(free=.055, stop=135.0)           # m3/s and Pa of one 120 x 120 x 25 mm fan at full speed: San Ace 9WPA1212P4G001, IP68
SPEED = .6              # normal speed of the two fans, the controller raises it when the module gets warm
MESH = .62              # free share of the mesh in the openings of the base plate
GAP = .007 * 1.72 * .78                     # inlet: gap below the lid, less its fins, m2
BOTTOM = (.0074 + .0070 + .0141) * MESH     # outlet: openings in the base plate, front, rear, both sides, m2
UNDER = .024 * .30 * 2                      # between crossbar and base plate, front and rear, m2
OUT = math.pi * .057 ** 2 * .75             # opening of one fan with its finger guard, m2
BENDS = 3.5             # down into the fins and out at their end, in velocity heads between the fins. ASSUMED
LOSS = 1.8              # openings, in velocity heads. ASSUMED
SPREAD = dict(a=.087, b=.100)               # plate of the module
PAD = dict(t=.001, k=6.0)                   # gel pad between module and box
LID = dict(t=.004)      # floor of the box, which faces up and carries the heat sink. ASSUMED: thickness
JOINT = dict(t=.0003, k=3.0)                # paste between box and heat sink
SUN = 1000 * .30 * .28 * .5                 # sun on the white lid: absorbed part, area in m2, share that warms the fresh air. ASSUMED
RHO, MU, K, CP, PR = 1.08, 1.98e-5, .0285, 1007, .71
OTHER = {'T4000': 28, 'T5000': 32}          # W, carrier board, memory, supply of the cameras inside the box
MODULE = {'T4000': (90, 75), 'T5000': (130, 80)}      # W, highest plate temperature


def sink(speed=SPEED, fans=2):
    """Heat sink to the air that enters it: resistance in K/W, air flow in m3/s, speed between the fins. With one fan the other half counts as dead."""
    s = SINK
    gap = (s['w'] - s['n'] * s['fin_t']) / (s['n'] - 1)
    area = (s['n'] - 1) * gap * s['fin_h']
    dh = 2 * gap * s['fin_h'] / (gap + s['fin_h'])
    free, stop = FAN['free'] * speed, FAN['stop'] * speed ** 2
    lo, hi = 1e-6, free
    for _ in range(60):
        q = (lo + hi) / 2                   # one fan, one end
        v = q / area
        re = RHO * v * dh / MU
        f = 24 / re if re < 2300 else .079 * re ** -.25
        dp = (4 * f * HALF / dh + BENDS) * RHO * v * v / 2 + LOSS * RHO * (q / OUT) ** 2 / 2 + sum(LOSS * RHO * (fans * q / a) ** 2 / 2 for a in (GAP, BOTTOM, UNDER))
        lo, hi = (q, hi) if stop * (1 - q / free) > dp else (lo, q)
    x = HALF / (dh * re * PR)
    nu = 7.54 + .03 / x / (1 + .016 * (1 / x) ** (2 / 3))
    if re > 3000:
        ff = (.79 * math.log(re) - 1.64) ** -2 / 8
        nu = ff * (re - 1000) * PR / (1 + 12.7 * math.sqrt(ff) * (PR ** (2 / 3) - 1))
    h = nu * K / dh
    m = math.sqrt(2 * h / (K_AL * s['fin_t'])) * s['fin_h']
    a = (2 * s['n'] * s['fin_h'] * math.tanh(m) / m + (s['n'] - 1) * gap) * HALF
    c = q * RHO * CP
    return 1 / (fans * c * (1 - math.exp(-h * a / c))), fans * q, v


def spreading(r):
    """From the area of the module to the whole heat sink (Lee, Song, Au, Moran 1995). The floor of the box counts as part of the base."""
    a, b = math.sqrt(SPREAD['a'] * SPREAD['b'] / math.pi), math.sqrt(SINK['w'] * SINK['l'] / math.pi)
    e, t = a / b, SINK['base'] / b
    lam = math.pi + 1 / (math.sqrt(math.pi) * e)
    bi = b / (K_AL * r * math.pi * b * b)
    phi = (math.tanh(lam * t) + lam / bi) / (1 + lam / bi * math.tanh(lam * t))
    return (e * t / math.sqrt(math.pi) + (1 - e) * phi / math.sqrt(math.pi)) / (K_AL * a * math.sqrt(math.pi))


def plate(module_w, other_w, amb, speed=SPEED, fans=2):
    """Temperature of the module plate."""
    (r, q, _), area = sink(speed, fans), SPREAD['a'] * SPREAD['b']
    path = PAD['t'] / PAD['k'] + LID['t'] / K_LID + JOINT['t'] / JOINT['k']
    return amb + SUN / (q * RHO * CP) + r * (module_w + other_w) + module_w * (spreading(r) + path / area)


def allowed(m, amb, speed=SPEED, fans=2):
    return next(x for x in range(MODULE[m][0], 0, -1) if plate(x, OTHER[m], amb, speed, fans) <= MODULE[m][1])


if __name__ == '__main__':
    for sp, n in ((SPEED, 2), (1.0, 2), (1.0, 1)):
        r, q, v = sink(sp, n)
        print(f'{n} fan(s) at {100 * sp:.0f} %: heat sink {r:.3f} K/W, spreading {spreading(r):.3f} K/W, air {q * 3600:.0f} m3/h, {v:.1f} m/s between the fins, sun {SUN:.0f} W')
        for m, (w, lim) in MODULE.items():
            line = ', '.join(f'{amb} C: {plate(w, OTHER[m], amb, sp, n):.0f}' for amb in (25, 35, 45))
            print(f'  {m} {w} W, limit {lim} C: plate at outside {line}. Module power allowed at 45 C: {allowed(m, 45, sp, n)} W')
