"""Heat of the unit: Jetson module in the closed box, standard heat sink on the box, two fans at the rear.   python heat.py

Fresh air comes in through the gap below the dome, runs through the fins from front to rear, goes down behind the box and
leaves through the two fans and the grille. Steady calculation for the standing car in the sun, no test. Values marked
ASSUMED need the drawing or data sheet of the bought part.
"""
import math

K_AL, K_BOX = 190.0, 100.0              # W/m K, extruded heat sink, die-cast box
# Fischer SK 56: 300 x 40 mm, base 10 mm, 16.5 kg/m (shop data). ASSUMED: 26 fins. Their thickness follows from the weight
SINK = dict(w=.300, l=.250, base=.010, fin_h=.030, n=26)
SINK['fin_t'] = (16.5 / 2700 - SINK['w'] * SINK['base']) / SINK['fin_h'] / SINK['n']
FAN = dict(free=.0387, stop=210.0, n=2)  # m3/s and Pa of one San Ace 9WPA0812P4G001 at full speed, 80 x 80 x 25 mm, IP68
SPEED = .6                              # normal speed, the controller raises it when the module gets warm
GAP = .0100 * .98 * .70                 # inlet: gap below the dome in front and at both sides, share left by the mesh, m2
DOWN = .050 * .26 * .75                 # way down behind the box, less the cables, m2
GRILLE = 2 * .073 * .080 * .62          # rear grille, m2
FACE = math.pi * (.038 ** 2 - .017 ** 2)        # ring that the blades of one fan sweep, m2
FINS_IN, LOSS = 1.5, 1.8                # losses in velocity heads: into and out of the fins, every other opening. ASSUMED
SPREAD = dict(a=.087, b=.100)           # plate of the module
PAD, BOX, JOINT = dict(t=.001, k=6.0), dict(t=.004), dict(t=.0003, k=3.0)      # gel pad, floor of the box (ASSUMED), paste
SUN = 1000 * .30 * .19 * .5             # sun on the light dome: absorbed part, area in m2, share that warms the fresh air. ASSUMED
RHO, MU, K, CP, PR = 1.08, 1.98e-5, .0285, 1007, .71
OTHER = {'T4000': 28, 'T5000': 32}      # W, carrier board, memory, supply of the cameras inside the box
MODULE = {'T4000': (90, 75), 'T5000': (130, 80)}      # W, highest plate temperature


def sink(speed=SPEED, fans=2):
    """Heat sink to the air that enters it: resistance in K/W, air flow in m3/s, speed between the fins."""
    s = SINK
    gap = (s['w'] - s['n'] * s['fin_t']) / (s['n'] - 1)
    area, dh = (s['n'] - 1) * gap * s['fin_h'], 2 * gap * s['fin_h'] / (gap + s['fin_h'])
    free, stop = FAN['free'] * speed * fans, FAN['stop'] * speed ** 2
    lo, hi = 1e-6, free
    for _ in range(60):
        q = (lo + hi) / 2
        v = q / area
        re = RHO * v * dh / MU
        f = 24 / re if re < 2300 else .079 * re ** -.25
        leak = 1.0 if fans == 2 else .75                    # one fan stopped: a quarter of the air comes back through it. ASSUMED
        dp = (4 * f * s['l'] / dh + FINS_IN) * RHO * v * v / 2 + sum(LOSS * RHO * (q / a) ** 2 / 2 for a in (GAP, DOWN, GRILLE * fans / 2))
        lo, hi = (q, hi) if stop * (1 - q / free) > dp else (lo, q)
    q *= leak
    v = q / area
    re = RHO * v * dh / MU
    x = s['l'] / (dh * re * PR)
    nu = 7.54 + .03 / x / (1 + .016 * (1 / x) ** (2 / 3))
    if re > 3000:
        ff = (.79 * math.log(re) - 1.64) ** -2 / 8
        nu = max(nu, ff * (re - 1000) * PR / (1 + 12.7 * math.sqrt(ff) * (PR ** (2 / 3) - 1)))
    h = nu * K / dh
    m = math.sqrt(2 * h / (K_AL * s['fin_t'])) * s['fin_h']
    a = (2 * s['n'] * s['fin_h'] * math.tanh(m) / m + (s['n'] - 1) * gap) * s['l']
    c = q * RHO * CP
    return 1 / (c * (1 - math.exp(-h * a / c))), q, v


def spreading(r):
    """From the area of the module to the whole heat sink (Lee, Song, Au, Moran 1995). The floor of the box is left out."""
    a, b = math.sqrt(SPREAD['a'] * SPREAD['b'] / math.pi), math.sqrt(SINK['w'] * SINK['l'] / math.pi)
    e, t = a / b, SINK['base'] / b
    lam = math.pi + 1 / (math.sqrt(math.pi) * e)
    bi = b / (K_AL * r * math.pi * b * b)
    phi = (math.tanh(lam * t) + lam / bi) / (1 + lam / bi * math.tanh(lam * t))
    return (e * t / math.sqrt(math.pi) + (1 - e) * phi / math.sqrt(math.pi)) / (K_AL * a * math.sqrt(math.pi))


def plate(module_w, other_w, amb, speed=SPEED, fans=2):
    """Temperature of the module plate."""
    (r, q, _), area = sink(speed, fans), SPREAD['a'] * SPREAD['b']
    path = PAD['t'] / PAD['k'] + BOX['t'] / K_BOX + JOINT['t'] / JOINT['k']
    return amb + SUN / (q * RHO * CP) + r * (module_w + other_w) + module_w * (spreading(r) + path / area)


def allowed(m, amb, speed=SPEED, fans=2):
    return next(x for x in range(MODULE[m][0], 0, -1) if plate(x, OTHER[m], amb, speed, fans) <= MODULE[m][1])


if __name__ == '__main__':
    print(f"fins: {SINK['n']} of {1000 * SINK['fin_t']:.1f} mm")
    for sp, n in ((SPEED, 2), (1.0, 2), (1.0, 1)):
        r, q, v = sink(sp, n)
        print(f'{n} fan(s) at {100 * sp:.0f} %: heat sink {r:.3f} K/W, spreading {spreading(r):.3f} K/W, air {q * 3600:.0f} m3/h, {v:.1f} m/s between the fins, sun {SUN:.0f} W')
        for m, (w, lim) in MODULE.items():
            line = ', '.join(f'{amb} C: {plate(w, OTHER[m], amb, sp, n):.0f}' for amb in (25, 35, 45))
            print(f'  {m} {w} W, limit {lim} C: plate at outside {line}. Module power allowed at 45 C: {allowed(m, 45, sp, n)} W')
