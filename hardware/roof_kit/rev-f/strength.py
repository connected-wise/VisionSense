"""Strength of revision F: how it holds on the car and how its inside holds on the base plate.   python strength.py

Hand formulas on the safe side, no test. Loads as for the original pod (../spec/spec.yaml). Values marked ASSUMED need a test or
the data sheet. Exit code 1 when a safety factor is below the one wanted.
"""
import math
import sys

G, E = 9.81, 69e3                       # m/s2, MPa aluminium
M = 18.5                                # kg, unit without rails, some reserve on the model
RAIL_KG = 2.2                           # two rails with clamps
YIELD = {'5754': 130.0, '6060': 150.0, '6082': 250.0, 'A2-70': 450.0, '8.8': 640.0, 'ASA at 60 C': 25.0}      # MPa
CRASH, UP = 15.0, 5.0                   # g: frontal crash with the factor for the sudden load, pothole
V, GUST = 160 / 3.6, 20.0               # m/s, driving speed and head wind on top
DRAG, LIFT, AREA, PLAN = .8, .8, .50 * .16 + .087 * .1, .42 * .50      # coefficients ASSUMED, areas in m2
q = 1.225 / 2 * (1.2 * (V + GUST)) ** 2                 # air runs 20 % faster over the roof
AIR, RISE = DRAG * AREA * q, LIFT * PLAN * q
CORE = {4: 3.14, 5: 4.02, 6: 4.77, 8: 6.47}             # mm
area = lambda d: math.pi * CORE[d] ** 2 / 4
bad = []


def show(name, stress, mat, want, note=''):
    s = YIELD[mat] / stress
    ok = s >= want
    print(f"{'ok  ' if ok else 'FAIL'} {name}: {stress:.0f} MPa in {mat}, safety {s:.1f}, wanted {want}{note}")
    bad.extend([] if ok else [name])


print(f'     wind at 160 km/h with 72 km/h of head wind: drag {AIR:.0f} N, lift {RISE:.0f} N, weight {M * G:.0f} N')
# four tongues of the base plate below hooks and clamps, uneven load: two carry everything
up = M * G * (UP - 1) + RISE
show('tongue of the base plate, pothole and wind', 6 * up / 2 * 17 / (36 * 5 ** 2), '5754', 1.5)
show('rear tongue at the end of its slot, pothole and wind', 6 * up / 2 * 9 / (26.8 * 5 ** 2), '5754', 1.5)
fwd = M * G * CRASH
show('screws of the front hooks, crash 15 g forward', fwd / 4 / area(5) * math.sqrt(3), 'A2-70', 1.2, ', four M5 in shear')
show('screws of the front hooks, pothole and wind', up / 2 / 2 * 3.5 / area(5), 'A2-70', 1.5, ', lever of the hook 3.5')
tip = (fwd * .085 - M * G * .19) / .38                   # centre of mass 85 mm above the rails tips the unit over the front edge
show('knob of the rear clamp, crash', max(tip, 0) / 2 * 2.0 / area(8), 'A2-70', 1.2, f', {max(tip, 0):.0f} N lift at the rear')
tot = (M + RAIL_KG) * G
show('bolts into the slot of the crossbars, crash', math.hypot(tot * CRASH / 8 * math.sqrt(3), (tot * CRASH * .11 / .76) / 4) / area(8), '8.8', 1.2, ', eight M8, the slot itself is the matter of the bar maker')
# rails: beam on two supports 760 mm apart, load of the tongues in the middle part
down = (M * G * (UP + 1)) / 2
b, h, t = 50.0, 25.0, 3.0
I = (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12
show('rail, pothole 6 g down', down / 2 * (380 - 215) / I * h / 2, '6060', 1.5, f', sag {down * 165 * (3 * 760 ** 2 - 4 * 165 ** 2) / (48 * E * I):.1f} mm')
# deck: heat sink, computer and lidar on four posts of 16 mm, fixed at both ends
DECK, H = 8.3, 67.0
Ip = math.pi * (16 ** 4 - 6.6 ** 4) / 64
Mp = DECK * G * CRASH / 4 * H / 2                       # Nmm at the end of a post
show('M6 screws through these posts, tightened with 8 Nm, crash', (8e3 / .2 / 6 + Mp / (.75 * 8)) / area(6), '8.8', 1.2)
print(f'     a post lifts off its seat at {8e3 / .2 / 6 * 8 / 4 / Mp:.1f} times the crash load')
show('posts below the heat sink, crash', DECK * G * CRASH / 4 * H / 2 / Ip * 8, '6082', 1.5)
k = 4 * 12 * E * Ip / H ** 3 * .25                      # quarter of the stiffness, because plate and heat sink give way. ASSUMED
print(f'     lowest frequency of heat sink, computer and lidar on their posts: about {math.sqrt(k * 1e3 / DECK) / 2 / math.pi:.0f} Hz')
# lidar on four posts of 13 mm
LID, HL = .447 + .45, 82.0
Il = math.pi * 13 ** 4 / 64
show('M6 end of the lidar posts, tightened with 3 Nm, crash', (3e3 / .2 / 6 + LID * G * CRASH / 4 * HL / 2 / (.75 * 6.5)) / area(6), '6082', 1.2)
show('posts of the lidar, crash', LID * G * CRASH / 4 * HL / Il * 6.5, '6082', 1.5)
print(f'     lidar on its posts: about {math.sqrt(4 * 12 * E * Il / HL ** 3 * .25 * 1e3 / LID) / 2 / math.pi:.0f} Hz')
# camera bracket: riser 34 x 2.5 mm, 45 mm high, camera 90 g in front of it
Ib, F = 34 * 2.5 ** 3 / 12, .11 * G * 10
show('camera bracket, 10 g in any direction', F * 47 / Ib * 1.25, '5754', 1.5)
print(f'     camera on its bracket: about {math.sqrt(3 * E * Ib / 47 ** 3 * 1e3 / .11) / 2 / math.pi:.0f} Hz')
show('radar bracket, 10 g', .19 * G * 10 * 42 / (44 * 2.5 ** 2 / 6), '5754', 1.5)
# dome and housing: suction of the wind on the dome, eight screws. Housing on ten screws
suck = LIFT * PLAN * q * 1.5
show('seats of the dome screws, wind', 3 * suck / 8 / (2 * math.pi * 3 ** 2) * (1 + 1.3 * math.log(11 / 3)) * .75, 'ASA at 60 C', 2.0)
show('tabs of the housing, wind', 6 * suck / 10 * 8 / (12.8 * 7 ** 2), 'ASA at 60 C', 2.0)
print('FAILED: ' + ', '.join(bad) if bad else 'all above the wanted safety')
sys.exit(bool(bad))
