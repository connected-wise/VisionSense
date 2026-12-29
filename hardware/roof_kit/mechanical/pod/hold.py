"""What holds the pod on the car: rails, clamps on the crossbars, hooks, stops, cam levers, rear catch, sling. And what belongs to the kit but not to the pod on the car: gauge and carrying grips.
Left side (y > 0), the right side is the mirror image."""
from body import LIFT_X, SHOE, TOE_X, TOE_Y, toe_end, toe_z
from hardware import CORE
from shape import *

Y0, Y1 = RAIL['y'] - RAIL['w'] / 2, RAIL['y'] + RAIL['w'] / 2      # side walls of the left rail
ROWS = (9.0, 31.0)                      # height of the bolts of hook and lever
HOOK_X = (174.0, 208.5)                 # rear pair countersunk from inside with nuts outside, front pair threaded into the hook
STOP_X = (-218.0, -199.0)               # through the lever base and the rail into the rear stop
SPREADS = tuple(float(P.SPEC['crossbars'][k]) for k in ('spread_min', 'spread_nominal', 'spread_max'))      # distance of the crossbars
FOOT = dict(w=40.0, t=6.0, z=5.0, bolt=15.0, end=24.0, play=.3)      # clamp over the rail: width, wall, underside of the flanges, bolt and end of a flange from the side wall of the rail, play beside the rail
TIE_B = [(-165.5, 30.0), (-152.0, 30.0)]                 # bolts of the rear tie in rivet nuts
CLAMP_X = (-322.0, -390.0, -458.0)      # rivet nuts for the cable clamps. Two of the three are free beside the clamp of the rear crossbar
CLAMP_Z = (13.5, 33.0)                  # middle of the cable, bolts of the clamps
LINER = 1.0
SLEEVE = 5.0                            # radius of the sleeves in the tube


def rail_holes():
    """x, z of all bolts through the rail with a sleeve."""
    return [(x, z) for x in HOOK_X + STOP_X for z in ROWS]


def foot_x(spread=None):
    """Middle of the clamps along the rail. They slide on the rail and stand wherever the crossbars are."""
    return [sx * (spread or P.SPREAD) / 2 for sx in (1, -1)]


def cable_clamp_x(spread=None):
    x0 = foot_x(spread)[1]
    return [x for x in CLAMP_X if abs(x - x0) > FOOT['w'] / 2 + 13][-2:]


def rail():
    """RK1-201: tube 40 x 40 x 3 mm. The sleeves go in from outside and end at the inner wall."""
    r = RAIL
    s = bx(-r['l'] / 2, r['l'] / 2, Y0, Y1, 0, r['h']).edges('|X').fillet(3)
    s = s.cut(bx(-r['l'], r['l'], Y0 + r['t'], Y1 - r['t'], r['t'], r['h'] - r['t']))
    c = [cyl((x, Y0 - 1, z), (0, 1, 0), 3.2, 10) for x, z in rail_holes()] + [cyl((x, Y1 + 1, z), (0, -1, 0), SLEEVE + .1, 10) for x, z in rail_holes()]
    c += [cyl((x, Y0 - 1, z), (0, 1, 0), 4.5, 6) for x, z in TIE_B]                      # rivet nuts M6
    c += [cyl((CAMP[0], Y1 + 1, CAMP[1]), (0, -1, 0), 8.2, 6)]                            # head of the lever pin
    c += [cyl((x, Y0 + 20, -1), (0, 0, 1), 3, 6) for x in (-470, 0, 470)]                 # drains
    c += [cyl((x, Y1 + 1, CLAMP_Z[1]), (0, -1, 0), 3.5, 6) for x in CLAMP_X]              # rivet nuts M5 for the cable clamps, in both rails
    return s.cut(comp(c))


def sleeves():
    y = Y0 + RAIL['t']
    return comp([ring((x, y, z), (0, 1, 0), SLEEVE, 3.2, Y1 - y) for x, z in rail_holes()])


def foot(x):
    """RK1-202: clamp over the rail for two T-bolts M8. Its flanges end 5 mm above the crossbar, so all of the bolt force presses the rail on the bar. No hole in the rail: it slides to every distance of the crossbars."""
    f, h = FOOT, RAIL['h']
    a, b = Y0 - f['play'], Y1 + f['play']
    prof = [(Y0 - f['end'], f['z']), (a, f['z']), (a, h), (b, h), (b, f['z']), (Y1 + f['end'], f['z']), (Y1 + f['end'], f['z'] + f['t']), (b + f['t'], f['z'] + f['t']), (b + f['t'], h + f['t']), (a - f['t'], h + f['t']), (a - f['t'], f['z'] + f['t']), (Y0 - f['end'], f['z'] + f['t'])]
    s = poly_yz(prof, x - f['w'] / 2, x + f['w'] / 2).edges('|X and >Z').fillet(5)
    return s.cut(comp([cyl((x, y, 0), (0, 0, 1), 4.5, 20) for y in (Y0 - f['bolt'], Y1 + f['bolt'])]))


def t_bolt(x, s):
    """M8 x 30 with a 60 mm long nut in the slot of the crossbar, washer and lock nut above the flange. The slot runs along y."""
    y = Y1 + FOOT['bolt'] if s > 0 else Y0 - FOOT['bolt']
    z = FOOT['z'] + FOOT['t']
    q = rbx(x - 14, x + 14, y - 30, y + 30, -8.5, -3.52, 1.5).union(cyl((x, y, -5), (0, 0, 1), 3.95, 30)).union(ring((x, y, z), (0, 0, 1), 8, 4.2, 1.6))
    return q.union(wp(hexa((x, y, z + 1.6), (0, 0, 1), 13, 8).val()).cut(cyl((x, y, 0), (0, 0, 1), 3.9, 40)))


BAR = dict(half=28.0, z=16.0, a=40.0, b=15.0, slot=(11.0, 3.5), room=(15.5, 11.5))      # crossbar as in the renderings: a box and an ellipse, T-slot on top. The bar of the car decides


def bar_profile():
    """Outline of a crossbar in x, z about its middle, without the slot."""
    t = np.linspace(0, 2 * math.pi, 73)[:-1]
    return unary_union([Polygon([(BAR['a'] * math.cos(v), BAR['b'] * (math.sin(v) - 1)) for v in t]), box(-BAR['half'], -BAR['z'], BAR['half'], 0)])


def crossbar(x):
    s = poly_xz([(x + a, b) for a, b in bar_profile().exterior.coords[:-1]], -635, 635)
    (w, t), (w1, t1) = BAR['slot'], BAR['room']
    return s.cut(bx(x - w, x + w, -640, 640, -t - 1, 1)).cut(bx(x - w1, x + w1, -640, 640, -t1, -t))


def _lip(d):
    """Height of the 15 degree taper of the front lug at x = 180 and 201, moved by d square to the face."""
    k = (28 - 22.6) / 20
    e = d * math.sqrt(1 + k * k)
    return 28 + e, 28 - 21 * k + e


def hook():
    """RK1-203: on the inner side wall of the rail. Lip with 15 degree taper over the front lug, flat stop in front, side faces."""
    a, b = _lip(LINER)
    s = bx(180.8, 216, 63, Y0, 3, 39).edges('>X and |Y').fillet(3).edges('<Y and |Z').fillet(2)
    s = s.cut(poly_xz([(170, 0), (201, 0), (201, b), (170, a + 10 * .27)], 67.8, 96.2))
    s = s.union(bx(166, 190, 96.2, Y0, 3, 39))
    c = [csink((HOOK_X[0], 96.2, z), (0, 1, 0), 3.2, 6, 6.2) for z in ROWS] + [cyl((HOOK_X[1], Y0 + .01, z), (0, -1, 0), CORE['M6'] / 2, 20) for z in ROWS]
    return s.cut(comp(c))


def hook_liner():
    """RK1-204: black POM, 1 mm, on the taper, the stop and both side faces. Glued."""
    a, b = _lip(LINER)
    a0, b0 = _lip(0.0)
    top = poly_xz([(181, a0 - .27 + .02), (201, b0 + .02), (201, b), (181, a - .27)], 67.8, 96.2)
    s = top.union(bx(200, 201, 67.8, 96.2, 12, 22.6))
    return s.union(poly_xz([(181, 10), (200, 10), (200, 22.6), (181, 27.7)], 67.8, 68.8)).union(poly_xz([(181, 10), (200, 10), (200, 22.6), (181, 27.7)], 95.2, 96.2))


def rear_stop():
    """RK1-205: behind the rear lug, takes a hit from behind. It is also the nut of the lever base."""
    x1 = -186.5 - LINER - STOP_SHIM
    s = bx(-224, x1, 82, Y0, 3, 39).union(bx(-224, x1, 66, Y0, 16, 39)).edges('<X and |Y').fillet(3)
    return s.cut(comp([cyl((x, Y0 + .01, z), (0, -1, 0), CORE['M6'] / 2, 17) for x in STOP_X for z in ROWS]))


STOP_SHIM = .5                          # nominal shims behind the liner of a rear stop


def stop_liner():
    """RK1-206: 1 mm POM, 0.5 mm behind the rear lug. RK1-225: shims behind it, 0 to 1 mm, chosen so that the gap is 0.5 mm in every unit."""
    return bx(-187.5, -186.5, 68, 96, 21, 39), bx(-187.5 - STOP_SHIM, -187.5, 68, 96, 21, 39)


# ------------------------------------------------------------------ cam lever
OVER = 8.0                              # degrees behind the dead centre when closed
OPEN = 60.0                             # the lever opens upward until its heel lies on the stop pin. Further up it would stand in the way of the pod, which goes back by 22 mm
NOSE, ARM_R = 5.0, CAMR - 5.0           # radius of the nose, distance of its centre from the pivot
STOP_PIN = (-205.0, 20.0)               # the closed lever lies on it, the catch hooks below it
CATCH_P = (-207.0, 30.0)                # pivot of the lever catch


def turn(s, deg):
    """Turn about the lever pivot. Positive opens the lever."""
    return wp(comp(s.vals())).rotate((CAMP[0], 0, CAMP[1]), (CAMP[0], 1, CAMP[1]), deg)


def lever_base():
    """RK1-207: 6 mm steel plate on the outer side wall. Pin of the lever and stop pin are pressed in."""
    x, z = CAMP
    s = rbx(-224, -173, Y1, Y1 + 6, 3, 39, 5, 'Y').cut(bx(-180.5, -170, Y1 + 5, Y1 + 9, 0, 40))
    s = s.cut(cyl((x, Y1 - 1, z), (0, 1, 0), 5, 10)).cut(cyl((*(STOP_PIN[0], Y1 - 1), STOP_PIN[1]), (0, 1, 0), 3, 10))
    return s.cut(comp([csink((a, Y1 + 6, b), (0, -1, 0), 3.2, 8, 6.2) for a in STOP_X for b in ROWS]))


def lever_pins():
    """RK1-208 with the stop pin: dia 10 mm, class 10.9, with a flat head behind the plate. Circlip in front, wave washer below it: its friction holds the open lever up."""
    x, z = CAMP
    s = cyl((x, Y1 - 3, z), (0, 1, 0), 8, 3).union(cyl((x, Y1 - .5, z), (0, 1, 0), 5, 34.5))
    s = s.union(ring((x, Y1 + 31.2, z), (0, 1, 0), 8, 4.8, 1)).union(ring((x, Y1 + 30.05, z), (0, 1, 0), 8, 4.8, 1.15))
    return s, cyl((STOP_PIN[0], Y1, STOP_PIN[1]), (0, 1, 0), 3, 35)


def cam():
    """RK1-209: steel cam. The nose presses on the shoe, down and forward, 35 degrees from vertical. Square seat for the arm."""
    x, z = CAMP
    s = cyl((x, 147.2, z), (0, 1, 0), 9, 12.6).union(cyl((x, 147.2, z - ARM_R), (0, 1, 0), NOSE, 12.6)).union(bx(x - NOSE, x + NOSE, 147.2, 159.8, z - ARM_R, z))
    s = turn(s, OVER_ANGLE)
    s = s.cut(turn(bx(x + HUB, x + 20, 147, 159.75, z - 20, z + 20), -OPEN))              # the toe passes here when the lever is open
    s = s.union(bx(x - 7, x + 7, 159.7, 166, z - 7, z + 7))
    return s.cut(cyl((x, 140, z), (0, 1, 0), 5.05, 40))


OVER_ANGLE = -math.degrees(PULL) - OVER # nose straight down at 0
HUB = 5.0                               # flat on the cam, distance from the pivot. It opens the bore a little, on the side without load


def lever():
    """RK1-210: lever arm, 6061 with orange coating. It sits on the square of the cam, the retaining ring on the pin holds it."""
    x, z = CAMP
    s = cyl((x, 160.2, z), (0, 1, 0), 12, 9.8).union(heel()).union(rbx(x - 82, x, 162, 170, z - 6, z + 6, 3, 'Y')).union(rbx(x - 82, x - 50, 160, 179, z - 6, z + 6, 4, 'Z'))
    s = s.cut(bx(x - 7.05, x + 7.05, 158, 166.05, z - 7.05, z + 7.05)).cut(cyl((x, 150, z), (0, 1, 0), 5.6, 30))
    return s.cut(cyl((CATCH_P[0], 150, CATCH_P[1]), (0, 1, 0), CORE['M4'] / 2, 30))


def heel():
    """Stop of the open lever. It meets the stop pin from below at OPEN."""
    x, z = CAMP
    a, b = STOP_PIN[0] - x, STOP_PIN[1] - z
    w = 3.5
    th = math.degrees(math.atan2(b, a)) + math.degrees(math.asin((w + 3.0) / math.hypot(a, b))) + OPEN      # direction of the heel when the lever is closed
    return wp(rbx(x + 6, x + 24.5, 160.2, 168.5, z - w, z + w, 1.5, 'Y').val().rotate(cq.Vector(x, 0, z), cq.Vector(x, 1, z), -th))


def lever_catch():
    """RK1-211: spring catch on the arm. It hooks below the stop pin. Squeeze its grip against the handle to open the lever, one hand is enough."""
    (px, pz), (sx, sz) = CATCH_P, STOP_PIN
    y = 170.3
    s = poly_xz([(px - 5, pz + 4), (px + 5, pz + 4), (px + 5, pz - 6.4), (sx - 3.2, sz + 3.6), (sx - 3.2, sz - 3.3), (sx - .8, sz - 3.3), (sx + .4, sz - 6.4), (px - 6, sz - 6.4), (px - 43, 11), (px - 43, 14), (px - 11, 17.2), (px - 5, pz - 5)], y, y + 3)
    s = s.union(rbx(px - 58, px - 30, 162, 177, 11, 14, 4))
    return s.cut(cyl((px, y - 1, pz), (0, 1, 0), 2.1, 6))


def shoe():
    """RK1-139 on 138 on the toe of the housing: 3 mm steel cap on 2 mm laminate, glued. Shims RK1-149 of 0.05, 0.1 and 0.2 mm below them set the preload."""
    p = lambda a, b: poly_xz([(TOE_X[0], toe_z(TOE_X[0], a)), (TOE_X[1], toe_z(TOE_X[1], a)), (TOE_X[1], toe_z(TOE_X[1], b)), (TOE_X[0], toe_z(TOE_X[0], b))], *TOE_Y).cut(toe_end())
    e = 1 - math.cos(math.radians(OVER))
    return p(SHOE, 3.0 + ARM_R * e), p(3.0 + ARM_R * e, ARM_R * -e + 2 * ARM_R * e)


# ------------------------------------------------------------------ rear catch
CP = (-172.0, 13.5)                     # pivot of the rear catch
TIE = (-180.0, -148.0, 6.0, 21.0)
TIE_Y = 95.0


def rear_tie():
    """RK1-214: bar between the rails, slot for the catch in the middle."""
    x0, x1, z0, z1 = TIE
    s = bx(x0, x1, -TIE_Y, TIE_Y, z0, z1).edges('|Y').chamfer(1.0).cut(bx(x0 - 1, CP[0] + 6.5, -11.5, 11.5, z0 - 1, z1 + 1))
    s = s.cut(cyl((CP[0], -30, CP[1]), (0, 1, 0), 3, 60))
    c = [cyl((x, sy * TIE_Y + sy * .01, 13.5), (0, -sy, 0), CORE['M6'] / 2, 20) for x in (-174, -154) for sy in (1, -1)]
    return s.cut(comp(c))


def tie_plate():
    """RK1-215: end plate of the tie, two screws into the rail."""
    s = bx(-180, -146, TIE_Y, TIE_Y + 4, 3, 21).union(bx(-172, -146, TIE_Y, TIE_Y + 4, 3, 38)).edges('|Y').fillet(2)
    c = [csink((x, TIE_Y + 4, 13.5), (0, -1, 0), 3.2, 6, 6.2) for x in (-174, -154)] + [cyl((x, 90, z), (0, 1, 0), 4.2, 20) for x, z in TIE_B]
    return s.cut(comp(c))


def tie_plate_pad():
    """RK1-216: glass fibre laminate, 1 mm, below the end plate. Bushes in the screw holes keep the screws off the plate."""
    s = bx(-180, -146, TIE_Y + 4, Y0, 3, 21).union(bx(-172, -146, TIE_Y + 4, Y0, 3, 38))
    s = s.union(fuse([cyl((x, TIE_Y + .1, z), (0, 1, 0), 4.1, 4) for x, z in TIE_B]))
    return s.cut(comp([cyl((x, 90, z), (0, 1, 0), 3.2, 20) for x, z in TIE_B]))


def rear_catch():
    """RK1-217: spring hook over the nose below the housing. A load upward pulls it tighter, because the pivot lies in front of the nose. RK1-218: release tab."""
    s = bx(-184, -178.2, -11, 11, 8, 37).union(bx(-184, -172, -11, 11, 31.3, 37)).union(bx(-184, CP[0], -11, 11, CP[1] - 5.5, CP[1] + 5.5)).union(cyl((CP[0], -11, CP[1]), (0, 1, 0), 5.5, 22))
    s = s.cut(cyl((CP[0], -20, CP[1]), (0, 1, 0), 3.05, 40)).cut(bx(-178.2, -160, -6, 6, 0, 30))
    tab = rbx(-236, -184.02, -11, 11, 8, 11, 4).union(bx(-187, -184.02, -11, 11, 8, 26))
    return s, tab


def catch_spring():
    """Double torsion spring 1.2 mm, pushes the hook forward. Force to be set with samples."""
    return comp([cyl((CP[0], -5.5, CP[1]), (0, 1, 0), 4.6, 11).cut(cyl((CP[0], -7, CP[1]), (0, 1, 0), 3.4, 14)), cyl((CP[0], -13.5, CP[1]), (0, 1, 0), 2.95, 27)])


PAD_X = (163.0, -175.0)                 # the front pair ends behind the front lugs, so that the pod turns freely when its rear is lifted


def pads():
    return comp([bx(x - 16, x + 16, RAIL['y'] - 14, RAIL['y'] + 14, RAIL['h'], Z0) for x in PAD_X])


def rail_caps():
    e = RAIL['l'] / 2
    return comp([rbx(x, x + s * 3, Y0, Y1, 0, RAIL['h'], 3, 'X').union(rbx(x - s * 14, x, Y0 + 3.3, Y1 - 3.3, 3.3, RAIL['h'] - 3.3, 2, 'X')) for x, s in ((e, 1), (-e, -1))])


# ------------------------------------------------------------------ sling
def sling_length(spread=None):
    """Free way from the snap hook to the crossbar and round the bar, mm."""
    bar = foot_x(spread)[1]
    return math.hypot(-227.0 - bar - 25, 20.0 - 3.9), bar_profile().convex_hull.buffer(1.5).exterior.length


def sling(spread=None):
    """Webbing 25 mm with a snap hook in the lug and a loop round the rear crossbar. A slide buckle beside the bar takes up the slack for every distance of the bars, at most 20 mm stay."""
    bar = foot_x(spread)[1]
    h = bar_profile().convex_hull
    loop = poly_xz([(bar + u, v) for u, v in h.buffer(2.7).exterior.coords[:-1]], -62.5, -37.5).cut(poly_xz([(bar + u, v) for u, v in h.buffer(.3).exterior.coords[:-1]], -63, -37))
    a, b = (-227.0, 20.0), (bar + 25, 3.9)
    k = math.hypot(a[0] - b[0], a[1] - b[1])
    n = ((a[1] - b[1]) / k * 1.2, (b[0] - a[0]) / k * 1.2)
    web = poly_xz([(a[0] - n[0], a[1] - n[1]), (a[0] + n[0], a[1] + n[1]), (b[0] + n[0], b[1] + n[1]), (b[0] - n[0], b[1] - n[1])], -62.5, -37.5)
    hk = wp(cq.Solid.makeTorus(11, 3.5, cq.Vector(-204.3, -50, 26.1), cq.Vector(.27, 0, -.963))).union(rbx(-226.9, -214, -62.5, -37.5, 18.4, 25, 2, 'Z'))
    d = np.array((b[0] - a[0], b[1] - a[1])) / k
    c = np.array(a) + d * min(k - 16, 34)                # buckle
    u = d * 11
    m = np.array((-d[1], d[0])) * 3.2
    buckle = poly_xz([tuple(c - u - m), tuple(c + u - m), tuple(c + u + m), tuple(c - u + m)], -66, -34)
    return loop.union(web).union(buckle), hk


# ------------------------------------------------------------------ kit parts that do not stay on the car
def gauge():
    """RK1-224: setting gauge. It lies in both front hooks while the clamps are tightened: distance of the rails, both hooks at the same x. The rear tie does the same at the rear."""
    s = bx(150, 181, -95.6, 95.6, 13, 18)
    for sy in (1, -1):
        s = s.union(bx(180, 199.9, sy * 68.9, sy * 95.1, 13, 18))
    return s.edges('|Z and <X').fillet(6).cut(comp([cyl((165, y, 10), (0, 0, 1), 12, 12) for y in (40, 0, -40)]))


GRIP_Y = B + 1.0                        # inner face of the grip plate, with 1 mm rubber below it


def grip():
    """RK1-226: plate 5 mm on two screws M8 in a side wall, below the window and above the connector. Two horns with holes for the shackles of a hoist, 200 mm outside of the axis, so that the slings pass the dome."""
    pts = [(-125, 69), (-105, 69), (-105, 95.5), (72, 95.5), (78, 69), (125, 69), (125, 98), (78, 98), (78, 188), (54, 188), (54, 126), (-54, 126), (-54, 188), (-78, 188), (-78, 112), (-125, 102)]
    s = poly_xz(pts, GRIP_Y, GRIP_Y + 5).edges('|Y').fillet(4)
    c = [cyl((x, B - 1, z), (0, 1, 0), 4.5, 10) for x, z in LIFT_X] + [cyl((x, B - 1, 176), (0, 1, 0), 6.5, 10) for x in (66, -66)] + [cyl((x, B - 1, 111), (0, 1, 0), 3.3, 10) for x in (60, -60)]
    return s.cut(comp(c))


def grip_pad():
    return comp([bx(x - 9.5, x + 9.5, B + .01, GRIP_Y, 70, 89).cut(cyl((x, B - 1, z), (0, 1, 0), 4.5, 10)) for x, z in LIFT_X])


def grip_handle():
    """Bow handle, 120 mm between its screws, 40 mm free behind it."""
    y0, y1, r = GRIP_Y + 5, GRIP_Y + 5 + 46, 14.0
    path = cq.Workplane('XY', origin=(0, 0, 111)).moveTo(-60, y0).lineTo(-60, y1 - r).radiusArc((-60 + r, y1), r).lineTo(60 - r, y1).radiusArc((60, y1 - r), r).lineTo(60, y0)
    return cq.Workplane(cq.Plane(origin=(-60, y0, 111), normal=(0, 1, 0))).circle(6).sweep(path)


def rivet_nuts(sy=1):
    """M6 for the rear tie, M5 for the cable clamps."""
    s = [ring((x, Y0 - .01, z), (0, 1, 0), 4.45, 2.5, 14) for x, z in TIE_B] + [ring((x, Y1 + .01, CLAMP_Z[1]), (0, -1, 0), 3.45, 2.1, 11) for x in CLAMP_X]
    return comp(s)
