"""Mounts of cameras and radars, fans in the bay, passages for cables."""
import body as Q
from hardware import CORE
from shape import *

# ------------------------------------------------------------------ cameras. Upright frame of a camera: x along the view, origin at the front of the lens
TILT = {q: P.SENS[q]['rpy'][1] for q in CAM}
BACK_OFF = 1.3                          # a camera moves back by this much before it comes up


def tilted(s, q):
    """From the frame of the camera itself (with its tilt) to the upright frame."""
    return s.rotate((0, 0, 0), (0, 1, 0), -TILT[q])


def to_kit(q, p, d):
    """Point and direction from the frame of a camera, with its tilt, to the kit frame."""
    R = P.rot(P.SENS[q]['rpy'])
    return tuple(R @ np.array(p, float) + np.array(P.SENS[q]['pos'], float)), tuple(R @ np.array(d, float))


def holder(q):
    """RK1-116 (4 degrees), 117 (0 degrees), 118 (12 degrees): foot on the ledge of the well, tray below the camera, frame against its front face. The tilt is milled into it.
    Its slot lies with the rear end against the pin of the ledge: push it forward, then tighten. To take it out, pull it back by 1.3 mm and lift.
    The camera comes in from behind. Two hard faces set it: the frame in front of the housing gives yaw and pitch, the tray below it gives roll. The spring RK1-148 presses it against both."""
    w = 12.7
    z = LEDGE - P.SENS[q]['pos'][2]
    tray = tilted(bx(-34, -13.2, -12.7, 12.7, -15.0, -12.5).union(bx(-14.0, -11.2, -12.7, 12.7, -15.0, 12.9).cut(cyl((-20, 0, 0), (1, 0, 0), 9.4, 20))), q)
    foot = bx(FOOT_X, WELL_X[1] - .3, -w, w, z, z + 3.0).edges('>X and |Z').fillet(6.6)
    web = bx(FOOT_X, -11.3, -w + .4, w - .4, z + 2, 3.0).cut(cyl((-20, 0, 0), (1, 0, 0), 9.6, 20))
    s = foot.union(web).union(tray)
    s = s.cut(tilted(bx(-40, -14.0, -12.75, 12.75, -12.5, 14), q))      # no side walls: the front face alone gives the direction
    s = s.cut(tilted(comp([cyl((-15, y, SPRING_Z), (1, 0, 0), CORE['M2'] / 2, 6) for y in SPRING_Y]), q))
    s = s.cut(comp([cyl((x, y, z - 1), (0, 0, 1), 1.4, 6) for x, y in Q.HOLD_X])).cut(cyl((-8.0, 0, z - 1), (0, 0, 1), 1.53, 6).union(cyl((-8.0 + BACK_OFF + .2, 0, z - 1), (0, 0, 1), 1.53, 6)).union(bx(-8.0, -8.0 + BACK_OFF + .2, -1.53, 1.53, z - 1, z + 5)))
    s = s.cut(fuse([cyl((x, y, z + 3.0), (0, 0, 1), 2.7, 20) for x, y in Q.HOLD_X]))
    return yaw(s, q)


SPRING_Y, SPRING_Z = (10.3, -10.3), 10.4         # screws M2 of the spring in the frame of the holder, frame of the camera


def spring(q):
    """RK1-148: leaf spring over the camera, stainless 0.4 mm, screwed to the front of the holder. Two fingers press the camera down, two press it forward, about 15 N each way. Drawn in the pressed state."""
    s = bx(-11.2, -10.8, -12.3, 12.3, 7.4, 13.3).cut(cyl((-20, 0, 0), (1, 0, 0), 9.9, 20)).cut(comp([cyl((-12, y, SPRING_Z), (1, 0, 0), 1.1, 3) for y in SPRING_Y]))
    s = s.union(bx(-33.4, -10.8, -9.5, 9.5, 12.92, 13.3).cut(bx(-29, -16, -4, 4, 12, 14)))
    s = s.union(fuse([bx(-29.5, -26.5, y - 2, y + 2, 12.51, 13.0) for y in (6.5, -6.5)]))
    s = s.union(fuse([bx(-33.4, -33.0, y - 2, y + 2, -2.0, 13.0).union(bx(-33.2, -32.61, y - 2, y + 2, -2.0, 1.5)) for y in (7.5, -7.5)]))
    return yaw(tilted(s, q), q)


def baffle(q):
    """Black foam ring on the barrel of the lens. It keeps light from inside off the window and comes out with the camera."""
    return yaw(tilted(ring((-1.6, 0, 0), (1, 0, 0), 10.6, 7.62, 1.1), q), q)


def _pane(q, x0, x1, h, r, which):
    """Square plate in front of the lens, half width h. which 0: round the clear field, 1: round the glass."""
    y, z = WIN_AT[q][which]
    return bx(x0, x1, y - h, y + h, z - h, z + h).edges('|X').fillet(r)


def window(q):
    """RK1-119: hardened glass 33.8 x 33.8 x 2 mm, glued into the recess with a gap of 0.3 mm. A black print on its inner face hides the glue, keeps ultraviolet light off it and limits the clear field."""
    k = WIN
    x = k['seat'] + k['glue']
    return yaw(_pane(q, x, x + k['t'], k['half'] - .3, k['r'] - .3, 1), q)


def window_print(q):
    k = WIN
    x = k['seat'] + k['glue']
    return yaw(_pane(q, x - .05, x - .002, k['half'] - .5, k['r'] - .5, 1).cut(_pane(q, x - 1, x + 1, k['clear'], 3.0, 0)), q)


def glue(q):
    k = WIN
    x = k['seat'] + k['glue']
    return yaw(_pane(q, k['seat'], x - .052, k['half'] - .5, k['r'] - .5, 1).cut(_pane(q, 0, 9, k['land'] + (-.4 if q in ('C4', 'C5') else .2), 3.0, 0)), q)


CAP_X1 = .7                             # front end of a cap, inside the outer wall


def cap(q):
    """RK1-121 to 123: cover of a camera well with a radial cord seal. The front and rear ones carry a dome post."""
    from top import dome_seats
    w = WELL_W[q]
    s = prism(rnd(frame(q, WELL_X[0] - WELL_T, CAP_X1, -w - WELL_T, w + WELL_T), convex=2.0), WELL_TOP, WELL_TOP + CAP_T)
    s = s.union(prism(mouth_plan(q, -.15).difference(mouth_plan(q, -3.0)), WELL_TOP - 3.5, WELL_TOP + .5))
    s = s.cut(prism(mouth_plan(q, 1.0).difference(mouth_plan(q, -1.3)), WELL_TOP - 2.7, WELL_TOP - .7))
    if q in ('C2', 'C3'):
        s = s.cut(prism(rnd(frame(q, -42, -12, -13.5, 13.5), convex=3.0), WELL_TOP - 4, WELL_TOP + 2.0))
    i = dict(C0=4, C1=5, C4=6, C5=7).get(q)
    z1 = WELL_TOP + CAP_T
    if i is not None:
        x, y, z = dome_seats()[i]
        z -= DOME['wall']
        s = s.union(cyl((x, y, z1 - .5), (0, 0, 1), 5, z - z1 + .5)).cut(cyl((x, y, z + 1), (0, 0, -1), CORE['M4'] / 2, 11))
    return s.cut(comp([cyl((*p, WELL_TOP - 5), (0, 0, 1), 1.7, 12) for p in Q.cap_screws(q)]))


def cap_seal(q):
    return prism(mouth_plan(q, -.02).difference(mouth_plan(q, -1.3)), WELL_TOP - 2.6, WELL_TOP - .8)


def camera_plug(q):
    """Angled coax jack, size estimated: 13 mm behind the seat of the plug, 14 mm wide, cable goes down."""
    s = tilted(cyl((-46.8, 0, 0), (1, 0, 0), 5.6, 5.2).cut(cyl((-47.5, 0, 0), (1, 0, 0), 4.7, 8)).union(bx(-58.5, -47.05, -6.0, 6.0, -11, 6.0).edges('|Y').fillet(1.5)), q)
    return yaw(s, q)


# ------------------------------------------------------------------ radars. Frame of a radar: x along the view, origin on its front face
def radar_carrier(q):
    """RK1-126, 127: sheet behind the radar. Its flange hangs on two M4 screws through the roof of the pocket, a rubber pad below the radar takes the vibration.
    After the two screws the radar comes straight out to the front.
    The holes for the radar follow its drawing, which is not at hand."""
    d, w, h = P.SENS[q]['size'][2], max(P.SENS[q]['size'][:2]) / 2, min(P.SENS[q]['size'][:2]) / 2
    b, f = (33.4, 28.7) if q != 'R0' else (65.0, 64.0)
    s = bx(-d - 2, -d, -b, b, -h + 2.2, h + PAD).edges('|X').fillet(4.5).cut(rbx(-d - 5, -d + 5, -b + 12, b - 12, -h + 14, h - 14, 6, 'X'))
    s = s.union(bx(-d - 12, -d, -f, f, h + PAD - 2, h + PAD))
    for y in Q.RAD_X[q]:                                 # press nuts
        s = s.union(cyl((-d - 7, y, h + PAD - 5.0), (0, 0, 1), 3.9, 4.0)).cut(cyl((-d - 7, y, h + PAD - 9), (0, 0, 1), CORE['M4'] / 2, 12))
    return wp(at(s, q))


def radar_pad(q):
    """RK1-145: sponge rubber on the floor of the pocket, 4 mm pressed to 3 mm. Water passes on both sides of it."""
    d, h = P.SENS[q]['size'][2], min(P.SENS[q]['size'][:2]) / 2
    return wp(at(bx(-d + 1, -9, -13, 13, -h - PAD + .01, -h + 1.99), q))


def gland(p, d, m, af, head):
    """Cable gland on the dry side of a wall: thread, hexagon, dome nut."""
    e = move(p, d, 8.5)
    return cyl(move(p, d, 1.0), d, m / 2 - .8, 7.6).union(hexa(e, d, af, 5)).union(cyl(move(e, d, 5), d, af / 2 - .3, head)).cut(cyl(move(p, d, -2), d, 3.2 if m < 14 else 4.2, head + 20))


def vent(p, d):
    """Pressure equalising membrane, M12 x 1.5, head in the shelter behind the radar."""
    n = tuple(-v for v in d)
    return cyl(move(p, d, .5), d, 5.2, 7.5).union(cyl(p, n, 9.0, 1.6)).union(cyl(move(p, n, 1.5), n, 8.0, 5.0))


# ------------------------------------------------------------------ fan bay
def fan(y):
    xa, xb = FAN_X
    fr = rbx(xa, xb, y - 40, y + 40, FAN_Z - 40, FAN_Z + 40, 4, 'X').cut(cyl((xa - 2, y, FAN_Z), (1, 0, 0), 38, 30))
    fr = fr.union(cyl((xa + 2, y, FAN_Z), (1, 0, 0), 15, 20))
    for k in range(4):
        fr = fr.union(bx(xb - 4, xb - 1, y - 1.5, y + 1.5, FAN_Z, FAN_Z + 39).rotate((0, y, FAN_Z), (1, y, FAN_Z), 45 + 90 * k))
    return fr.cut(comp([cyl((xa - 1, y + a, FAN_Z + b), (1, 0, 0), 2.2, 30) for a in FAN_H for b in FAN_H]))


FAN_H = (35.75, -35.75)                 # hole pitch 71.5 mm


def rotor(y):
    xm = sum(FAN_X) / 2
    return comp([wp(bx(xm - 6, xm + 6, -1, 1, 14, 36).val().rotate(cq.Vector(xm, 0, 25), cq.Vector(xm, 0, 26), 40)).rotate((0, 0, 0), (1, 0, 0), 360 / 7 * k).translate((0, y, FAN_Z)) for k in range(7)])


def fan_screws():
    """y, z and True for the four that also hold the grille."""
    return [(s * FAN_Y + a, FAN_Z + b, abs(s * FAN_Y + a) > 60) for s in (1, -1) for a in FAN_H for b in FAN_H]


def shroud():
    """RK1-128: seals the fan frames to the bay, with bosses for the fans. Foam closes the trough below it."""
    xb, x1 = Q.SHROUD
    s = bx(xb, x1, -BAY + .3, BAY - .3, FAN_Z - 41.8, COVER[0] - .1)
    for sy in (1, -1):
        s = s.cut(cyl((xb - 1, sy * FAN_Y, FAN_Z), (1, 0, 0), 38, 5))
    s = s.union(fuse([cyl((xb, y, z), (1, 0, 0), 4.5, 8.4) for y, z, _ in fan_screws()]).intersect(bx(-A, 0, -BAY + .3, BAY - .3, FAN_Z - 41.8, 200)))
    s = s.cut(comp([cyl((xb - 1, y, z), (1, 0, 0), 2.8, 12) for y, z, _ in fan_screws()]))
    return s.cut(comp([csink((xb, y, z), (1, 0, 0), 2.25, 6, 4.0) for y, z in Q.SHROUD_X]))


def fan_foam():
    """RK1-146: closes the two openings of the trough below the shroud, so that the fans do not draw their own air. The cables of the fans lie in a slit."""
    a = rbx(-180, -167, 41.2, 63.8, ZF + .01, FAN_Z - 42.01, 5).cut(rbx(-181, -166, 47, 53, ZF - 5, ZF + 6, 2.9, 'X'))
    return comp([a, rbx(-180, -167, -63.8, -24.2, ZF + .01, FAN_Z - 42.01, 5)])


def fan_inserts():
    """Threaded inserts M4 x 6, pressed in from the front, so that the screws pull them against the shroud."""
    return comp([ring((Q.SHROUD[0] + 2.0, y, z), (1, 0, 0), 2.79, CORE['M4'] / 2, 6.0) for y, z, _ in fan_screws()])


GRILLE_Y = BAY - .4


def rear_grille():
    """RK1-129. Four of the fan screws hold it. Slats fall to the outside, so rain runs off."""
    x0, x1 = -A + .6, -A + 4
    s = bx(x0, x1, -GRILLE_Y, GRILLE_Y, 58, 142.5).edges('|X').fillet(7)
    for i in range(12):
        z = 64 + i * 6.1
        for y0, y1 in ((-75, -2), (2, 75)):
            c = poly_xz([(x0 - 1, z), (x1 + 1, z), (x1 + 1, z + 4), (x0 - 1, z + 4)], y0, y1)
            s = s.cut(c)
    s = s.union(fuse([cyl((x0, y, z), (1, 0, 0), 4.6, x1 - x0 + 1.0) for y, z, g in fan_screws() if g]).intersect(bx(-A, 0, -GRILLE_Y, GRILLE_Y, 58, 142.5)))
    s = s.cut(comp([cyl((x0 + 2.0, y, z), (1, 0, 0), 4.4, 5) for y, z, g in fan_screws() if not g]))      # room for the heads of the inner screws
    return s.cut(comp([cbore((x0, y, z), (1, 0, 0), 2.2, 9, 3.7, 2.9) for y, z, g in fan_screws() if g]))


def fan_plugs():
    """Sealed inline plugs of the two fans in the trough, M8 class, size estimated."""
    out = []
    for y0, x in ((-10.0, -191.0), (-61.0, -198.0)):
        out.append(cyl((x, y0, ZF + 6.0), (0, 1, 0), 5.0, 50).edges('%CIRCLE').fillet(1.0))
    return out
