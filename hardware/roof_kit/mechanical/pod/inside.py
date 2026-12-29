"""Parts in the sealed space: camera shelves, gap pads, inside fan, gel."""
import body as Q
import top as W
from boards import cam_holes
from hardware import CORE
from params import rects
from shape import *


def cam_shelf(which):
    """RK1-131, 132: 2 mm shelf on bosses of the floor, 4 mm press-in spacers. Open below the solder pins of the camera jacks."""
    x0, x1, y0, y1 = rects()[f'RK-CAM4-{which}']
    top = Q.SHELF_Z
    s = rbx(x0, x1, y0, y1, top - SHELF_T, top, 2)
    if which == 'A':                                     # jacks at the front edge
        s = s.cut(rbx(x1 - 14, x1 + 5, 118.5, 169.5, 0, 200, 3))
    else:                                                # jacks at the right edge
        s = s.cut(rbx(62, 113, y0 - 5, y0 + 14, 0, 200, 3))
    s = s.union(fuse([cyl((x, y, top), (0, 0, 1), 2.8, STANDOFF) for x, y in cam_holes(which)]))
    return s.cut(comp([cyl((x, y, top - 5), (0, 0, 1), CORE['M3'] / 2, 12) for x, y in cam_holes(which)] + [cyl((*p, top - 5), (0, 0, 1), 1.7, 9) for p in Q.SHELF_X[which]]))


def pads():
    """Gap pads in their gaps. Order them 0.5 or 1 mm thicker, see README.md. (name, x0, x1, y0, y1, z0, z1)"""
    f, bot = ZF, P.CAR_BOT
    net, pwr, cam = Q.NET_Z, Q.PWR_Z, P.CAM_TOP - P.PCB_T
    r = Q.RAISED
    drive = bot - 1.5 - 3.2
    out = [('p1', 4, 31, -36, -10, f + 18.1, bot), ('p2', *r[8][:4], f + 16.6, bot), ('p3', *r[9][:4], f + 17.6, bot), ('p4', *W.LID_BOSS[0][:4], 77.3, ZS - 16.7), ('p5', *W.LID_BOSS[1][:4], 74.3, ZS - 19.7),
           ('p6', *r[3][:4], f + 5, net), ('p7', *r[4][:4], f + 5, net), ('p8', *r[5][:4], f + 6, net), ('p9a', -24.7, -6.7, 137, 163, Q.SHELF_Z, cam), ('p9b', 82, 108, -49, -31, Q.SHELF_Z, cam),
           ('p11', *r[1][:3], -73, f + 4, pwr), ('p12', *r[2][:4], f + 4, pwr), ('drive', *r[6][:4], f + 12.8, drive), ('drive_back', -18, 3, -38, 28, drive + 3.2, bot),
           ('p14', *W.LID_BOSS[3][:4], ZS - 27.6, ZS - 26.6)]
    s = {n: bx(a, b, c, d, z0, z1) for n, a, b, c, d, z0, z1 in out}
    a, b, c, d = r[0][:4]
    s['p10'] = bx(a, b, c, d, f + 4, pwr).cut(comp([cyl((*p, f), (0, 0, 1), 7, 12) for p in Q.PWR_X]))
    x0, y0 = P.nav2k(28, 45)
    x1, y1 = P.nav2k(11, 22)
    s['p13'] = bx(x0, x1, y0, y1, P.NAV_TOP + 2.4, P.NAV_TOP + 3.4).union(bx(x0, x1, y0, y1, W.NAV_LID, W.NAV_LID + 1))
    mx, my = P.c2k(*P.MODULE_C)
    s['gel_module'] = bx(mx - 49, mx + 49, my - 42, my + 42, P.TTP_Z, P.TTP_Z + GEL)
    return s


def inside_fan():
    """60 x 60 x 25 mm, blows up."""
    (cx, cy), (z0, z1), e, w = Q.IFAN['c'], Q.IFAN['z'], Q.IFAN['p'], Q.IFAN['s'] / 2
    s = rbx(cx - w, cx + w, cy - w, cy + w, z0, z1, 4).cut(cyl((cx, cy, z0 - 1), (0, 0, 1), 28.5, 40)).union(cyl((cx, cy, z0 + 1), (0, 0, 1), 15, z1 - z0 - 2))
    for k in range(3):
        s = s.union(bx(cx, cx + 29.5, cy - 1.5, cy + 1.5, z0, z0 + 3).rotate((cx, cy, 0), (cx, cy, 1), 60 + 120 * k))
    return s.cut(comp([cyl((cx + a, cy + b, z0 - 1), (0, 0, 1), 2.2, 40) for a in (e, -e) for b in (e, -e)]))


def net_spacer():
    """M2.5 spacer, 10 mm, between RK-NET and RK-CAR. Its stud goes through RK-NET into the floor boss."""
    p = Q.NET_MID
    h = P.CAR_BOT - P.NET_TOP
    return wp(hexa((*p, P.NET_TOP), (0, 0, 1), 4.5, h).val()).rotate((*p, 0), (*p, 1), 30).cut(cyl((*p, P.CAR_BOT + 1), (0, 0, -1), CORE['M2.5'] / 2, 7)).union(cyl((*p, P.NET_TOP - 7), (0, 0, 1), CORE['M2.5'] / 2 - .02, 7.5))


def car_spacers():
    """The 8 mm spacers that come with the carrier. The M2 screw passes through their M2.5 thread, to be checked on the part."""
    return comp([wp(hexa((*p, Q.CAR_Z), (0, 0, 1), 5, 8).val()).cut(cyl((*p, Q.CAR_Z - 1), (0, 0, 1), 1.05, 10)) for p in Q.CAR_X])


def tie_bases():
    return comp([rbx(x - 7, x + 7, y - 5, y + 5, ZF + 5, ZF + 10, 1.5).cut(bx(x - 8, x + 8, y - 2, y + 2, ZF + 7.5, ZF + 9)).cut(cyl((x, y, ZF), (0, 0, 1), 3.1, 20).intersect(bx(-A, A, -B, B, ZF + 6.5, 90))).cut(cyl((x, y, ZF), (0, 0, 1), 1.6, 20)) for x, y in Q.BASES])


def net_pin():
    """Stud M2.5 x 10 in the floor boss of RK-NET that lies below RK-CAR. It stands in the hole of the board, no screw is needed there."""
    return cyl((*Q.NET_PIN, Q.NET_Z - 7.8), (0, 0, 1), 1.02, 10)


def pwr_post():
    """Hexagon spacer M3 x 20 with stud in place of the screw of RK-PWR that lies below the land of the lid. A spanner turns it above the parts of the board."""
    p = Q.PWR_POST
    return wp(hexa((*p, P.PWR_TOP), (0, 0, 1), 5.5, 20).val()).cut(cyl((*p, P.PWR_TOP + 21), (0, 0, -1), CORE['M3'] / 2, 9)).union(cyl((*p, P.PWR_TOP - 6), (0, 0, 1), CORE['M3'] / 2 - .03, 6.5))


def ground_stud():
    """M5 stud with nuts, for the screens of the cables and the metal of the housing."""
    g = Q.GROUND
    return cyl((*g, ZF - 1), (0, 0, 1), CORE['M5'] / 2 - .03, 21).union(wp(hexa((*g, ZF + 6), (0, 0, 1), 8, 4).val())).union(wp(hexa((*g, ZF + 12), (0, 0, 1), 8, 4).val()))


def car_pin():
    """Stud M2.5 x 12 in the spacer below the SFP cage. It stands in a hole of its boss and holds the board sideways only."""
    return cyl((*Q.CAR_PIN, Q.CAR_Z - 6), (0, 0, 1), 1.02, 12)
