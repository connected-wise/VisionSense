#!/usr/bin/env python3
"""Slim two-piece enclosure for the Hosyond 2.4" ESP32-32E display
(Amazon B0D93LXTQB, 240x320 ILI9341, resistive touch, ESP32-WROOM-32E).

    pip install cadquery
    python3 enclosure.py            # writes STEP + STL next to this file

Parts
    tray  front shell: bezel + side walls. The board drops in face-down and
          rests on four corner blocks that double as screw bosses.
    lid   back plate with four standoff posts that clamp the PCB, an inner lip
          that plugs into the tray walls, and a tab that closes the USB notch.
    Four M3x12 countersunk screws go lid -> PCB mounting holes -> tray bosses.
    bracket  optional hollow 45 deg wedge on the front bezel border, screwed from
          inside through its foot ring (4 x M3x6 pan head). Its small tilted
          face holds six magnets for the camera housing, so the camera looks
          at the screen.

Coordinates (board frame, looking at the screen in landscape):
    X  0 .. PCB_L   left -> right   (ESP32 antenna at X=0, USB-C at X=PCB_L)
    Y  0 .. PCB_W   bottom -> top   (microSD/BAT/UART edge at Y=0)
    Z  0 = PCB front face, +Z toward the viewer, PCB back face at -PCB_T

Only PCB size and active area are published by the seller. Everything marked
(est.) was scaled off the product photos -- check with calipers before printing.
"""
from pathlib import Path

import cadquery as cq

# ----------------------------------------------------------------- board ---
PCB_L, PCB_W = 74.4, 42.9        # seller spec
PCB_T = 1.6                      # (est.) standard FR4
PCB_R = 4.0                      # (est.) board corner radius
HOLE_INSET = 4.0                 # (est.) hole centre from both board edges
                                 #        -> 66.4 x 34.9 mm pattern, dia ~3.2
AA_L, AA_W = 48.96, 36.72        # seller spec, active area
AA_CX, AA_CY = 35.0, PCB_W / 2   # (est.) active-area centre on the board
LCD_X0, LCD_LEN = 7.07, 60.26    # (est.) panel outline along X (full board width in Y)
LCD_H = 4.2                      # (est.) PCB front face -> top of touch glass, upper bound
BACK_H = 5.5                     # tallest back part + margin. First print (4.2) left the
                                 # lid ~1 mm proud on the speaker JST header, so +1.3.

USB_CY = 21.2                    # (est.) USB-C centre, Y
USB_CZ = -(PCB_T + 1.6)          # receptacle centreline sits 1.6 above the PCB back
TF_X = (29.0, 44.4)              # (est.) microSD socket span along the Y=0 edge
RESET_XY = (70.6, 33.3)          # (est.) tact switch centres
BOOT_XY = (70.6, 10.0)
JST_TOP = [(46.0, 53.8), (28.1, 38.6), (13.6, 24.0)]   # (est.) speaker, SPI, expand
JST_BOT = [(57.1, 65.4), (46.0, 56.4)]                 # (est.) battery, UART

# ------------------------------------------------------------- enclosure ---
WALL = 1.2                       # side walls (3 perimeters @ 0.4 nozzle)
CLR = 0.3                        # board-to-wall clearance
BEZEL_T = 1.0                    # front face thickness
LID_T = 1.2                      # back plate thickness
LCD_GAP = 0.2                    # air gap so the bezel never presses the touch film
WIN_MARGIN = 1.0                 # window opening = active area + this, per side
WIN_CHAMFER = 0.6
USB_W, USB_H = 9.4, 3.7          # receptacle shell 8.94 x 3.26 + ~0.2 clearance per side
USB_OVERHANG = 1.0               # (est.) receptacle mouth past the PCB edge
LIP_T, LIP_H, LIP_CLR = 1.0, 1.8, 0.1   # lid lip that plugs into the tray walls

# --------------------------------------------------------------- bracket ---
# Hollow wedge (hood) on the FRONT of the case: one face sits on the bezel
# border around the screen, the small tilted face holds magnets for the camera
# housing's flat face so the camera looks at the screen through the opening.
FRONT_MOUNT = True               # tray gets four M3 pilots in the bezel border for the bracket
FOOT_T = 2.0                     # bracket's inward foot flange on the bezel (the L)
FOOT_MARGIN = 0.5                # foot ring covers the whole bezel border up to this far from the window
FOOT_Y = (13.0, 30.2)            # front screw rows, in the gaps between the magnets
FOOT_X = (3.2, 71.2)             # front screw columns (antenna end, USB end)
FPC_CLEAR = 0.8                  # (est.) room left over the LCD flex on the USB end
WEDGE_DEG = 45.0                 # angle between camera face and display
WEDGE_MIN_H = 2.0                # height of the camera face's low edge above the bezel
WEDGE_THIN_AT = "bottom"         # long edge the camera face starts from: "bottom" (microSD
                                 # edge, Y=0) or "top" (speaker/SPI header edge)
WEDGE_WALL = 1.6                 # shell wall thickness
MAG_D = 9.525                    # 3/8 in disc magnets on the camera face
MAG_T = 1.6                      # magnet thickness, 1/16 in; recess is this + 0.1 deep
MAG_CLR = 0.15                   # diametral clearance on the recess (press/glue fit)
PAD_RIM = 1.0                    # wall around / between the magnet recesses
PAD_W = 38.7                     # camera face length along X: half the case length
PAD_L = 3 * (MAG_D + MAG_CLR) + 4 * PAD_RIM   # along the tilt: 33.0, half the full 45 deg face
NOTCH_W = 6.4                    # screwdriver wells through the sloping walls over the foot screws
WEDGE_FLANGE_T = MAG_T + 0.1 + 1.0   # camera-face flange: recess depth + 1 mm floor

TF_H = 2.6
PILOT_D = 2.5                    # M3 self-tapping into printed boss
SCREW_D = 3.4                    # M3 clearance through lid posts
CSK_D = 6.4                      # M3 countersunk head
POST_D = 6.0
PIN_D = 2.4                      # paper-clip holes over RESET / BOOT

# -------------------------------------------------------------- derived ----
Z_BEZEL_IN = LCD_H + LCD_GAP                 # inner face of the bezel
Z_FRONT = Z_BEZEL_IN + BEZEL_T               # outer front face
Z_LID_IN = -(PCB_T + BACK_H)                 # inner face of the lid / top of walls
Z_BACK = Z_LID_IN - LID_T                    # outer back face
X0, X1 = -(CLR + WALL), PCB_L + CLR + WALL
Y0, Y1 = -(CLR + WALL), PCB_W + CLR + WALL
R_IN = 3.0
R_OUT = R_IN + WALL
HOLES = [(x, y) for x in (HOLE_INSET, PCB_L - HOLE_INSET)
         for y in (HOLE_INSET, PCB_W - HOLE_INSET)]
OUTER = (X1 - X0, Y1 - Y0, Z_FRONT - Z_BACK)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def rbox(x0, x1, y0, y1, z0, z1, r):
    return box(x0, x1, y0, y1, z0, z1).edges("|Z").fillet(r)


def cyl(x, y, z0, z1, d):
    return cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(d / 2).extrude(z1 - z0)


def usb_cutter():
    """Port-sized notch in the tray end wall, open toward the lid so the board
    (receptacle overhanging the PCB edge) still drops straight in."""
    z_front = USB_CZ + USB_H / 2
    return box(PCB_L - 0.2, X1 + 1, USB_CY - USB_W / 2, USB_CY + USB_W / 2,
               Z_LID_IN - 3, z_front).edges("|X").fillet(1.0)


def csk(x, y, z_face, direction):
    """M3 countersink cutter starting at z_face, going along +/-Z."""
    depth = (CSK_D - SCREW_D) / 2
    c = cyl(x, y, min(z_face, z_face + direction * 0.2), max(z_face, z_face + direction * 0.2), CSK_D)
    cone = cq.Solid.makeCone(CSK_D / 2, SCREW_D / 2, depth,
                             cq.Vector(x, y, z_face + direction * 0.2), cq.Vector(0, 0, direction))
    return c.union(cq.Workplane(obj=cone))


def make_tray(all_ports=False):
    t = rbox(X0, X1, Y0, Y1, Z_LID_IN, Z_FRONT, R_OUT)
    t = t.faces(">Z").edges().chamfer(0.6)
    t = t.cut(rbox(-CLR, PCB_L + CLR, -CLR, PCB_W + CLR, Z_LID_IN - 1, Z_BEZEL_IN, R_IN))

    # screen window, chamfered on the outside for finger/stylus access
    wx0, wx1, wy0, wy1 = window_rect()
    t = t.cut(rbox(wx0, wx1, wy0, wy1, Z_BEZEL_IN - 1, Z_FRONT + 1, 1.0))
    t = t.edges(cq.selectors.BoxSelector((wx0 - .1, wy0 - .1, Z_FRONT - .01),
                                         (wx1 + .1, wy1 + .1, Z_FRONT + .01))).chamfer(WIN_CHAMFER)

    # corner blocks: PCB seat (Z=0) + screw bosses, kept clear of the LCD ends
    lcd_clear = 0.5
    seat_y = HOLE_INSET + 3.0
    for xa, xb in ((-CLR, LCD_X0 - lcd_clear), (LCD_X0 + LCD_LEN + lcd_clear, PCB_L + CLR)):
        for ya, yb in ((-CLR, seat_y), (PCB_W - seat_y, PCB_W + CLR)):
            t = t.union(box(xa, xb, ya, yb, 0, Z_BEZEL_IN))
    for x, y in HOLES:
        t = t.cut(cyl(x, y, -0.01, Z_FRONT - 0.6, PILOT_D))
    if FRONT_MOUNT:   # extra blocks + blind pilots, screwed from the front through the bracket feet
        xa, xb = LCD_X0 + LCD_LEN + lcd_clear, PCB_L + CLR
        for ya, yb in ((seat_y, FOOT_Y[0] + 2.5), (FOOT_Y[1] - 2.5, PCB_W - seat_y)):
            t = t.union(box(-CLR, LCD_X0 - lcd_clear, ya, yb, 0, Z_BEZEL_IN))
            t = t.union(box(xa, xb, ya, yb, FPC_CLEAR, Z_BEZEL_IN))
        for y in FOOT_Y:
            t = t.cut(cyl(FOOT_X[0], y, 0.8, Z_FRONT + 1, PILOT_D))
            t = t.cut(cyl(FOOT_X[1], y, FPC_CLEAR + 0.6, Z_FRONT + 1, PILOT_D))

    # USB-C: notch open toward the lid
    t = t.cut(usb_cutter())
    # microSD: slot in the bottom long wall, just above the PCB back face
    t = t.cut(box(TF_X[0], TF_X[1], Y0 - 1, 1.0, -PCB_T - TF_H, -PCB_T + 0.3))

    if all_ports:   # optional notches for the JST 1.25 side-entry headers
        m = 0.5
        for xa, xb in JST_TOP:
            t = t.cut(box(xa - m, xb + m, PCB_W - 1, Y1 + 1, Z_LID_IN - 1, -PCB_T + 0.2))
        for xa, xb in JST_BOT:
            t = t.cut(box(xa - m, xb + m, Y0 - 1, 1.0, Z_LID_IN - 1, -PCB_T + 0.2))
    return t


def make_lid():
    l = rbox(X0, X1, Y0, Y1, Z_BACK, Z_LID_IN, R_OUT)
    l = l.faces("<Z").edges().chamfer(0.5)

    # inner lip: plugs into the tray walls so the lid locates and closes tight
    a, b = CLR - LIP_CLR, CLR - LIP_CLR - LIP_T
    zl = Z_LID_IN + LIP_H
    lip = rbox(-a, PCB_L + a, -a, PCB_W + a, Z_LID_IN, zl, R_IN - LIP_CLR).cut(
        rbox(-b, PCB_L + b, -b, PCB_W + b, Z_LID_IN - 1, zl + 1, R_IN - LIP_CLR - LIP_T))
    m = 0.8                                           # gaps over the edge headers
    for xa, xb in JST_TOP:
        lip = lip.cut(box(xa - m, xb + m, PCB_W - 3, Y1, Z_LID_IN - 1, zl + 1))
    for xa, xb in JST_BOT:
        lip = lip.cut(box(xa - m, xb + m, Y0, 3, Z_LID_IN - 1, zl + 1))
    l = l.union(lip)

    # tab that closes the tray's USB notch behind the receptacle
    g = 0.15
    l = l.union(box(PCB_L + CLR + 0.05, X1, USB_CY - USB_W / 2 + g, USB_CY + USB_W / 2 - g,
                    Z_LID_IN, USB_CZ - USB_H / 2))

    for x, y in HOLES:
        l = l.union(cyl(x, y, Z_LID_IN, -PCB_T, POST_D))
    for x, y in HOLES:
        l = l.cut(cyl(x, y, Z_BACK - 1, 1, SCREW_D))
        l = l.cut(csk(x, y, Z_BACK, +1))
    for x, y in (RESET_XY, BOOT_XY):
        l = l.cut(cyl(x, y, Z_BACK - 1, Z_LID_IN + 1, PIN_D))
    return l


def window_rect():
    return (AA_CX - AA_L / 2 - WIN_MARGIN, AA_CX + AA_L / 2 + WIN_MARGIN,
            AA_CY - AA_W / 2 - WIN_MARGIN, AA_CY + AA_W / 2 + WIN_MARGIN)


def _hull_planes(pts, tol=1e-6):
    """Facet planes (unit normal n, offset d, inside = n.p <= d) of the convex hull of pts."""
    import itertools
    planes = []
    for a, b, c in itertools.combinations(pts, 3):
        n = (b - a).cross(c - a)
        if n.Length < tol:
            continue
        n = n.normalized()
        side = [n.dot(p - a) for p in pts]
        if max(side) > tol and min(side) < -tol:
            continue
        if max(side) > tol:
            n = n * -1
        d = n.dot(a)
        if not any((n - m).Length < 1e-4 and abs(d - e) < 1e-4 for m, e in planes):
            planes.append((n, d))
    return planes


def _clip(body, n, d):
    """Keep the part of body with n.p <= d."""
    x = cq.Vector(1, 0, 0) if abs(n.x) < 0.9 else cq.Vector(0, 1, 0)
    k = cq.Workplane(cq.Plane(origin=n * d, xDir=x - n * x.dot(n), normal=n)).rect(600, 600).extrude(300)
    return body.cut(k)


def _pad_frame():
    """Camera face frame for the "bottom" build: origin at the middle of its low
    edge, v up the slope, n the outward normal."""
    import math
    c, s = math.cos(math.radians(WEDGE_DEG)), math.sin(math.radians(WEDGE_DEG))
    o = cq.Vector((X0 + X1) / 2, Y0, Z_FRONT + WEDGE_MIN_H)
    return o, cq.Vector(1, 0, 0), cq.Vector(0, c, s), cq.Vector(0, -s, c)


def make_bracket():
    """Thin-walled hollow pyramid-like wedge on the front bezel. Its foot ring is
    screwed down from inside (4 x M3x6 pan head) into pilots in the bezel border;
    the small 45 deg camera face holds six 3/8 in magnets in blind recesses."""
    z0 = Z_FRONT
    o, u, v, n = _pad_frame()
    V = cq.Vector
    base = [V(x, y, z0) for x in (X0, X1) for y in (Y0, Y1)]
    pad = [o + u * a + v * b for a in (-PAD_W / 2, PAD_W / 2) for b in (0, PAD_L)]
    planes = _hull_planes(base + pad)
    top = max(p.z for p in pad) + 1

    def hull(inset, r):
        h = rbox(X0 + inset, X1 - inset, Y0 + inset, Y1 - inset, z0 - 2, top + 2, r)
        for m, d in planes:
            if (m - n).Length < 1e-4 or m.z < -0.999:          # camera face / base
                h = _clip(h, m, d + (1 if inset else 0))
            else:                                               # side walls
                h = _clip(h, m, d - inset)
        return h

    solid = hull(0, R_OUT)
    w = WEDGE_WALL
    b = solid.cut(hull(w, R_OUT - w))

    def on_pad(a0, a1, b0, b1, c0, c1):                          # box in pad coordinates
        return cq.Workplane(cq.Plane(origin=o + u * a0 + v * b0 + n * c0, xDir=u, normal=n)) \
            .rect(a1 - a0, b1 - b0, centered=False).extrude(c1 - c0)

    pd = MAG_D + MAG_CLR
    col = PAD_W / 2 - PAD_RIM - pd / 2                           # magnet column offset from centre
    flange = solid.intersect(on_pad(-300, 300, -300, 300, -WEDGE_FLANGE_T, 1))
    b = b.union(flange)
    # lens opening and blind recesses, cut last so the shell cannot refill them
    b = b.cut(on_pad(-(col - pd / 2 - PAD_RIM), col - pd / 2 - PAD_RIM, 3.0, PAD_L - 2.0, -50, 5)
              .edges("|(0,%f,%f)" % (n.y, n.z)).fillet(1.5))
    for a in (-col, col):
        for i in range(3):
            c = o + u * a + v * (PAD_RIM + pd / 2 + i * (pd + PAD_RIM)) - n * (MAG_T + 0.1)
            b = b.cut(cq.Workplane(cq.Plane(origin=c, xDir=u, normal=n)).circle(pd / 2).extrude(5))
    if WEDGE_THIN_AT != "bottom":
        b = b.mirror("XZ", basePointVector=(0, (Y0 + Y1) / 2, 0))

    wx0, wx1, wy0, wy1 = window_rect()
    m = FOOT_MARGIN
    foot = rbox(X0, X1, Y0, Y1, z0, z0 + FOOT_T, R_OUT).cut(
        rbox(wx0 - m, wx1 + m, wy0 - m, wy1 + m, z0 - 1, z0 + FOOT_T + 1, 1.5))
    b = b.union(foot)
    for x in FOOT_X:
        for y in FOOT_Y:
            b = b.cut(cyl(x, y, z0 - 1, z0 + FOOT_T + 1, SCREW_D))
            b = b.cut(cyl(x, y, z0 + FOOT_T, top + 5, NOTCH_W))   # head + screwdriver well
    return b


def bracket_print(b):
    """Camera face flat on the bed (recesses open downward, they bridge fine); the foot ring needs supports."""
    sign = 1 if WEDGE_THIN_AT == "bottom" else -1
    y_hinge = Y0 if sign == 1 else Y1
    zc = Z_FRONT + WEDGE_MIN_H
    b = b.rotate((0, y_hinge, zc), (1, y_hinge, zc), -sign * WEDGE_DEG).rotate((0, 0, 0), (1, 0, 0), 180)
    return b.translate((0, 0, -b.val().BoundingBox().zmin))


def make_board():
    """Keep-out model of the display module, used for the fit check/preview."""
    pcb = rbox(0, PCB_L, 0, PCB_W, -PCB_T, 0, PCB_R)
    for x, y in HOLES:
        pcb = pcb.cut(cyl(x, y, -PCB_T - 1, 1, 3.2))
    zb = -PCB_T
    parts = {
        "lcd": box(LCD_X0, LCD_X0 + LCD_LEN, 0.09, PCB_W - 0.09, 0, LCD_H),
        "esp32": box(0, 25.3, 12.0, 31.0, zb - 3.25, zb),
        "usb": box(66.4, PCB_L + USB_OVERHANG, USB_CY - 4.5, USB_CY + 4.5, zb - 3.26, zb).edges("|X").fillet(1.2),
        "tf": box(29.4, 44.15, 1.8, 15.8, zb - 1.9, zb),
        "reset": box(RESET_XY[0] - 2, RESET_XY[0] + 2, RESET_XY[1] - 1.7, RESET_XY[1] + 1.7, zb - 2.5, zb),
        "boot": box(BOOT_XY[0] - 2, BOOT_XY[0] + 2, BOOT_XY[1] - 1.7, BOOT_XY[1] + 1.7, zb - 2.5, zb),
    }
    for i, (xa, xb) in enumerate(JST_TOP):
        parts[f"jst_top{i}"] = box(xa, xb, 37.3, 42.4, zb - 3.7, zb)
    for i, (xa, xb) in enumerate(JST_BOT):
        parts[f"jst_bot{i}"] = box(xa, xb, 0.5, 6.3, zb - 3.7, zb)
    return pcb, parts


def check_fit(tray, lid):
    pcb, parts = make_board()
    bad = []
    for name, solid in [("pcb", pcb)] + list(parts.items()):
        for shell_name, shell in (("tray", tray), ("lid", lid)):
            v = shell.intersect(solid).val().Volume()
            if v > 1e-3:
                bad.append(f"{name} hits {shell_name}: {v:.2f} mm^3")
    v = tray.intersect(lid).val().Volume()
    if v > 1e-3:
        bad.append(f"lid hits tray: {v:.2f} mm^3")
    return bad


def main():
    out = Path(__file__).resolve().parent
    tray, tray_all, lid, bracket = make_tray(), make_tray(all_ports=True), make_lid(), make_bracket()
    problems = check_fit(tray, lid) + check_fit(tray_all, lid)
    if bracket.intersect(tray).val().Volume() > 1e-3:
        problems.append("bracket hits tray")
    print(f"outer size  {OUTER[0]:.1f} x {OUTER[1]:.1f} x {OUTER[2]:.1f} mm")
    print(f"window      {AA_L + 2 * WIN_MARGIN:.2f} x {AA_W + 2 * WIN_MARGIN:.2f} mm")
    print("fit check   " + ("OK" if not problems else "; ".join(problems)))

    # STEP in board coordinates; STL already flipped into print orientation
    printable = {
        "tray": tray.rotate((0, 0, 0), (1, 0, 0), 180).translate((0, 0, Z_FRONT)),
        "tray_all_ports": tray_all.rotate((0, 0, 0), (1, 0, 0), 180).translate((0, 0, Z_FRONT)),
        "lid": lid.translate((0, 0, -Z_BACK)),
        "bracket": bracket_print(bracket),
    }
    for name, part in {"tray": tray, "tray_all_ports": tray_all, "lid": lid, "bracket": bracket}.items():
        cq.exporters.export(part, str(out / f"{name}.step"))
        cq.exporters.export(printable[name], str(out / f"{name}.stl"), tolerance=0.02, angularTolerance=0.2)
    if problems:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
