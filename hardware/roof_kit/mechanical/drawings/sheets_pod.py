"""Sheets of the whole pod: RK1-DR-01 general arrangement, RK1-DR-02 sections, RK1-DR-09 exploded view, RK1-DR-10 connector and cable."""
from shapely.geometry import Point
from shapely.ops import nearest_points, unary_union

from common import *
from paper import T_VIEW as V_
from shape import bx
from views import project_mesh

import body as Q
import hold as HO
import pod as POD
import top as W
from dims import A, B, CAM, CONN, COVER, FAN_Y, FAN_Z, LIDAR_Z, NECK_Z, POSTS, RAD, RAIL, WALL, Z0, ZD, ZF, ZL, ZR, ZS

INNER = r'rk_(car|net|pwr|cam4).*|jetson.*|pad_.*|gel_.*|ffc_.*|coax_.*|fan_inside.*|cam_shelf.*|tie_base.*|camera_c\d_(spring|baffle)|camera_pins|rk_net_pin|fan_inserts|fan_(left|right)_rotor|window_glue_.*|ground_stud|pod_lid_seal|.*_parts_.*'
SP = P.SPEC


def outer(d, no=''):
    return d.pick('.*', no=INNER + (f'|{no}' if no else ''))


def mass_of(d):
    ps = POD.pod_parts(list(d.parts.values()))
    m = sum(p.kg() for p in ps)
    c = [sum(p.kg() * p.shape.Center().toTuple()[i] for p in ps) / m for i in range(3)]
    r = sum(p.kg() for p in d.parts.values() if p.group == 'rails')
    return m, c, r


def cog(s, x, y, r=2.2):
    """Sign for the centre of mass."""
    n = 8
    for q, f in enumerate((BLACK, '#ffffff', BLACK, '#ffffff')):
        a = [(x, y)] + [(x + r * math.cos(math.pi / 2 * (q + i / n)), y + r * math.sin(math.pi / 2 * (q + i / n))) for i in range(n + 1)]
        s.line(a, .15, BLACK, None, True, f, top=True, tag='cog')


def smooth_bar(x):
    """Crossbar with a true ellipse instead of the many flats of the model, for clean views."""
    b = HO.BAR
    e = cq.Workplane('XZ', origin=(x, 635, -b['b'])).ellipse(b['a'], b['b']).extrude(1270)
    s = e.union(cq.Workplane().box(2 * b['half'], 1270, b['z']).translate((x, 0, -b['z'] / 2)))
    (w, t), (w1, t1) = b['slot'], b['room']
    s = s.cut(cq.Workplane().box(2 * w, 1300, t + 1).translate((x, 0, (1 - t) / 2))).cut(cq.Workplane().box(2 * w1, 1300, t1 - t).translate((x, 0, -(t + t1) / 2)))
    return shape_of(s)


def general(d):
    s = sheet(1, 'General arrangement', 1, 2, '1:5', 'RK1-000 pod with rails')
    k = 1 / 5
    dome = d['pod_dome']
    top_z = d['lidar_cap'].BoundingBox().zmax
    low = d['pod_body'].BoundingBox().zmin
    dome_z = bounds(dome).zmax
    m, c, mr = mass_of(d)
    allp = [p.shape for p in outer(d) if not p.name.startswith('crossbar')] + [smooth_bar(x * P.SPREAD / 2) for x in (1, -1)]
    x0, x1 = -RAIL['l'] / 2, RAIL['l'] / 2
    sp = P.SPREAD / 2
    # side
    v = View(s, 'right', k, (138, 200))
    v.solids(allp, w=.22, clip=box(27, 187, 268, 266), loft=dome, mesh=True)
    v.h((-A, 0, ZR), (A, 0, ZR), 6)
    v.h((-sp, 0, 0), (sp, 0, 0), -5.5, pre='crossbars ')
    v.h((x0, 0, 0), (x1, 0, 0), -12, pre='rail ')
    xr = v.p(x1, 0, 0)[0]
    for i, (z, a) in enumerate(((Z0, A), (ZR, A), (dome_z, 68), (LIDAR_Z, 45), (top_z, 43))):
        v.v((x1 if z == Z0 else a, 0, 0), (a, 0, z), 0, at=xr + 6 + 6.5 * i, d=1, text=None if z != LIDAR_Z else f'{num(LIDAR_Z)} optical centre')
    s.view_label(138, 280, 'Seen from the right side', 'Front of the car at right')
    x, y = v.p(c[0], 0, c[2])
    cog(s, x, y)
    s.leader((x - 1.4, y + 1.4), (x - 52, y + 30), 'centre of mass, pod', head=None, size=2.8)
    # front
    f = View(s, 'front', k, (344, 200))
    yb = 52
    f.solids(allp, w=.22, clip=box(344 - yb, 187, 344 + yb, 266), loft=dome, mesh=True)
    f.h((0, -B, ZR), (0, B, ZR), 6)
    f.h((0, -RAIL['y'], 0), (0, RAIL['y'], 0), -5)
    f.h((0, -RAIL['y'] + 20, 0), (0, RAIL['y'] - 20, 0), -11)
    s.view_label(344, 280, 'Seen from the front', 'Crossbars and cable cut short')
    f.axis((0, 0, -30), (0, 0, top_z))
    # top
    t = View(s, 'above', k, (138, 112))
    t.solids(allp, w=.22, clip=box(27, 66, 268, 159), loft=dome, mesh=True)
    t.v((A, -B, 0), (A, B, 0), 0, at=t.p(x1, 0, 0)[0] + 13, shift=12)
    t.v((x1, -RAIL['y'], 0), (x1, RAIL['y'], 0), 0, at=t.p(x1, 0, 0)[0] + 6, shift=12)
    b = bounds(d['cable_plug'])
    t.solids([p.shape for p in d.pick('cable_plug|connector.*')], w=.22, clip=box(27, 50, 268, 66)) if b.ymin / 5 + 112 < 66 else None
    t.v((b.xmax, b.ymin, 0), (x1, 0, 0), 0, at=t.p(x1, 0, 0)[0] + 20, suf=' with plug', d=1)
    s.view_label(138, 168, 'Seen from above', 'Front of the car at right. Crossbars and cable cut short')
    # rear
    r = View(s, 'rear', k, (344, 89))
    r.solids(allp, w=.22, clip=box(344 - yb, 76, 344 + yb, 155), loft=dome, mesh=True)
    r.h((0, B, ZR), (0, -B, ZR), 5)
    s.view_label(344, 168, 'Seen from the rear', 'Crossbars and cable cut short')
    # notes
    cb = SP['crossbars']
    s.notes(24, 56, 118, [
        f'Drawn for a crossbar spacing of {num(P.SPREAD)} mm. Specification: {cb["spread_min"]} to {cb["spread_max"]} mm. The clamps slide on the rail, no hole is drilled for the spacing.',
        'Origin of all positions: top of the crossbars, below the lidar axis, midway between the crossbars.',
        f'Lowest point of the pod off the rails: the lugs of the housing, z {num(low, 1)}. The height of 42 mm is its underside. Room below z = 0: the T-bolts reach {num(-d["t_bolt_0"].BoundingBox().zmin, 1)} mm into the slot of the bar.'], size=2.75)
    s.table(146, 55, [('Mass and size', 40), ('Value', 34)], [
        ('Pod', f'{m:.2f} kg, target {SP["mass"]["pod_limit_kg"]} kg'), ('Rails on the car', f'{mr:.2f} kg'), ('Centre of mass, pod', f'{num(c[0], 1)}, {num(c[1], 1)}, {num(c[2], 1)}'),
        ('Height, limit', f'{num(top_z, 1)}, {SP["envelope"]["limits"]["height_above_crossbar"]}'), ('Length x width, limit', f'{num(2 * A)} x {num(2 * B)}')], 2.7)
    return s


def sensors(d):
    s = sheet(1, 'Sensor positions', 2, 2, '1:3', 'RK1-000 pod with rails')
    k = 1 / 3
    m, c, mr = mass_of(d)
    ps = [p.shape for p in outer(d, 'cable.*|sling.*|crossbar.*') if p.group != 'rails']
    dome = d['pod_dome']
    t = View(s, 'above', k, (120, 194))
    t.solids(ps, w=.2, loft=dome, mesh=True)
    v = View(s, 'right', k, (303, 146))
    v.solids(ps, w=.2, loft=dome, mesh=True)
    S = P.SENS
    # plan: centres and view directions
    for q, u in S.items():
        x, y, z = u['pos']
        px, py = t.p(x, y, z)
        s.circle(px, py, .9, .25, RED, fill='#ffffff', tag='sens')
        if u['kind' if 'kind' in u else 'id'] in ('radar', 'camera'):
            a = math.radians(u['rpy'][2])
            ex, ey = px + math.cos(a) * 6.5, py + math.sin(a) * 6.5
            s.line([(px, py), (ex, ey)], .25, RED, tag='sens')
            s.arrow(ex, ey, math.cos(a), math.sin(a), RED)
            cs, sn = math.cos(a), math.sin(a)
            at = (ex + math.copysign(3.0, cs), ey + math.copysign(.6, sn) - .9) if abs(cs * sn) > .1 else (ex - cs - abs(sn) * 3.4, ey - sn + abs(cs) * 2.0 - .9)
            s.text(*at, q, 3.3, 'c', True, color=RED, mask=True)
        else:
            s.text(px + 2, py + 1.4, q, 3.3, 'l', True, color=RED, mask=True)
    ords = [S[q]['pos'] for q in ('C0', 'R1', 'C2', 'R3', 'C4', 'R0', 'A0', 'A1')]
    t.ordinate(ords, (0, 0, 0), 1, 13, 'x', start=6.5)
    t.ordinate([S[q]['pos'] for q in ('C2', 'C3', 'R1', 'R2', 'C0', 'C1', 'C4', 'C5')], (0, 0, 0), -1, 13, 'y', start=6.5)
    s.view_label(120, 113, 'Seen from above, front at right', '')
    s.text(120, 108.3, 'Red: middle of a radar face, front of a lens, axis of lidar and antennas. Arrows: view direction.', 2.7, 'c')
    # side
    b = v.box
    zs = [('R1', 'corner radars'), ('R0', 'front radar'), ('C0', 'cameras'), ('A0', 'antennas'), ('L0', 'lidar')]
    for q, u in S.items():
        if q in ('L0', 'R0', 'C0', 'C3', 'C5', 'R2', 'R4', 'A0', 'A1'):
            px, py = v.p(u['pos'])
            s.circle(px, py, .9, .25, RED, fill='#ffffff', tag='sens')
    v.v((A, 0, 0), S['R0']['pos'], 0, at=b[2] + 6)
    v.v((A, 0, 0), S['C1']['pos'], 0, at=b[2] + 12.5)
    v.v((A, 0, 0), S['A1']['pos'], 0, at=b[2] + 19)
    v.v((A, 0, 0), S['L0']['pos'], 0, at=b[2] + 25.5)
    v.v((-A, 0, 0), S['R4']['pos'], 0, at=b[0] - 13)
    v.v((-A, 0, 0), (-A, 0, Z0), 0, at=b[0] - 6)
    s.line([(b[0] - 15, v.p(0, 0, 0)[1]), (b[2] + 28, v.p(0, 0, 0)[1])], THIN, dash=V.CHAIN, tag='centre')
    s.text(b[0] - 12, v.p(0, 0, 0)[1] - 3.6, 'z = 0, top of the crossbars', 2.7)
    x, y = v.p(c[0], 0, c[2])
    cog(s, x, y)
    # lowest beam
    f = SP['sensors']['lidar']['units'][0]['fov_v'][0]
    e = math.tan(math.radians(f))
    for sg in (1, -1):
        s.line([v.p(sg * 43, 0, LIDAR_Z + 43 * e), v.p(sg * 226, 0, LIDAR_Z + 226 * e)], THIN, RED, (2, 1), tag='sens')
    s.leader(v.p(-150, 0, LIDAR_Z + 150 * e), (v.p(-150, 0, 0)[0] - 8, 250), f'lowest lidar beam {f}°', color=RED, head='dot', size=2.8)
    s.view_label(303, 278.5, 'Seen from the right side, front at right', '')
    # table
    rows = []
    for q, u in S.items():
        g = [x for k_ in ('lidar', 'radar', 'camera') for x in SP['sensors'][k_]['units'] if x['id'] == q]
        if g:
            g = g[0]
            rows.append((q, f'{g.get("model") or "camera"}, {g["role"]}', *(num(x, 1) for x in u['pos']), num(u['rpy'][1]), num(u['rpy'][2]), f'{g["fov_h"]} x {(g["fov_v"][1] - g["fov_v"][0]) if isinstance(g["fov_v"], list) else g["fov_v"]}'))
        else:
            rows.append((q, f'{u["model"]}, {u["role"]}', *(num(x, 2) for x in u['pos']), '', '', 'sky'))
    i = SP['sensors']['imu']
    rows.append((i['id'], f'{i["model"]}, inertial sensor on RK-NAV', *(num(x, 1) for x in i['pos']), '0', '0', ''))
    s.table(24, 105, [('Id', 9), ('Sensor', 78), ('x', 14, 'r'), ('y', 14, 'r'), ('z', 14, 'r'), ('Elevation (°)', 18, 'r'), ('Yaw (°)', 13, 'r'), ('View (°)', 20, 'c')], rows, 2.75, row_h=4.25)
    hd = S['A1']['pos'][0] - S['A0']['pos'][0]
    s.notes(222, 116, 185, [
        f'Frame: x forward, y left, z up. The positions in the table are the targets of the calibration, not tolerances of the parts. Distance of the antennas {num(hd)} mm, both on the middle line.',
        'Positive elevation looks up, positive yaw turns to the left.',
        f'Centre of mass of the pod: x {num(c[0], 1)}, y {num(c[1], 1)}, z {num(c[2], 1)} mm at {m:.2f} kg. Weights of boards, module, fans and cables are partly estimates.',
        'The hole patterns of lidar, radars and antennas are not known yet. The plates that carry them have no such holes in this revision.'], size=2.85)
    return s


# ---------------------------------------------------------------- RK1-DR-02
def style(d):
    """Fill and hatch of a part in a section."""
    def f(n):
        p = d.parts[n]
        if n == 'pod_body':
            return dict(angle=45, spacing=2.6)
        if n in ('pod_lid', 'pod_fins'):
            return dict(angle=-45, spacing=1.9)
        if p.mat in ('6061', '5052', 'steel', 'stainless'):
            return dict(angle=(45, -45, 30, -30)[sum(map(ord, n)) % 4], spacing=1.3)
        if '_parts_' in n:
            return dict(fill='#c9ced3', spacing=0, dark='#8b9197')
        if p.mat in ('silicone', 'epdm'):
            return dict(fill='#e3b98f', spacing=0, dark='#b5702c')
        return dict(fill='#eceff1', spacing=0)
    return f


def cut_list(d, axis, at, no='crossbar.*|cable|cable_plug|sling.*|cable_clamp.*'):
    """Parts that reach behind the plane, for View.section()."""
    k = 'xyz'[axis]
    out = []
    for p in d.pick('.*', no=no):
        b = p.shape.BoundingBox()
        lo, hi = getattr(b, k + 'min'), getattr(b, k + 'max')
        if (lo < at) if axis == 0 else (hi > at):      # the front view looks to the rear, the view from the right looks to the left
            out.append((p.name, p.shape))
    return out


def dry_space(s, v, d, origin, clip=None):
    """Fills the closed space inside housing and lid, and inside the cup of RK-NAV. Found from the solids: holes in the union of the cut parts."""
    out = []
    for names in (('pod_body', 'pod_lid', 'pod_fins', 'pod_lid_seal'), ('rk_nav_housing', 'lidar_plate')):
        f = [q for n in names for q in section_faces(d[n], origin, v.n, v.uv)]
        g = v.paper(unary_union([q.buffer(.12) for q in f]))
        for p in (g.geoms if hasattr(g, 'geoms') else [g]):
            for r in p.interiors:
                q = Polygon(r).buffer(.1)
                if q.area > 25:
                    out.append(q if clip is None else q.intersection(clip))
                    s.area(out[-1], DRY, tag='area')
    return out


def flow(s, v, pts, w=.75, head=3.6):
    """Smooth arrow for the way of the air through points of the model."""
    q = [v.p(p) for p in pts]
    for _ in range(3):
        q = [q[0]] + [(a[0] * (1 - t) + b[0] * t, a[1] * (1 - t) + b[1] * t) for a, b in zip(q, q[1:]) for t in (.25, .75)] + [q[-1]]
    dx, dy = q[-1][0] - q[-2][0], q[-1][1] - q[-2][1]
    n = math.hypot(dx, dy)
    e = (q[-1][0] - dx / n * head * .8, q[-1][1] - dy / n * head * .8)
    s.line([p for p in q if math.dist(p, q[-1]) > head * .8] + [e], w, AIR, top=True, tag='air')
    ux, uy, h = dx / n, dy / n, head * .3
    s.line([q[-1], (q[-1][0] - ux * head - uy * h, q[-1][1] - uy * head + ux * h), (q[-1][0] - ux * head + uy * h, q[-1][1] - uy * head - ux * h)], 0, AIR, None, True, AIR, top=True, tag='air')


def away(s, x, y, r=1.7):
    """Air that flows away from the viewer."""
    s.circle(x, y, r, .3, AIR, fill='#ffffff', top=True, tag='air')
    k = r * .7
    for a in (1, -1):
        s.line([(x - k, y - a * k), (x + k, y + a * k)], .3, AIR, top=True, tag='air')


def callouts(s, side, at, items, lo, hi, gap=8.0):
    """Row of item numbers beside a view. side: top or bottom (at is y) or left or right (at is x). items: (number, tip on paper). They stand in the order of their tips and move apart."""
    i = 0 if side in ('top', 'bottom') else 1
    items = sorted(items, key=lambda q: q[1][i])
    pos = [min(max(q[1][i], lo), hi) for q in items]
    for _ in range(4000):
        moved = False
        for j in range(len(pos) - 1):
            if pos[j + 1] - pos[j] < gap - 1e-4:
                m = (gap - pos[j + 1] + pos[j]) / 2
                pos[j], pos[j + 1], moved = pos[j] - m, pos[j + 1] + m, True
        if pos[0] < lo:
            pos[0], moved = lo, True
        if pos[-1] > hi:
            pos[-1], moved = hi, True
        if not moved:
            break
    for (n, tip), q in zip(items, pos):
        s.balloon(n, (q, at) if i == 0 else (at, q), tip)


def tip(poly, near=None):
    """Point inside a polygon for the end of a leader."""
    g = [p for p in (poly.geoms if hasattr(poly, 'geoms') else [poly]) if p.area > 0]
    if near is None:
        return max(g, key=lambda p: p.area).representative_point().coords[0]
    q = Point(near)
    p = min(g, key=lambda p: p.distance(q))
    c = p.buffer(-min(.4, .25 * p.area / p.length))
    return nearest_points(c if not c.is_empty else p, q)[0].coords[0]


def nearest(v, cut):
    """near(name, x, y, z): point inside the cut part closest to a point of the model, or that point for a part behind the cut."""
    return lambda n, *q: tip(cut[n], v.p(*q)) if n in cut else v.p(*q)


def items_table(s, d, x, y, w, nums, size=2.55):
    """Numbers of the callouts with name, quantity and material."""
    rows = []
    for n in nums:
        r = d.rows[n]
        rows.append((n, r[1], r[2], r[3] or ('circuit board' if n[0] == '4' else 'bought')))
    return s.table(x, y, [('RK1-', 11), ('Name', (w - 19) * .47), ('Qty', 8, 'c'), ('Material', (w - 19) * .53)], rows, size, row_h=size * 1.5, bold_first=True)


def legend(s, x, y):
    s.rect(x, y - .4, x + 7, y + 2.8, .2, DRY, tag='area')
    s.text(x + 9, y, 'dry space, closed', 2.85)
    s.line([(x + 46, y + 1.2), (x + 51, y + 1.2)], .75, AIR, tag='air')
    s.line([(x + 53.5, y + 1.2), (x + 50, y + 2.3), (x + 50, y + .1)], 0, AIR, None, True, AIR, tag='air')
    s.text(x + 56, y, 'way of the air. This space gets wet in rain', 2.85)


def middle(d):
    s = sheet(2, 'Section along the car', 1, 2, '1:2 and 1:1', 'RK1-000 pod with rails')
    v = View(s, 'right', .5, (150, 125), (0, 0, 0))
    o = (0, 0, 0)
    parts = cut_list(d, 1, 0)
    dry_space(s, v, d, o)
    c = v.section(parts, o, clip=box(26, 100, 272, 277), w=.4, w_behind=.16, style=style(d), loft=d['pod_dome'], mesh=True)
    air_in = lambda z: [(178, 0, 151.8), (156, 0, 151 - (136 - z) * .05), (138, 0, z + 9 - (136 - z) * .2), (112, 0, z), (30, 0, z)]
    for z in (113, 124.5, 136):                        # through the fins to the fans
        flow(s, v, [(236, 0, 128 + (z - 112) * .3), (222, 0, 143), (206, 0, 151.8)] + air_in(z))
        flow(s, v, [(10, 0, z), (-90, 0, z), (-150, 0, z), (-160, 0, z - .5), (-174, 0, z - (136 - z) * .6 - 5)])
    for z in (75, 98, 121):
        flow(s, v, [(-212, 0, z), (-240, 0, z)])
    near = nearest(v, c)
    callouts(s, 'top', 238, [('106', near('gnss_plate_a0', -150, 0, 156)), ('110', near('pod_dome', -110, 0, 188)), ('307', near('gnss_a0', -90, 0, 170)), ('324', near('lidar_cable', -60, 0, 205))], 34, 97, 9)
    callouts(s, 'top', 238, [('107', near('rk_nav_housing', 44, 0, 170)), ('108', near('rk_nav_cover', 29, 0, 204)), ('103', near('pod_lid_cover', 100, 0, 143)), ('102', near('pod_lid', 145, 0, 101)),
                              ('115', near('pod_seam', 206, 0, 145.4)), ('111', near('pod_seam_mesh', 203, 0, 150))], 184, 266, 9)
    s.balloon('301', (188, 262), near('lidar_window', 10, 0, 262))
    s.balloon('105', (178, 249), near('lidar_plate', 57, 0, 220))
    s.balloon('405', (109, 238), near('rk_nav', -20, 0, 197))
    callouts(s, 'bottom', 104, [('218', near('rear_catch_tab', -225, 0, 9.5)), ('129', near('rear_grille', -207, 0, 80)), ('146', near('fan_foam', -190, 0, 50)) if 'fan_foam' in c else ('308', v.p(-193, 0, 90)), ('217', near('rear_catch', -181, 0, 20)),
                                 ('128', near('fan_shroud', -178, 0, 82)), ('214', near('rear_tie', -160, 0, 14)), ('140', near('pod_lid_seal', -146, 0, 97)), ('403', near('rk_pwr', -110, 0, 53)), ('101', near('pod_body', -40, 0, 44)),
                                 ('143', near('pad_drive', -8, 0, 62)), ('401', near('jetson_module', 20, 0, 77)), ('331', near('gel_module', 38, 0, 87)), ('309', v.p(84, 0, 68)), ('126', near('radar_carrier_r0', 180, 0, 120)), ('145', near('radar_pad_r0', 190, 0, 47)),
                                 ('302', near('radar_r0_housing', 195, 0, 80)), ('201', v.p(228, 0, 12))], 34, 268, 8.4)
    if 'fan_foam' in c:
        s.balloon('308', (31, 150), v.p(-193, 0, 90))
    s.view_label(150, 281, 'Section along the middle, y = 0, 1:2')
    legend(s, 24, 90)
    items_table(s, d, 281, 283, 126, ['101', '102', '103', '105', '106', '107', '108', '110', '111', '115', '126', '128', '129', '140', '143', '145', '146', '201', '214', '217', '218', '301', '302', '307', '308', '309', '324', '331', '401', '403', '405'])
    # intake
    q = View(s, 'right', 1, (330, 98), (158, 0, 128))
    clip = box(280, 64, 390, 133)
    dry_space(s, q, d, o, clip)
    q.section(parts, o, clip=clip, w=.45, w_behind=.16, style=style(d), loft=d['pod_dome'], mesh=True)
    for z in (113, 124.5, 136):
        flow(s, q, [(217, 0, 141 + (z - 113) * .1), (206, 0, 151.8)] + air_in(z)[:4])
    q.v((A, 0, ZR + POD.SEAM), (A - 3, 0, ZD), 13, d=1, suf=' slot')
    q.v((POD.FINS['x1'], 0, ZL), (POD.FINS['x1'], 0, POD.FINS['z1']), -6, d=1, suf=' fins')
    s.view_label(335, 141, 'Way of the air at the front, y = 0, 1:1')
    n = sum(1 for h in holes(d['pod_body'], (0, 0, 1), 3.01) if abs(h['r'] - 3) < .01 and h['lo'] < Z0 + .1)
    s.notes(24, 86, 150, [
        'Item numbers are the part numbers without RK1-. Screws are on RK1-DR-09. The cut runs through the lidar axis and between the two fans. Thin lines lie behind it. Bought parts are drawn as full bodies.',
        'Dry space: housing, lid with cord seal, windows, glands and connector close it. A membrane (316) lets the pressure out. The cup of RK-NAV below the lidar plate is a second closed space.',
        f'Air: in through the slot of {num(ZD - ZR - POD.SEAM)} mm below the front edge of the dome, between the fins, out through the two fans and the grille. Radar pockets, fan bay, fins and the space below the dome get wet. {n} drains of 6 mm lead out through the floor.',
        f'The gap for the heat gel (331) is {num(POD.GEL)} mm in the model. It depends on floor boss, spacer, board, standoffs, module and pedestal. Measure it in every unit before the lid goes on for good.'], size=2.8)
    return s


def across(d):
    s = sheet(2, 'Section across the car', 2, 2, '1:2 and 1:1', 'RK1-000 pod with rails')
    v = View(s, 'front', .5, (143, 125), (0, 0, 0))
    o = (0, 0, 0)
    dry_space(s, v, d, o)
    c = v.section(cut_list(d, 0, 0), o, clip=box(26, 100, 262, 277), w=.4, w_behind=.16, style=style(d), loft=d['pod_dome'], mesh=True)
    for y in range(-80, 125, 20):
        away(s, *v.p(0, y + .5, 124))
    near = nearest(v, c)
    callouts(s, 'top', 232, [('102', near('pod_fins', 0, -87, 130)), ('104', v.p(-20, -45.3, 175)), ('110', near('pod_dome', 0, -120, 188)), ('107', near('rk_nav_housing', 0, -32, 172)), ('103', near('pod_lid_cover', 0, -70, 143.5))], 34, 100, 9)
    s.balloon('105', (193, 246), near('lidar_plate', 0, 58, 219))
    callouts(s, 'top', 232, [('108', near('rk_nav_cover', 0, 29, 204)), ('325', near('rk_nav_cable', 0, 75, 165)),
                              ('140', near('pod_lid_seal', 0, 182, 97)), ('404', near('rk_cam4_a', 0, 170, 66.5))], 184, 256, 9)
    s.balloon('301', (181, 262), near('lidar_window', 0, 10, 262))
    s.balloon('405', (105, 238), near('rk_nav', 0, -20, 197))
    callouts(s, 'bottom', 104, [('310', v.p(-80, -212, 70)), ('201', near('rail_1', 0, -134, 1.5)), ('219', near('pads_1', 0, -120, 41)), ('101', near('pod_body', 0, -60, 44)), ('401', near('jetson_module', 0, 20, 77)), ('331', near('gel_module', 0, 8, 87)),
                                 ('143', near('pad_drive', 0, 6, 62)), ('402', near('rk_net', 0, 90, 55)), ('131', near('cam_shelf_a', 0, 130, 61)), ('322', near('coax_c5', 0, -152, 76))], 34, 252, 9)
    s.view_label(143, 281, 'Section across at the lidar axis, x = 0, 1:2', 'Seen from the front')
    legend(s, 24, 90)
    away(s, 142, 91.2)
    s.text(146, 90, 'air flows away from the viewer', 2.85)
    # fan
    o2 = (0, FAN_Y, 0)
    q = View(s, 'right', 1, (338, 218), (-160, FAN_Y, 96))
    clip = box(280, 165, 396, 274)
    dry_space(s, q, d, o2, clip)
    e = q.section(cut_list(d, 1, FAN_Y), o2, clip=clip, w=.45, w_behind=.16, style=style(d), loft=d['pod_dome'], mesh=True)
    for z in (113, 124.5, 136):
        flow(s, q, [(-104, 0, z), (-150, 0, z), (-160, 0, z - .5), (-177, 0, z - (136 - z) * .6 - 5)])
    for z in (75, 98, 121):
        flow(s, q, [(-183, 0, z), (-216, 0, z)])
    near = nearest(q, e)
    callouts(s, 'bottom', 160, [('129', near('rear_grille', -207, FAN_Y, 66)), ('308', near('fan_left', -200, FAN_Y, 62)), ('128', near('fan_shroud', -176, FAN_Y, 60)),
                                 ('101', near('pod_body', -164, FAN_Y, 70))], 284, 394, 9)
    s.view_label(338, 281, f'Section through the left fan, y = {num(FAN_Y)}, 1:1')
    nums = ['101', '102', '103', '104', '105', '107', '108', '110', '128', '129', '131', '140', '143', '201', '219', '301', '308', '310', '322', '325', '331', '401', '402', '404', '405']
    items_table(s, d, 262, 154, 148, nums, 2.5)
    s.notes(24, 86, 185, [
        'Item numbers are the part numbers without RK1-. The cut runs through the lidar axis, the module and its pedestal. Thin lines lie behind it, the cable to the car is left out.',
        'The module presses on the pedestal of the lid through the gel, the drive on the floor through pads. RK-NET stands below RK-CAR, the camera boards stand on shelves at both sides.',
        f'The air passes {POD.NFIN - 1} channels between {POD.NFIN} fins of {num(POD.FINS["t"], 1)} mm, spacing {num(POD.FINS["p"])} mm, below the cover sheet. The housing leads it past the closed space.',
        'The rails stand on the crossbars at z = 0. The pod rests on the rubber pads (219).'], size=2.8)
    return s


# ---------------------------------------------------------------- RK1-DR-09
ISO = ((1, -1, .8), (1, 1, 0))


def moved(p, off):
    return p.shape.moved(cq.Location(cq.Vector(*off)))


def stack(s, d, x, top, layers, k, side, gap=4.0, lo=16.0):
    """Column of an exploded view. layers: from top to bottom, each ([(pattern, shift)], [(number, part, place, side)]).
    place: point of the box of the part, -1 to 1 along x, y, z. side: L or R. Each layer is drawn for itself below the one before, on the same axis."""
    y, col, x0, x1 = top, dict(L=[], R=[]), x, x
    for parts, items in layers:
        got = {p.name: moved(p, off) for rx, off in parts for p in d.pick(rx)}
        g = group(list(got.values()))
        v = View(s, ISO, k, (0, 0))
        lines = project_mesh(g, v.n, v.r, tol=.1)[0]
        v.at = (x, y - k * max(q[1] for l in lines for q in l))
        v.solids(g, w=.18, smooth=False, mesh=True, loft=got.get('pod_dome'))
        y = v.box[1] - gap
        x0, x1 = min(x0, v.box[0]), max(x1, v.box[2])
        for n, name, at, sd in items:
            c = got[name].BoundingBox()
            if len(at) == 4:
                col[sd].append((n, v.p(at[:3])))
                continue
            m, h = ((c.xmin + c.xmax) / 2, (c.ymin + c.ymax) / 2, (c.zmin + c.zmax) / 2), (c.xlen / 2, c.ylen / 2, c.zlen / 2)
            col[sd].append((n, v.p([a + b * q for a, b, q in zip(m, h, at)])))
    for sd, xx in (('L', x0 - side), ('R', x1 + side)):
        if col[sd]:
            callouts(s, 'left', xx, col[sd], lo, top - 2, 7.7)
    return y


def explode(d):
    s = sheet(9, 'Exploded view', 1, 3, '1:6', 'RK1-000 pod with rails')
    k = 1 / 6
    O = (0, 0, 0)
    lid = min((q[0] for q in next(h for h in POD.hardware.all_screws() if h.use == 'lid').at), key=lambda q: q[0] + q[1])
    c, sn = (0, 0, 0), screw_no(d)
    stack(s, d, 74, 275, [
        ([('pod_dome_cap_.*', (0, 0, 48)), ('pod_dome_screws', (0, 0, 22)), ('pod_dome', O)], [('114', 'pod_dome_cap_2', c, 'L'), (sn['pod_dome_screws'], 'pod_dome_screws', (-.95, .5, -.3), 'L'), ('110', 'pod_dome', (.25, -.75, .4), 'R')]),
        ([('lidar_(base|window|cap)', O)], [('301', 'lidar_window', (.3, -.3, 0), 'R')]),
        ([('lidar_plate_screws', (0, 0, 26)), ('lidar_plate', O)], [(sn['lidar_plate_screws'], 'lidar_plate_screws', (-1, -1, .5), 'L'), ('105', 'lidar_plate', (.6, -.6, 0), 'R')]),
        ([('rk_nav_cover', (0, 0, 28)), ('rk_nav|rk_nav_parts_.*|nav_sma_plugs', O), ('rk_nav_housing|rk_nav_gland_.*', (0, 0, -34))], [('108', 'rk_nav_cover', (.2, -.5, 1), 'R'), ('405', 'rk_nav', (.9, -.3, 1), 'R'), ('107', 'rk_nav_housing', (.6, -1, 0), 'R'), ('313', 'rk_nav_gland_0', c, 'L')]),
        ([('gnss_a[01]', (0, 0, 24)), ('gnss_plate_[a-z0-9]*|gnss_tape_.*', O), ('gnss_post_.*', (0, 0, -26)), ('pod_dome_post_.*', (0, 0, -26))], [('307', 'gnss_a0', (-.4, -.4, .9), 'L'), ('106', 'gnss_plate_a0', (-.3, -1, 0), 'L'), ('113', 'gnss_post_7', c, 'R'), ('109', 'pod_dome_post_3', c, 'R')]),
        ([('pod_seam', O), ('pod_seam_mesh.*', (0, 0, 14))], [('115', 'pod_seam', (0, -1, 0), 'L'), ('111', 'pod_seam_mesh', (1, -.3, .5), 'R')]),
    ], k, 8)
    stack(s, d, 180, 275, [
        ([('pod_lid_plugs', (0, 0, 24)), ('pod_lid_cover|pod_lid_side_.*', O)], [('134', 'pod_lid_plugs', (-1, -.4, 0), 'L'), ('103', 'pod_lid_cover', (.3, -.5, 1), 'R')]),
        ([('lidar_post_.*', (0, 0, 30)), ('pod_lid_spacer_.*', (0, 0, 18)), ('pod_lid_screws', (0, 0, 30)), ('pod_lid|pod_fins|pod_lid_gland_.*', O), ('pod_lid_seal', (0, 0, -60))],
         [('104', 'lidar_post_1', (0, 0, .5), 'R'), ('112', 'pod_lid_spacer_7', (0, 0, .3), 'R'), (sn['pod_lid_screws'], 'pod_lid_screws', (*lid[:2], lid[2] + 38, 0), 'L'), ('102', 'pod_lid', (.94, -.3, 1), 'R'), ('314', 'pod_lid_gland_0', c, 'L'), ('140', 'pod_lid_seal', (.95, -.2, 0), 'R')]),
        ([('rk_cam4_.*', (0, 0, 22)), ('cam_shelf_[ab]', O)], [('404', 'rk_cam4_b', (.6, -.8, 1), 'R'), ('132', 'cam_shelf_b', (.9, -.5, 0), 'R'), ('131', 'cam_shelf_a', (-1, 0, 0), 'L')]),
        ([('rk_car|rk_car_parts_.*|jetson.*', O), ('rk_car_spacers', (0, 0, -16)), ('fan_inside', (30, -30, -16))], [('401', 'jetson_module', (0, -.5, 1), 'R'), ('309', 'fan_inside', (.6, -.9, 0), 'R'), ('330', 'rk_car_spacers', (-1, -1, -.5), 'L')]),
        ([('rk_net|rk_net_parts_.*', (0, 20, 14)), ('rk_pwr|rk_pwr_parts_.*', (0, -20, 0))], [('402', 'rk_net', (.8, -.4, 1), 'R'), ('403', 'rk_pwr', (.3, -1, 0), 'L')]),
    ], k, 8)
    out = lambda q, r: (r * math.cos(math.radians(P.SENS[q]['rpy'][2])), r * math.sin(math.radians(P.SENS[q]['rpy'][2])), 0)
    cam = lambda q: (0, 0, 140)
    parts = [(f'pod_lid_cap(_seal)?_{q.lower()}', (0, 0, 230)) for q in CAM] + [(f'camera_{q.lower()}(_lens|_holder|_plug|_spring|_baffle)?', cam(q)) for q in CAM] + [(f'window(_print)?_{q.lower()}', out(q, 45)) for q in CAM]
    parts += [(f'radar_(carrier_|pad_)?{q.lower()}(_housing|_plug)?', out(q, 85)) for q in RAD]
    parts += [('pod_body|pod_shoe.*', O), ('fan_shroud', (-45, 0, 0)), ('fan_(left|right)(_rotor)?', (-90, 0, 0)), ('rear_grille', (-130, 0, 0)), ('connector_gasket', (0, -22, 0)), ('connector', (0, -45, 0)), ('cable_plug', (0, -95, 0))]
    stack(s, d, 316, 275, [
        (parts, [('121', 'pod_lid_cap_c0', (0, 0, 1), 'R'), ('117', 'camera_c1_holder', (1, 0, -.5), 'R'), ('305', 'camera_c1', (0, -1, 0), 'R'), ('116', 'camera_c0_holder', (1, 0, -.5), 'R'), ('119', 'window_c1', (1, 0, 0), 'R'), ('302', 'radar_r0_housing', (1, .4, 0), 'R'), ('303', 'radar_r2_housing', (.3, -.3, -.3), 'R'),
                 ('101', 'pod_body', (.2, -1, .1), 'L'), ('310', 'connector', (0, -1, 0), 'L'), ('144', 'connector_gasket', (-1, 0, 0), 'L'), ('311', 'cable_plug', (0, -.6, 0), 'L'), ('128', 'fan_shroud', (0, .8, 1), 'L'), ('308', 'fan_right', (-.9, -.2, 1), 'L'), ('129', 'rear_grille', (-1, -.7, .3), 'L'),
                 ('122', 'pod_lid_cap_c5', (0, 0, 1), 'L'), ('123', 'pod_lid_cap_c3', (0, 0, 1), 'L'), ('118', 'camera_c3_holder', (0, -1, 0), 'L'), ('126', 'radar_carrier_r0', (0, 1, .9), 'R')]),
        ([(re.escape(p.name), O) for p in d.parts.values() if p.group == 'rails' and not p.name.startswith('sling')] + [('sling.*', O)],
         [('201', 'rail_0', (.8, 0, 1), 'R'), ('202', 'foot_1', (-.7, 0, -.9), 'R'), ('319', 't_bolt_1', (0, 0, .9), 'R'), ('203', 'hook_0', (0, 0, 1), 'R'), ('220', 'rail_caps_1', (1, -1, 0), 'R'), ('205', 'rear_stop_1', (0, 1, 1), 'L'), ('210', 'lever_1', (-.8, -.5, 0), 'L'), ('214', 'rear_tie', (0, .4, 1), 'L'),
          ('217', 'rear_catch', (0, 0, 1), 'L'), ('222', 'cable_clamps', (-.9, -.5, 0), 'L'), ('321', 'sling', (0, 0, 1), 'L'), ('219', 'pads_1', (1, 0, 1), 'R')]),
    ], k, 7, lo=60)
    s.text(74, 280, 'Dome, lidar, antennas', V_, 'c', True)
    s.text(180, 280, 'Lid and boards', V_, 'c', True)
    s.text(316, 280, 'Housing with sensors, rails', V_, 'c', True)
    s.notes(24, 52, 180, [
        'The right group stands at the bottom, the middle group goes on it, the left group goes on top. In each group the parts stand above the ones they go on.',
        'Item numbers are the part numbers without RK1-. The full list is on sheet 2, the order of the assembly with the screws on sheet 3.',
        'Left and right parts of one kind carry one number here: 203, 205, 210. The cables are left out.'], size=2.8)
    return s


def drawn_on():
    """Part number -> drawing with its dimensions, or in brackets the drawing that only shows it with its item number."""
    t = {}
    for dr, ns in (('(09)', '116 117 118 119 121 122 123 134 303 305 313 314 330 319 321'), ('(02)', '111 115 128 129 140 143 145 201 301 302 307 308 309 322 324 325 331 401 402 403 404 405'), ('03', '101'), ('04', '102'), ('05', '110 114'),
                   ('06', '104 105 107 109 112 113 133'), ('07', '224 225 226 228 201 202 203L 203R 204 205L 205R 206 207L 207R 208 209 210L 210R 211L 211R 212 214 215 216 217 218 219 221 138 139'), ('(07)', '220 222 223 227 338'),
                   ('08', '103 106 108 126 127 131 132'), ('10', '310 311 312'), ('(10)', '144')):
        t.update({n: dr for n in ns.split()})
    return t


def step_of(d):
    """Part number -> first step of the assembly in which it goes in."""
    t = {}
    for p in d.parts.values():
        n = (p.pid or '').removeprefix('RK1-')
        if n:
            try:
                q = POD.stage(p.name)
            except StopIteration:
                continue
            t[n] = min(q, t.get(n, 99))
    return t


def screws_of():
    return POD.hardware.all_screws() + POD.hardware.kit_screws()


def screw_no(d):
    return {q.name: next((n for n, r in d.rows.items() if r[1].startswith(f'Screw: {q.use};')), '') for q in screws_of()}


def parts_list(d):
    s = sheet(9, 'Parts list', 2, 3, 'none', 'RK1-000 pod with rails')
    dr, st, sn = drawn_on(), step_of(d), screw_no(d)
    no_step = {sn[q.name] for q in POD.hardware.kit_screws()}
    sc = {sn[q.name]: q for q in screws_of()}
    rows = []
    for n, r in sorted(d.rows.items()):
        q = sc.get(n)
        name = r[1] if q is None else f'{q.order}, {q.use}'
        rows.append((n, name, r[2], '' if n in no_step else q.stage if q else st.get(n, ''), dr.get(n, '')))
    cols = [('RK1-', 11.5), ('Name', 84), ('Qty', 8.5, 'c'), ('Step', 9, 'c'), ('Sheet', 11, 'c')]
    # blocks of the same height, the last one ends above the title block
    size, rh = 2.55, 2.55 * 1.52
    x, y0 = 24.0, 280.0
    tall = lambda r: max(1, len(wrap(str(r[1]), cols[1][1] - 1.8, size))) * size * 1.22 + rh - size * 1.22
    room = [y0 - 16 - rh, y0 - 58 - rh, y0 - 70 - rh]
    for w in room:
        part, h = [], 0
        while rows and h + tall(rows[0]) <= w:
            h += tall(rows[0])
            part.append(rows.pop(0))
        if part:
            y = s.table(x, y0, cols, part, size, row_h=rh, bold_first=True)
        x += 130
    if rows:
        s.warn.append(f'{len(rows)} parts do not fit on the parts list')
    s.notes(284, y - 5, 124, ['Step: first step of the assembly in which the part goes in, see sheet 3.', 'Sheet: drawing RK1-DR with the dimensions of the part. In brackets: the drawing shows the part with its item number only.', 'Made parts without a drawing of their own: the shape is in the STEP files in the folder pod/step. Cut strips, seals, word marks and the type plate have no STEP file.'], title='', size=2.55, numbered=False)
    return s


ADVICE = {
    0: 'Set the rails with the rear tie and the gauge 224, then tighten the clamps. See RK1-DR-07.',
    2: 'Lead the cables 324, 325 and the power wires of the lidar through the loose glands of the lid before their lower plugs are fitted. J5 of RK-PWR and all its other plugs go in now.',
    3: 'The three outer screws stay loose, so that RK-NET can follow the plug of RK-CAR.',
    4: 'Plug the flat cables into the underside of RK-CAR first. Mate RK-CAR with RK-NET, tighten RK-CAR, then the screws of RK-NET.',
    5: 'Heat gel comes in step 10, not here.',
    8: 'Bend radius of a coax 30 mm or more.',
    9: 'Seat on the dowel pin, tighten, then no force on the lens.',
    10: 'Measure the gel gap in every unit, above 1.5 mm use shim plate 150. Clean land and cord. Pull the cables up while the lid goes down. Tighten crosswise, again after 24 h. Leave 150 mm of cable above the lid.',
    12: 'Seats of the four lidar posts clean and dry, no paste.',
    15: 'The lidar plate (105) lies on the bench for this step.',
    16: 'Do not touch the lidar window.',
    17: 'Snug only: the plastic creeps.',
    18: 'Two persons and a hoist or a third person. Hooks in front first, lower the rear until the catch snaps, then close both levers. Sling around the rear crossbar.',
}


def order(d):
    s = sheet(9, 'Assembly order', 3, 3, 'none', 'RK1-000 pod with rails')
    sn = screw_no(d)
    st = {}
    for p in d.parts.values():
        n = (p.pid or '').removeprefix('RK1-')
        if n:
            try:
                st.setdefault(POD.stage(p.name), set()).add(n)
            except StopIteration:
                pass
    rows = []
    for k, text, _ in POD.STAGE:
        q = [f'{sn[h.name]}: {len(h.at)}x {h.order}, {num(h.torque)} Nm' + (', no lock' if h.lock.startswith('none') else ', strong lock' if 'strong' in h.lock else ', lock nut' if h.lock == 'lock nut' else '') for h in POD.hardware.all_screws() if h.stage == k]
        rows.append((k, text[0].upper() + text[1:] + ('. ' + ADVICE[k] if k in ADVICE else ''), ', '.join(sorted(st.get(k, []))), '\n'.join(q)))
    cols = [('Step', 9, 'c'), ('What goes in', 62), ('Parts RK1-', 45), ('Screws RK1-, with torque', 73)]
    size, rh = 3.0, 3.0 * 1.55
    tall = lambda r: max(len(wrap(str(v), c[1] - 1.8, size)) for v, c in zip(r, cols)) * size * 1.22 + rh - size * 1.22
    x, y0 = 24.0, 280.0
    for w, last in ((y0 - 14 - rh, 9), (y0 - 58 - rh, 99)):
        part, h = [], 0
        while rows and rows[0][0] <= last and h + tall(rows[0]) <= w:
            h += tall(rows[0])
            part.append(rows.pop(0))
        y = s.table(x, y0, cols, part, size, row_h=rh, bold_first=True)
        x += 193
    if rows:
        s.warn.append(f'{len(rows)} steps do not fit')
    at = lambda n: min((k for k, v in st.items() if n in v), default=99)
    known = []
    known.append(f'The cables 324 and 325 stand in step {at("324")}, where their upper plugs go in. They hang in the loose glands of the lid from step 2 on, their lower plugs go in with steps 2 and 3.')
    if at('323') > at('401'):
        known.append(f'Error in this order: the flat cables 323 stand in step {at("323")}, but their sockets are on the underside of RK-CAR. Plug them into RK-CAR before step {at("401")}.')
    s.notes(217, y - 4, 188, [
        'Steps, parts and screws come from the lists in pod.py and hardware.py. The script check.py in the folder pod tests the room for the driver at every screw and the free way of the parts.',
        'Thread lock of medium strength on every screw where nothing else stands here. Torques are calculated or usual values for the thread in aluminium, nobody has tried them.', *known], size=2.7)
    return s


# ---------------------------------------------------------------- RK1-DR-10
def _cable():
    """mechanical/cable/cable.py as a module: lengths, bundle, connector."""
    import importlib.util
    q = importlib.util.spec_from_file_location('rk1_cable', MECH / 'cable' / 'cable.py')
    m = importlib.util.module_from_spec(q)
    q.loader.exec_module(m)
    return m


def md_table(path, first):
    """Rows of the first table in a text file whose head begins with the cell first."""
    out, on = [], False
    for l in path.read_text().splitlines():
        c = [re.sub(r'\[([^\]]*)\]\([^)]*\)|\*\*', r'\1', v).strip() for v in l.strip().strip('|').split('|')] if l.startswith('|') else None
        if not on and c and c[0] == first:
            on = True
        elif on and c is None:
            break
        elif on and not set(c[0]) <= set('-: '):
            out.append(c)
    return out


def cutout(d):
    s = sheet(10, 'Connector, cut-out in the housing', 1, 2, '2:1 and 1:1', 'RK1-101, 144, 310, 311, 525')
    C = _cable()
    b = d['pod_body']
    x, y, z = C.CONN['x'], C.CONN['y'], C.CONN['z']
    a = C.PITCH / 2
    bore = max((h for h in holes(b, (0, 1, 0), 30) if math.dist((h['c'][0], h['c'][2]), (x, z)) < .1), key=lambda h: h['r'])
    thr = [h for h in holes(b, (0, 1, 0), 3) if h['c'][1] < y + 12 and any(math.dist((h['c'][0], h['c'][2]), (x + i * a, z + j * a)) < .05 for i in (-1, 1) for j in (-1, 1))]
    deep = thr[0]['hi'] - thr[0]['lo']
    r = bore['r']
    # from outside
    v = View(s, 'right', 2, (102, 206), (x, y, z))
    X0, X1 = 46, 158
    v.solids(shape_of(cq.Workplane(obj=b).intersect(bx(x - 60, x + 60, y - 1, y + 14, Z0 - 2, ZR + 5))), w=.35, clip=box(X0, 146, X1, 264))
    f = C.FLANGE / 2
    s.line([v.p(x + i * f, y, z + j * f) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))], .2, AIR, (2.4, 1.2), True, tag='behind')
    v.center((x, y, z), r)
    for h in thr:
        v.center((h['c'][0], y, h['c'][2]), 3)
    v.wide(x - a, x + a, 0, '±0.1', to=z - a, at=141)
    v.wide(x - f, x + f, 0, to=z - f, at=134.5, suf=', square flange of RK1-310')
    v.high(z - a, z + a, 0, '±0.1', to=x + a, at=165)
    v.high(Z0, z, 0, to=(x - 27, x - r), at=36)
    s.flag('T2', 36, v.p(x, y, z)[1] + 5)
    v.dia((x, y, z), r, (152, 262), tol='+0.2 / 0', lines=['right through'])
    h = max(thr, key=lambda h: h['c'][2] - h['c'][0])
    back = min(metal_behind(b, [((q['c'][0], y + deep, q['c'][2]), q['r']) for q in thr], (0, 1, 0)))
    v.note((h['c'][0], y, h['c'][2]), (56, 266), [f'4x {thread_of(h["r"])}, hole {num(deep, 1)} deep'])
    s.flag('T3', 29.5, 261.8)
    s.flag_at('T1', (52, 222), v.p(x - 21.5, y, z + 3))
    s.view_label(102, 281, 'Seen from outside, front of the car at right, 2:1', f'Centre of the hole at x {num(x)}, z {num(z)}. Dashed: edge of the flange and of the gasket')
    # section through two threads
    w = View(s, 'front', 2, (206, 206), (x + a, y + 5, z))
    w.section([('pod_body', b)], (x + a, 0, 0), clip=box(188, 146, 234, 264), style=lambda n: dict(angle=45), spacing=2.4, behind=False)
    for j in (-1, 1):
        w.axis((x + a, y, z + j * a), (x + a, y + deep, z + j * a), 4)
    lo, hi = _wall(b, x + a, z - 10)
    w.wide(lo, hi, 0, to=(Z0 + 5, Z0), at=141, suf=' wall')
    s.view_label(212, 281, 'Section through two threads, 2:1', f'x = {num(x + a)}, seen from the front')
    # section with connector and plug
    u = View(s, 'front', 1, (338, 214), (x, y, z))
    ps = [(p.name, p.shape) for p in d.parts.values() if p.name in ('pod_body', 'pod_lid', 'pod_lid_seal', 'connector', 'connector_gasket', 'cable_plug')]
    st = {'pod_body': dict(angle=45, spacing=2.6), 'pod_lid': dict(angle=-45, spacing=3), 'pod_lid_seal': style(d)('pod_lid_seal'), 'connector_gasket': dict(solid=True, dark='#b5702c'), 'connector': dict(fill='#d9e6f2', spacing=0), 'cable_plug': dict(fill='#e8eef4', spacing=0)}
    u.section(ps, (x, 0, 0), clip=box(244, 172, 406, 256), style=st.get, behind=False)
    kd, kl = C.KEEP_D / 2, C.KEEP_L
    s.line([u.p(x, hi, z - kd), u.p(x, hi + kl, z - kd), u.p(x, hi + kl, z + kd), u.p(x, hi, z + kd)], .25, '#2f855a', (2.4, 1.2), tag='behind')
    u.wide(hi, hi + kl, 0, to=(Z0, z - kd), at=178, pre='keep free ', suf=f' x Ø{num(2 * kd)}')
    u.wide(y - C.OUT, y, 0, to=(z - 20, Z0 + 5), at=178, pre='plug, about ')
    tipc = lambda n, *q: tip(section_poly(u, d[n], (x, 0, 0)), u.p(*q))
    s.view_label(326, 281, 'Section with connector and plug, 1:1', f'x = {num(x)}, seen from the front')
    callouts(s, 'top', 264, [('311', tipc('cable_plug', x, y - 30, z + 20)), ('310', tipc('connector', x, y - 1.8, z + 20)), ('144', tipc('connector_gasket', x, y - .3, z + 21)), ('101', tipc('pod_body', x, y + 2, z + 23)), ('102', tipc('pod_lid', x, y + 50, 101))], 250, 400, 9)
    no = screw_no(d)['connector_screws']
    y1 = parts_short(s, d, 24, 125, 178, ['101', '144', '310', '311', no])
    rows = [('Face around the hole, 46 x 46', ('flat', '0.1', '', 'Ra 1.6'), 'The gasket is 0.64 mm thick and must close all round. No coating here: the screen of the cable is earthed through this face.'),
            ('Centre of the hole to the underside and to the middle of the housing', '±0.2', 'Room for the plug and the contacts.'),
            ('Four threads to the hole', ('pos', 'Ø0.2', ''), 'The holes in the flange have 0.4 mm of play.')]
    tight(s, 242, 168, 166, rows)
    n = [f'The hole of {num(2 * r)} is a proposal: larger than the rear thread M37 of the receptacle and smaller than the bore of the gasket of {num(C.BORE_GASKET)}. The maker drawing was not read. Check hole, screws and free length with it before the housing is made.',
         f'Dimensions of the flange and of the gasket: dealer and maker listings. Free space of {num(kl)} mm behind the wall, plug with angled backshell {num(C.OUT)} mm long: estimates.',
         f'Screws RK1-{no}: 0.8 Nm, thread lock. The heads leave 0.2 mm to a coupling nut of Ø48 (calculated). No wider washers. Try it with the real plug.',
         f'Behind the four threads {back:.1f} mm of metal is left to the dry space. The 3D file has flat hole bottoms: use a drill with a flat end and check the depth.']
    bad = [q for q, _ in next(h for h in POD.hardware.all_screws() if h.use == 'lid').at if abs(q[0] - x) < r and q[1] < y + 12]
    for q in bad:
        g = min(holes(b, (0, 0, 1), 3), key=lambda h: math.dist(h['c'][:2], q[:2]) + (0 if h['hi'] > ZS - 5 else 99))
        if g['lo'] < z + math.sqrt(r * r - (q[0] - x) ** 2):
            n.append(f'Error in this state of the model: the hole for the lid screw at x {num(q[0])}, y {num(q[1])} opens into this bore. The seal of the housing has a leak there. Move the screw before the housing is made.')
    s.notes(24, y1 - 5, 178, n, size=2.8)
    return s


def section_poly(v, shape, o):
    return unary_union([v.paper(g) for g in section_faces(shape, o, v.n, v.uv)])


def _wall(shape, x, z):
    """Lowest and highest y of the wall at the right side, at x, z."""
    f = shape.intersect(cq.Workplane().box(.02, 30, .02).translate((x, -B + 10, z)).val())
    b = sorted(f.Solids(), key=lambda q: q.BoundingBox().ymin)[0].BoundingBox()
    return b.ymin, b.ymax


def cable_sheet(d):
    s = sheet(10, 'Cable from the pod to the car', 2, 2, '1:4', 'RK1-222, 311, 312')
    C = _cable()
    d0, d1, flat = C.bundle()
    F = MECH / 'cable' / 'README.md'
    # on the rail
    v = View(s, 'right', .25, (110, 235), (-250, -200, 60))
    c = box(24, 180, 214, 272)
    v.solids([p.shape for p in outer(d, 'crossbar.*|sling.*|pod_dome.*|lidar.*|gnss.*|nav_.*|rk_nav.*')], w=.22, clip=c, mesh=True)
    x, z = C.CONN['x'], C.CONN['z']
    r = C.ROUTE
    ca, cb = r[C.CLAMP_B - 3], r[C.CLAMP_B - 1]
    v.ordinate([(ca[0], 0, 0), (cb[0], 0, 0), (x, 0, 0), (0, 0, 0)], (0, 0, 0), -1, 12)
    s.view_label(110, 281, 'On the car, seen from the right side, 1:4', 'Front of the car at right. x from the lidar axis')
    s.balloon('311', (165, 266), v.p(x, 0, z))
    s.balloon('312', (134, 196), v.p(-135, 0, 24))
    s.balloon('222', (70, 256), v.p(ca[0], 0, ca[2] + 14))
    s.line([(70 - 2, 256 - 3), v.p(cb[0], 0, cb[2] + 14)], .18, tag='lead')
    s.dot(*v.p(cb[0], 0, cb[2] + 14))
    # tree
    br = {q[0]: q for q in md_table(F, 'Branch')}
    ends = [('Battery +', f'Fuse 40 A (T4000) or 50 A (T5000) within {num(C.FUSE_TAIL)} m of the battery. Two 8 AWG wires'),
            ('Battery -', 'Lug on the battery post, not on the body. Two 8 AWG wires, tied to the plus wires'),
            ('Network', 'RJ45, screened, Cat 6A, no joint between plug and RJ45'), ('CAN FD', 'D-sub 9 socket: 2 = L, 7 = H, 3 = ground. 120 ohm at the far end'),
            ('Ignition tap', '22 AWG, fuse 1 A at the tap'), ('Stop and off switch', 'Sealed plug, 4 ways, code open'), ('Motion permitted', 'Sealed plug, 2 ways, code open'), ('Console', 'USB-A plug, service only')]
    X0, X1, X2, X3, ym = 226, 236, 276, 300, 228
    s.rect(X0, ym - 8, X1, ym + 8, .4, '#d9e6f2', tag='model')
    s.text((X0 + X1) / 2, ym + 10, 'Plug 311', 2.8, 'c', True)
    s.line([(X1, ym), (X2, ym)], 1.6, '#4a5560', tag='model')
    s.rect(X2, ym - 3.5, X2 + 6, ym + 3.5, .3, '#4a5560', tag='model')
    s.text(X2 + 3, ym + 5.2, 'Split', 2.8, 'c', True)
    s.dim((X1, ym), (X2, ym), ym - 18, f'{num(C.LOOM)} m', 'h')
    s.text((X1 + X2) / 2, ym + 3.6, f'braid and jacket, about Ø{num(d1, 0)}', 2.6, 'c')
    top, gap = 272, 12.4
    for i, (n, t) in enumerate(ends):
        yy = top - i * gap
        s.line([(X2 + 6, ym), (X3 - 8, yy), (X3, yy)], .5 if i > 1 else .9, '#4a5560', tag='model')
        s.circle(X3 + 1.2, yy, 1.2, .3, fill='#ffffff')
        l = re.sub(' at most', '', br[n][1]).split(',')[0]
        l = l if l[0].isdigit() else br['Battery +'][1].split(',')[0]
        s.text(X3 + 4, yy + .6, f'{n}, {l}', 2.9, bold=True)
        for j, q in enumerate(wrap(t, 104, 2.6)):
            s.text(X3 + 4, yy - 3.0 - j * 3.3, q, 2.6)
    s.view_label(318, 281, 'Branches, not to scale. Lengths after the split')
    # contacts
    con = [tuple(q[:5]) for q in md_table(F, 'Name') if len(q) == 5]
    s.text(24, 166, 'Contacts of the plug', 3.4, bold=True)
    y0 = s.table(24, 163.5, [('Name', 18), ('Size', 18), ('Signal', 50), ('In the pod', 46), ('In the car', 46)], con, 2.5, row_h=3.75, bold_first=True)
    s.notes(24, y0 - 4, 178, ['The names L and S belong to this project. The letters of the cavities of insert 25-17 were not found. Give each name a cavity from the maker drawing before the cable is made. S1 and S2 stand side by side, the same for S13 and S14.'], title='', size=2.6, numbered=False)
    # data
    al = f'{num(C.TRUNK)} m, {num(C.LIMIT)} m at most'
    rows = [('Plug to battery', al), ('Battery loop', f'{num(C.L_LIMIT)} µH at most, plus and minus in one tight bundle all the way'),
            ('Bundle', f'{", ".join(n for n, *_ in C.WIRES)}: about Ø{num(d0, 0)}, side by side {num(flat, 0)} mm (calculated from estimated wires)'),
            ('Bend radius', '90 mm fixed, 180 mm when moved (estimate, four and nine times the diameter)'),
            ('Screen', 'Clamped all round in the backshell. In the car on battery - at the split'),
            ('Clamps 222', f'On the right rail at x {num(ca[0])} and {num(cb[0])}, y {num(ca[1])}, z {num(ca[2])}'),
            ('Plug', d.rows['311'][8] + ', sockets, key A, backshell 90 degrees'), ('Connector in the pod', d.rows['310'][8] + ', pins, key A')]
    s.text(214, 166, 'Data', 3.4, bold=True)
    y0 = s.table(214, 163.5, [('Item', 34), ('Value', 160)], rows, 2.6, head=False, bold_first=True)
    s.notes(214, y0 - 5, 194, ['Plug in and unplug with the kit switched off. The contacts are not made to break the supply current.',
                               'Codes were seen in dealer or maker listings, not confirmed for this use. Contacts, tools and sealing plugs: folder mechanical/cable, section 3.',
                               'Nothing here was built. The lengths suit a battery in the trunk. For another car measure the way first.'], size=2.7)
    return s


def sheets(d):
    return {'01-1': lambda: general(d), '01-2': lambda: sensors(d), '02-1': lambda: middle(d), '02-2': lambda: across(d), '09-1': lambda: explode(d), '09-2': lambda: parts_list(d), '09-3': lambda: order(d), '10-1': lambda: cutout(d), '10-2': lambda: cable_sheet(d)}
