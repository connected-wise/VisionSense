"""RK1 compact pod: one housing with the computer and all sensors, two rails on the crossbars, one cable to the car.

    python pod.py OUT.glb      model for rendering, and a comparison with spec/spec.yaml
    python pod.py --step       STEP files in step/ and parts.csv
    python check.py            all checks

dims.py numbers and plan views | body.py housing | top.py lid, dome, lidar support | mounts.py cameras, radars, fans | inside.py shelves, pads
hold.py rails, hooks, levers, catch | harness.py connector and cables | hardware.py screws | catalog.py part list | stepfiles.py STEP files
Kit frame: x forward, y left, z up, origin on the crossbar top plane, below the lidar axis. Millimetres.
"""
import re
import sys
from pathlib import Path

import cadquery as cq

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parent.parent / 'cad')]
import body as Q
import boards
import catalog
import hardware
import harness as N
import hold as H
import inside as I
import mounts as M
import sensors_cad
import top as W
# names that cooling.py, strength.py and mechanical/cable/cable.py take from here
from dims import *                      # noqa: F401
from dims import ANT as _ant            # noqa: F401
from body import body, body_lugs, dome_columns, striker          # noqa: F401
from mounts import rear_grille          # noqa: F401
from shape import *                     # noqa: F401
from top import COLLAR, PROFILE, antenna_plate, cover, dome, dome_solid, intake_mesh, lid, lidar_plate, nav_cover      # noqa: F401

# Steps of the assembly: number, what happens, pattern of the parts that go in. The cables that pass the lid (lidar, power of the lidar, RK-NAV) hang in the loose glands of the lid
# from the start, because their plugs do not pass a gland. A cable stands here at the step after which it has its last form.
STAGE = [
    (0, 'rails on the car', r'crossbar_\d|rail_.*|foot_.*|t_bolt_\d|hook_.*|rear_stop_.*|stop_(liner|shim)_\d|clamp_.*|lever_.*|cam_\d|stop_pin_\d|rear_tie.*|tie_plate_.*|rear_catch.*|pads_\d|rivet_nuts_\d|cable_clamp.*'),
    (1, 'housing with windows, connector, cable glands, membrane, inserts, shoes', r'pod_body|window_.*|connector.*|pod_gland_.*|pod_vent|pod_shoe.*|ground_stud|type_plate|wordmark_.*|pod_seam|camera_pins|tie_base.*|lift_plugs|rk_net_pin'),
    (2, 'lid beside the housing with its three cables in the loose glands. RK-PWR and its pads, slid in below the land, all its plugs with the one for the lidar', r'rk_pwr.*|pad_p1[012]'),
    (3, 'RK-NET on its spacer and its pin, not tight, plugs of the lidar and of RK-NAV', r'rk_net.*|pad_p[678]'),
    (4, 'pads and drive, RK-CAR without the module with both flat cables plugged in from below, then the three screws of RK-NET', r'rk_car.*|pad_p[123]|pad_drive.*|ffc_.*'),
    (5, 'module on RK-CAR', r'jetson.*'),
    (6, 'shelves of the camera boards, inside fan', r'cam_shelf.*|fan_inside.*|pad_p9.*'),
    (7, 'camera boards', r'rk_cam4.*'),
    (8, 'flat cables on the camera boards, wires, coax down to the wells', r'coax_.*'),
    (9, 'cameras in their holders, from above', r'camera_.*'),
    (10, 'lid with seal, gel and pads, its cables pulled up through the glands, then the glands tight', r'pod_lid|pod_fins|pod_lid_seal|pod_lid_screws|gel_module|pad_p4|pad_p5|pad_p14|pod_lid_gland.*'),
    (11, 'fans with shroud and grille, from behind', r'fan_.*|rear_grille.*'),
    (12, 'spacers, cover sheet, lidar posts', r'pod_lid_cover|pod_lid_side_.*|pod_lid_plugs|pod_lid_spacer_\d|pod_lid_studs|lidar_post_\d|gnss_post_\d'),
    (13, 'radars on their carriers, from outside', r'radar_.*'),
    (14, 'caps of the camera wells', r'pod_lid_cap_.*'),
    (15, 'dome posts, mesh, antennas, RK-NAV with its cup on the lidar plate', r'pod_dome_post_\d|pod_seam_mesh.*|gnss_.*|rk_nav.*|nav_.*|lidar_cable|pad_p13'),
    (16, 'lidar on its plate, plate on the posts', r'lidar_.*'),
    (17, 'dome, screws, caps', r'pod_dome.*'),
    (18, 'pod on the rails, cable, sling', r'cable.*|sling.*'),
]


def stage(name):
    for s in hardware.all_screws():
        if s.name == name:
            return s.stage
    return next(n for n, _, p in STAGE if re.fullmatch(p, name))


def wordmark(sy):
    t = comp(cq.Workplane('XZ').text('VisionSense', 20, .08, font='Inter', kind='bold', combine=False).vals())
    if sy > 0:
        return t.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180).moved(cq.Location(cq.Vector(0, B + .09, 82)))
    return t.moved(cq.Location(cq.Vector(16, -B - .01, 82)))      # further forward, the connector sits behind it


def build(ctx=True):
    """All parts of the pod and of the rails. ctx: with the crossbars of the car."""
    # housing
    add('pod_body', 'box', body(), 'silver', '6061', 'machined')
    for q, (p, d, m) in Q.GL.items():
        add(f'pod_gland_{q.lower()}', 'box', M.gland(p, d, m, 15 if m == 12 else 20, 8 if m == 12 else 10), 'black', 'pa12', 'bought')
    add('pod_vent', 'box', M.vent(*Q.VENT[:2]), 'black', 'pa12', 'bought')
    add('lift_plugs', 'box', comp([cyl((x, sy * (B - .6), z), (0, -sy, 0), CORE_M8, 10) for x, z in Q.LIFT_X for sy in (1, -1)]), 'steel', 'stainless', 'bought')
    add('ground_stud', 'box', I.ground_stud(), 'steel', 'stainless', 'bought')
    add('type_plate', 'box', bx(30, 90, -18, 18, Z0 - .01, Z0 + .29), 'alu', '5052', 'cut')
    sp, ss = H.shoe()
    for i, sy in enumerate((1, -1)):
        add(f'pod_shoe_pad_{i}', 'box', H.mirror(sp, sy), 'yellow', 'fr4', 'cut')
        add(f'pod_shoe_{i}', 'box', H.mirror(ss, sy), 'steel', 'steel', 'machined')
        add('wordmark_' + ('left', 'right')[i], 'skin', wordmark(sy), 'grey', mass=.0002)
    # lid and what stands on it
    l, f = lid()
    add('pod_lid', 'box', l, 'alu', '6061', 'machined')
    add('pod_fins', 'box', f, 'alu', '6061', 'machined')
    add('pod_lid_seal', 'box', W.lid_seal(), 'rubber', 'silicone', 'cut')
    c, side = cover()
    add('pod_lid_cover', 'box', c, 'alu', '5052', 'sheet')
    for n, q in side.items():
        add(f'pod_lid_side_{n}', 'box', q, 'alu', '5052', 'sheet')
    add('pod_lid_plugs', 'box', W.cover_plugs(), 'rubber', 'epdm', 'bought')
    for i, p in enumerate(W.PILLARS):
        add(f'pod_lid_spacer_{i}', 'box', W.pillar_low(p), 'alu', '6061', 'turned')
        add(f'gnss_post_{i}', 'box', W.pillar_high(p), 'alu', '6061', 'turned')
    for i, p in enumerate(W.LID_GL):
        add(f'pod_lid_gland_{i}', 'box', M.gland((*p, ZL - 8.5), (0, 0, 1), 16, 20, 9), 'black', 'pa12', 'bought')
    for u in ANT:
        add(f'gnss_plate_{u["id"].lower()}', 'box', antenna_plate(u['pos'][0]), 'alu', '5052', 'sheet')
        add(f'gnss_tape_{u["id"].lower()}', 'box', W.antenna_tape(u['pos'][0]), 'black', 'epdm', 'cut')
    for i, p in enumerate(POSTS):
        add(f'lidar_post_{i}', 'box', W.lidar_post(p), 'alu', '6061', 'turned')
    add('lidar_plate', 'box', lidar_plate(), 'white', '6061', 'turned')
    add('rk_nav_housing', 'box', W.nav_cup(), 'alu', '6061', 'machined')
    add('rk_nav_cover', 'box', nav_cover(), 'steel', '6061', 'machined')
    for i, (p, d) in enumerate(W.CUP_GL):
        add(f'rk_nav_gland_{i}', 'box', M.gland(move(p, d, -6.5), d, 12, 15, 8), 'black', 'pa12', 'bought')
    # dome
    add('pod_dome', 'skin', dome(), 'white', 'asa', 'thermoformed')
    for i, q in enumerate(W.dome_caps()):
        add(f'pod_dome_cap_{i}', 'skin', q, 'white', 'asa', 'printed')
    for i in range(4):
        add(f'pod_dome_post_{i}', 'box', W.dome_post(i), 'alu', '6061', 'turned')
    add('pod_seam', 'skin', W.seam().cut(comp([cyl((200, y, ZR - 1), (0, 0, 1), 1.7, 4) for y in W.MESH_Y])), 'black', 'epdm', 'cut')
    add('pod_seam_mesh', 'skin', intake_mesh(), 'black', 'stainless', 'sheet')
    # fans
    add('rear_grille', 'skin', rear_grille(), 'grey', 'pa12', 'printed')
    for sy, n in ((1, 'left'), (-1, 'right')):
        add(f'fan_{n}', 'box', M.fan(sy * FAN_Y), 'black', mass=FAN['mass_kg'])
        add(f'fan_{n}_rotor', 'box', M.rotor(sy * FAN_Y), 'black', mass=0)
    add('fan_shroud', 'box', M.shroud(), 'black', 'pa12', 'printed')
    add('fan_inserts', 'box', M.fan_inserts(), 'gold', 'steel', 'bought')
    add('fan_foam', 'box', M.fan_foam(), 'black', 'epdm', 'cut', mass=.002)
    for i, q in enumerate(M.fan_plugs()):
        add(f'fan_plug_{i}', 'box', q, 'black', 'pa12', 'bought')
    # cameras and radars
    for q in CAM:
        n = q.lower()
        add(f'window_{n}', 'mounts', M.window(q), 'window', 'glass', 'cut')
        add(f'window_glue_{n}', 'mounts', M.glue(q), 'black', 'silicone', 'cut')
        add(f'window_print_{n}', 'mounts', M.window_print(q), 'black', 'none', 'cut', mass=0)
        add(f'camera_{n}_holder', 'mounts', M.holder(q), 'alu', '6061', 'machined')
        add(f'camera_{n}_spring', 'mounts', M.spring(q), 'steel', 'stainless', 'sheet')
        add(f'camera_{n}_baffle', 'mounts', M.baffle(q), 'rubber', 'none', 'cut', mass=.0001)
        add(f'camera_{n}_plug', 'cabling', M.camera_plug(q), 'black', 'pa12', 'bought', mass=.004)
        add(f'pod_lid_cap_{n}', 'box', M.cap(q), 'alu', '6061', 'machined')
        add(f'pod_lid_cap_seal_{n}', 'box', M.cap_seal(q), 'rubber', 'silicone', 'cut')
    add('camera_pins', 'mounts', comp([cyl((*spot(q, -8.0), LEDGE - 5), (0, 0, 1), 1.5, 8) for q in CAM]), 'steel', 'stainless', 'bought')
    for q in RAD:
        add(f'radar_carrier_{q.lower()}', 'mounts', M.radar_carrier(q), 'alu', '5052', 'sheet')
        add(f'radar_pad_{q.lower()}', 'mounts', M.radar_pad(q), 'rubber', 'epdm', 'cut', mass=.0004)
        add(f'radar_cable_{q.lower()}', 'cabling', N.radar_cable(q), 'black', mass=.006)
    # connector and cables
    c, g = N.connector()
    add('connector', 'box', c, 'steel', mass=.09)
    add('connector_gasket', 'box', g, 'rubber', 'silicone', 'bought')
    add('cable_plug', 'cabling', N.plug(), 'grey', mass=.12)
    for q, p in N.coax().items():
        add(f'coax_{q.lower()}', 'cabling', N.tube(p, N.COAX_R, N.COAX_D), 'black', mass=round(N.length(p, N.COAX_R) * 2.0e-5, 4))
    for w in 'AB':
        add(f'ffc_{w.lower()}', 'cabling', N.ffc(w), 'white', mass=.0005)
    for n, (p, r, d) in N.upper().items():
        add(n, 'cabling', N.tube(p, r, d), 'black', mass=round(N.length(p, r) * d * d * 1.5e-6, 4))
    # sealed space
    boards.build()
    for w in 'AB':
        add(f'cam_shelf_{w.lower()}', 'box', I.cam_shelf(w), 'alu', '5052', 'sheet')
    for n, q in I.pads().items():
        add(n if n == 'gel_module' else f'pad_{n}', 'box', q, 'gel', 'silicone', 'cut')
    add('rk_net_spacer', 'box', I.net_spacer(), 'gold', 'steel', 'bought')
    add('rk_car_spacers', 'box', I.car_spacers(), 'steel', 'steel', 'bought')
    add('rk_car_pin', 'box', I.car_pin(), 'steel', 'stainless', 'bought')
    add('rk_net_pin', 'box', I.net_pin(), 'steel', 'stainless', 'bought')
    add('rk_pwr_post', 'box', I.pwr_post(), 'gold', 'steel', 'bought')
    add('fan_inside', 'box', I.inside_fan(), 'black', mass=.09)
    add('tie_bases', 'box', I.tie_bases(), 'black', 'pa12', 'bought')
    sensors_cad.build()
    # rails
    for i, sy in enumerate((1, -1)):
        m = lambda s: H.mirror(s, sy)
        add(f'rail_{i}', 'rails', m(H.rail()), 'silver', '6061', 'cut')
        add(f'rail_sleeves_{i}', 'rails', m(H.sleeves()), 'steel', 'stainless', 'cut')
        add(f'rail_caps_{i}', 'rails', m(H.rail_caps()), 'black', 'pa12', 'bought')
        add(f'rivet_nuts_{i}', 'rails', m(H.rivet_nuts()), 'steel', 'stainless', 'bought')
        add(f'hook_{i}', 'rails', m(H.hook()), 'grey', '6061', 'machined')
        add(f'hook_liner_{i}', 'rails', m(H.hook_liner()), 'black', 'pa12', 'cut')
        add(f'rear_stop_{i}', 'rails', m(H.rear_stop()), 'grey', '6061', 'machined')
        a, b = H.stop_liner()
        add(f'stop_liner_{i}', 'rails', m(a), 'black', 'pa12', 'cut')
        add(f'stop_shim_{i}', 'rails', m(b), 'steel', 'stainless', 'cut')
        add(f'clamp_{i}', 'rails', m(H.lever_base()), 'grey', 'steel', 'machined')
        a, b = H.lever_pins()
        add(f'lever_pin_{i}', 'rails', m(a), 'steel', 'steel', 'turned')
        add(f'stop_pin_{i}', 'rails', m(b), 'steel', 'steel', 'bought')
        add(f'cam_{i}', 'rails', m(H.cam()), 'steel', 'steel', 'machined')
        add(f'lever_{i}', 'rails', m(H.lever()), 'orange', '6061', 'machined')
        add(f'lever_catch_{i}', 'rails', m(H.lever_catch()), 'red', 'stainless', 'sheet')
        add(f'tie_plate_{i}', 'rails', m(H.tie_plate()), 'grey', '6061', 'cut')
        add(f'tie_plate_pad_{i}', 'rails', m(H.tie_plate_pad()), 'yellow', 'fr4', 'cut')
        add(f'pads_{i}', 'rails', m(H.pads()), 'rubber', 'epdm', 'cut')
    add('rear_tie', 'rails', H.rear_tie(), 'grey', '6061', 'machined')
    a, b = H.rear_catch()
    add('rear_catch', 'rails', a, 'steel', 'stainless', 'machined')
    add('rear_catch_tab', 'rails', b, 'orange', 'stainless', 'sheet')
    add('rear_catch_spring', 'rails', H.catch_spring(), 'steel', 'steel', 'bought')
    for q in on_bars(None, ctx):
        add(*q[:3], **q[3])
    for s in hardware.all_screws():
        add(s.name, s.group, hardware.solid(s), 'steel', mass=round(hardware.steel_mass(s), 5))
    for p in REG:
        p.pid = catalog.find(p.name)
    return REG


def on_bars(spread=None, ctx=True):
    """Parts whose place depends on the distance of the crossbars: (name, group, shape, further values for add())."""
    out, k, j = [], 0, 0
    for x in H.foot_x(spread):
        for sy in (1, -1):
            out.append((f'foot_{j}', 'rails', H.mirror(H.foot(x), sy), dict(color='grey', mat='6061', made='machined')))
            j += 1
            for s in (1, -1):
                out.append((f't_bolt_{k}', 'rails', H.mirror(H.t_bolt(x, s), sy), dict(color='steel', mat='stainless')))
                k += 1
    a, b = H.sling(spread)
    out += [('cable_clamps', 'rails', N.cable_clamps(spread), dict(color='steel', mat='stainless', made='sheet')), ('cable', 'cabling', N.cable(spread), dict(color='black', mass=.5)),
            ('sling', 'cabling', a, dict(color='black', mass=.08)), ('sling_hook', 'cabling', b, dict(color='steel', mass=.05))]
    if ctx:
        out += [(f'crossbar_{i}', 'crossbars', H.crossbar(x), dict(color='black')) for i, x in enumerate(H.foot_x(spread))]
    return out


def kit_parts():
    """Parts of the kit that do not stay on the car: setting gauge for the rails, carrying grips. Not in build(), so not in the renderings."""
    n = len(REG)
    add('gauge', 'kit', H.gauge(), 'orange', '5052', 'cut')
    for i, sy in enumerate((1, -1)):
        add(f'grip_{i}', 'kit', H.mirror(H.grip(), sy), 'grey', '6061', 'cut')
        add(f'grip_pad_{i}', 'kit', H.mirror(H.grip_pad(), sy), 'rubber', 'epdm', 'cut')
        add(f'grip_handle_{i}', 'kit', H.mirror(H.grip_handle(), sy), 'black', '6061', 'bought')
    for s in hardware.kit_screws():
        add(s.name, s.group, hardware.solid(s), 'steel', mass=round(hardware.steel_mass(s), 5))
    out = REG[n:]
    del REG[n:]
    for p in out:
        p.pid = catalog.find(p.name)
    return out


CORE_M8 = hardware.CORE['M8'] / 2 - .03
POD_ONLY = ('crossbars', 'rails', 'kit')
OFF_POD = ('cable', 'cable_plug', 'sling', 'sling_hook')      # stay on the car


def pod_parts(ps):
    return [p for p in ps if p.group not in POD_ONLY and p.name not in OFF_POD]


def measured(ps):
    """Values of the finished model that spec.yaml repeats for readers without a CAD library, as (name, model, spec, allowed difference)."""
    kg, m, e = {}, P.SPEC['mass'], P.SPEC['envelope']
    pod = pod_parts(ps)
    for p in pod:
        kg[p.group] = kg.get(p.group, 0) + p.kg()
    tot = sum(p.kg() for p in pod)
    c = [p.shape.Center() for p in pod]
    com = [sum(p.kg() * q.toTuple()[i] for p, q in zip(pod, c)) / tot for i in range(3)]
    top = lambda n: next(p.shape.BoundingBox().zmax for p in ps if p.name == n)
    out = [('mass.pod_kg', tot, m['pod_kg'], .01), ('mass.rails_kg', sum(p.kg() for p in ps if p.group == 'rails'), m['rails_kg'], .01), ('mass.cable_kg', sum(p.kg() for p in ps if p.name in OFF_POD[:2]), m['cable_kg'], .01),
           ('envelope.height_above_crossbar', top('lidar_cap'), e['height_above_crossbar'], .1), ('pod.dome.top_z', top('pod_dome'), DOME['top_z'], .1)]
    out += [(f'mass.pod_groups_kg.{n}', kg[g], m['pod_groups_kg'][n], .01) for n, g in (('housing', 'box'), ('dome_and_trim', 'skin'), ('windows', 'mounts'), ('boards', 'boards'), ('sensors', 'sensors'))]
    return out + [(f'mass.pod_centre_of_mass[{i}]', v, m['pod_centre_of_mass'][i], 1) for i, v in enumerate(com)]


if __name__ == '__main__':
    ps = build()
    print('Values that spec/spec.yaml must take over from this model:')
    for n, a, b, d in measured(ps):                     # before the export: a mesh on the shapes widens their bounding boxes
        if abs(a - b) > d:
            print(f'  {n}: {b} -> {a:.2f}')
    if '--step' in sys.argv:
        import stepfiles
        kit = kit_parts()
        for n, b in stepfiles.write_all(ps, kit):
            print(f'  step/{n}: {b / 1e6:.2f} MB')
        catalog.write(ps + kit, HERE / 'parts.csv')
    for a in sys.argv[1:]:
        if a.endswith('.glb'):
            import export as X
            X.write_glb(ps, a, .12, .25)
