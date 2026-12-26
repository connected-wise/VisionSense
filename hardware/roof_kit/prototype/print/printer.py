"""Numbers for printing the pod on a Bambu Lab H2C. The split script and the test prints import them from here.

    import printer as pr
    pr.usable('left', brim=8)                 largest piece in mm: x, y, z
    pr.fits((210, 200, 103), brim=8)          (nozzle side, angle on the plate) or None
    pr.JOBS['C2 wall'], pr.FIT['key'], pr.INSERT['M4'], pr.TESTS['T2']

    python printer.py --check [folder]        compare with the profiles of the maker (folder resources/profiles/BBL of Bambu Studio)
    python printer.py --seams                 free places for seams in the housing of today. Needs CadQuery
    python printer.py --tables                write the tables of settings.md again

Millimetres, degrees C, hours, Nm. Letters behind a value say where it comes from:
P profile files of Bambu Studio 02.09, E search excerpt, M general knowledge from memory, C calculated here, D our decision.
"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]

# ------------------------------------------------------------------ printer
PRINTER = dict(
    name='Bambu Lab H2C', bed=(330, 320), height=325,                                               # P
    left=dict(x=(0, 325), y=(0, 320), z=320, hotends=1),                                            # P
    right=dict(x=(25, 330), y=(0, 320), z=325, hotends=6),                                          # P: 6 hotends that change by themselves
    both=dict(x=(25, 325), y=(0, 320), z=320),                                                      # C: overlap of the two
    clump_zone=(145, 310, 251, 326),                                                                # P: x0, y0, x1, y1. Keep free when the detection of clumps is on (off in the presets)
    layer={0.4: (.08, .28), 0.6: (.12, .42)}, first_layer={0.4: .2, 0.6: .3}, line={0.4: (.42, .45), 0.6: (.62, .62)},      # P: outer line, other lines
    plate='Textured PEI Plate', no_plate=('Cool Plate', 'Smooth PEI Plate / High Temp Plate', '3D Effect Plate'),           # P
    left_never=('TPU',), right_never=('PPS-CF', 'PPA-CF'),                                          # P
    chamber_max=65, nozzle_max=350)                                                                 # E
MARGIN = 2.0            # D: free edge between brim and the limit of the nozzle
Z_SPARE = 5.0           # D
TOWER = 60 + 10         # P: prime tower 60 wide, plus gap and its brim (D). Only when a second filament is used


def usable(side='left', brim=8.0, gap=0.0, tower=False, clump=False):
    """Largest piece that stands on the plate with its brim. side: left, right or both."""
    a = PRINTER[side]
    e = 2 * (brim + gap + MARGIN)
    y = (PRINTER['clump_zone'][1] if clump else a['y'][1]) - a['y'][0]
    return a['x'][1] - a['x'][0] - e - (TOWER if tower else 0), y - e, a['z'] - Z_SPARE


def fits(size, side=None, **kw):
    """(side, angle in degrees) for a piece of the size x, y, z, or None. Tries the right nozzle first, because its hotends change by themselves."""
    for s in (side,) if side else ('right', 'left'):
        X, Y, Z = usable(s, **kw)
        if size[2] > Z:
            continue
        for a in sorted(range(0, 91, 5), key=lambda a: a % 90 != 0):
            c, n = math.cos(math.radians(a)), math.sin(math.radians(a))
            if size[0] * c + size[1] * n <= X + 1e-6 and size[0] * n + size[1] * c <= Y + 1e-6:
                return s, a
    return None


GOOD_LENGTH = dict(ASA=250, PETG=300, PLA=300)      # D: longest side to plan with. ASA: warping. Longer pieces only after test T2

# ------------------------------------------------------------------ materials. preset: name for the 0.4 and the 0.6 nozzle
# flow: mm3/s of a standard and of a high flow hotend. fan: lowest, highest, at overhangs (%). dry: (temperature, hours) in an AMS 2 Pro and in an AMS HT
M = dict
MATERIAL = {
    'ASA': M(preset=('Bambu ASA @BBL H2C', 'Bambu ASA @BBL H2C 0.6 nozzle'), nozzle=270, bed=100, chamber=65, fan=(10, 35, 80), fan_off=3, slow=12, flow={0.4: (20, 30), 0.6: (25, 30)},
             density=1.05, dry=((65, 12), (80, 8)), hard=False, side='both', shrink=99.6, hot=92, use='C2 walls, dome and small parts'),
    'PETG': M(preset=('Bambu PETG HF @BBL H2C', 'Bambu PETG HF @BBL H2C 0.6 nozzle'), nozzle=245, bed=70, chamber=0, fan=(20, 40, 100), fan_off=3, slow=10, flow={0.4: (25, 35), 0.6: (30, 35)},
              density=1.28, dry=((65, 12), (65, 12)), hard=False, side='both', shrink=99.6, hot=62, use='C1 housing, lid and dome, gauges'),
    'PLA': M(preset=('Bambu PLA Basic @BBL H2C', 'Bambu PLA Basic @BBL H2C 0.6 nozzle'), nozzle=220, bed=55, chamber=0, fan=(60, 80, 100), fan_off=1, slow=4, flow={0.4: (25, 40), 0.6: (30, 40)},
             density=1.26, dry=((45, 12), (45, 12)), hard=False, side='both', shrink=99.8, hot=None, use='C1 dummies, indoors only'),
    'TPU': M(preset=('Bambu TPU 95A HF @BBL H2C 0.4 nozzle', 'Bambu TPU 95A HF @BBL H2C'), nozzle=230, bed=35, chamber=0, fan=(100, 100, 100), fan_off=1, slow=8, flow={0.4: (12, 12), 0.6: (12, 12)},
             density=1.22, dry=((65, 12), (75, 18)), hard=False, side='right', shrink=100.0, hot=None, use='feet, grommets, dummy of the radar pad, cradle'),
    'PC': M(preset=('Bambu PC @BBL H2C', 'Bambu PC @BBL H2C 0.6 nozzle'), nozzle=280, bed=110, chamber=60, fan=(10, 40, 60), fan_off=3, slow=12, flow={0.4: (20, 30), 0.6: (25, 30)},
            density=1.185, dry=((65, 12), (80, 8)), hard=False, side='both', shrink=99.5, hot=None, use='not needed'),
    'PA6-GF': M(preset=('Bambu PA6-GF @BBL H2C 0.4 nozzle', 'Bambu PA6-GF @BBL H2C'), nozzle=265, bed=100, chamber=60, fan=(10, 30, 40), fan_off=3, slow=2, flow={0.4: (10.5, 10.5), 0.6: (10.5, 10.5)},
                density=1.14, dry=((65, 12), (85, 12)), hard=True, side='both', shrink=99.7, hot=None, use='not needed. Takes up water and changes its size'),
    'PAHT-CF': M(preset=('Bambu PAHT-CF @BBL H2C 0.4 nozzle', 'Bambu PAHT-CF @BBL H2C'), nozzle=290, bed=100, chamber=60, fan=(10, 30, 40), fan_off=3, slow=2, flow={0.4: (8, 8), 0.6: (8, 8)},
                 density=1.06, dry=((65, 12), (85, 12)), hard=True, side='both', shrink=99.8, hot=None, use='only when a small ASA part is too soft. Not near antennas or bare boards'),
    'PET-CF': M(preset=('Bambu PET-CF @BBL H2C 0.4 nozzle', 'Bambu PET-CF @BBL H2C'), nozzle=270, bed=100, chamber=50, fan=(1, 80, 75), fan_off=3, slow=1, flow={0.4: (5, 5), 0.6: (5, 5)},
                density=1.29, dry=((65, 12), (80, 12)), hard=True, side='left', shrink=99.8, hot=None, use='as PAHT-CF. On the product list'),
    'Support ABS': M(preset=('Bambu Support for ABS @BBL H2C 0.4 nozzle', 'Bambu Support for ABS @BBL H2C'), nozzle=270, bed=90, chamber=60, fan=(10, 30, 80), fan_off=3, slow=12, flow={0.4: (6, 6), 0.6: (6, 6)},
                     density=1.16, dry=((65, 12), (80, 4)), hard=False, side='both', shrink=None, hot=None, use='contact layers below ASA'),
    'Support PLA/PETG': M(preset=('Bambu Support For PLA/PETG @BBL H2C 0.4 nozzle', 'Bambu Support For PLA/PETG @BBL H2C'), nozzle=210, bed=60, chamber=0, fan=(20, 30, 100), fan_off=1, slow=8, flow={0.4: (6, 6), 0.6: (6, 6)},
                          density=1.19, dry=((60, 12), (60, 12)), hard=False, side='both', shrink=None, hot=None, use='contact layers below PETG and PLA, only at visible faces')}
# P: all values above except shrink, hot, use and the lower side limit of PET-CF at 0.4 (P says both, but left only at 0.6. E says left only). hard: needs a hardened nozzle (P)
# shrink: percent for the field "shrinkage" of the filament preset, start value until test T2 is measured. ASA from E, the others M. All presets have 100 (P)
# hot: heat deflection temperature at 1.8 MPa, E
EXPANSION = dict(ASA=95e-6, aluminium=23.6e-6)      # 1/K. ASA from E (injection moulded grade), aluminium M

# ------------------------------------------------------------------ jobs. process: preset for the 0.4 and the 0.6 nozzle. Only the values that differ from the preset, or that matter, stand here
JOBS = {
    'C1 shell': M(material='PETG', process=('0.24mm Standard @BBL H2C', '0.30mm Standard @BBL H2C 0.6 nozzle'), layer=(.24, .30), walls=(3, 2), top=4, bottom=4, infill=(15, 'gyroid'), brim=5, gap=.1,
                  support='own material, tree', threshold=(35, 30), z_gap=.2, seam='aligned, painted on an inner corner', parts='housing, lid, large outside parts'),
    'C1 tall': M(material='PETG', process=('0.24mm Standard @BBL H2C', '0.30mm Standard @BBL H2C 0.6 nozzle'), layer=(.24, .30), walls=(3, 2), top=4, bottom=4, infill=(15, 'gyroid'), brim=8, gap=0,
                 support='none', threshold=(35, 30), z_gap=.2, seam='aligned, on an edge', parts='rail tubes, posts, pins and sleeves that stand on a small foot'),
    'C1 dummy': M(material='PLA', process=('0.24mm Standard @BBL H2C', '0.30mm Standard @BBL H2C 0.6 nozzle'), layer=(.24, .30), walls=(2, 2), top=4, bottom=3, infill=(10, 'gyroid'), brim=0, gap=.1,
                  support='own material, tree', threshold=(35, 30), z_gap=.2, seam='aligned', parts='boards, module, lidar, radars, cameras, fans, antennas'),
    'C1 dome': M(material='PETG', process=('0.20mm Standard @BBL H2C', '0.24mm Balanced Quality @BBL H2C 0.6 nozzle'), layer=(.20, .24), walls=(4, 3), top=5, bottom=4, infill=(15, 'gyroid'), brim=12, gap=0,
                 support='own material, tree, on the plate only', threshold=(30, 30), z_gap=.2, seam='aligned, on the joint edge', parts='dome quarters'),
    'C2 wall': M(material='ASA', process=('0.20mm High Quality @BBL H2C', '0.24mm Balanced Strength @BBL H2C 0.6 nozzle'), layer=(.20, .24), walls=(5, 4), top=6, bottom=5, infill=(25, 'gyroid'), brim=8, gap=0,
                 support='Support for ABS as contact layers, or ASA with a gap', threshold=(30, 30), z_gap=.2, seam='aligned, painted on an inner corner, not on a seal land or joint', parts='wall ring of the working pod'),
    'C2 dome': M(material='ASA', process=('0.20mm High Quality @BBL H2C', '0.24mm Balanced Quality @BBL H2C 0.6 nozzle'), layer=(.20, .24), walls=(4, 3), top=6, bottom=5, infill=(25, 'gyroid'), brim=12, gap=0,
                 support='ASA with a gap, tree, on the plate only', threshold=(30, 30), z_gap=.2, seam='aligned, on the joint edge', parts='dome quarters'),
    'C2 small': M(material='ASA', process=('0.20mm Standard @BBL H2C', '0.24mm Balanced Strength @BBL H2C 0.6 nozzle'), layer=(.20, .24), walls=(4, 3), top=5, bottom=5, infill=(40, 'gyroid'), brim=5, gap=0,
                  support='Support for ABS as contact layers', threshold=(30, 30), z_gap=.2, seam='aligned, on an edge', parts='fan shroud, grille, caps, cable holders, drill jigs that get warm'),
    'soft': M(material='TPU', process=('0.20mm Standard @BBL H2C', '0.24mm Balanced Strength @BBL H2C 0.6 nozzle'), layer=(.20, .24), walls=(3, 2), top=4, bottom=4, infill=(20, 'gyroid'), brim=0, gap=.1,
              support='none, design without', threshold=(30, 30), z_gap=.2, seam='aligned', parts='feet, grommets, cradle, dummy pads')}

# speeds in mm/s and accelerations in mm/s2 of the process presets for the 0.4 nozzle (P). Only the estimate of the printing time uses them
SPEED_KEYS = ('outer_wall_speed', 'inner_wall_speed', 'sparse_infill_speed', 'internal_solid_infill_speed', 'top_surface_speed', 'initial_layer_speed', 'gap_infill_speed', 'bridge_speed', 'support_speed', 'support_interface_speed',
              'travel_speed', 'default_acceleration', 'outer_wall_acceleration', 'initial_layer_acceleration', 'travel_acceleration')
SPEED = {'Standard': (200, 300, 350, 250, 200, 50, 250, 50, 150, 80, 1000, 8000, 5000, 500, 10000), 'High Quality': (60, 150, 200, 200, 150, 50, 250, 50, 150, 80, 500, 4000, 2000, 500, 10000)}


def speeds(job):
    n = next(k for k in SPEED if k in JOBS[job]['process'][0])
    return dict(zip(SPEED_KEYS, SPEED[n]))


# ------------------------------------------------------------------ gaps on each side of a fit, as modelled. E for the range of 0.2 to 0.4, the choice is D. Test T1 corrects them
FIT = dict(press=.10, key=.20, slide=.30, glue=.20, loose=.40, plug=.30, bought=.30)
FIT_USE = dict(press='pin that stays in', key='bow tie key, short tongue, short step', slide='sliding faces longer than 50 mm', glue='tongue in groove with glue', loose='large faces, caps that come off often',
               plug='opening for a real plug or cable gland', bought='seat for a bought part of up to 100 mm, longer ones need growth() on top')
HOLE = {'M2': 2.6, 'M2.5': 3.1, 'M3': 3.6, 'M4': 4.7, 'M5': 5.7, 'M6': 6.8, 'M8': 9.2}      # free hole in a print: medium row of ISO 273 (M) and 0.2 because printed holes come out small (M)
SELF_CUT = {'M2': 1.7, 'M2.5': 2.15, 'M3': 2.6, 'M4': 3.5, 'M5': 4.4, 'M6': 5.3}            # M: the screw cuts its own thread, about five times. C1, in C2 only well caps and mesh, there with a hand tap
INSERT = {  # brass insert for hot pressing: hole, length, smallest wall around the hole. E, the column of the hole is our reading. Torque D
    'M3': M(hole=4.0, length=5.7, wall=1.6, code='RX-M3x5.7', torque=.4), 'M4': M(hole=5.6, length=8.1, wall=2.1, code='RX-M4x8.1', torque=.6), 'M5': M(hole=6.4, length=9.5, wall=2.6, code='RX-M5x9.5', torque=1.0)}
INSERT_SPARE = 1.0                                                                          # E: hole deeper than the insert
CORD = {3.0: M(width=3.8, depth=2.3), 1.8: M(width=2.4, depth=1.35)}                        # D: groove in a print, 0.2 wider than in metal. 3.0 has the depth of the lid of the pod
SQUEEZE = (.15, .30)                                                                        # M: share of the cord that is pressed
DOME_STAND = dict(face='side skirt', tilt=2.0, sink=.4)                                     # C: the skirt has 2 degrees of draft and is bent by about 0.3 mm. Tilted only, it stands on 0.4 cm2. Cut flat by 0.4 mm as well, it stands on 17 to 20 cm2
FOOT = dict(load=40.0, tall=3.0, tall_brim=8.0, high=100.0, step=2.0, pull=.01)              # D: rules for the first layer, see check_print.py. load: cm3 of the piece for each cm2 of contact. tall: height by width from which the wide brim is needed, without gap above the height high. step: cm2 that may start in the air less than one layer above the plate. pull: N/mm2 from the weight of a piece that leans
LIMIT = dict(overhang=45, bridge=10, bridge_hidden=15, wall=1.2, wall_c1=2.0, wall_wet=3.0, foot_chamfer=.5, corner_radius=3.0, seam_to_hole=8.0, flat_land=.2, dome=2.5)
# bridge_hidden: face inside a cap or a hook that nobody sees and nothing seals (M)
# overhang: from vertical, visible and sealing faces (M). The presets put support below faces that are less than 30 degrees above level, 35 at 0.24 mm (P), so inside faces may lean to 55. corner_radius: E. The rest D
JOINT = dict(
    key=M(length=24.0, neck=8.0, head=14.0, depth=2.6, thick=2.4, pitch=60.0),              # bow tie across the seam, in a pocket of 2.6 mm on the underside of a 4 mm floor
    step=M(length=8.0, thick=1.5),                                                          # outer part of the wall that goes over the cut, overlap 8 mm, C1. The upper walls are only 3 mm thick
    # C2: rib along the seam on the inside of the wall. axis: distance from the outside face to the middle of the tongue and to the middle of the screws
    # flange: length of the rib on the side of the screw head and on the side of the insert. pitch: largest distance of two screws. More than 16.5 would touch a post of the metal frame
    tongue=M(rib=16.5, axis=5.0, thick=3.0, length=5.0, groove=3.4, depth=5.4, screw='M4', screw_axis=11.5, boss=10.0, pitch=18.0, flange=(8.0, 11.0)),
    metal=M(strip=(8.0, 3.0), pressed=2.0, screw='M4', hole=5.8, screws=18, pitch=105.0))   # C2: foot of the walls on the metal plate, values of ../frame/c2_frame.py. Bought EPDM strip 8 x 3 pressed to 2, holes of 5.8 in the plate


def growth(length, dt, a='ASA', b='aluminium'):
    """How much longer than b a part of a gets when it warms by dt."""
    return (EXPANSION[a] - EXPANSION[b]) * length * dt


def shrink_preset(designed, measured, preset=100.0):
    """New value for the field "shrinkage" from a test print that was made with the value preset."""
    return preset * measured / designed


def squeeze(cord, depth, gap=0.0):
    return (cord - depth - gap) / cord


def clamp(size, torque, k=.2):
    """Force of a screw in N. k: dry thread (M)."""
    return torque / (k * float(size[1:]) / 1000)


def insert_ok(size, boss, depth):
    """Missing diameter and missing depth of a boss for an insert. 0, 0 is good."""
    i = INSERT[size]
    return max(0.0, round(i['hole'] + 2 * i['wall'] - boss, 2)), max(0.0, round(i['length'] + INSERT_SPARE - depth, 2))


# ------------------------------------------------------------------ test prints, built by tests.py
TESTS = {
    'T1': M(name='fit coupon', material=('PETG', 'ASA'), job=('C1 shell', 'C2 wall'), size=(100, 70, 34),
            content=dict(floor=4.0, seam='along x at half width', key_gaps=(.15, .20, .25), bosses=(('M3', 8), ('M4', 10), ('M4', 9), ('M5', 12)), boss_height=12.0, holes=(3.4, 3.6, 3.8, 4.5, 4.7, 4.9),
                         self_cut=('M2', 'M2.5'), groove=M(cord=3.0, length=60.0, radius=7.8), joint=dict(PETG='step', ASA='tongue'), joint_height=30.0)),
    'T2': M(name='long corner', material=('ASA',), job=('C2 wall',), size=(210, 200, 60),
            content=dict(outline='quarter of the outside of the pod, x > 0 and y > 0', wall=4.0, floor=4.0, flange=30.0, bar=16.0, height=60.0, marks=dict(x=(20, 200), y=(20, 190)))),
    'T3': M(name='leak box', material=('ASA',), job=('C2 wall',), size=(80, 80, 50),
            content=dict(wall=4.0, floor=4.0, halves=2, joint='tongue', lid=6.0, cord=3.0, screws='M4', edge=6.0, seal_at=13.2, land=16.0)),
    'T4': M(name='dome sample', material=('ASA',), job=('C2 dome',), size=(140, 45, 80),
            content=dict(box=(70, 210, 120, 200), part='dome of the model, with one screw seat and the edge over the intake', stand='side skirt down, tilted 2 degrees, cut flat by 0.4 mm'))}
PASS = dict(length_100=.2, key_step=.2, insert_tilt=1.0, insert_torque=2.0, insert_pull=250.0, groove_width=.15, groove_depth=.1, lift=.3, seam_flat=.2, large=.3, lean=.5, leak_hours=24, dome_wall=2.6)
# insert_torque: times the torque in INSERT. insert_pull: N for 10 minutes on M4. lift, large, lean: T2 in mm. dome_wall: smallest wall of T4


# ------------------------------------------------------------------ compare with the profiles
def profiles(folder):
    idx = {}
    for kind in ('machine', 'process', 'filament'):
        for f in (Path(folder) / kind).glob('*.json'):
            d = json.loads(f.read_text(encoding='utf-8'))
            idx[kind, d.get('name', f.stem)] = d

    def get(kind, name):
        d = idx[kind, name]
        return {**(get(kind, d['inherits']) if d.get('inherits') else {}), **d}
    return get


def check(folder):
    get, bad, n = profiles(folder), [], 0

    def same(what, mine, theirs):
        nonlocal n
        n += 1
        if mine != theirs:
            bad.append(f'{what}: here {mine}, profile {theirs}')
    num = lambda v: float(v[0] if isinstance(v, list) else v)
    rect = lambda s: ((lambda p: (min(q[0] for q in p), min(q[1] for q in p), max(q[0] for q in p), max(q[1] for q in p)))([tuple(map(int, c.split('x'))) for c in (s.split(',') if isinstance(s, str) else s)]))
    for i, d in enumerate((0.4, 0.6)):
        m = get('machine', f'Bambu Lab H2C {d} nozzle')
        same('bed', (0, 0, *PRINTER['bed']), rect(m['printable_area']))
        same('height', PRINTER['height'], num(m['printable_height']))
        for j, s in enumerate(('left', 'right')):
            a = PRINTER[s]
            same(s, (a['x'][0], a['y'][0], a['x'][1], a['y'][1], a['z']), (*rect(m['extruder_printable_area'][j]), int(m['extruder_printable_height'][j])))
            same(s + ' hotends', a['hotends'], int(m['extruder_max_nozzle_count'][j]))
            same(s + ' never', PRINTER[s + '_never'], tuple(m['unprintable_filament_types'][j].split(',')))
        same('clump zone', PRINTER['clump_zone'], rect(m['wrapping_exclude_area']))
        same('layers', PRINTER['layer'][d], (num(m['min_layer_height']), num(m['max_layer_height'])))
        for k, v in MATERIAL.items():
            f = get('filament', v['preset'][i])
            same(f'{k} {d} fits the printer', True, f'Bambu Lab H2C {d} nozzle' in f['compatible_printers'])
            own = (v['nozzle'], v['bed'], v['chamber'], *v['fan'], v['fan_off'], v['slow'], v['density'], v['flow'][d][0])
            keys = ('nozzle_temperature', 'textured_plate_temp', 'chamber_temperatures', 'fan_min_speed', 'fan_max_speed', 'overhang_fan_speed', 'close_fan_the_first_x_layers', 'slow_down_layer_time', 'filament_density', 'filament_max_volumetric_speed')
            same(f'{k} {d}', tuple(map(float, own)), tuple(num(f[q]) for q in keys))
            q = f['filament_max_volumetric_speed']
            same(f'{k} {d} high flow', float(v['flow'][d][1]), float(q[min(1, len(q) - 1)]))
            same(f'{k} {d} drying', tuple(float(x) for p in v['dry'] for x in p), tuple(float(f[q][j]) for j in (0, 1) for q in ('filament_dev_ams_drying_temperature', 'filament_dev_ams_drying_time')))
            same(f'{k} {d} hard nozzle', v['hard'], num(f['required_nozzle_HRC']) >= 40)
            same(f'{k} {d} no correction for shrinkage', '100%', f['filament_shrink'][0])
            only = {1: 'left', 2: 'right'}.get(int(num(f['filament_printable'])), 'both')
            n += 1
            if only not in ('both', v['side']):
                bad.append(f'{k} {d}: only on the {only} side in the profile')
        for k, v in JOBS.items():
            p = get('process', v['process'][i])
            same(f'{k} {d} fits the printer', True, f'Bambu Lab H2C {d} nozzle' in p['compatible_printers'])
            same(f'{k} {d}', (v['layer'][i], PRINTER['first_layer'][d], float(v['threshold'][i]), v['z_gap'], *PRINTER['line'][d]),
                 tuple(num(p[q]) for q in ('layer_height', 'initial_layer_print_height', 'support_threshold_angle', 'support_top_z_distance', 'outer_wall_line_width', 'inner_wall_line_width')))
            if d == 0.4:
                same(f'{k} speeds', tuple(map(float, speeds(k).values())), tuple(num(p[q]) for q in SPEED_KEYS))
    print(f'{n} values compared, {len(bad)} differ')
    print('\n'.join(bad))
    return not bad


# ------------------------------------------------------------------ free places for seams in the housing
def seam_rows():
    """For each place of a vertical cut through the housing: smallest distance to a boss, a gland, a drain or a lid screw, the walls and pads that it cuts, distance to the wall of the next pocket."""
    sys.dont_write_bytecode = True
    import solids                                                      # puts the folder of the pod model on the path
    import body as Q
    from dims import CAM, CONN, RAD, WALL, WELL_T, bay_plan, box, pocket_plan, well_plan
    pts = [(p, 4) for p in (*Q.CAR_X, *Q.PWR_X, *Q.BASES, *sum(Q.SHELF_X.values(), []))] + [(p, 3.5) for p in (*Q.NET_X, Q.NET_MID)] + [(Q.GROUND, 7)]
    c, e = Q.IFAN['c'], Q.IFAN['p']
    pts += [((c[0] + a, c[1] + b), 4.5) for a in (e, -e) for b in (e, -e)] + [(p, 5) for p in Q.LID_X] + [(p[:2], 6) for p in Q.dome_columns()] + [(p[:2], r) for p, r in Q.DRAINS]
    pts += [((p[0] + d[0] * u, p[1] + d[1] * u), {12: 10.5, 16: 12.0}[m]) for p, d, m in (*Q.GL.values(), Q.VENT) for u in (0, 7)]      # glands with their bosses
    area = {q: pocket_plan(q, WALL) for q in RAD} | {q: well_plan(q, WELL_T) for q in CAM} | {'fan bay': bay_plan(WALL), 'connector': box(CONN[0] - 24, -200, CONN[0] + 24, -170)}
    area |= {f'pad floor {i}': box(a, y0, b, y1) for i, (a, b, y0, y1, _) in enumerate(Q.RAISED)}

    def line(axis, v, lo, hi):
        g = box(v - .01, lo, v + .01, hi) if axis == 'x' else box(lo, v - .01, hi, v + .01)
        k = 'xy'.index(axis)
        d = min(abs(p[k] - v) - r for p, r in pts if lo <= p[1 - k] <= hi)
        return round(d, 1), [n for n, a in area.items() if a.intersects(g)], min((a.distance(g) for n, a in area.items() if n[0] in 'RCf' and not a.intersects(g)), default=99)
    out = {}
    for name, axis, lo, hi, span in (('cut across the car', 'x', -200, 200, range(-60, 61)), ('front half, cut along the car', 'y', 0, 210, range(-130, 131)), ('rear half, cut along the car', 'y', -210, 0, range(-130, 131))):
        rows = [(v + .5 * h, *line(axis, v + .5 * h, lo, hi)) for v in span for h in (0, 1)]
        out[name] = axis, [r for r in rows if r[1] >= 3 and r[3] >= 3]
    return out


def best_seams(limit=45.0):
    """x of the cut across the car, y of the cut in the front half, y in the rear half. Away from the edge by limit at least, so that no piece gets too long, no cut camera well, 5 mm beside the next boss, 3 mm when there is no such place, then few cut pads."""
    out = []
    for name, (axis, rows) in seam_rows().items():
        for free in (5, 4, 3):
            ok = [r for r in rows if abs(r[0]) <= limit and r[1] >= free and not any(n[0] == 'C' for n in r[2])]
            if ok:
                break
        else:
            raise SystemExit(f'{name}: no place for a seam, every line comes closer than 3 mm to a boss. printer.py --seams shows the places. Change LIMIT or the pieces in c1.py')
        out.append(min(ok, key=lambda r: (3 * sum(n.startswith('pad') for n in r[2]) + 5 * ('connector' in r[2]) - min(r[1], 15), abs(r[0])))[0])
    return tuple(out)


def seams():
    found = seam_rows()                                                 # first: it puts the folder of the pod model on the path
    from dims import SEAT, WALL, WELL_T
    for name, (axis, rows) in found.items():
        rows.sort(key=lambda r: (len([n for n in r[2] if n[0] != 'p']), len(r[2]), -min(r[1], r[3])))
        best = {}
        for r in rows:                                                  # the best place for each set of cut walls
            best.setdefault(tuple(r[2]), r)
        print(name)
        for v, d, cut, w in list(best.values())[:5]:
            print(f'  {axis} = {v:6.1f}  {d:4.1f} mm to the next boss, {w:4.1f} mm to the wall of the next pocket, cuts: {", ".join(cut) or "nothing"}')
    print('used for C1:')
    for v, (name, (axis, rows)) in zip(best_seams(), found.items()):
        _, d, cut, w = next(r for r in rows if r[0] == v)
        print(f'  {name}: {axis} = {v:g}, {d:.1f} mm to the next boss, {w:.1f} mm to the wall of the next pocket, cuts: {", ".join(cut) or "nothing"}')
    print(f'opening for the lid {SEAT.bounds[2] - SEAT.bounds[0]:.0f} x {SEAT.bounds[3] - SEAT.bounds[1]:.0f} mm, wall {WALL:g} mm, wells {WELL_T:g} mm')


# ------------------------------------------------------------------ tables of settings.md
def tables():
    deg = lambda v: f'{v}' if v else 'off'
    row = lambda *c: '| ' + ' | '.join(str(x) for x in c) + ' |'
    head = lambda c, a=None: [row(*c), '|' + '|'.join('---:' if a and a[i:i + 1] == 'r' else '---' for i in range(len(c))) + '|']
    mm = lambda v: ' x '.join(f'{x:.0f}' for x in v)
    T = {}
    t = head(('Nozzle', 'Reach x', 'Reach y', 'Height', 'Piece with 8 mm brim', 'Same, with prime tower', 'Piece with 5 mm brim'), 'lrrrrrr')
    for s, n in (('left', 'Left, one hotend'), ('right', 'Right, up to six hotends'), ('both', 'Both in one job')):
        a = PRINTER[s]
        t.append(row(n, f"{a['x'][0]} to {a['x'][1]}", f"{a['y'][0]} to {a['y'][1]}", a['z'], mm(usable(s)), mm(usable(s, tower=True)), mm(usable(s, 5, .1))))
    T['area'] = t
    t = head(('Material', 'Preset, 0.4 nozzle', 'Nozzle', 'Plate', 'Chamber', 'Fan, at overhangs (%)', 'Flow 0.4 / 0.6 (mm³/s)', 'Drying, AMS 2 Pro or AMS HT', 'Side', 'Use'), 'llrrrllll')
    for k, v in MATERIAL.items():
        f, d = v['fan'], v['dry']
        t.append(row(k, f"`{v['preset'][0]}`", v['nozzle'], v['bed'], deg(v['chamber']), (f'{f[0]} to {f[1]}' if f[0] < f[1] else f'{f[0]}') + f', {f[2]}', f"{v['flow'][.4][0]:g} / {v['flow'][.6][0]:g}",
                     f'{d[0][0]} °C {d[0][1]} h, {d[1][0]} °C {d[1][1]} h', dict(both='any', left='left only', right='right only')[v['side']], v['use'] + (', hardened nozzle' if v['hard'] else '')))
    T['materials'] = t
    j = JOBS
    t = head(('Setting', *j))
    two = lambda p: ' / '.join(f'{x:g}' for x in p)
    for n, f in (('Material', lambda v: v['material']), ('Parts', lambda v: v['parts']), ('Process preset, 0.4 nozzle', lambda v: f"`{v['process'][0]}`"), ('Process preset, 0.6 nozzle', lambda v: f"`{v['process'][1]}`"),
                 ('Layer 0.4 / 0.6 (mm)', lambda v: two(v['layer'])), ('Wall loops 0.4 / 0.6', lambda v: two(v['walls'])), ('Top, bottom layers', lambda v: f"{v['top']}, {v['bottom']}"),
                 ('Infill', lambda v: f"{v['infill'][0]} % {v['infill'][1]}"), ('Brim (mm), gap to the part', lambda v: f"{v['brim']}, {v['gap']:g}" if v['brim'] else 'none'), ('Support', lambda v: v['support']), ('Seam', lambda v: v['seam']),
                 ('Chamber', lambda v: deg(MATERIAL[v['material']]['chamber']))):
        t.append(row(n, *(f(v) for v in j.values())))
    T['jobs'] = t
    t = head(('Fit', 'Gap on each side (mm)', 'For'), 'lrl')
    T['fits'] = t + [row(k, f'{v:.2f}', FIT_USE[k]) for k, v in FIT.items()]
    t = head(('Thread', 'Free hole', 'Self cut hole, C1, in C2 only well caps and mesh', 'Insert', 'Hole for the insert', 'Depth of the hole', 'Smallest boss', 'Torque (Nm)', 'Clamp force (N)'), 'lrrlrrrrr')
    for k, v in HOLE.items():
        i = INSERT.get(k)
        t.append(row(k, v, SELF_CUT.get(k, ''), *((i['code'], i['hole'], f"{i['length'] + INSERT_SPARE:.1f}", f"{i['hole'] + 2 * i['wall']:.1f}", i['torque'], f"{clamp(k, i['torque']):.0f}") if i else [''] * 6)))
    T['threads'] = t
    p = HERE / 'settings.md'
    s, n = p.read_text(encoding='utf-8'), 0
    for k, v in T.items():
        a, b = f'<!-- table {k} -->\n', f'<!-- end {k} -->'
        i, e = s.index(a) + len(a), s.index(b)
        s, n = s[:i] + '\n'.join(v) + '\n' + s[e:], n + 1
    p.write_text(s, encoding='utf-8')
    print(n, 'tables written')


if __name__ == '__main__':
    a = sys.argv[1:]
    if '--check' in a:
        f = a[a.index('--check') + 1] if len(a) > a.index('--check') + 1 else ''
        if not f:
            sys.exit('give the folder resources/profiles/BBL of Bambu Studio')
        sys.exit(0 if check(f) else 1)
    elif '--seams' in a:
        seams()
    elif '--tables' in a:
        tables()
    else:
        for s in ('left', 'right', 'both'):
            print(s, ' x '.join(f'{v:.0f}' for v in usable(s)))
