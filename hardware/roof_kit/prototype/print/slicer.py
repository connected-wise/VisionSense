"""Estimate of filament and time with PrusaSlicer, for a printer profile made from the numbers of the H2C in printer.py. Bambu Studio slices in its own way, so its grams and hours are the real ones.
The estimate leaves out: heating the chamber, levelling, purging when a second filament is used, and the slower chamber fan rules of the maker."""
import math
import re
import subprocess
import tempfile
from pathlib import Path

import numpy as np

import printer as pr
from plates import read_3mf, stl
from solids import Manifold, Mesh, arrays, join

PROGRAM = 'prusa-slicer'
WARM = 0.15             # hours for heating and levelling, D


def ini(job, support, nozzle=0.4, build_plate_only=False, brim=None):
    """Text of a profile for PrusaSlicer 2.7."""
    j, i = dict(pr.JOBS[job]), (0.4, 0.6).index(nozzle)
    j['brim'] = j['brim'] if brim is None else brim
    m, v = pr.MATERIAL[j['material']], pr.speeds(job)
    p = pr.PRINTER
    a, b = p['bed']
    s = dict(
        printer_technology='FFF', gcode_flavor='marlin2', bed_shape=f'0x0,{a}x0,{a}x{b},0x{b}', max_print_height=p['left']['z'], nozzle_diameter=nozzle, filament_diameter=1.75, filament_density=m['density'],
        layer_height=j['layer'][i], first_layer_height=p['first_layer'][nozzle], perimeters=j['walls'][i], top_solid_layers=j['top'], bottom_solid_layers=j['bottom'], fill_density=f"{j['infill'][0]}%", fill_pattern=j['infill'][1],
        perimeter_generator='arachne', external_perimeter_extrusion_width=p['line'][nozzle][0], perimeter_extrusion_width=p['line'][nozzle][1], infill_extrusion_width=p['line'][nozzle][1], solid_infill_extrusion_width=p['line'][nozzle][1],
        top_infill_extrusion_width=p['line'][nozzle][0], first_layer_extrusion_width=.5 if nozzle == .4 else .62, extrusion_width=p['line'][nozzle][1], seam_position='aligned',
        brim_width=j['brim'], brim_separation=j['gap'], brim_type='outer_only' if j['brim'] else 'no_brim', skirts=0,
        support_material=int(support), support_material_auto=1, support_material_style='organic', support_material_threshold=j['threshold'][i], support_material_contact_distance=j['z_gap'], support_material_buildplate_only=int(build_plate_only),
        support_material_interface_layers=2, support_material_spacing=2.5, support_material_xy_spacing='0.35', dont_support_bridges=1,
        external_perimeter_speed=v['outer_wall_speed'], perimeter_speed=v['inner_wall_speed'], small_perimeter_speed='50%', infill_speed=v['sparse_infill_speed'], solid_infill_speed=v['internal_solid_infill_speed'],
        top_solid_infill_speed=v['top_surface_speed'], first_layer_speed=v['initial_layer_speed'], gap_fill_speed=v['gap_infill_speed'], bridge_speed=v['bridge_speed'], support_material_speed=v['support_speed'],
        support_material_interface_speed=v['support_interface_speed'], travel_speed=v['travel_speed'], enable_dynamic_overhang_speeds=0,
        default_acceleration=v['default_acceleration'], external_perimeter_acceleration=v['outer_wall_acceleration'], perimeter_acceleration=v['default_acceleration'], first_layer_acceleration=v['initial_layer_acceleration'],
        travel_acceleration=v['travel_acceleration'], infill_acceleration=v['default_acceleration'], machine_limits_usage='time_estimate_only',
        machine_max_acceleration_x='20000,20000', machine_max_acceleration_y='20000,20000', machine_max_acceleration_z='500,500', machine_max_acceleration_e='5000,5000', machine_max_acceleration_extruding='20000,20000',
        machine_max_acceleration_retracting='5000,5000', machine_max_acceleration_travel='9000,9000', machine_max_feedrate_x='1000,1000', machine_max_feedrate_y='1000,1000', machine_max_feedrate_z='30,30', machine_max_feedrate_e='50,50',
        machine_max_jerk_x='9,9', machine_max_jerk_y='9,9', machine_max_jerk_z='3,3', machine_max_jerk_e='2.5,2.5', retract_length=.8, retract_speed=30, retract_before_travel=1, retract_lift=.4, retract_layer_change=1,
        filament_max_volumetric_speed=m['flow'][nozzle][0], temperature=m['nozzle'], first_layer_temperature=m['nozzle'], bed_temperature=m['bed'], first_layer_bed_temperature=m['bed'], cooling=1, slowdown_below_layer_time=m['slow'],
        min_print_speed=10, fan_always_on=1, min_fan_speed=m['fan'][0], max_fan_speed=m['fan'][1], bridge_fan_speed=m['fan'][2], disable_fan_first_layers=m['fan_off'], gcode_comments=0, gcode_resolution=.0125, resolution=.01)
    return ''.join(f'{k} = {x}\n' for k, x in s.items())


def hours(t):
    u = dict(d=24, h=1, m=1 / 60, s=1 / 3600)
    return sum(int(a) * u[b] for a, b in re.findall(r'(\d+)([dhms])', t))


def run(path, job, support, folder=None, build_plate_only=False, keep=False, nozzle=.4, brim=None):
    """Slices one plate file. Returns grams, hours, layers and the messages of the program."""
    ms = [Manifold(Mesh(v.astype(np.float32), f.astype(np.uint32))).transform(M) for _, v, f, Ms in read_3mf(path) for M in Ms]
    with tempfile.TemporaryDirectory(dir=folder) as d:
        d = Path(d)
        (d / 'p.ini').write_text(ini(job, support, nozzle, build_plate_only=build_plate_only, brim=brim))
        (d / 'p.stl').write_bytes(stl(join(ms)))
        g = d / 'p.gcode'
        r = subprocess.run([PROGRAM, '--load', d / 'p.ini', '--dont-arrange', '--export-gcode', '--threads', '1', '-o', g, d / 'p.stl'], capture_output=True, text=True)
        if not g.exists():
            raise RuntimeError(f'{path.name}: {(r.stdout + r.stderr)[-800:]}')
        t = g.read_text()
        if keep:
            Path(keep).write_text(t)
    q = lambda p: re.search(p, t)[1]
    msg = [x.strip() for x in (r.stdout + r.stderr).splitlines() if re.search('warning|error|unstable|empty|loose|bridg|stability|thin', x, re.I)]
    msg = [re.sub(r'^\[[\d .:-]+\] \[0x[0-9a-f]+\] \[\w+\]\s*', '', m) for m in msg]      # without time and address of the log
    msg = [m + (f' ({msg.count(m)} times)' if msg.count(m) > 1 else '') for m in dict.fromkeys(msg)]
    kinds = {}
    e, last, kind, rel = 0.0, 0.0, '', 'M83' in t
    for L in t.splitlines():
        if L.startswith(';TYPE:'):
            kind = L[6:]
        elif L.startswith('G1') and ' E' in L:
            x = float(re.search(r' E(-?[\d.]+)', L)[1])
            dx = x if rel else x - last
            last = x
            kinds[kind] = kinds.get(kind, 0.0) + max(0.0, dx) * (' X' in L or ' Y' in L)
        elif L.startswith('G92 E'):
            last = float(L[5:])
    k = math.pi * 1.75 ** 2 / 4 / 1000 * pr.MATERIAL[pr.JOBS[job]['material']]['density']
    kinds = {a: b * k for a, b in kinds.items()}
    sup = sum(b for a, b in kinds.items() if a.startswith('Support'))
    return dict(g=float(q(r'; (?:total )?filament used \[g\] = ([\d.]+)')), h=round(hours(q(r'; estimated printing time \(normal mode\) = (.*)')) + WARM, 2), support_g=round(sup, 1), brim_g=round(kinds.get('Skirt/Brim', 0.0), 1), layers=t.count(';LAYER_CHANGE'), msg=msg)


# ------------------------------------------------------------------ picture of single layers
COLOUR = {'External perimeter': (214, 90, 40), 'Overhang perimeter': (200, 30, 160), 'Perimeter': (240, 170, 60), 'Internal infill': (150, 180, 210), 'Solid infill': (90, 130, 190), 'Top solid infill': (60, 90, 160), 'Bridge infill': (60, 160, 90),
          'Support material': (170, 170, 170), 'Support material interface': (110, 110, 110), 'Skirt/Brim': (205, 200, 190), 'Gap fill': (120, 80, 40), 'Internal bridge infill': (90, 190, 120)}


def layers(gcode, at, size=700):
    """One picture for each height in at (share of all layers, 0 to 1), side by side."""
    from PIL import Image, ImageDraw
    from pictures import font
    L = Path(gcode).read_text().split(';LAYER_CHANGE')[1:]
    a, b = pr.PRINTER['bed']
    s = size / a * 2
    out = []
    for w in at:
        n = min(len(L) - 1, max(0, round(w * (len(L) - 1))))
        z = re.search(r';Z:([\d.]+)', L[n])[1]
        im = Image.new('RGB', (int(a * s), int(b * s)), 'white')
        d = ImageDraw.Draw(im)
        x = y = 0.0
        kind = ''
        for q in L[n].splitlines():
            if q.startswith(';TYPE:'):
                kind = q[6:]
            elif q.startswith('G1'):
                c = dict(re.findall(r' ([XYE])(-?[\d.]+)', q))
                u, v = float(c.get('X', x)), float(c.get('Y', y))
                if 'E' in c and float(c['E']) > 0 and (u, v) != (x, y):
                    d.line((x * s, im.height - y * s, u * s, im.height - v * s), fill=COLOUR.get(kind, (0, 0, 0)), width=2)
                x, y = u, v
        im = im.resize((size, int(size * b / a)), Image.LANCZOS)
        ImageDraw.Draw(im).text((8, 6), f'layer {n + 1} of {len(L)}, z {z} mm', fill=(0, 0, 0), font=font(16))
        out.append(im)
    r = Image.new('RGB', (size * len(out), out[0].height), 'white')
    for i, im in enumerate(out):
        r.paste(im, (i * size, 0))
    return r
