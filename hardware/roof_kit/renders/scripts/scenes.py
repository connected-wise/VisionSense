"""Render the RK1 product images.   python scenes.py SCENE [--samples N] [--scale F] [--threads N] [--out DIR]

Scenes: hero, rear, vehicle, vehicle_rear, top, exploded, inside, detail. Geometry comes from mechanical/glb/rk1_assembly.glb.
Vehicle scenes also need the Khronos CarConcept sample (CC BY 4.0) for the wheels; without it plain wheels are drawn.
"""
import argparse
import json
import math
import os
import sys

import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import car
import studio as st

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
GLB = f'{ROOT}/mechanical/glb/rk1_assembly.glb'
GROUPS = ('skin', 'frame', 'box', 'boards', 'sensors', 'mounts', 'crossbars')


def materials():
    return {
        'white': st.mat('rk_white', st.srgb('F1F3F4'), rough=.36, coat=.35, coat_rough=.2, bump=.02),
        'grey': st.mat('rk_grey', st.srgb('8A949C'), rough=.45, metallic=.2),
        'alu': st.mat('rk_alu', st.srgb('C9CED2'), metallic=1, rough=.34),
        'alu_dark': st.mat('rk_alu_dark', st.srgb('6E777E'), metallic=.9, rough=.4),
        'steel': st.mat('rk_steel', st.srgb('B9BEC3'), metallic=1, rough=.25),
        'black': st.mat('rk_black', st.srgb('2B2F33'), rough=.5),
        'lidar_window': st.mat('rk_lidar_window', (.02, .021, .026), rough=.07, coat=1),
        'glass': st.mat('rk_glass', (.01, .012, .016), rough=.03, coat=1),
        'radar': st.mat('rk_radar', st.srgb('3A4046'), rough=.55),
        'pcb': st.mat('rk_pcb', st.srgb('1F5B46'), rough=.35, coat=.3),
        'rubber': st.mat('rk_rubber', st.srgb('26292C'), rough=.8),
    }


def load(keep=None):
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=GLB)
    objs = [o for o in bpy.data.objects if o not in before]
    bpy.context.view_layer.update()
    out = {}
    for o in objs:
        if o.type != 'MESH':
            continue
        chain, p = [], o
        while p:
            chain.append(p.name.split('.')[0].lower()); p = p.parent
        grp = next((g for g in GROUPS for c in chain if c == g or c.startswith(g + '_') or c.startswith(g + '/')), 'other')
        w = o.matrix_world.copy()
        o.parent = None
        o.matrix_world = w
        o['grp'] = grp
        out[o.name] = o
    for o in objs:
        if o.type != 'MESH':
            bpy.data.objects.remove(o, do_unlink=True)
    return out


def group(objs, *names):
    return [o for o in objs.values() if o['grp'] in names]


def box(objs):
    v = [o.matrix_world @ Vector(c) for o in objs for c in o.bound_box]
    return Vector([min(p[i] for p in v) for i in range(3)]), Vector([max(p[i] for p in v) for i in range(3)])


def shade(objs, assign):
    """assign: function(name, group) -> material or None to keep the exported one."""
    for n, o in objs.items():
        m = assign(n.lower(), o['grp'])
        if m:
            o.data = o.data.copy(); o.data.materials.clear(); o.data.materials.append(m)
        for p in o.data.polygons:
            p.use_smooth = True
        car.smooth_by_angle(o, 28)


if __name__ == '__main__':
    st.reset(samples=8, w=640, h=360)
    print(json.dumps({g: [n for n, o in load().items() if o['grp'] == g] for g in ('skin',)}))
