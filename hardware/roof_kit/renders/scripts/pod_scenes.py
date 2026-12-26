"""Render the compact pod.   python pod_scenes.py SCENE GLB OUT.png [samples] [scale]"""
import math
import os
import sys

import bpy
from mathutils import Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import studio as st
import scenes as sc

v, glb, out = sys.argv[1:4]
samples = int(sys.argv[4]) if len(sys.argv) > 4 else 32
k = float(sys.argv[5]) if len(sys.argv) > 5 else 1.0
sc.GLB = glb
sc.GROUPS = ('skin', 'box', 'boards', 'sensors', 'mounts', 'crossbars', 'rails', 'cabling')
st.reset(samples=samples, w=int(1600 * k), h=int(1000 * k), threads=2)
bpy.context.scene.view_settings.look = 'AgX - Medium High Contrast'
bpy.context.scene.view_settings.exposure = .45
o = sc.load()


def hide(f):
    for n in list(o):
        if f(n.lower(), o[n]['grp']):
            bpy.data.objects.remove(o.pop(n), do_unlink=True)


M = sc.materials()
M['silver'] = st.mat('rk_silver', st.srgb('B4BCC2'), metallic=.35, rough=.42)
M['window'] = st.mat('rk_window', (.012, .015, .02), rough=.03, coat=1)
M['radar'] = st.mat('rk_radar2', st.srgb('59626A'), rough=.5)
M['orange'] = st.mat('rk_orange', st.srgb('F08A24'), rough=.45)
for n, ob in o.items():
    m = ob.data.materials[0].name.split('.')[0] if ob.data.materials else ''
    if m in M:
        ob.data = ob.data.copy(); ob.data.materials.clear(); ob.data.materials.append(M[m])
    for p in ob.data.polygons:
        p.use_smooth = True

if v == 'compare':
    hide(lambda n, g: g in ('crossbars', 'rails', 'cabling'))
    for ob in o.values():
        ob.location.y -= .42; ob.location.z -= .018
    sc.GLB = os.environ['OLD_GLB']
    old = sc.load()
    lo = min((old[n].matrix_world @ Vector(c)).z for n in old if old[n]['grp'] == 'skin' for c in old[n].bound_box)
    for n, ob in old.items():
        if ob['grp'] in ('crossbars', 'frame'):
            bpy.data.objects.remove(ob, do_unlink=True); continue
        for p in ob.data.polygons:
            p.use_smooth = True
        ob.location.y += .50; ob.location.z -= lo
    st.world('F6F8FA', 'D5DBE0', .95)
    st.floor(-.001, catcher=True)
    st.area('key', (2.4, -2.4, 3.0), (0, 0, .1), 2.4, 90)
    st.area('fill', (-2.4, 2.4, 2.0), (0, 0, .1), 2.4, 30)
    st.camera((3.6, -.55, 1.9), (0, .17, .06), 58)
    st.render(out)
    st.backdrop(out, out, 'F7F9FA', 'DDE3E8')
elif v in ('front', 'rear', 'side', 'top', 'open'):
    st.world('F6F8FA', 'D5DBE0', .95)
    if v == 'open':
        hide(lambda n, g: n.startswith(('pod_dome', 'pod_seam', 'pod_lid', 'pod_fins', 'gnss', 'lidar', 'rk_nav', 'nav_sma')) or g in ('crossbars', 'rails', 'cabling'))
        z = sc.box(list(o.values()))[0].z - .001
    else:
        z = -.032
    st.floor(z, catcher=True)
    st.area('key', (1.0, -1.3, 1.5), (0, 0, .1), 1.2, 22)
    st.area('fill', (-1.4, 1.0, 1.0), (0, 0, .1), 1.4, 9)
    st.area('rim', (-.9, -1.2, .7), (0, 0, .1), .7, 6)
    cam = {'front': ((1.25, -.86, .60), (0, 0, .105), 62), 'rear': ((-1.25, -.90, .58), (-.02, 0, .10), 60), 'side': ((0, -1.7, .30), (0, 0, .12), 62),
           'top': ((0, -.001, 2.0), (0, 0, 0), 70), 'open': ((.42, -.62, .95), (0, 0, .03), 60)}[v]
    st.camera(*cam)
    st.render(out)
    st.backdrop(out, out, 'F7F9FA', 'DDE3E8')
else:
    import car
    bpy.context.scene.view_settings.exposure = -.1
    car.build()
    bars = [sc.box([ob]) for n, ob in o.items() if n.lower().startswith('crossbar')]
    car.towers([(lo.x + hi.x) / 2 * 1000 for lo, hi in bars], min(lo.z for lo, hi in bars) * 1000)
    dz = float(os.environ.get('POD_DZ', '0'))
    st.world('EEF3F7', 'C3CBD2', 1.0)
    st.floor(car.GROUND / 1000, color='D9DEE2')
    st.area('key', (4, -5, 5), (0, 0, -.5), 4, 420)
    st.area('fill', (-5, 4, 4), (0, 0, -.5), 4, 160)
    cam = {'car': ((6.3, -5.7, 1.25), (-.12, 0, -.72), 50), 'car_rear': ((-7.2, -4.3, 1.25), (-.9, 0, -.8), 50), 'car_close': ((2.5, -2.1, .85), (0, 0, -.02), 50)}[v]
    st.camera(*cam)
    st.render(out)
